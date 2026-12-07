// Estacion base ESP32 para Rover v2 con INA219 e INA228. USB a 115200 baudios.
#include <Arduino.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <LoRa.h>
#include <math.h>

namespace V2 {
constexpr size_t SIZE=64;
constexpr uint32_t RADIO_RETRY_MS=3000;
constexpr int GET=1, DATA=2, SET=3, ACK=4, ERROR=5, HEARTBEAT=6;
constexpr int SERVO_ID=11, SERVO_PAGES=2, SERVOS_PER_PAGE=3;
constexpr int SERVO_MIN_US=1000, SERVO_MAX_US=2500;
constexpr int INA_ID=12, INA_COUNT=4, FIRST_INA228_PAGE=2;
constexpr long INA228_BUS_MAX=435200, INA228_SHUNT_MAX=2097148;
using Doc=JsonDocument;
struct Profile { const char *name; int sf; long bw; int cr; int pre; };
const Profile PROFILES[]={{"S",7,250000,5,6},{"M",9,125000,6,8},{"E",11,125000,8,10}};
inline bool due(uint32_t now,uint32_t at) { return (int32_t)(now-at)>=0; }
inline bool number(JsonVariantConst v,long lo,long hi) { return v.is<long>() && v.as<long>()>=lo && v.as<long>()<=hi; }
inline void make(Doc &d,int r,int i,int o,uint16_t s,int page=0) {
  d.clear(); d["v"]=2; d["r"]=r; d["i"]=i; d["o"]=o; d["s"]=s; d["p"]=page;
}
inline bool valid(const Doc &d,int origin) {
  if(!d.is<JsonObjectConst>() || d.size()<6 || d.size()>8) return false;
  for(JsonPairConst pair:d.as<JsonObjectConst>()) {
    const char *k=pair.key().c_str();
    if(strcmp(k,"v") && strcmp(k,"r") && strcmp(k,"i") && strcmp(k,"o") && strcmp(k,"s") && strcmp(k,"p") && strcmp(k,"d") && strcmp(k,"e")) return false;
  }
  if(!number(d["v"],2,2) || !number(d["r"],origin,origin) || !number(d["i"],1,255) || !number(d["o"],1,6) || !number(d["s"],1,65535) || !number(d["p"],0,8191)) return false;
  if(d["o"].as<int>()==ERROR) { if(!number(d["e"],1,255)) return false; }
  else if(!d["e"].isUnbound()) return false;
  if(!d["d"].isUnbound()) {
    JsonVariantConst payload=d["d"];
    if(payload.is<JsonArrayConst>()) {
      const bool ina228Sample=origin==1 && d["i"].as<int>()==INA_ID && d["o"].as<int>()==DATA &&
                              number(d["p"],FIRST_INA228_PAGE,INA_COUNT-1) && payload.size()==2;
      if(ina228Sample) {
        if(!number(payload[0],0,INA228_BUS_MAX) || !number(payload[1],-INA228_SHUNT_MAX,INA228_SHUNT_MAX)) return false;
      } else {
        if(payload.size()>6) return false;
        for(JsonVariantConst x:payload.as<JsonArrayConst>()) if(!number(x,-65535,65536)) return false;
      }
    } else if(payload.is<const char*>()) {
      if(d["i"].as<int>()!=5 || d["o"].as<int>()!=DATA || d["p"].as<int>()<2) return false;
      const char *str=payload.as<const char*>(); size_t n=strlen(str);
      if(!n || n>12 || n%4) return false;
      for(size_t k=0;k<n;k++) if(!isalnum((unsigned char)str[k]) && str[k]!='+' && str[k]!='/' && str[k]!='=') return false;
    } else return false;
  }
  return !d.overflowed();
}
inline bool encode(const Doc &d,uint8_t *wire) {
  if(!number(d["r"],0,1) || !valid(d,d["r"].as<int>())) return false;
  size_t n=measureJson(d); if(n>SIZE) return false;
  char text[SIZE+1]; if(serializeJson(d,text,sizeof(text))!=n) return false;
  memset(wire,' ',SIZE); memcpy(wire,text,n); return true;
}
inline bool decode(const uint8_t *wire,size_t n,int origin,Doc &d) {
  if(n!=SIZE) return false;
  size_t end=n; while(end && wire[end-1]==' ') --end;
  for(size_t k=0;k<end;k++) if(wire[k]<32 || wire[k]>126) return false;
  if(!end || deserializeJson(d,(const char*)wire,end) || !valid(d,origin)) return false;
  char text[SIZE+1]; return serializeJson(d,text,sizeof(text))==end && memcmp(text,wire,end)==0;
}
inline int pages(int id) { switch(id) { case 2:return 5; case 3:return 13; case 4:case 6:case 8:return 2; case SERVO_ID:return SERVO_PAGES; case INA_ID:return INA_COUNT; default:return 1; } }
inline uint32_t crc32(const uint8_t *data,size_t length) {
  uint32_t crc=0xffffffffUL;
  for(size_t k=0;k<length;k++) { crc^=data[k]; for(int bit=0;bit<8;bit++) crc=(crc>>1)^((crc&1)?0xedb88320UL:0); }
  return crc^0xffffffffUL;
}
inline void b64(const uint8_t *src,size_t n,char *out) {
  const char *alphabet="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"; size_t at=0;
  for(size_t k=0;k<n;k+=3) {
    uint32_t v=(uint32_t)src[k]<<16; if(k+1<n) v|=(uint32_t)src[k+1]<<8; if(k+2<n) v|=src[k+2];
    out[at++]=alphabet[(v>>18)&63]; out[at++]=alphabet[(v>>12)&63];
    out[at++]=k+1<n?alphabet[(v>>6)&63]:'='; out[at++]=k+2<n?alphabet[v&63]:'=';
  }
  out[at]=0;
}
inline void event(const char *name,uint16_t seq=0,int detail=0) { Serial.printf("{\"event\":\"%s\",\"s\":%u,\"detail\":%d}\n",name,seq,detail); }
class Radio {
  SPIClass *bus=nullptr; int cs=0;
  uint8_t regRead(uint8_t address) {
    bus->beginTransaction(SPISettings(8000000,MSBFIRST,SPI_MODE0));
    digitalWrite(cs,LOW); bus->transfer(address&0x7f); uint8_t value=bus->transfer(0); digitalWrite(cs,HIGH);
    bus->endTransaction(); return value;
  }
  void regWrite(uint8_t address,uint8_t value) {
    bus->beginTransaction(SPISettings(8000000,MSBFIRST,SPI_MODE0));
    digitalWrite(cs,LOW); bus->transfer(address|0x80); bus->transfer(value); digitalWrite(cs,HIGH); bus->endTransaction();
  }
public:
  int mode=0,power=14,rssi=0; float snr=0;
  uint32_t tx=0,rx=0,invalid=0;
  uint32_t airtime() const {
    const Profile &p=PROFILES[mode]; int de=p.sf==11?1:0;
    double symbols=8+ceil((8.0*SIZE-4*p.sf+28+16)/(4*(p.sf-2*de)))*p.cr;
    return (uint32_t)ceil((p.pre+4.25+symbols)*(1UL<<p.sf)*1000.0/p.bw);
  }
  uint32_t timeout() const { return airtime()+1200; }
  bool begin(SPIClass &spi,int sck,int miso,int mosi,int select,int reset,int dio) {
    bus=&spi; cs=select; spi.begin(sck,miso,mosi,select); LoRa.setSPI(spi); LoRa.setPins(select,reset,dio);
    return restart();
  }
  bool restart() {
    // LoRa.begin vuelve a pulsar RESET y verifica la version del chip por SPI.
    if(!LoRa.begin(433000000)) return false;
    apply(0,14);
    return true;
  }
  void apply(int index,int dbm) {
    mode=index; power=dbm; const Profile &p=PROFILES[index]; LoRa.idle();
    LoRa.setSignalBandwidth(p.bw); LoRa.setSpreadingFactor(p.sf); LoRa.setCodingRate4(p.cr); LoRa.setPreambleLength(p.pre);
    // Match the working practice; correct the SF11 / 125k low data rate bit.
    bus->beginTransaction(SPISettings(8000000,MSBFIRST,SPI_MODE0));
    digitalWrite(cs,LOW); bus->transfer(0x26); uint8_t reg=bus->transfer(0); digitalWrite(cs,HIGH);
    reg=(p.sf==11)?(reg|8):(reg&~8);
    digitalWrite(cs,LOW); bus->transfer(0xa6); bus->transfer(reg); digitalWrite(cs,HIGH); bus->endTransaction();
    LoRa.setSyncWord(0x12); LoRa.setTxPower(dbm); LoRa.enableCrc();
    Serial.printf("{\"event\":\"radio_profile\",\"mode\":%d,\"power\":%d,\"sf\":%d,\"bw\":%ld,\"cr\":%d,\"airtime_ms\":%lu}\n",index,dbm,p.sf,p.bw,p.cr,(unsigned long)airtime());
  }
  bool send(const uint8_t *wire) {
    if(regRead(0x42)!=0x12) return false; // REG_VERSION del SX127x
    if(!LoRa.beginPacket() || LoRa.write(wire,SIZE)!=SIZE) return false;
    // Bounded TX: hardware problems must not freeze the USB command processor.
    if(!LoRa.endPacket(true)) return false;
    uint32_t until=millis()+airtime()+1000;
    // IRQ_FLAGS / TX_DONE, as in the driver's blocking endPacket implementation.
    // isTransmitting() is private in LoRa 0.8.0, so do not call it externally.
    while((regRead(0x12)&0x08)==0) { if(due(millis(),until)) { LoRa.idle(); return false; } delay(1); }
    regWrite(0x12,0x08);
    ++tx; return true;
  }
  bool poll(int origin,Doc &d) {
    int n=LoRa.parsePacket(); if(n<=0) return false;
    ++rx;
    if(n!=SIZE) { ++invalid; event("radio_reject",0,n); return false; }
    rssi=LoRa.packetRssi(); snr=LoRa.packetSnr();
    uint8_t wire[SIZE];
    for(size_t offset=0;offset<SIZE;++offset) {
      const int value=LoRa.read();
      if(value<0) { ++invalid; event("radio_reject",0,n); return false; }
      wire[offset]=static_cast<uint8_t>(value);
    }
    if(!decode(wire,SIZE,origin,d)) { ++invalid; event("radio_reject",0,n); return false; }
    return true;
  }
};
inline bool selfTest() {
  Doc d,back; uint8_t wire[SIZE]; make(d,0,9,GET,65535);
  if(!encode(d,wire) || !decode(wire,SIZE,0,back)) return false;
  make(d,1,INA_ID,DATA,65535,INA_COUNT-1);
  JsonArray measurements=d["d"].to<JsonArray>();
  measurements.add(INA228_BUS_MAX); measurements.add(-INA228_SHUNT_MAX);
  if(measureJson(d)!=SIZE || !encode(d,wire) || !decode(wire,SIZE,1,back)) return false;
  make(d,1,5,DATA,65535,7283); d["d"]="AAAAAAAAAAAA";
  return encode(d,wire) && decode(wire,SIZE,1,back);
}
}


#include <esp_system.h>

class StationV2 {
  V2::Radio radio; bool codecReady=false,ready=false,contacted=false;
  enum { NONE=0, QUERY=1, IMAGE=2, RELEASE=3, HB=4, CONFIG=5, PROBE=6, SCAN=7, DRIVE=8 };
  struct Job { bool active=false; int id=0,page=0,total=0; uint16_t seq=0; } query,image;
  int queryOp=V2::GET, servoChannel=0, servoPulse=0; // servoPulse = velocidad -100..100 %
  bool pending=false,release=false; uint16_t releaseSeq=0,nextSeq=1;
  int kind=NONE,attempt=0,requestId=0,requestPage=0,requestOp=0;
  uint16_t requestSeq=0; uint8_t wire[64]; uint32_t deadline=0;
  int configStage=0,wantedMode=-1,wantedPower=14,scanMode=0,configCycles=0;
  uint32_t switchAt=0,lastContact=0,lastHB=0,lastStats=0;
  uint32_t lastRadioAttempt=0;
  uint32_t imageStarted=0, imageNext=0;
  int imageKind=1;                        // 1 detectar ahora, 2 reporte, 3 ultima deteccion
  uint32_t lastPC=0;
  bool driveDirty=false, driveSession=false, driveAllowed=false;
  bool driveAuto=false, sentAuto=false;   // modo autonomo (ID 15) por el mismo canal prioritario
  uint8_t autoMisses=0;
  int driveLeft=0,driveRight=0, sentLeft=0,sentRight=0;
  uint32_t driveAt=0;
  static constexpr uint32_t DRIVE_PC_LEASE=600;
  uint32_t retries=0,failed=0; char line[180]; size_t used=0; bool overflow=false;
  static constexpr int NOARG=INT32_MIN;
  uint16_t seq() { uint16_t value=nextSeq++; if(!nextSeq) nextSeq=1; return value; }
  void finished(const char *event,uint16_t s,int id,const char *job="query") {
    Serial.printf("{\"event\":\"%s\",\"s\":%u,\"i\":%d,\"kind\":\"%s\"}\n",event,s,id,job);
  }
  void transmit() {
    ++attempt;
    if(!radio.send(wire)) V2::event("tx_error",requestSeq);
    // Camera driver may need more than one frame interval for a fresh capture.
    uint32_t wait=(kind==IMAGE && requestPage==0)?max(radio.timeout(),(uint32_t)10000):radio.timeout();
    if(kind==DRIVE) wait=350; // Perfil rapido solamente, sin reintentos de movimiento.
    deadline=millis()+wait;
  }
  void send(int job,int id,uint16_t s,int page,int op,int a=NOARG,int b=NOARG) {
    V2::Doc req; V2::make(req,0,id,op,s,page);
    if(a!=NOARG) { JsonArray d=req["d"].to<JsonArray>(); d.add(a); if(b!=NOARG) d.add(b); } // b puede ser negativo (velocidad)
    if(!V2::encode(req,wire)) { V2::event("encode_error",s); return; }
    pending=true; kind=job; requestId=id; requestSeq=s; requestPage=page; requestOp=op; attempt=0; transmit();
  }
  void beginScan() { configStage=4; scanMode=0; radio.apply(0,14); }
  void reportRadioState() {
    lastRadioAttempt=millis();
    V2::event(ready?"ready":"radio_init_failed");
  }
  void recoverRadio() {
    driveAllowed=false; driveSession=false; driveDirty=false; driveLeft=driveRight=0;
    V2::event("radio_restarting");
    contacted=false;
    ready=radio.restart();
    reportRadioState();
  }
  void modeResult(const V2::Doc &res) {
    if(kind==CONFIG) { configStage=2; switchAt=millis()+700; return; }
    int remoteMode=res["d"][0].as<int>(),remotePower=res["d"][1].as<int>();
    if(!V2::number(res["d"][0],0,2) || !V2::number(res["d"][1],2,20) || remoteMode!=radio.mode) { beginScan(); return; }
    radio.apply(remoteMode,remotePower);
    if(wantedMode>=0 && (remoteMode!=wantedMode || remotePower!=wantedPower)) {
      if(++configCycles<=2) { configStage=1; return; }
      configStage=0; V2::event("radio_failed"); return;
    }
    configStage=0;
    Serial.printf("{\"event\":\"radio_applied\",\"mode\":%d,\"power\":%d}\n",remoteMode,remotePower);
  }
  void response(const V2::Doc &res) {
    int op=res["o"];
    if(kind==DRIVE) {
      autoMisses=0;
      if(op==V2::ERROR) {
        finished("drive_error",requestSeq,14,"drive"); driveAllowed=false;
        driveLeft=driveRight=0; driveDirty=(sentLeft!=0 || sentRight!=0);
      } else {
        if(!sentLeft && !sentRight && driveSession) driveAllowed=true;
        finished("drive_ack",requestSeq,14,"drive");
      }
      return;
    }
    // Error 11 en la pagina 0: la Raspberry Pi todavia prepara el paquete; volver a preguntar.
    if(kind==IMAGE && image.active && image.page==0 && op==V2::ERROR && res["e"].as<int>()==11) {
      if(millis()-imageStarted<60000UL) { imageNext=millis()+1500; return; }
    }
    if(op==V2::ERROR) {
      if(kind==QUERY) { finished("remote_error",query.seq,query.id); query.active=false; }
      else if(kind==IMAGE) { finished("image_failed",image.seq,5,"image"); release=true; releaseSeq=image.seq; image.active=false; }
      else if(kind==CONFIG || kind==PROBE || kind==SCAN) { configStage=0; V2::event("radio_failed",requestSeq,res["e"]); }
      else if(kind==RELEASE) release=false;
      return;
    }
    if(kind==CONFIG || kind==PROBE || kind==SCAN) { modeResult(res); return; }
    if(kind==HB) {
      lastHB=millis();
      if(res["d"].size()==4 && V2::number(res["d"][0],radio.mode,radio.mode) && V2::number(res["d"][1],2,20) && res["d"][1].as<int>()!=radio.power) {
        radio.apply(radio.mode,res["d"][1].as<int>());
        Serial.printf("{\"event\":\"radio_applied\",\"mode\":%d,\"power\":%d}\n",radio.mode,radio.power);
      }
    }
    if(kind==QUERY) {
      if(++query.page>=query.total) { finished("complete",query.seq,query.id); query.active=false; }
    } else if(kind==IMAGE && image.active) {
      if(image.page==0) {
        int bytes=res["d"][0].as<int>(),total=res["d"][1].as<int>();
        if(bytes<4 || bytes>65536 || total!=(bytes+8)/9 || total>7282) { finished("image_failed",image.seq,5,"image"); image.active=false; release=true; releaseSeq=image.seq; return; }
        image.total=total+2;
      }
      if(++image.page>=image.total) {
        release=true; releaseSeq=image.seq; image.active=false; finished("image_sent",image.seq,5,"image");
      }
    } else if(kind==RELEASE) release=false;
  }
  void timeout() {
    ++failed;
    if(kind==DRIVE) {
      // Autonomo: tolera hasta 2 tramas perdidas seguidas; el siguiente latido del PC reintenta
      // y el rover se detiene solo si pasa 1.5 s sin recibir ninguno. El teclado no tolera ninguna.
      if(sentAuto && driveSession && ++autoMisses<=2) return;
      autoMisses=0;
      finished("drive_timeout",requestSeq,14,"drive");
      driveAllowed=false; driveLeft=driveRight=0; driveDirty=(sentLeft!=0 || sentRight!=0);
      return;
    }
    if(kind==QUERY) {
      finished("timeout",query.seq,query.id); query.active=false;
      if(!image.active) { wantedMode=-1; beginScan(); }
    }
    else if(kind==IMAGE && image.active) { finished("image_failed",image.seq,5,"image"); release=true; releaseSeq=image.seq; image.active=false; }
    else if(kind==CONFIG || kind==PROBE) beginScan();
    else if(kind==SCAN) {
      if(++scanMode<3) radio.apply(scanMode,14);
      else {
        configStage=0; wantedMode=-1;
        V2::event("radio_failed");
        recoverRadio();
      }
    } else if(kind==RELEASE) release=false;
    else if(kind==HB && !image.active && !query.active && !driveDirty && !driveSession) { wantedMode=-1; beginScan(); }
  }
  void command(const V2::Doc &cmd) {
    const char *action=cmd["action"] | "";
    lastPC=millis();
    if(!strcmp(action,"keepalive")) return;
    const bool isAuto=!strcmp(action,"auto");
    if(isAuto || !strcmp(action,"drive")) {
      if(isAuto ? !V2::number(cmd["speed"],0,100) : (!V2::number(cmd["left"],-100,100) || !V2::number(cmd["right"],-100,100))) { V2::event("serial_bad_request"); return; }
      if(isAuto && !cmd["dist"].isNull() && !V2::number(cmd["dist"],0,500)) { V2::event("serial_bad_request"); return; }
      // Autonomo: el segundo valor es la distancia de la mision en decimetros (0 = sin limite).
      int left=isAuto ? cmd["speed"].as<int>() : cmd["left"].as<int>(), right=isAuto ? (cmd["dist"] | 0) : cmd["right"].as<int>();
      if(!ready || radio.mode!=0 || configStage || query.active || image.active || release ||
         ((left || right) && (!driveAllowed || !driveSession || isAuto!=driveAuto || millis()-driveAt>DRIVE_PC_LEASE))) {
        finished("drive_error",0,14,"drive"); return;
      }
      if(isAuto!=driveAuto) driveAllowed=false;
      if(!driveSession) autoMisses=0;
      driveAuto=isAuto; driveLeft=left; driveRight=right; driveAt=millis(); driveDirty=true; driveSession=true;
      return;
    }
    if(driveDirty || (pending && kind==DRIVE) || (driveSession && millis()-driveAt<=DRIVE_PC_LEASE)) { V2::event("busy"); return; }
    if(!strcmp(action,"cancel")) {
      if(image.active) { release=true; releaseSeq=image.seq; image.active=false; finished("image_cancelled",releaseSeq,5,"image"); if(pending && kind==IMAGE) attempt=4; }
      return;
    }
    if(!ready) { V2::event("radio_init_failed"); return; }
    if(!strcmp(action,"radio") || !strcmp(action,"sync")) {
      if(query.active || image.active || release || configStage || pending) { V2::event("busy"); return; }
      configCycles=0;
      if(!strcmp(action,"sync")) { wantedMode=-1; beginScan(); }
      else {
        if(!V2::number(cmd["mode"],0,2) || !V2::number(cmd["power"],2,20)) { V2::event("serial_bad_request"); return; }
        wantedMode=cmd["mode"]; wantedPower=cmd["power"]; configStage=1;
      }
      V2::event("radio_changing"); return;
    }
    if(strcmp(action,"") ||
       !(V2::number(cmd["i"],1,V2::SERVO_ID) || V2::number(cmd["i"],V2::INA_ID,V2::INA_ID)) ||
       !(V2::number(cmd["o"],V2::GET,V2::GET) ||
         ((V2::number(cmd["i"],6,6) || V2::number(cmd["i"],V2::SERVO_ID,V2::SERVO_ID)) &&
          V2::number(cmd["o"],V2::SET,V2::SET)))) { V2::event("serial_bad_request"); return; }
    int id=cmd["i"];
    bool servoSet=cmd["o"].as<int>()==V2::SET;
    if(servoSet && id==6 && (!V2::number(cmd["channel"],0,6) || !V2::number(cmd["pulse"],-100,100))) { V2::event("serial_bad_request"); return; }
    if(servoSet && id==V2::SERVO_ID && (!V2::number(cmd["channel"],0,7) ||
        !V2::number(cmd["pulse"],V2::SERVO_MIN_US,V2::SERVO_MAX_US))) { V2::event("serial_bad_request"); return; }
    if(query.active || configStage || ((id==5 || servoSet) && (image.active || release))) { V2::event("busy"); return; }
    if(id==5) {
      imageKind=V2::number(cmd["kind"],1,3) ? cmd["kind"].as<int>() : 1; imageNext=millis();
      image.active=true; image.id=5; image.page=0; image.total=2; image.seq=seq();
      imageStarted=millis();
      finished("started",image.seq,5,"image");
    } else {
      query.active=true; query.id=id; query.page=0; query.seq=seq();
      queryOp=servoSet?V2::SET:V2::GET;
      if(servoSet) { servoChannel=cmd["channel"].as<int>(); servoPulse=cmd["pulse"].as<int>(); }
      query.total=servoSet?1:(id==V2::INA_ID && !(cmd["all_ina"] | false) ? V2::FIRST_INA228_PAGE : V2::pages(id));
      finished("started",query.seq,id);
    }
  }
  void serialInput() {
    for(int budget=0;budget<180 && Serial.available();budget++) {
      char c=(char)Serial.read();
      if(c=='\n') {
        line[used]=0; V2::Doc cmd;
        if(overflow || deserializeJson(cmd,line) || !cmd.is<JsonObject>()) V2::event("serial_bad_request");
        else command(cmd);
        used=0; overflow=false;
      } else if(c!='\r') { if(used<sizeof(line)-1) line[used++]=c; else overflow=true; }
    }
  }
public:
  void begin() {
    Serial.begin(115200); nextSeq=(uint16_t)esp_random(); if(!nextSeq) nextSeq=1;
    V2::event("boot_reset",0,esp_reset_reason());
    codecReady=V2::selfTest();
    if(!codecReady) { V2::event("codec_failed"); return; } V2::event("codec_ok");
    ready=radio.begin(SPI,18,19,23,5,14,26);
    reportRadioState();
  }
  void loop() {
    serialInput();
    if(driveSession && millis()-driveAt>DRIVE_PC_LEASE) {
      driveLeft=driveRight=0; driveDirty=true; driveSession=false; driveAllowed=false;
    }
    if(!ready) {
      if(codecReady && millis()-lastRadioAttempt>=V2::RADIO_RETRY_MS) recoverRadio();
      if(!ready) return;
    }
    if(image.active && (millis()-imageStarted>7200000UL || millis()-lastPC>10000)) {
      finished("image_failed",image.seq,5,"image"); release=true; releaseSeq=image.seq; image.active=false;
      if(pending && kind==IMAGE) attempt=4;
    }
    V2::Doc res;
    if(radio.poll(1,res)) {
      int op=res["o"].as<int>();
      bool expected=(op==V2::ERROR || (requestOp==V2::GET && op==V2::DATA) || (requestOp==V2::SET && op==V2::ACK) || (requestOp==V2::HEARTBEAT && op==V2::HEARTBEAT));
      bool match=pending && res["s"].as<int>()==requestSeq && res["i"].as<int>()==requestId && res["p"].as<int>()==requestPage && expected;
      if(match) {
        if(kind==CONFIG && op==V2::ACK && (res["d"][0].as<int>()!=wantedMode || res["d"][1].as<int>()!=wantedPower)) return;
        if(kind==DRIVE && op==V2::ACK && (res["d"].size()!=2 || !V2::number(res["d"][0],sentLeft,sentLeft) ||
           !(sentAuto ? V2::number(res["d"][1],0,99) : V2::number(res["d"][1],sentRight,sentRight)))) return;   // auto: d[1] = estado
        if(kind==QUERY && queryOp==V2::SET && op==V2::ACK &&
           (res["d"].size()!=2 || !V2::number(res["d"][0],servoChannel,servoChannel) ||
            !V2::number(res["d"][1],servoPulse,servoPulse))) return;
        lastContact=millis(); contacted=true;
        Serial.printf("{\"event\":\"rx\",\"bytes\":64,\"rssi\":%d,\"snr\":%.2f,\"packet\":",radio.rssi,radio.snr); serializeJson(res,Serial); Serial.println("}");
        pending=false; response(res);
      }
    }
    if(pending && V2::due(millis(),deadline)) {
      if(attempt<4 && kind!=SCAN && kind!=DRIVE && !(kind==HB && driveSession)) { ++retries; V2::event("retry",requestSeq,attempt); transmit(); }
      else { pending=false; timeout(); }
    }
    if(!ready) return;
    if(!pending) {
      if(driveDirty && !configStage && radio.mode==0) {
        driveDirty=false; sentLeft=driveLeft; sentRight=driveRight; sentAuto=driveAuto;
        send(DRIVE,sentAuto?15:14,seq(),0,V2::SET,sentLeft,sentRight);
      }
      else if(configStage==2) { if(V2::due(millis(),switchAt)) { radio.apply(wantedMode,wantedPower); configStage=3; } }
      else if(configStage==1) send(CONFIG,9,seq(),1,V2::SET,wantedMode,wantedPower);
      else if(configStage==3) send(PROBE,9,seq(),0,V2::GET);
      else if(configStage==4) send(SCAN,9,seq(),0,V2::GET);
      else if(release) send(RELEASE,5,releaseSeq,0,V2::SET);
      else if(query.active) {
        if(queryOp==V2::SET) send(QUERY,query.id,query.seq,0,V2::SET,servoChannel,servoPulse);
        else send(QUERY,query.id,query.seq,query.page,V2::GET);
      }
      else if(!driveSession && millis()-lastHB>=3000) { lastHB=millis(); send(HB,9,seq(),0,V2::HEARTBEAT); }
      else if(image.active && (image.page || V2::due(millis(),imageNext)))
        send(IMAGE,5,image.seq,image.page,V2::GET,image.page==0 ? imageKind : NOARG);
    }
    if(millis()-lastStats>=1000) {
      lastStats=millis();
      Serial.printf("{\"event\":\"stats\",\"tx\":%lu,\"rx\":%lu,\"invalid\":%lu,\"retries\":%lu,\"failed\":%lu,\"link\":%s}\n",
        (unsigned long)radio.tx,(unsigned long)radio.rx,(unsigned long)radio.invalid,(unsigned long)retries,(unsigned long)failed,contacted && millis()-lastContact<max((uint32_t)10000,radio.timeout()*5)?"true":"false");
    }
  }
};
StationV2 app;
void setup() { app.begin(); }
void loop() { app.loop(); delay(1); }


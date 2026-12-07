// INTEGRACION: INA directos + LoRa + PCA9685 (0x52) en segundo bus I2C para 6 drivers de motor.
// Control manual de velocidad PWM (-100..100 %); todos detenidos al arrancar. Probar sin carga.
// Driver n: IN2=PWM 2(n-1), IN1=PWM 2(n-1)+1. Positivo = PWM en IN1, negativo = PWM en IN2.
// Confirmar que GPIO3 no este conectado a DIO0 del LoRa.
// PRUEBA PCB ESP32-S3: dos INA219 y dos INA228 en I2C directo, SIN TCA9548A.
// Basado en rover_ina219(2).ino; conserva el protocolo LoRa de la estacion base INA.
// Aislar/retirar el TCA antes de puentear SDA/SCL. No unir SDA con SCL.
// LoRa: SCK=18, MISO=12, MOSI=11, NSS=5, RESET=14, DIO0=13.
// I2C directo: SDA=8, SCL=9, 100 kHz. Tramas LoRa de 64 bytes.
#include <Arduino.h>
#include <ArduinoJson.h>
#include <SPI.h>
#include <LoRa.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <esp_system.h>
#include <math.h>
#include <stdarg.h>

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
char logBuffer[192];
size_t logSize=0, logOffset=0;

inline void pumpLog() {
  if(logOffset==logSize) return;
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  if(!Serial.isPlugged()) return;
#endif
  const int room=Serial.availableForWrite();
  if(room<=0) return;
  const size_t count=min(static_cast<size_t>(room),logSize-logOffset);
  logOffset+=Serial.write(reinterpret_cast<const uint8_t *>(logBuffer+logOffset),count);
}

inline void logLine(const char *format,...) {
  pumpLog();
  // Conserva una sola linea pendiente. Un USB lento no detiene LoRa.
  if(logOffset!=logSize) return;
  va_list arguments;
  va_start(arguments,format);
  const int length=vsnprintf(logBuffer,sizeof(logBuffer),format,arguments);
  va_end(arguments);
  if(length<=0 || static_cast<size_t>(length)>=sizeof(logBuffer)) return;
  logOffset=0;
  logSize=static_cast<size_t>(length);
  pumpLog();
}

inline void event(const char *name,uint16_t seq=0,int detail=0) {
  logLine("{\"event\":\"%s\",\"s\":%u,\"detail\":%d}\n",name,seq,detail);
}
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
    logLine("{\"event\":\"radio_profile\",\"mode\":%d,\"power\":%d,\"sf\":%d,\"bw\":%ld,\"cr\":%d,\"airtime_ms\":%lu}\n",index,dbm,p.sf,p.bw,p.cr,(unsigned long)airtime());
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


#include "PiLink.h"   // enlace WiFi con la Raspberry Pi (LiDAR, navegacion, deteccion)
#include "AutoPilot.h" // modo autonomo: esquivar obstaculos en caja con giros por encoder
#include "Encoders.h"  // encoders M3 (GPIO16/17) y M5 (GPIO41/42)

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Este sketch es para ESP32-S3. Selecciona ESP32S3 Dev Module o tu placa S3 exacta."
#endif

namespace PCB {
constexpr int LORA_SCK=18, LORA_MISO=12, LORA_MOSI=11;
constexpr int LORA_NSS=5, LORA_RESET=14, LORA_DIO0=13;
constexpr int SDA_PIN=8, SCL_PIN=9;
constexpr uint8_t INA_ADDRESSES[]={0x40, 0x44, 0x41, 0x45};
static_assert(sizeof(INA_ADDRESSES)==V2::INA_COUNT, "Una pagina LoRa por sensor");
}

class InaMonitor {
  // INA219 (TI): PGA /8, ADC de 12 bits para bus y shunt.
  static constexpr uint16_t DEFAULT_CONFIG=0x399F, TRIGGER_CONFIG=0x399B;
  static constexpr uint8_t CONFIG_REG=0x00, SHUNT_REG=0x01, BUS_REG=0x02;
  static constexpr uint16_t CONVERSION_READY=0x02, MATH_OVERFLOW=0x01;
  enum Status { OK=0, MUX_UNAVAILABLE_RESERVED=1, NO_RESPONSE=2, UNEXPECTED_CONFIG=3,
                I2C_FAILURE=4, CONVERSION_TIMEOUT=5, OUT_OF_RANGE=6, UNEXPECTED_MODEL=7 };
  bool wireReady=false;
  uint32_t recoveryCount=0;

  void startWire() {
    wireReady=Wire.begin(PCB::SDA_PIN, PCB::SCL_PIN, 100000);
    Wire.setTimeOut(20);
    V2::event(wireReady ? "ina219_i2c_ready" : "ina219_i2c_failed");
  }

  bool readRegisterBytes(uint8_t address, uint8_t reg, size_t count, uint32_t &value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if(Wire.endTransmission(false)!=0 || Wire.requestFrom(address, count)!=count) {
      return false;
    }
    value=0;
    for(size_t index=0;index<count;++index) {
      value=(value<<8) | static_cast<uint8_t>(Wire.read());
    }
    return true;
  }

  bool readRegister(uint8_t address, uint8_t reg, uint16_t &value) {
    uint32_t bytes=0;
    if(!readRegisterBytes(address, reg, 2, bytes)) return false;
    value=static_cast<uint16_t>(bytes);
    return true;
  }

  bool writeRegister(uint8_t address, uint8_t reg, uint16_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(static_cast<uint8_t>(value>>8));
    Wire.write(static_cast<uint8_t>(value & 0xFF));
    return Wire.endTransmission()==0;
  }

  Status selectSensor(uint8_t address) {
    // I2C directo: comprobar el INA sin seleccionar ningun canal del TCA.
    if(!wireReady) return I2C_FAILURE;
    Wire.beginTransmission(address);
    const uint8_t probeStatus=Wire.endTransmission();
    if(probeStatus==0) return OK;
    return probeStatus==2 ? NO_RESPONSE : I2C_FAILURE;
  }

  Status readIna219(uint8_t address, uint32_t &busCounts, int32_t &shuntCounts) {
    uint16_t config=0;
    if(!readRegister(address, CONFIG_REG, config)) return I2C_FAILURE;
    // Comprueba la configuracion conocida antes de escribir en la direccion.
    if(config!=DEFAULT_CONFIG && config!=TRIGGER_CONFIG) return UNEXPECTED_CONFIG;

    if(!writeRegister(address, CONFIG_REG, TRIGGER_CONFIG)) return I2C_FAILURE;

    const uint32_t deadline=millis()+20;
    do {
      delay(1);
      uint16_t bus=0;
      if(!readRegister(address, BUS_REG, bus)) return I2C_FAILURE;
      if(!(bus & CONVERSION_READY)) continue;

      uint16_t shunt=0;
      if(!readRegister(address, SHUNT_REG, shunt)) return I2C_FAILURE;
      busCounts=bus>>3;                          // 4 mV por cuenta en VIN-
      shuntCounts=static_cast<int16_t>(shunt);    // 10 uV por cuenta, con signo
      if((bus & MATH_OVERFLOW) || busCounts>6500 ||
         shuntCounts<=-32000 || shuntCounts>=32000) return OUT_OF_RANGE;
      return OK;
    } while(!V2::due(millis(), deadline));
    return CONVERSION_TIMEOUT;
  }

  Status readIna228(uint8_t address, uint32_t &busCounts, int32_t &shuntCounts) {
    constexpr uint8_t ADC_CONFIG_REG=0x01, VSHUNT_REG=0x04, VBUS_REG=0x05;
    constexpr uint8_t DIAG_REG=0x0B, MANUFACTURER_REG=0x3E, DEVICE_REG=0x3F;
    constexpr uint16_t TRIGGER_BUS_SHUNT=0x3B68; // 1052 us por entrada, sin promediar
    constexpr uint16_t NARROW_RANGE=0x0010;
    uint16_t manufacturer=0, device=0, config=0;
    if(!readRegister(address, MANUFACTURER_REG, manufacturer) ||
       !readRegister(address, DEVICE_REG, device)) return I2C_FAILURE;
    if(manufacturer!=0x5449 || (device>>4)!=0x228) return UNEXPECTED_MODEL;
    if(!readRegister(address, CONFIG_REG, config) ||
       !writeRegister(address, ADC_CONFIG_REG, TRIGGER_BUS_SHUNT)) return I2C_FAILURE;

    const uint32_t deadline=millis()+20;
    do {
      delay(1);
      uint16_t flags=0;
      if(!readRegister(address, DIAG_REG, flags)) return I2C_FAILURE;
      if(!(flags & CONVERSION_READY)) continue;

      uint32_t bus=0, shunt=0;
      if(!readRegisterBytes(address, VBUS_REG, 3, bus) ||
         !readRegisterBytes(address, VSHUNT_REG, 3, shunt)) return I2C_FAILURE;
      busCounts=bus>>4; // 195.3125 uV por cuenta
      const uint32_t shunt20=shunt>>4;
      const int32_t signedShunt=(shunt20 & 0x80000) ?
                               static_cast<int32_t>(shunt20)-0x100000 :
                               static_cast<int32_t>(shunt20);
      if(busCounts>V2::INA228_BUS_MAX || signedShunt<=-524288 ||
         signedShunt>=524287) return OUT_OF_RANGE;
      // Normaliza ambos rangos a 78.125 nV por cuenta, sin perder precision.
      shuntCounts=signedShunt*((config & NARROW_RANGE) ? 1 : 4);
      return OK;
    } while(!V2::due(millis(), deadline));
    return CONVERSION_TIMEOUT;
  }

public:
  void begin() {
    // No se manipula GPIO21 ni se escribe a 0x70.
    startWire();
  }

  uint32_t recoveries() const { return recoveryCount; }

  void appendPage(JsonArray data, int page, uint16_t seq) {
    const uint8_t address=PCB::INA_ADDRESSES[page];
    const bool isIna228=page>=V2::FIRST_INA228_PAGE;
    uint32_t busCounts=0;
    int32_t shuntCounts=0;
    Status status=selectSensor(address);
    if(status==OK) {
      status=isIna228 ? readIna228(address, busCounts, shuntCounts) :
                        readIna219(address, busCounts, shuntCounts);
    }
    if(status!=OK) {
      data.add(static_cast<int>(status));
      V2::logLine("{\"event\":\"%s\",\"s\":%u,\"address\":\"0x%02X\",\"detail\":%d}\n",
                    isIna228 ? "ina228_error" : "ina219_error", seq, address, status);
      return;
    }
    data.add(busCounts);
    data.add(shuntCounts);
    if(isIna228) {
      V2::logLine("{\"event\":\"ina228_sample\",\"s\":%u,\"address\":\"0x%02X\",\"bus_counts\":%lu,\"shunt_counts\":%ld}\n",
                    seq, address, static_cast<unsigned long>(busCounts), static_cast<long>(shuntCounts));
    } else {
      V2::logLine("{\"event\":\"ina219_sample\",\"s\":%u,\"address\":\"0x%02X\",\"bus_mV\":%u,\"shunt_uV\":%d}\n",
                    seq, address, static_cast<unsigned>(busCounts)*4, static_cast<int>(shuntCounts)*10);
    }
  }
};

// Servos directos al ESP32-S3. Pines asignados por el usuario:
// Servo 1=GPIO3, Servo 3=GPIO10, Servo 4=GPIO48, Servo 6=GPIO47.
// Servo 2 y Servo 5 quedan deshabilitados hasta asignarles un GPIO seguro.
// PWM independiente a 50 Hz mediante LEDC. PCA9685 0x52 y sus motores no se modifican.
class SteeringServos {
  static constexpr uint8_t SERVO1_PIN=3;
  static constexpr uint8_t SERVO3_PIN=10;
  static constexpr uint8_t SERVO4_PIN=48;
  static constexpr uint8_t SERVO6_PIN=47;
  static constexpr uint32_t SERVO_FREQ_HZ=50;
  // ESP32-S3 admite hasta 14 bits de resolución LEDC.
  static constexpr uint8_t RESOLUTION_BITS=14;
  static constexpr uint8_t CHANNEL_SERVO1=4;
  static constexpr uint8_t CHANNEL_SERVO3=5;
  static constexpr uint8_t CHANNEL_SERVO4=6;
  static constexpr uint8_t CHANNEL_SERVO6=7;
  bool ready1=false, ready3=false, ready4=false, ready6=false;
  // Índices 0..5 corresponden a servos 1..6. Cero = no asignado.
  uint16_t lastPulseUs[6]={};

  bool attachOutput(uint8_t pin,uint8_t channel) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    return ledcAttach(pin,SERVO_FREQ_HZ,RESOLUTION_BITS);
#else
    if(ledcSetup(channel,SERVO_FREQ_HZ,RESOLUTION_BITS)<=0) return false;
    ledcAttachPin(pin,channel);
    return true;
#endif
  }
  void writeOutput(uint8_t pin,uint8_t channel,uint16_t pulseUs) {
    // Periodo de 20,000 us. Convertir el ancho de pulso a duty de 14 bits.
    constexpr uint32_t MAX_DUTY=(1UL<<RESOLUTION_BITS)-1;
    const uint32_t duty=(uint32_t)(((uint64_t)pulseUs*MAX_DUTY+10000ULL)/20000ULL);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    (void)channel;
    ledcWrite(pin,duty);
#else
    (void)pin;
    ledcWrite(channel,duty);
#endif
  }
  bool setOne(uint8_t logicalServo,uint16_t pulseUs) {
    if(pulseUs<V2::SERVO_MIN_US || pulseUs>V2::SERVO_MAX_US) return false;
    switch(logicalServo) {
      case 0:
        if(!ready1) return false;
        writeOutput(SERVO1_PIN,CHANNEL_SERVO1,pulseUs); break;
      case 2:
        if(!ready3) return false;
        writeOutput(SERVO3_PIN,CHANNEL_SERVO3,pulseUs); break;
      case 3:
        if(!ready4) return false;
        writeOutput(SERVO4_PIN,CHANNEL_SERVO4,pulseUs); break;
      case 5:
        if(!ready6) return false;
        writeOutput(SERVO6_PIN,CHANNEL_SERVO6,pulseUs); break;
      default: return false; // Servo 2 y 5 aún no tienen GPIO asignado.
    }
    lastPulseUs[logicalServo]=pulseUs;
    return true;
  }
public:
  void begin() {
    ready1=attachOutput(SERVO1_PIN,CHANNEL_SERVO1);
    ready3=attachOutput(SERVO3_PIN,CHANNEL_SERVO3);
    ready4=attachOutput(SERVO4_PIN,CHANNEL_SERVO4);
    ready6=attachOutput(SERVO6_PIN,CHANNEL_SERVO6);
    center();
    const uint8_t readyCount=(ready1?1:0)+(ready3?1:0)+(ready4?1:0)+(ready6?1:0);
    if(readyCount==4) V2::event("direct_servos_ready",0,readyCount);
    else V2::event("direct_servos_init_failed",0,readyCount);
  }
  int command(uint8_t logicalServo,uint16_t pulseUs) {
    if(logicalServo>7 || pulseUs<V2::SERVO_MIN_US || pulseUs>V2::SERVO_MAX_US) return 1;
    // Canal 7 mueve simultaneamente los cuatro servos conectados.
    if(logicalServo==7) {
      if(!ready1 || !ready3 || !ready4 || !ready6) return 7;
      writeOutput(SERVO1_PIN,CHANNEL_SERVO1,pulseUs);
      writeOutput(SERVO3_PIN,CHANNEL_SERVO3,pulseUs);
      writeOutput(SERVO4_PIN,CHANNEL_SERVO4,pulseUs);
      writeOutput(SERVO6_PIN,CHANNEL_SERVO6,pulseUs);
      lastPulseUs[0]=lastPulseUs[2]=lastPulseUs[3]=lastPulseUs[5]=pulseUs;
      return 0;
    }
    // Canal 6 conserva el comportamiento anterior: mover Servo 1 y Servo 6 juntos.
    if(logicalServo==6) {
      if(!ready1 || !ready6) return 7;
      writeOutput(SERVO1_PIN,CHANNEL_SERVO1,pulseUs);
      writeOutput(SERVO6_PIN,CHANNEL_SERVO6,pulseUs);
      lastPulseUs[0]=lastPulseUs[5]=pulseUs;
      return 0;
    }
    const bool assigned=(logicalServo==0 || logicalServo==2 || logicalServo==3 || logicalServo==5);
    if(!assigned) return 8;
    return setOne(logicalServo,pulseUs)?0:7;
  }
  void center() {
    if(ready1) writeOutput(SERVO1_PIN,CHANNEL_SERVO1,1500);
    if(ready3) writeOutput(SERVO3_PIN,CHANNEL_SERVO3,1500);
    if(ready4) writeOutput(SERVO4_PIN,CHANNEL_SERVO4,1500);
    if(ready6) writeOutput(SERVO6_PIN,CHANNEL_SERVO6,1500);
    if(ready1) lastPulseUs[0]=1500;
    if(ready3) lastPulseUs[2]=1500;
    if(ready4) lastPulseUs[3]=1500;
    if(ready6) lastPulseUs[5]=1500;
  }
  uint16_t lastPulse(uint8_t logicalServo) const { return logicalServo<6 ? lastPulseUs[logicalServo] : 1500; }
};

class ServoTest {
  // Nombre conservado por compatibilidad: ahora controla 6 drivers de motor con PWM del PCA9685.
  static constexpr int SDA_PIN=40, SCL_PIN=39;
  static constexpr uint8_t DEFAULT_ADDRESS=0x52; // PCA9685 nuevo de los drivers.
  static constexpr uint8_t SCAN_FIRST=0x40, SCAN_LAST=0x5F; // Rango donde se busca el PCA9685.
  static constexpr int NUM_SERVOS=6; // 6 drivers de motor
  static constexpr int ACTIVE_SERVOS=6;
  static_assert(ACTIVE_SERVOS>=1 && ACTIVE_SERVOS<=NUM_SERVOS, "Drivers activos invalidos");
  static constexpr float PWM_FREQ_HZ=1000; // Frecuencia PWM de los drivers de motor.
  // Canales IN2/IN1: 1:1/0, 2:2/3, 3:12/13, 4:6/7, 5:8/9, 6:10/11. PWM 4/5 sin uso de motor.
  static constexpr uint8_t IN2_CH(int d) { return d==0 ? 1 : (d==2 ? 12 : 2*d); }
  static constexpr uint8_t IN1_CH(int d) { return d==0 ? 0 : (d==2 ? 13 : 2*d+1); }
  Adafruit_PWMServoDriver *pwmPtr=nullptr;
  uint8_t address=DEFAULT_ADDRESS;
  uint8_t foundAddress=0, foundCount=0; // Resultado del escaneo de Wire1 (0 = nada en el rango).
  uint8_t found[16]={0}; // Primeras 16 direcciones que respondieron (para reportarlas por LoRa).
  uint8_t reportCursor=0;
  bool ready=false;
  bool configured=false;
  bool keyboardActive=false, keyboardStopPending=false; // incluye sesion a 0 %
  uint32_t keyboardAt=0, lastStopTry=0;
  static constexpr uint32_t KEYBOARD_LEASE_MS=900;
  uint8_t state=0; // 0 sin iniciar, 1 ultimo sondeo OK, 2 sin ACK, 3 bus, 4 pwm.begin
  int commanded[NUM_SERVOS]={0,0,0,0,0,0}; // Velocidad solicitada -100..100 %.

  bool probe() {
    Wire1.beginTransmission(address);
    return Wire1.endTransmission()==0;
  }
  // Escanea Wire1. Adopta la primera direccion 0x40..0x5F que responda (prefiere la actual).
  // Devuelve true si la direccion de trabajo cambio y hay que recrear el driver.
  bool scan() {
    foundCount=0; foundAddress=0; memset(found,0,sizeof(found));
    for(uint8_t a=0x08;a<0x78;++a) {
      Wire1.beginTransmission(a);
      if(Wire1.endTransmission()!=0) continue;
      if(foundCount<16) found[foundCount]=a;
      if(foundCount<255) ++foundCount;
      if(a>=SCAN_FIRST && a<=SCAN_LAST && (!foundAddress || a==address)) foundAddress=a;
      V2::event("i2c_scan_found",0,a);
    }
    // Direccion fija 0x52: no adoptar otra (podria ser otro PCA, p. ej. el de servos). Solo se reporta el escaneo.
    return false;
  }
  // Reinicia el periferico I2C1 por si el bus quedo colgado.
  void restartBus() {
    Wire1.end();
    delay(2);
    Wire1.begin(SDA_PIN,SCL_PIN,100000);
    Wire1.setTimeOut(20);
  }
  void makeDriver() {
    delete pwmPtr;
    pwmPtr=new Adafruit_PWMServoDriver(address, Wire1);
  }
  // Aplica velocidad con signo a un driver: >0 PWM en IN1, <0 PWM en IN2, 0 ambos apagados.
  void setMotor(int driver,int percent) {
    const uint16_t duty=(uint16_t)((abs(percent)*4095L)/100);
    uint16_t in1=0,in2=0;
    if(percent>0) in1=duty; else if(percent<0) in2=duty;
    // Apaga primero el lado que deja de conducir, evitando IN1 e IN2 activos a la vez.
    // setPin: 0 = salida siempre apagada, 4095 = siempre encendida, otro = PWM.
    if(percent>0) pwmPtr->setPin(IN2_CH(driver),0);
    else if(percent<0) pwmPtr->setPin(IN1_CH(driver),0);
    pwmPtr->setPin(IN1_CH(driver),in1);
    pwmPtr->setPin(IN2_CH(driver),in2);
    commanded[driver]=percent; // Orden solicitada, NO velocidad medida.
  }
public:
  void begin(bool center=true) {
    // Wire sigue reservado a los INA en GPIO8/9.
    if(!Wire1.begin(SDA_PIN,SCL_PIN,100000)) {
      state=3; V2::event("pca_i2c_failed"); return;
    }
    Wire1.setTimeOut(20);
    scan();
    makeDriver();
    bool begun=false;
    for(int attempt=0;attempt<3 && !begun;++attempt) {
      begun=pwmPtr->begin();
      if(!begun) { V2::event("pca_begin_retry",0,attempt); restartBus(); delay(5); }
    }
    if(!begun) {
      state=4; V2::event("pca_init_failed"); return; // No bloquear INA ni LoRa.
    }
    pwmPtr->setPWMFreq(PWM_FREQ_HZ);
    // Todos los canales (motores) apagados al iniciar.
    for(int i=0; i<16; ++i) pwmPtr->setPWM(i,0,4096);
    for(int &v:commanded) v=0;
    configured=true;
    ready=true; state=1;
    V2::event("pca_ready",0,ACTIVE_SERVOS);
  }
  // Parada de teclado: comprobar la escritura de ambos canales de cada driver.
  // No es una parada de emergencia fisica ni mide el giro.
  bool keyboardStop() {
    keyboardActive=false; lastStopTry=millis();
    if(!configured || !pwmPtr) { keyboardStopPending=false; return false; }
    bool ok=true;
    for(int i=0;i<ACTIVE_SERVOS;++i) {
      bool a=pwmPtr->setPWM(IN1_CH(i),0,4096)==0;
      bool b=pwmPtr->setPWM(IN2_CH(i),0,4096)==0;
      if(a && b) commanded[i]=0;
      else ok=false;
    }
    keyboardStopPending=!ok; ready=ok; state=ok?1:2;
    return ok;
  }
  void keyboardAbort() { if(keyboardActive || keyboardStopPending) keyboardStop(); }
  void keyboardWatchdog() {
    uint32_t now=millis();
    if(keyboardActive && now-keyboardAt>=KEYBOARD_LEASE_MS) keyboardStop();
    else if(keyboardStopPending && now-lastStopTry>=100) keyboardStop();
  }
  int keyboardDrive(int left,int right) {
    if(left<-100 || left>100 || right<-100 || right>100) return 1;
    if(!configured || !pwmPtr) return 7;
    if(!left && !right) {
      if(!keyboardStop()) return 6;
      keyboardActive=true; keyboardAt=millis(); return 0;
    }
    if(keyboardStopPending) return 6;
    if(!keyboardActive || millis()-keyboardAt>=KEYBOARD_LEASE_MS) { keyboardStop(); return 8; }
    keyboardAt=millis(); keyboardActive=true;
    // Suposicion: drivers 1-3 izquierda, 4-6 derecha; signos como en control manual.
    for(int i=0;i<ACTIVE_SERVOS;++i) {
      int v=i<3?left:right;
      uint16_t duty=(uint16_t)((abs(v)*4095L)/100);
      // Primero apagar el canal opuesto; mantener el PWM activo entre renovaciones.
      bool ok;
      if(v>0) ok=pwmPtr->setPWM(IN2_CH(i),0,4096)==0 && pwmPtr->setPWM(IN1_CH(i),v==100?4096:0,v==100?0:duty)==0;
      else if(v<0) ok=pwmPtr->setPWM(IN1_CH(i),0,4096)==0 && pwmPtr->setPWM(IN2_CH(i),v==-100?4096:0,v==-100?0:duty)==0;
      else {
        bool a=pwmPtr->setPWM(IN1_CH(i),0,4096)==0;
        bool b=pwmPtr->setPWM(IN2_CH(i),0,4096)==0;
        ok=a && b;
      }
      if(!ok) {
        keyboardStop(); return 6;
      }
      commanded[i]=v;
    }
    ready=true; state=1;
    return 0;
  }
  // Solo se llama ante una orden SET explicita. channel 0..5 = driver, 6 = todos. percent -100..100.
  int manualPulse(int channel,int percent) {
    if(channel<0 || channel>6 || percent<-100 || percent>100) return 1;
    if(keyboardActive || keyboardStopPending) return 8;
    // Si fallo el arranque, reintentar la misma inicializacion.
    if(!configured) begin(false);
    if(!configured) return 7;
    // Un fallo transitorio no queda enclavado. Reintentos limitados a esta orden.
    bool ack=false;
    for(int attempt=0;attempt<3;++attempt) {
      if(probe()) { ack=true; break; }
      if(attempt<2) delay(5);
    }
    if(!ack) {
      // Reescanea una vez: si el PCA aparece en otra direccion, reinicializa con ella.
      restartBus();
      const bool moved=scan();
      ack=probe();
      if(moved || ack) { configured=false; begin(false); if(!configured) return 7; ack=probe(); }
      if(!ack) { ready=false; state=2; return 6; }
    }
    ready=true; state=1;
    for(int i=0;i<ACTIVE_SERVOS;++i) {
      if(channel!=6 && i!=channel) continue;
      setMotor(i,percent);
    }
    V2::event("motor_speed_command",0,percent);
    return 0;
  }
  uint8_t status() const { return state; }
  // Resumen para el enlace WiFi: promedio izquierda (drivers 1-3) y derecha (4-6), en %.
  int leftAverage() const { return (commanded[0]+commanded[1]+commanded[2])/3; }
  int rightAverage() const { return (commanded[3]+commanded[4]+commanded[5])/3; }
  bool keyboardMoving() const { if(!keyboardActive) return false; for(int v:commanded) if(v) return true; return false; }
  // Una direccion hallada por llamada, rotando.
  uint8_t nextScanReport(int &index,int &count) {
    count=foundCount;
    if(!foundCount) { index=0; return 0; }
    const int n=foundCount<16?foundCount:16;
    index=reportCursor%n; ++reportCursor;
    return found[index];
  }
  bool available() const { return ready; }
  int pulse(int channel) const { return commanded[channel]; }
};

// Pulsos de direccion (us) para los servos 1, 3, 4 y 6. Medido en el rover: los cuatro a 1000
// giran a la izquierda y los cuatro a 2000 giran a la derecha; centro 1500.
namespace Steer {
constexpr uint8_t SERVO[4]={0,2,3,5};                 // canales logicos de los servos 1, 3, 4, 6
constexpr int CENTER[4]={1500,1500,1500,1500};
constexpr int LEFT[4]  ={1000,1000,1000,1000};
constexpr int RIGHT[4] ={2000,2000,2000,2000};
}
constexpr int AUTO_ID=15, AUTO_MAX_SPEED=100, AUTO_MAX_DM=500;   // mision: hasta 50 m

class RoverV2 {
  static constexpr uint32_t CONTACT_TIMEOUT_MS=45000;
  static constexpr uint32_t AUTO_LEASE_MS=1500, AUTO_TICK_MS=40;
  AutoPilot pilot; bool autoArmed=false; uint32_t autoLeaseAt=0, autoTickAt=0; int autoSteer=999;
  V2::Radio radio;
  InaMonitor inaMonitor;
  ServoTest servoTest;
  SteeringServos steeringServos;
  PiLink piLink;
  Encoders encoders; uint32_t lastEncoderLog=0;
  SPIClass loraSpi{FSPI};
  bool codecReady=false,ready=false;
  uint32_t lastSerialHeartbeat=0;
  esp_reset_reason_t resetReason=ESP_RST_UNKNOWN;
  uint32_t lastContact=0,switchAt=0; int switchMode=-1,switchPower=14;
  uint16_t configSeq=0;
  struct Cache { bool used=false; uint16_t seq=0; int id=0,page=0,op=0; uint32_t stamp=0; uint8_t req[64],reply[64]; } cache[16];
  int cursor=0;
  void reportRadioState() {
    lastContact=millis();
    V2::event(ready?"ready":"radio_init_failed");
  }
  AutoPilot::Input autoInput() const {
    AutoPilot::Input in; in.lidarOk=piLink.lidarForAuto(); 
    in.encLeft=encoders.leftCount(); in.encRight=encoders.rightCount();
    for(int k=0;k<8;++k) in.sector[k]=piLink.sectorMm(k);
    return in;
  }
  bool applySteer(int steer) {
    if(steer==autoSteer) return true;
    const int amount=steer<0 ? -steer : steer;
    for(int k=0;k<4;++k) {
      const int end=steer<0 ? Steer::LEFT[k] : Steer::RIGHT[k];
      const int us=Steer::CENTER[k]+(end-Steer::CENTER[k])*amount/100;
      if(steeringServos.command(Steer::SERVO[k],us)) { autoSteer=999; return false; }
    }
    autoSteer=steer; return true;
  }
  // Detiene motores y centra la direccion. El estado del piloto lo decide quien llama.
  void autoHalt() {
    autoArmed=false; servoTest.keyboardStop(); autoSteer=999; applySteer(0);
    V2::event("auto_halt",0,pilot.state());
  }
  void autoAbort() { autoArmed=false; if(pilot.running()) { pilot.off(); autoHalt(); } }
  void autoTick() {
    if(!pilot.running()) return;
    const uint32_t now=millis();
    if(now-autoLeaseAt>=AUTO_LEASE_MS) { pilot.fail(AutoPilot::LINK_LOST); autoHalt(); return; }
    if(now-autoTickAt<AUTO_TICK_MS) return;
    autoTickAt=now;
    const int before=pilot.state();
    const AutoPilot::Output out=pilot.step(now,autoInput());
    if(!pilot.running()) { autoHalt(); return; }
    if(!applySteer(out.steer) || servoTest.keyboardDrive(out.left,out.right)) {
      pilot.fail(AutoPilot::HARDWARE); autoHalt(); return;
    }
    if(pilot.state()!=before) V2::event("auto_state",0,pilot.state());
  }
  // SET 15 [velocidad, distancia dm]. Velocidad 0 = detener y armar; >0 = arrancar o renovar.
  // Distancia 0 = sin limite; >0 = ir y regresar. Responde [velocidad, estado].
  int autoCommand(int speed,int distanceDm) {
    if(!speed) {
      pilot.off(); autoArmed=false; autoSteer=999;
      if(!applySteer(0)) return 7;
      const int result=servoTest.keyboardDrive(0,0);
      if(result) return result;
      autoArmed=true; autoLeaseAt=millis(); return 0;
    }
    autoLeaseAt=millis();
    if(pilot.running()) { pilot.setSpeed(speed); return 0; }
    if(!autoArmed) return pilot.state()>=9 ? 0 : 8;    // tras terminar o fallar exige primero una orden 0
    autoArmed=false;
    if(servoTest.keyboardDrive(0,0)) return 6;
    pilot.start(millis(),speed,distanceDm/10.0f,autoInput());
    V2::event("auto_state",0,pilot.state());
    if(!pilot.running()) autoHalt();
    return 0;
  }
  void recoverRadio() {
    autoAbort();
    servoTest.keyboardAbort();
    steeringServos.center();
    V2::event("radio_restarting");
    switchMode=-1; switchAt=0;
    for(auto &entry:cache) entry.used=false;
    ready=radio.restart();
    reportRadioState();
  }
  bool sendReply(const uint8_t *wire,uint16_t seq) {
    delay(35);
    if(radio.send(wire)) return true;
    V2::event("tx_error",seq);
    recoverRadio();
    return false;
  }
  void error(V2::Doc &res,int code) { res.remove("d"); res["o"]=V2::ERROR; res["e"]=code; }
  // ID 5: la camara esta en la Raspberry Pi. Transfiere sus paquetes comprimidos.
  // p0 = [bytes, fragmentos] (error 11 = la Pi aun prepara), p1 = CRC32, p2.. = 9 bytes en Base64.
  void cameraPage(const V2::Doc &req,V2::Doc &res,int page) {
    const uint16_t seq=req["s"];
    if(page==0) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      int ask=0;
      const int result=piLink.packages.open(seq,a.size()==1 ? a[0].as<int>() : 1,piLink.connected(),ask);
      if(ask) piLink.requestPackage(ask);
      if(result) { error(res,result); return; }
      JsonArray d=res["d"].to<JsonArray>(); d.add(piLink.packages.length()); d.add(piLink.packages.fragments()); return;
    }
    if(!piLink.packages.has(seq)) { error(res,5); return; }
    if(page==1) { const uint32_t c=piLink.packages.crc(); JsonArray d=res["d"].to<JsonArray>(); d.add(c>>16); d.add(c&0xffff); return; }
    uint8_t bytes[9]; const int n=piLink.packages.fragment(page-2,bytes);
    if(!n) { error(res,1); return; }
    char text[13]; V2::b64(bytes,n,text); res["d"]=text;
  }
  void route(const V2::Doc &req,V2::Doc &res) {
    int id=req["i"],op=req["o"],page=req["p"]; uint16_t seq=req["s"];
    if(op==V2::HEARTBEAT && id==9) { res["o"]=V2::HEARTBEAT; JsonArray d=res["d"].to<JsonArray>(); int idx=0,cnt=0; const int addr=servoTest.nextScanReport(idx,cnt);
      // d[2]=direccion I2C hallada en Wire1 (rota en cada heartbeat), d[3]=indice*100+total.
      d.add(radio.mode); d.add(radio.power); d.add(addr); d.add(idx*100+cnt); return; }
    if(op==V2::SET && id==9 && page==1) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      if(a.size()!=2 || !V2::number(a[0],0,2) || !V2::number(a[1],2,20)) { error(res,1); return; }
      autoAbort();
      servoTest.keyboardAbort();
      steeringServos.center();
      switchMode=a[0]; switchPower=a[1]; configSeq=seq; res["o"]=V2::ACK;
      JsonArray d=res["d"].to<JsonArray>(); d.add(switchMode); d.add(switchPower); return;
    }
    // Accept the existing dashboard's image cancellation/release command.
    if(op==V2::SET && id==5 && page==0) { piLink.packages.close(); res["o"]=V2::ACK; return; }
    if(op==V2::GET && id==5) { cameraPage(req,res,page); return; }
    if(op==V2::SET && id==AUTO_ID) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      if(page!=0 || a.size()!=2 || !V2::number(a[0],0,AUTO_MAX_SPEED) || !V2::number(a[1],0,AUTO_MAX_DM)) { error(res,1); return; }
      const int speed=a[0].as<int>();
      if(speed && radio.mode!=0) { error(res,1); return; }
      const int result=autoCommand(speed,a[1].as<int>());
      if(result) { error(res,result); return; }
      res["o"]=V2::ACK; JsonArray d=res["d"].to<JsonArray>(); d.add(speed); d.add(pilot.report()); return;
    }
    if(op==V2::SET && id==14) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      if(page!=0 || a.size()!=2 || !V2::number(a[0],-100,100) || !V2::number(a[1],-100,100)) { error(res,1); return; }
      int left=a[0].as<int>(), right=a[1].as<int>();
      autoAbort();                       // una orden de teclado quita el modo autonomo
      if((left || right) && radio.mode!=0) { error(res,1); return; }
      if((left+right>0 && piLink.blockedAhead(1)) || (left+right<0 && piLink.blockedAhead(-1))) {
        servoTest.keyboardStop(); V2::event("pi_obstacle_refused"); error(res,9); return;   // 9 = obstaculo (LiDAR de la Pi)
      }
      int result=servoTest.keyboardDrive(left,right);
      if(result) { error(res,result); return; }
      res["o"]=V2::ACK; JsonArray d=res["d"].to<JsonArray>(); d.add(left); d.add(right); return;
    }
    if(op==V2::SET && id==V2::SERVO_ID) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      if(page!=0 || a.size()!=2 || !V2::number(a[0],0,7) ||
         !V2::number(a[1],V2::SERVO_MIN_US,V2::SERVO_MAX_US)) { error(res,1); return; }
      const int channel=a[0].as<int>(), pulseUs=a[1].as<int>();
      if(pilot.running()) { error(res,8); return; }
      const int result=steeringServos.command(channel,pulseUs);
      if(result) { error(res,result); return; }
      res["o"]=V2::ACK;
      JsonArray d=res["d"].to<JsonArray>(); d.add(channel); d.add(pulseUs); return;
    }
    if(op==V2::SET && id==6) {
      JsonArrayConst a=req["d"].as<JsonArrayConst>();
      if(page!=0 || a.size()!=2 || !V2::number(a[0],0,6) || !V2::number(a[1],-100,100)) { error(res,1); return; }
      int channel=a[0].as<int>(), us=a[1].as<int>();
      int result=servoTest.manualPulse(channel,us);
      if(result) { error(res,result); return; }
      res["o"]=V2::ACK;
      JsonArray d=res["d"].to<JsonArray>(); d.add(channel); d.add(us); return;
    }
    if(op!=V2::GET || !req["d"].isUnbound()) { error(res,2); return; }
    if(id==V2::INA_ID && page<V2::pages(id)) {
      inaMonitor.appendPage(res["d"].to<JsonArray>(), page, seq);
      return;
    }
    if(id==V2::SERVO_ID) {
      if(page>=V2::pages(id)) { error(res,2); return; }
      // Tres pulsos por trama para respetar los 64 bytes de LoRa.
      JsonArray d=res["d"].to<JsonArray>();
      for(int k=0;k<V2::SERVOS_PER_PAGE;++k) d.add(steeringServos.lastPulse(page*V2::SERVOS_PER_PAGE+k));
      return;
    }
    if(id<1 || id>10 || page>=V2::pages(id)) { error(res,2); return; }
    if(id==3 || id==4 || id==8) {   // LiDAR, IMU y navegacion vienen de la Raspberry Pi
      const bool have=id==3 ? piLink.lidarFresh() : (id==4 ? piLink.imuFresh() : piLink.navFresh());
      if(!have || !piLink.page(id,page,res["d"].to<JsonArray>())) { error(res,2); return; }
      return;
    }
    if(id==6) {
      // Consulta pasiva: no acceder al bus I2C ni escribir PWM.
      JsonArray d=res["d"].to<JsonArray>();
      d.add(servoTest.status());
      for(int k=0;k<3;k++) d.add(servoTest.pulse(page*3+k));
      return;
    }
    // Deterministic per sequence: all pages belong to one coherent fake snapshot.
    int drift=seq%20; JsonArray d=res["d"].to<JsonArray>();
    switch(id) {
      case 1: d.add(1); d.add(0); d.add((unsigned)(seq%3600)); break;
      case 2:
        if(page==0) { for(int k=0;k<6;k++) d.add(1); }
        else if(page<=2) { for(int k=0;k<3;k++) d.add(120+drift+k+(page==2?3:0)); }
        else { for(int k=0;k<3;k++) d.add(80+drift+k); }
        break;
      case 3:
        if(page==0) { int nearest=9999; for(int k=1;k<=12;k++) nearest=min(nearest,900+(int)((seq+k*7)%100)*10); d.add(nearest); d.add(0); }
        else { d.add((page-1)*30); d.add(900+((seq+page*7)%100)*10); }
        break;
      case 7: d.add(12200+drift*10); d.add(1400+drift*5); d.add(850-drift); break;
      case 8: if(page==0) { d.add(12345+drift); d.add(-2345); } else { d.add(120+drift); d.add(90); } break;
      case 9: d.add(radio.mode); d.add(radio.power); d.add(2); break;
      case 10: d.add(2450+drift*3); break;
    }
  }
public:
  void begin() {
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial.setTxTimeoutMs(0);
#endif
    delay(300);
    resetReason=esp_reset_reason();
    V2::event("boot_reset",0,resetReason);
    codecReady=V2::selfTest();
    if(!codecReady) { V2::event("codec_failed"); return; } V2::event("codec_ok");
    V2::event("board_esp32s3_pcb_ina_direct");
    V2::event("camera_unavailable");
    inaMonitor.begin();
    servoTest.begin();
    steeringServos.begin();
    encoders.begin();
    piLink.begin();
    pinMode(PCB::LORA_DIO0,INPUT);
    ready=radio.begin(loraSpi,PCB::LORA_SCK,PCB::LORA_MISO,PCB::LORA_MOSI,
                      PCB::LORA_NSS,PCB::LORA_RESET,PCB::LORA_DIO0);
    reportRadioState();
  }
  void loop() {
    servoTest.keyboardWatchdog();
    V2::pumpLog();
    piLink.setOdometry(encoders.leftMm(),encoders.rightMm());
    piLink.loop(servoTest.leftAverage(),servoTest.rightAverage());
    autoTick();
    if(!pilot.running() && servoTest.keyboardMoving()) {
      const int net=servoTest.leftAverage()+servoTest.rightAverage();
      if((net>0 && piLink.blockedAhead(1)) || (net<0 && piLink.blockedAhead(-1))) {
        servoTest.keyboardStop(); V2::event("pi_obstacle_stop");
      }
    }
    const uint32_t now=millis();
    if(now-lastEncoderLog>=1000 && now-lastSerialHeartbeat>=500) {
      lastEncoderLog=now;
      V2::logLine("{\"event\":\"encoders\",\"m3\":%ld,\"m5\":%ld,\"left_mm\":%ld,\"right_mm\":%ld}\n",
                  static_cast<long>(encoders.leftCount()),static_cast<long>(encoders.rightCount()),
                  static_cast<long>(encoders.leftMm()),static_cast<long>(encoders.rightMm()));
    }
    if(now-lastSerialHeartbeat>=1000) {
      lastSerialHeartbeat=now;
      V2::logLine("{\"event\":\"rover_alive\",\"millis\":%lu,\"rx\":%lu,\"tx\":%lu,\"invalid\":%lu,\"heap\":%lu,\"reset\":%d,\"i2c_resets\":%lu}\n",
                  static_cast<unsigned long>(now),static_cast<unsigned long>(radio.rx),
                  static_cast<unsigned long>(radio.tx),static_cast<unsigned long>(radio.invalid),
                  static_cast<unsigned long>(ESP.getFreeHeap()),resetReason,
                  static_cast<unsigned long>(inaMonitor.recoveries()));
    }
    if(!ready) {
      if(codecReady && millis()-lastContact>=V2::RADIO_RETRY_MS) recoverRadio();
      if(!ready) return;
    }
    if(switchMode>=0 && switchAt && V2::due(millis(),switchAt)) {
      radio.apply(switchMode,switchPower); switchMode=-1; switchAt=0; lastContact=millis();
    }
    V2::Doc req;
    if(!radio.poll(0,req)) {
      if(millis()-lastContact>=CONTACT_TIMEOUT_MS) {
        if(radio.mode!=0 || radio.power!=14) V2::event("radio_fallback");
        recoverRadio();
      }
      return;
    }
    int op=req["o"],id=req["i"],page=req["p"]; uint16_t seq=req["s"];
    if(op!=V2::GET && op!=V2::SET && op!=V2::HEARTBEAT) return;
    lastContact=millis();
    uint8_t input[64]; if(!V2::encode(req,input)) return;
    // Preserve v2 duplicate handling for telemetry and radio configuration.
    if(id!=5) for(auto &entry:cache) if(entry.used && entry.seq==seq && entry.id==id && entry.page==page && entry.op==op && millis()-entry.stamp<15000) {
      if(memcmp(input,entry.req,64)==0) {
        if(sendReply(entry.reply,seq)) V2::event("duplicate",seq);
      }
      else V2::event("sequence_conflict",seq);
      return;
    }
    V2::Doc res; V2::make(res,1,id,V2::DATA,seq,page); route(req,res);
    uint8_t reply[64]; if(!V2::encode(res,reply)) { V2::event("encode_error",seq); return; }
    if(id!=5) { auto &entry=cache[cursor]; cursor=(cursor+1)%16; entry.used=true; entry.seq=seq; entry.id=id; entry.page=page; entry.op=op; entry.stamp=millis(); memcpy(entry.req,input,64); memcpy(entry.reply,reply,64); }
    if(!sendReply(reply,seq)) return;
    V2::event("request",seq,page);
    // Change only after ACK has finished transmitting in the old profile.
    if(switchMode>=0 && seq==configSeq && res["o"].as<int>()==V2::ACK) switchAt=millis()+350;
  }
};
RoverV2 app;
void setup() { app.begin(); }
void loop() { app.loop(); delay(1); }
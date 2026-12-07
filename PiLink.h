// PiLink.h - WiFi link Raspberry Pi <-> ESP32-S3 (TCP, un JSON por linea).
// Va en la misma carpeta que el .ino y se incluye DESPUES del namespace V2 (usa V2::Doc, V2::event, V2::logLine).
//
// El ESP32 es el servidor (puerto 5000). Se une al hotspot del celular (STA_SSID) y la Pi lo encuentra
// como rover-esp32.local. Ya NO crea su propia red, salvo que pongas KEEP_AP=true (red "Rover-ESP32", 192.168.4.1).
//
// Pi -> ESP32                                          ESP32 -> Pi
//   {"t":"lidar","d":[8 sectores mm],"b":bits bloqueo}   {"t":"rover","l":izq %,"r":der %,"st":paro 0|1,"dl":mm,"dr":mm}
//   {"t":"nav","h":cdeg,"x":cm,"y":cm,"n":estrellas,     cada 500 ms
//    "l":bloqueo estelar,"c":"CP3"}
//   {"t":"imu","h":rumbo cdeg,"p":cabeceo cdeg,"r":alabeo cdeg}  cada 500 ms
//   {"t":"det","c":clase,"p":%,"d":mm}  {"t":"cp",...}
//   {"t":"hb"}  {"t":"cfg","stop":0|1}
//
// Sectores del LiDAR (bit 0..7): FRONT, FRONT RIGHT, RIGHT, REAR RIGHT, BACK, REAR LEFT, LEFT, FRONT LEFT.
#pragma once
#include <WiFi.h>
#include <ESPmDNS.h>
#include "Paquetes.h"

namespace PiCfg {
constexpr char AP_SSID[]="Rover-ESP32";
constexpr char AP_PASS[]="rover1234";      // minimo 8 caracteres
constexpr char STA_SSID[]="iPhone de Ricardo";   // hotspot del celular (debe ser EXACTO al nombre del iPhone)
constexpr char STA_PASS[]="backt0m3";
constexpr bool KEEP_AP=false;              // true: ademas de unirse al hotspot, ofrece su propia red (respaldo)
constexpr char HOSTNAME[]="rover-esp32";
constexpr uint16_t PORT=5000;
constexpr uint32_t FRESH_MS=2000;          // datos de la Pi mas viejos que esto se consideran desconocidos
constexpr uint32_t STATUS_MS=500;          // cada cuanto se informa a la Pi
constexpr uint32_t SILENCE_MS=6000;        // la Pi manda al menos un mensaje por segundo
constexpr bool OBSTACLE_STOP=true;         // la Pi lo puede cambiar con {"t":"cfg","stop":0}
constexpr bool PI_REQUIRED=false;          // true: sin datos del LiDAR de la Pi no se permite avanzar
}

class PiLink {
  WiFiServer server{PiCfg::PORT};
  WiFiClient client;
  char line[320]; size_t used=0; bool overflow=false, linked=false, mdnsOn=false;
  uint32_t lastRx=0, lastStatus=0, lastRetry=0;
  // Ultimos datos recibidos de la Pi.
  int sector[8]={0,0,0,0,0,0,0,0}; uint8_t blocked=0; uint32_t lidarAt=0;
  int xCm=0, yCm=0, hdgCdeg=0, stars=0; bool lock=false; char cp[10]=""; uint32_t navAt=0;

  long odoLeft=0, odoRight=0;   // distancia de los encoders M3 / M5 (mm)
  int imuHdg=0, imuPitch=0, imuRoll=0; uint32_t imuAt=0;   // BNO055 conectado a la Pi (centigrados)

  static int clampInt(int v,int lo,int hi) { return v<lo ? lo : (v>hi ? hi : v); }
  static bool fresh(uint32_t at) { return at && (int32_t)(millis()-at)<(int32_t)PiCfg::FRESH_MS; }

  WiFiClient acceptClient() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    return server.accept();
#else
    return server.available();
#endif
  }

  void handle(const char *text) {
    V2::Doc d;
    if(deserializeJson(d,text)) { V2::event("pi_bad_json"); return; }
    const char *type=d["t"] | "";
    if(!strcmp(type,"lidar")) {
      JsonArrayConst a=d["d"].as<JsonArrayConst>();
      if(a.size()!=8) return;
      for(int k=0;k<8;++k) sector[k]=clampInt(a[k].as<int>(),0,12000);
      blocked=(uint8_t)(int)(d["b"] | 0);
      lidarAt=millis();
    } else if(!strcmp(type,"nav")) {
      xCm=clampInt(d["x"] | 0,-30000,30000);
      yCm=clampInt(d["y"] | 0,-30000,30000);
      const int h=d["h"] | 0;
      hdgCdeg=((h%36000)+36000)%36000;
      stars=clampInt(d["n"] | 0,0,999);
      lock=(int)(d["l"] | 0)!=0;
      strlcpy(cp,d["c"] | "",sizeof(cp));
      navAt=millis();
    } else if(!strcmp(type,"imu")) {
      if(!d["h"].is<int>() || !d["p"].is<int>() || !d["r"].is<int>()) return;
      imuHdg=clampInt(d["h"].as<int>(),0,35999);
      imuPitch=clampInt(d["p"].as<int>(),-18000,18000);
      imuRoll=clampInt(d["r"].as<int>(),-18000,18000);
      imuAt=millis();
    } else if(!strcmp(type,"pkg")) {
      packages.begin(d["k"] | 0,d["n"] | 0,d["len"] | 0,d["crc"].as<uint32_t>());
    } else if(!strcmp(type,"chk")) {
      if(packages.chunk(d["n"] | 0,d["o"] | -1,d["b"] | "")) V2::event("pi_package_ready");
    } else if(!strcmp(type,"det")) {
      V2::logLine("{\"event\":\"pi_detection\",\"class\":\"%.24s\",\"conf\":%d,\"dist_mm\":%d}\n",
                  d["c"] | "?",(int)(d["p"] | 0),(int)(d["d"] | 0));
    } else if(!strcmp(type,"cp")) {
      V2::logLine("{\"event\":\"pi_checkpoint\",\"name\":\"%.10s\",\"kind\":\"%.12s\",\"x_cm\":%d,\"y_cm\":%d}\n",
                  d["n"] | "?",d["e"] | "?",(int)(d["x"] | 0),(int)(d["y"] | 0));
    } else if(!strcmp(type,"cfg")) {
      if(!d["stop"].isNull()) obstacleStop=(int)d["stop"]!=0;
      V2::event("pi_cfg",0,obstacleStop ? 1 : 0);
    }
    // "hb" solo sirve para mantener viva la conexion (lastRx se actualiza al leer).
  }

public:
  bool obstacleStop=PiCfg::OBSTACLE_STOP;
  Paquetes packages;   // deteccion y reporte comprimidos
  void requestPackage(int kind) { if(linked) client.printf("{\"t\":\"req\",\"k\":%d}\n",kind); }

  void begin() {
    WiFi.persistent(false);
    WiFi.setHostname(PiCfg::HOSTNAME);
    const bool sta=PiCfg::STA_SSID[0]!=0;
    const bool ap=PiCfg::KEEP_AP || !sta;    // sin SSID configurado no queda mas remedio que ofrecer red propia
    WiFi.mode(ap && sta ? WIFI_AP_STA : (ap ? WIFI_AP : WIFI_STA));
    if(ap) WiFi.softAP(PiCfg::AP_SSID,PiCfg::AP_PASS);
    if(sta) {
      WiFi.setAutoReconnect(true);           // si el iPhone se apaga/reaparece, vuelve solo
      WiFi.setSleep(false);                  // menos latencia en el enlace TCP
      WiFi.begin(PiCfg::STA_SSID,PiCfg::STA_PASS);
    }
    server.begin();
    server.setNoDelay(true);
    V2::event("wifi_started",0,PiCfg::STA_SSID[0] ? 2 : 1);
  }

  // Llamar en cada vuelta de loop(). No bloquea. left/right = ordenes de motor actuales (-100..100 %).
  void setOdometry(long leftMm,long rightMm) { odoLeft=leftMm; odoRight=rightMm; }
  void loop(int left,int right) {
    const uint32_t now=millis();
    if(PiCfg::STA_SSID[0] && WiFi.status()!=WL_CONNECTED) {
      mdnsOn=false;                          // al reconectar se vuelve a anunciar rover-esp32.local
      if(now-lastRetry>10000) { lastRetry=now; WiFi.reconnect(); }
    }
    if(!mdnsOn && PiCfg::STA_SSID[0] && WiFi.status()==WL_CONNECTED) {
      MDNS.end();
      mdnsOn=MDNS.begin(PiCfg::HOSTNAME);
      if(mdnsOn) MDNS.addService("rover","tcp",PiCfg::PORT);
      V2::logLine("{\"event\":\"wifi_ip\",\"ip\":\"%s\"}\n",WiFi.localIP().toString().c_str());
      V2::event(mdnsOn ? "pi_mdns_ready" : "pi_mdns_failed");
    }
    if(!linked || !client.connected()) {
      if(linked) { client.stop(); linked=false; V2::event("pi_disconnected"); }
      WiFiClient incoming=acceptClient();
      if(incoming) {
        client=incoming; client.setNoDelay(true);
        used=0; overflow=false; linked=true; lastRx=now; lastStatus=0;
        V2::event("pi_connected");
      }
      return;
    }
    for(int budget=0; budget<300 && client.available(); ++budget) {
      const int c=client.read();
      if(c<0) break;
      lastRx=now;
      if(c=='\n') {
        if(!overflow && used) { line[used]=0; handle(line); }
        used=0; overflow=false;
      } else if(c!='\r') {
        if(used<sizeof(line)-1) line[used++]=(char)c; else overflow=true;
      }
    }
    if(now-lastRx>PiCfg::SILENCE_MS) {
      client.stop(); linked=false; V2::event("pi_timeout");
      return;
    }
    if(now-lastStatus>=PiCfg::STATUS_MS) {
      lastStatus=now;
      client.printf("{\"t\":\"rover\",\"l\":%d,\"r\":%d,\"st\":%d,\"dl\":%ld,\"dr\":%ld}\n",left,right,obstacleStop ? 1 : 0,odoLeft,odoRight);
    }
  }

  bool connected() const { return linked; }
  bool lidarFresh() const { return fresh(lidarAt); }
  bool navFresh() const { return fresh(navAt); }
  bool imuFresh() const { return fresh(imuAt); }

  // Datos para el modo autonomo: exigen ser de hace menos de 1 s. Todos los sectores en 0 =
  // LiDAR callado (la Pi lo manda asi), nunca se interpreta como camino libre.
  bool lidarForAuto() const {
    if(!lidarAt || millis()-lidarAt>=1000) return false;
    for(int k=0;k<8;++k) if(sector[k]>0) return true;
    return false;
  }
  bool imuForAuto() const { return imuAt && millis()-imuAt<1000; }
  int sectorMm(int k) const { return sector[k]; }
  int imuHeadingCdeg() const { return imuHdg; }

  // dir>0: avanzar (FRONT, FRONT RIGHT, FRONT LEFT); dir<0: retroceder (REAR RIGHT, BACK, REAR LEFT).
  bool blockedAhead(int dir) const {
    if(!obstacleStop) return false;
    if(!lidarFresh()) return PiCfg::PI_REQUIRED;
    const uint8_t mask=dir>0 ? 0x83 : 0x38;
    return (blocked & mask)!=0;
  }

  // Paginas LoRa para el dashboard. ID 4 (IMU): p0=[rumbo, cabeceo], p1=[alabeo], en centigrados.
  // ID 3 (LiDAR): p0=[mas cercano mm, obstaculo], p1..8=[angulo, mm], p9..12=[0,0].
  // ID 8 (navegacion): p0=[x cm, y cm], p1=[rumbo centigrados, estrellas].
  bool page(int id,int page,JsonArray d) const {
    if(id==3) {
      if(page==0) {
        int nearest=0;
        for(int k=0;k<8;++k) if(sector[k]>0 && (!nearest || sector[k]<nearest)) nearest=sector[k];
        d.add(nearest); d.add(blocked ? 1 : 0);
        return true;
      }
      if(page>=1 && page<=8) { d.add((page-1)*45); d.add(sector[page-1]); return true; }
      if(page>=9 && page<=12) { d.add(0); d.add(0); return true; }
    } else if(id==4) {
      if(page==0) { d.add(imuHdg); d.add(imuPitch); return true; }
      if(page==1) { d.add(imuRoll); return true; }
    } else if(id==8) {
      if(page==0) { d.add(xCm); d.add(yCm); return true; }
      if(page==1) { d.add(hdgCdeg); d.add(stars); return true; }
    }
    return false;
  }
};

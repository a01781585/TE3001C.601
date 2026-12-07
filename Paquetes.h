// Paquetes.h - paquetes comprimidos de la Raspberry Pi (deteccion y reporte) y su envio por la camara (ID 5).
// Solo logica y memoria; no toca WiFi ni radio.
#pragma once
#include <stdint.h>
#include <string.h>

class Paquetes {
public:
  static constexpr int MAX=8192;
  // Tipo pedido por el dashboard: 1 = detectar ahora, 2 = reporte, 3 = ultima deteccion guardada.
  enum Result { OK=0, BAD=1, UNAVAILABLE=2, NO_TRANSFER=5, PENDING=11 };

  // ---- recepcion desde la Pi ----
  void begin(int kind,int id,int length,uint32_t crc) {
    inKind=0;
    if((kind!=1 && kind!=2) || length<1 || length>MAX) return;
    inKind=kind; inId=id; inLen=length; inCrc=crc; got=0;
  }
  // true cuando el paquete quedo completo y verificado.
  bool chunk(int id,int offset,const char *base64) {
    if(!inKind || id!=inId || offset!=got) return false;
    const int n=decode(base64,incoming+got,inLen-got);
    if(n<=0) { inKind=0; return false; }
    got+=n;
    if(got<inLen) return false;
    const int slot=inKind-1; inKind=0;
    if(crc32(incoming,inLen)!=inCrc) return false;
    memcpy(stored[slot],incoming,inLen); storedLen[slot]=inLen; ++serial[slot];
    return true;
  }

  // ---- envio a la base ----
  // Pagina 0 de una transferencia. askPi = tipo a pedirle a la Pi ahora (0 = nada).
  int open(uint16_t seq,int kind,bool piConnected,int &askPi) {
    askPi=0;
    if(!active || seq!=txSeq) {
      if(kind<1 || kind>3) return BAD;
      active=false; ready=false;
      if(kind==3) {
        if(!storedLen[0]) return UNAVAILABLE;
        active=true; txSeq=seq; freeze(0); return OK;
      }
      if(!piConnected) return UNAVAILABLE;
      active=true; txSeq=seq; waitSlot=kind-1; waitSerial=serial[waitSlot]; askPi=kind;
    }
    if(!ready && serial[waitSlot]!=waitSerial) freeze(waitSlot);
    if(ready) return OK;
    return piConnected ? PENDING : UNAVAILABLE;
  }
  bool has(uint16_t seq) const { return active && ready && seq==txSeq; }
  int length() const { return txLen; }
  int fragments() const { return (txLen+8)/9; }
  uint32_t crc() const { return txCrc; }
  // Copia el fragmento (hasta 9 bytes) y devuelve su tamano; 0 si no existe.
  int fragment(int index,uint8_t *out) const {
    if(index<0 || index>=fragments()) return 0;
    const int n=txLen-index*9<9 ? txLen-index*9 : 9;
    memcpy(out,tx+index*9,n); return n;
  }
  void close() { active=false; ready=false; }

  static uint32_t crc32(const uint8_t *data,int length) {
    uint32_t c=0xffffffffUL;
    for(int k=0;k<length;k++) { c^=data[k]; for(int b=0;b<8;b++) c=(c>>1)^((c&1)?0xedb88320UL:0); }
    return c^0xffffffffUL;
  }

private:
  uint8_t incoming[MAX], stored[2][MAX], tx[MAX];
  int inKind=0,inId=0,inLen=0,got=0; uint32_t inCrc=0;
  int storedLen[2]={0,0}; uint32_t serial[2]={0,0};
  bool active=false,ready=false; uint16_t txSeq=0; int txLen=0,waitSlot=0; uint32_t waitSerial=0,txCrc=0;

  void freeze(int slot) { txLen=storedLen[slot]; memcpy(tx,stored[slot],txLen); txCrc=crc32(tx,txLen); ready=true; }
  static int value(char c) {
    if(c>='A' && c<='Z') return c-'A';
    if(c>='a' && c<='z') return c-'a'+26;
    if(c>='0' && c<='9') return c-'0'+52;
    return c=='+' ? 62 : (c=='/' ? 63 : -1);
  }
  static int decode(const char *s,uint8_t *out,int room) {
    uint32_t bits=0; int count=0,n=0;
    for(;*s && *s!='=';++s) {
      const int v=value(*s); if(v<0) return -1;
      bits=(bits<<6)|v; count+=6;
      if(count>=8) { count-=8; if(n>=room) return -1; out[n++]=(uint8_t)(bits>>count); }
    }
    return n;
  }
};

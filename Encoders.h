// Encoders.h - encoders en cuadratura de los motores M3 (izquierda) y M5 (derecha).
// Cuenta los 4 flancos (A y B) por interrupcion. Cuentas por metro medidas en el rover.
#pragma once
#include <Arduino.h>

namespace EncCfg {
constexpr uint8_t LEFT_A=16, LEFT_B=17;     // M3
constexpr uint8_t RIGHT_A=41, RIGHT_B=42;   // M5
constexpr float LEFT_CPM=-5991.573f;        // cuentas por metro al AVANZAR (el signo es el sentido)
constexpr float RIGHT_CPM=5578.652f;
}

struct Quadrature { uint8_t pinA=0, pinB=0; volatile uint8_t last=0; volatile int32_t count=0; };

// Funcion suelta (no miembro): el enlazador del ESP32-S3 falla con IRAM_ATTR dentro de la clase.
static void IRAM_ATTR quadratureIsr(void *arg) {
  Quadrature *q=static_cast<Quadrature *>(arg);
  const uint8_t now=(uint8_t)((digitalRead(q->pinA)<<1)|digitalRead(q->pinB));
  const uint8_t step=(uint8_t)((q->last<<2)|now);
  if(step==0x2 || step==0x4 || step==0xB || step==0xD) q->count=q->count+1;
  else if(step==0x1 || step==0x7 || step==0x8 || step==0xE) q->count=q->count-1;
  q->last=now;
}

static void quadratureBegin(Quadrature &q,uint8_t a,uint8_t b) {
  q.pinA=a; q.pinB=b; pinMode(a,INPUT_PULLUP); pinMode(b,INPUT_PULLUP);
  q.last=(uint8_t)((digitalRead(a)<<1)|digitalRead(b));
  attachInterruptArg(digitalPinToInterrupt(a),quadratureIsr,&q,CHANGE);
  attachInterruptArg(digitalPinToInterrupt(b),quadratureIsr,&q,CHANGE);
}

class Encoders {
public:
  void begin() { quadratureBegin(left,EncCfg::LEFT_A,EncCfg::LEFT_B); quadratureBegin(right,EncCfg::RIGHT_A,EncCfg::RIGHT_B); }
  int32_t leftCount() const { return left.count; }
  int32_t rightCount() const { return right.count; }
  // Distancia acumulada desde el arranque; positiva = avance.
  int32_t leftMm() const { return (int32_t)(left.count*1000.0f/EncCfg::LEFT_CPM); }
  int32_t rightMm() const { return (int32_t)(right.count*1000.0f/EncCfg::RIGHT_CPM); }
private:
  Quadrature left, right;
};

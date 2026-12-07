// AutoPilot.h - modo autonomo: avanza recto y esquiva obstaculos en caja con giros de 90 grados
// medidos por encoder. Solo logica (no toca hardware): recibe LiDAR + cuentas de encoder y
// devuelve velocidad y direccion. El .ino aplica la salida a motores (PCA9685) y servos.
//
//   avanza -> obstaculo -> para (foto) -> retrocede -> gira 90 al lado libre -> gira 90 de regreso
//   -> rebasa recto -> gira 90 hacia la linea -> gira 90 y sigue en el rumbo original
//
// Mision (distancia > 0): llega hasta esa distancia, da media vuelta en tres puntos (90 hacia delante y
// 90 en reversa con la direccion contraria), regresa hasta el punto de partida y se detiene.
#pragma once
#include <stdint.h>

namespace AutoCfg {
// ---- distancias (mm, medidas DESDE EL LiDAR) ----
constexpr int FRONT_MM=500, DIAG_MM=350;       // avanzando en linea: detiene aqui
constexpr int NEAR_FRONT_MM=200, NEAR_DIAG_MM=150; // durante la maniobra: espera si algo se acerca
constexpr int CLEAR_LEFT_MM=600;               // espacio al frente antes de girar a la izquierda
constexpr int CLEAR_RIGHT_MM=750;              // a la derecha el radio de giro es mayor
constexpr int CLEAR_UTURN_MM=1200;             // la media vuelta avanza ~0.93 m: espacio antes de empezar
constexpr float BACK_MAX_UTURN_M=1.20f;
constexpr int REAR_MM=200;                     // no retrocede si hay algo atras a esta distancia
// ---- encoders (valores medidos en el rover a PWM 100 %) ----
constexpr float LEFT_CPM=5991.573f, RIGHT_CPM=5578.652f;   // cuentas por metro (sin signo)
constexpr int32_t TURN_LEFT_M3=2774,  TURN_LEFT_M5=4160;   // 90 grados a la izquierda
constexpr int32_t TURN_RIGHT_M3=5803, TURN_RIGHT_M5=4076;  // 90 grados a la derecha
// ---- maniobra (m) ----
constexpr float BACK_MIN_M=0.10f, BACK_MAX_M=0.80f;
constexpr float RADIUS_LEFT_M=0.385f, RADIUS_RIGHT_M=0.541f; // radio de cada giro (de las cuentas)
constexpr float NEAR_GOAL_M=0.50f;             // obstaculo a menos de esto del destino: se da por llegado
constexpr float SIDE_M=0.0f;                   // recta lateral extra (los dos arcos ya separan ~0.9 m)
constexpr float PASS_M=0.30f;                  // recta para rebasar el obstaculo (AJUSTAR)
// ---- control de rectas ----
constexpr float BALANCE_GAIN=600.0f;           // % de PWM que se quita al lado adelantado, por metro
constexpr float BALANCE_TRIM=300.0f;           // correccion que se acumula (% por metro y segundo)
constexpr int BALANCE_MAX=35;
// ---- tiempos (ms) ----
constexpr uint32_t PHOTO_MS=2500;              // parado frente al obstaculo para la foto (AJUSTAR)
constexpr uint32_t SETTLE_MS=400;              // motores parados mientras los servos cambian
constexpr uint32_t BACK_MAX_MS=6000, TURN_MAX_MS=5000, STRAIGHT_MAX_MS=6000;
constexpr uint32_t WAIT_MAX_MS=5000;           // obstaculo durante la maniobra
constexpr uint32_t CLEAN_MS=3000;              // avance libre que reinicia el contador de intentos
constexpr uint32_t STALL_MS=800;               // cada ventana cada encoder debe avanzar...
constexpr int32_t STALL_COUNTS=150;            // ...al menos estas cuentas
constexpr int MAX_ATTEMPTS=3;
}

class AutoPilot {
public:
  // 0 apagado; 1..8 trabajando; 9 mision completada; >=10 detenido por una falla.
  // Tras 9 o una falla queda asi hasta una nueva orden 0.
  enum State { OFF=0, CRUISE=1, PAUSE=2, BACK=3, TURN_OUT=4, PASS=5, TURN_IN=6, TURNAROUND=7, WAIT=8, DONE=9,
               NO_LIDAR=10, ENCODER=11, STUCK=12, TURN_TIMEOUT=13,
               BOXED_IN=15, HARDWARE=16, LINK_LOST=17 };
  struct Input { bool lidarOk; int sector[8]; int32_t encLeft, encRight; };  // sector 0 = sin eco
  struct Output { int left=0, right=0, steer=0; };   // %, %, direccion -100 (izq) .. 100 (der)

  int state() const { return st; }
  bool running() const { return st>=CRUISE && st<=WAIT; }
  void off() { st=OFF; }
  void fail(int code) { st=code; }
  // Estado para el dashboard: la media vuelta es 7 y en el viaje de regreso se suma 20.
  int report() const {
    if(!running()) return st;
    const int shown=(uturn && (st==PAUSE || st==BACK)) ? TURNAROUND : st;
    return returning ? shown+20 : shown;
  }
  float progress() const { return along; }

  // goalM = 0: avanza sin limite. goalM > 0: va esa distancia y regresa.
  void start(uint32_t now,int speedPercent,float goalM,const Input &in) {
    speed=speedPercent; attempts=0; side=1; trim=0; goal=goalM; along=0; heading=1; returning=false; uturn=false;
    if(!in.lidarOk) { st=NO_LIDAR; return; }
    cruise(now,in);
  }

  void setSpeed(int speedPercent) { speed=speedPercent; }

  Output step(uint32_t now,const Input &in) {
    Output out;
    if(!running()) return out;
    if(!in.lidarOk) { st=NO_LIDAR; return out; }

    switch(st) {
      case CRUISE: {
        const float here=along+heading*(distLeft(in)+distRight(in))/2;   // distancia desde la salida
        // La media vuelta avanza la suma de los dos radios: se empieza antes para no pasar del destino.
        const float turnAt=goal-(AutoCfg::RADIUS_LEFT_M+AutoCfg::RADIUS_RIGHT_M);
        if(goal>0 && !returning && here>=turnAt) { along=here; turnAround(now,in); return out; }
        if(returning && here<=0) { along=here; st=DONE; return out; }
        if(obstacle(in,AutoCfg::FRONT_MM,AutoCfg::DIAG_MM)) {
          along=here;
          if(goal>0 && !returning && turnAt-here<=AutoCfg::NEAR_GOAL_M) { turnAround(now,in); return out; }
          if(returning && here<=AutoCfg::NEAR_GOAL_M) { st=DONE; return out; }
          if(now-since>=AutoCfg::CLEAN_MS) attempts=0;
          if(++attempts>AutoCfg::MAX_ATTEMPTS) { st=STUCK; return out; }
          if(attempts==1) side=chooseSide(in);      // en reintentos conserva el lado, para no oscilar
          uturn=false; enter(PAUSE,now);
          return out;
        }
        if(stalled(now,in)) { st=ENCODER; return out; }
        return straight(1,in,now);
      }
      case PAUSE:
        if(now-since>=(uturn ? AutoCfg::SETTLE_MS : AutoCfg::PHOTO_MS)) { enter(BACK,now); mark(now,in); }
        return out;
      case BACK: {
        const float backed=(distLeft(in)+distRight(in))/2;
        const int needed=uturn ? AutoCfg::CLEAR_UTURN_MM : (side>0 ? AutoCfg::CLEAR_RIGHT_MM : AutoCfg::CLEAR_LEFT_MM);
        const bool frontFree=!within(in.sector[0],needed);
        const bool rear=rearBlocked(in);
        if(frontFree && (uturn || rear || backed>=AutoCfg::BACK_MIN_M)) {
          along-=heading*backed; segment=0; beginSegment(now); return settle();
        }
        if(rear || backed>=(uturn ? AutoCfg::BACK_MAX_UTURN_M : AutoCfg::BACK_MAX_M) || now-since>=AutoCfg::BACK_MAX_MS) { st=BOXED_IN; return out; }
        if(stalled(now,in)) { st=ENCODER; return out; }
        return straight(-1,in,now);
      }
      case WAIT:
        if(!blocked(in)) {
          st=resume; since=now; markAt=now; markL=in.encLeft; markR=in.encRight;
          out.steer=segmentSteer(); return out;
        }
        if(now-since>=AutoCfg::WAIT_MAX_MS) { st=STUCK; return out; }
        out.steer=segmentSteer(); return out;
      default: break;
    }

    // ---- maniobra: giros y rectas ----
    if(settling) {
      if(now-since<AutoCfg::SETTLE_MS) return settle();
      settling=false; since=now; mark(now,in);
    }
    if(blocked(in)) {
      resume=st; enter(WAIT,now); out.steer=segmentSteer(); return out;
    }
    const int turn=segmentTurn();                 // +1 derecha, -1 izquierda, 0 recta
    bool done;
    if(turn) {
      const int32_t m3=turn>0 ? AutoCfg::TURN_RIGHT_M3 : AutoCfg::TURN_LEFT_M3;
      const int32_t m5=turn>0 ? AutoCfg::TURN_RIGHT_M5 : AutoCfg::TURN_LEFT_M5;
      done=((float)moved(in.encLeft,startL)/m3+(float)moved(in.encRight,startR)/m5)/2>=1.0f;
    } else done=(distLeft(in)+distRight(in))/2>=segmentLength();
    if(done) {
      along+=heading*(turn ? (turn>0 ? AutoCfg::RADIUS_RIGHT_M : AutoCfg::RADIUS_LEFT_M) : (distLeft(in)+distRight(in))/2);
      if(++segment>=(uturn ? 2 : SEGMENTS)) {
        if(uturn) { uturn=false; returning=true; heading=-heading; attempts=0; }
        cruise(now,in); return out;
      }
      if(!uturn && !segmentTurn() && segmentLength()<=0) ++segment;
      beginSegment(now); return settle();
    }
    if(now-since>=(turn ? AutoCfg::TURN_MAX_MS : AutoCfg::STRAIGHT_MAX_MS)) { st=TURN_TIMEOUT; return out; }
    if(stalled(now,in)) { st=ENCODER; return out; }
    if(turn) { out.left=segmentDir()*speed; out.right=segmentDir()*speed; out.steer=100*turn; return out; }
    return straight(1,in,now);
  }

private:
  static constexpr int SEGMENTS=7;
  int st=OFF, resume=OFF, speed=0, attempts=0, side=1, segment=0, heading=1;
  bool settling=false, uturn=false, returning=false;
  float goal=0, along=0;
  uint32_t since=0, markAt=0, trimAt=0;
  float trim=0;
  int32_t startL=0, startR=0, markL=0, markR=0;

  // 0 giro al lado libre, 1 lateral, 2 giro de regreso, 3 rebase, 4 giro a la linea, 5 lateral, 6 enderezar
  // En la media vuelta: 0 giro hacia delante, 1 giro en reversa con la direccion contraria.
  int segmentTurn() const {
    if(uturn) return segment==0 ? side : -side;
    switch(segment) { case 0: case 6: return side; case 2: case 4: return -side; default: return 0; }
  }
  float segmentLength() const { return segment==3 ? AutoCfg::PASS_M : AutoCfg::SIDE_M; }
  int segmentSteer() const { return 100*segmentTurn(); }
  int segmentState() const { return uturn ? TURNAROUND : (segment<=2 ? TURN_OUT : (segment==3 ? PASS : TURN_IN)); }
  int segmentDir() const { return (uturn && segment==1) ? -1 : 1; }
  void turnAround(uint32_t now,const Input &in) { uturn=true; attempts=0; side=chooseSide(in); enter(PAUSE,now); }
  static bool rearBlocked(const Input &in) {
    return within(in.sector[3],AutoCfg::REAR_MM) || within(in.sector[4],AutoCfg::REAR_MM) || within(in.sector[5],AutoCfg::REAR_MM);
  }
  bool blocked(const Input &in) const {
    return segmentDir()>0 ? obstacle(in,AutoCfg::NEAR_FRONT_MM,AutoCfg::NEAR_DIAG_MM) : rearBlocked(in);
  }
  void beginSegment(uint32_t now) { enter(segmentState(),now); settling=true; }
  Output settle() const { Output o; o.steer=segmentSteer(); return o; }

  void enter(int next,uint32_t now) { st=next; since=now; }
  void cruise(uint32_t now,const Input &in) { settling=false; enter(CRUISE,now); mark(now,in); }
  // Inicio de un tramo en movimiento: referencia de distancia y de atasco.
  void mark(uint32_t now,const Input &in) { startL=in.encLeft; startR=in.encRight; markL=in.encLeft; markR=in.encRight; markAt=now; }
  bool stalled(uint32_t now,const Input &in) {
    if(now-markAt<AutoCfg::STALL_MS) return false;
    const bool bad=moved(in.encLeft,markL)<AutoCfg::STALL_COUNTS || moved(in.encRight,markR)<AutoCfg::STALL_COUNTS;
    markAt=now; markL=in.encLeft; markR=in.encRight;
    return bad;
  }
  static int32_t moved(int32_t a,int32_t b) { const int32_t d=a-b; return d<0 ? -d : d; }
  float distLeft(const Input &in) const { return moved(in.encLeft,startL)/AutoCfg::LEFT_CPM; }
  float distRight(const Input &in) const { return moved(in.encRight,startR)/AutoCfg::RIGHT_CPM; }
  // Recta: parte de la velocidad pedida en ambos lados y frena el que se adelanta.
  // trim aprende la diferencia entre motores y se conserva de un tramo recto al siguiente.
  Output straight(int dir,const Input &in,uint32_t now) {
    const float ahead=distLeft(in)-distRight(in);
    const uint32_t dt=now-trimAt<200 ? now-trimAt : 0;
    trimAt=now;
    trim+=ahead*AutoCfg::BALANCE_TRIM*dt/1000.0f;
    if(trim>AutoCfg::BALANCE_MAX) trim=AutoCfg::BALANCE_MAX;
    if(trim<-AutoCfg::BALANCE_MAX) trim=-AutoCfg::BALANCE_MAX;
    int fix=(int)(ahead*AutoCfg::BALANCE_GAIN+trim);
    if(fix>AutoCfg::BALANCE_MAX) fix=AutoCfg::BALANCE_MAX;
    if(fix<-AutoCfg::BALANCE_MAX) fix=-AutoCfg::BALANCE_MAX;
    int l=speed-(fix>0 ? fix : 0), r=speed+(fix<0 ? fix : 0);
    Output o; o.left=dir*(l>0 ? l : 0); o.right=dir*(r>0 ? r : 0); return o;
  }
  static bool within(int mm,int limit) { return mm>0 && mm<=limit; }
  static int room(int mm) { return mm>0 ? mm : 12000; }
  static bool obstacle(const Input &in,int front,int diag) {
    return within(in.sector[0],front) || within(in.sector[1],diag) || within(in.sector[7],diag);
  }
  // +1 = derecha, -1 = izquierda: el lado con mas espacio (empate: izquierda, gira mas cerrado).
  static int chooseSide(const Input &in) {
    const int right=room(in.sector[1])<room(in.sector[2]) ? room(in.sector[1]) : room(in.sector[2]);
    const int left=room(in.sector[7])<room(in.sector[6]) ? room(in.sector[7]) : room(in.sector[6]);
    return right>left ? 1 : -1;
  }
};

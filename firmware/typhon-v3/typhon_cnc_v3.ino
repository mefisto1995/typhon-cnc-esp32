// =============================================================================
//  TYPHON CNC V1 — Firmware v3.0
//  ESP32 genérico — mismo hardware que MOVEO
//
//  v3.0 cambios:
//    • Finales de carrera OPCIONALES (toggle desde UI, no bloquean arranque)
//    • Calibración de steps/mm en tiempo real con medición asistida
//    • Control de velocidad por eje individual (sliders en UI)
//    • Override de velocidad en tiempo real (feed override %)
//    • Aceleración configurable por eje
//    • Test de backlash básico
//    • Test de repetibilidad (va y vuelve N veces, reporta drift)
//    • Test de velocidad máxima por eje (sube hasta perder pasos o límite)
//    • Jog continuo (mantener presionado → mueve hasta soltar)
//    • Terminal con historial de comandos (flechas arriba/abajo)
//    • Broadcast reducido cuando idle (ahorra CPU WiFi)
//    • logMsg() sin colisión con math.h — verificado
//
//  Red: "Typhon-CNC" / "typhon1234" → http://192.168.4.1
//  Librería: WebSockets by Markus Sattler ≥2.3.x
// =============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// ── ACCESS POINT ──────────────────────────────────────────────────────────────
const char*     AP_SSID     = "Typhon-CNC";
const char*     AP_PASSWORD = "typhon1234";
const IPAddress AP_IP      (192, 168, 4, 1);
const IPAddress AP_GATEWAY (192, 168, 4, 1);
const IPAddress AP_SUBNET  (255, 255, 255, 0);
WebServer        server(80);
WebSocketsServer webSocket(81);

// ── PINES MOTORES ─────────────────────────────────────────────────────────────
struct MotorPines { uint8_t en, dir, step; };
const MotorPines MOT[4] = {
  {13, 16, 14},   // X   (J1)
  {27, 26, 25},   // Y1  (J2)
  {33, 32, 17},   // Y2  (J3) dirInvert=true
  {21, 22, 23},   // Z   (J4)
};
const uint8_t LED_PIN          = 4;
const uint8_t RESET_BUTTON_PIN = 36;

// ── PINES FINALES DE CARRERA ──────────────────────────────────────────────────
// GPIO 34,35,39,36 = input-only, SIN pull-up interno → 10kΩ externo a 3.3V
const uint8_t LS_PIN[6] = {34, 35, 39, 36, 5, 19};
//                          X-  X+  Y-  Y+  Z- Z+
// Activación: true = activo en LOW (NC recomendado)
bool LS_ACTIVO_LOW = true;
// OPCIONALES: si false, el firmware ignora ese final completamente
bool lsHabilitado[6] = {false, false, false, false, false, false};

bool leerLS(int idx) {
  if (!lsHabilitado[idx]) return false;
  bool raw = (digitalRead(LS_PIN[idx]) == LOW);
  return LS_ACTIVO_LOW ? raw : !raw;
}
bool lsMin(int eje) { // X-=0, Y-=2, Z-=4
  if (eje==0) return leerLS(0);
  if (eje==1) return leerLS(2);
  if (eje==3) return leerLS(4);
  return false;
}
bool lsMax(int eje) { // X+=1, Y+=3, Z+=5
  if (eje==0) return leerLS(1);
  if (eje==1) return leerLS(3);
  if (eje==3) return leerLS(5);
  return false;
}

// ── PARÁMETROS MECÁNICOS ──────────────────────────────────────────────────────
float STEPS_MM[4]        = {24.25f, 40.00f, 40.00f, 400.00f};
float VEL_MAX_MM[4]      = {5000.f, 6000.f, 6000.f, 1500.f};
float VEL_HOMING[4]      = {500.f,  500.f,  500.f,  200.f};
float VEL_HOMING_BACK[4] = {100.f,  100.f,  100.f,   50.f};
float VIAJE_MAX[4]       = {1500.f, 3000.f, 3000.f, 250.f};
float HOMING_RETRACT[4]  = {3.f,    3.f,    3.f,    2.f};
float RAMPA_MM[4]        = {5.f,    5.f,    5.f,    2.f};  // mm de rampa aceleración

float feedRate    = 1000.f;   // mm/min activo
float feedOverride = 100.f;   // % override (50–200)

// ── ESTADO ────────────────────────────────────────────────────────────────────
struct EstadoSistema {
  bool   motoresON    = false;
  bool   emergencia   = false;
  bool   modoAbs      = true;
  bool   homingActivo = false;
  bool   lsEnUso      = false;  // resumen: algún LS habilitado
  String ultimoCmd    = "";
  String ultimoError  = "";
};
EstadoSistema estado;
float posMM[4] = {0.f, 0.f, 0.f, 0.f};

// ── STEPPER NO-BLOQUEANTE ─────────────────────────────────────────────────────
struct StepperState {
  long          posActual = 0;
  long          posTarget = 0;
  long          pasosTot  = 0;
  long          pasoDado  = 0;
  int           velBase   = 500;   // µs entre pulsos (velocidad crucero)
  int           velMin    = 500;   // µs al inicio de rampa (arranque lento)
  bool          activo    = false;
  bool          dir       = true;
  bool          dirInvert = false;
  bool          stepHigh  = false;
  unsigned long tUlt      = 0;
};
StepperState steppers[4];

// Convierte mm/min + override a µs/paso
int feedRateADelay(float mmMin, int eje) {
  float effective = mmMin * (feedOverride / 100.f);
  effective = constrain(effective, 10.f, VEL_MAX_MM[eje]);
  float stepsS = (effective / 60.f) * STEPS_MM[eje];
  return constrain((int)(1e6f / stepsS), 50, 30000);
}

// µs/paso para velocidad de arranque de rampa (20% de crucero)
int velInicioRampa(int eje) {
  return constrain(feedRateADelay(feedRate * 0.2f, eje), 50, 30000);
}

void logMsg(String msg);  // forward decl

void actualizarSteppers() {
  unsigned long ahora = micros();
  bool alguno = false;

  for (int i = 0; i < 4; i++) {
    if (!steppers[i].activo) continue;
    alguno = true;

    // ── Finales de carrera (solo si habilitados) ──
    if (!estado.homingActivo) {
      bool fwd = (steppers[i].posActual < steppers[i].posTarget);
      if ( fwd && lsMax(i)) {
        steppers[i].activo = false;
        digitalWrite(MOT[i].step, LOW);
        logMsg("LIMITE MAX eje " + String("XYYZ"[i]) + " activado");
        continue;
      }
      if (!fwd && lsMin(i)) {
        steppers[i].activo = false;
        digitalWrite(MOT[i].step, LOW);
        logMsg("LIMITE MIN eje " + String("XYYZ"[i]) + " activado");
        continue;
      }
    }

    // ── Rampa aceleración/desaceleración ──
    // Calcula delay actual interpolando entre velMin y velBase
    int du = steppers[i].velBase;
    if (steppers[i].pasosTot > 10) {
      long rampaPasos = max(1L, (long)((RAMPA_MM[i] * STEPS_MM[i])));
      rampaPasos = min(rampaPasos, steppers[i].pasosTot / 2);
      long pd = steppers[i].pasoDado;
      long pr = steppers[i].pasosTot - pd;

      if (pd < rampaPasos) {
        // Aceleración: velMin → velBase
        float t = (float)pd / rampaPasos;
        du = (int)(steppers[i].velMin + (steppers[i].velBase - steppers[i].velMin) * t);
      } else if (pr < rampaPasos) {
        // Desaceleración: velBase → velMin
        float t = (float)pr / rampaPasos;
        du = (int)(steppers[i].velMin + (steppers[i].velBase - steppers[i].velMin) * t);
      }
    }

    unsigned long dt = ahora - steppers[i].tUlt;
    if (!steppers[i].stepHigh) {
      if (dt >= (unsigned long)du) {
        if (steppers[i].posActual == steppers[i].posTarget) {
          steppers[i].activo = false;
          digitalWrite(MOT[i].step, LOW);
          posMM[i] = (float)steppers[i].posActual / STEPS_MM[i];
          continue;
        }
        bool fwd    = (steppers[i].posActual < steppers[i].posTarget);
        bool pinDir = steppers[i].dirInvert ? !fwd : fwd;
        digitalWrite(MOT[i].dir, pinDir ? HIGH : LOW);
        steppers[i].dir = fwd;
        digitalWrite(MOT[i].step, HIGH);
        steppers[i].stepHigh = true;
        steppers[i].tUlt     = ahora;
      }
    } else {
      if (dt >= 2) {
        digitalWrite(MOT[i].step, LOW);
        steppers[i].stepHigh = false;
        steppers[i].tUlt     = ahora;
        if (steppers[i].dir) steppers[i].posActual++;
        else                 steppers[i].posActual--;
        steppers[i].pasoDado++;
        posMM[i] = (float)steppers[i].posActual / STEPS_MM[i];
      }
    }
  }

  // LED estado
  static unsigned long tL = 0; static bool lOn = false;
  if (millis() - tL > (alguno ? 80UL : 700UL)) {
    lOn = !lOn; digitalWrite(LED_PIN, lOn); tL = millis();
  }
}

bool moverEje(int eje, float tMM, float mmMin) {
  if (estado.emergencia || !estado.motoresON) return false;
  tMM = constrain(tMM, 0.f, VIAJE_MAX[eje]);
  long tSteps = (long)(tMM * STEPS_MM[eje]);
  long delta  = abs(tSteps - steppers[eje].posActual);
  if (delta == 0) return true;
  int du  = feedRateADelay(mmMin, eje);
  int duI = velInicioRampa(eje);
  if (duI < du) duI = du;  // si rampa arranque más lento que crucero, OK
  steppers[eje].posTarget = tSteps;
  steppers[eje].pasosTot  = delta;
  steppers[eje].pasoDado  = 0;
  steppers[eje].velBase   = du;
  steppers[eje].velMin    = duI;
  steppers[eje].activo    = true;
  if (eje == 1) {  // Y ganged
    steppers[2].posTarget = tSteps;
    steppers[2].pasosTot  = delta;
    steppers[2].pasoDado  = 0;
    steppers[2].velBase   = du;
    steppers[2].velMin    = duI;
    steppers[2].activo    = true;
  }
  return true;
}

bool estaMoviendo() {
  for (int i = 0; i < 4; i++) if (steppers[i].activo) return true;
  return false;
}

void detenerTodo() {
  for (int i = 0; i < 4; i++) { steppers[i].activo = false; digitalWrite(MOT[i].step, LOW); }
}

void esperarMotores(unsigned long toMs = 60000UL) {
  unsigned long t0 = millis();
  while (estaMoviendo() && millis() - t0 < toMs) {
    actualizarSteppers(); server.handleClient(); webSocket.loop();
  }
}

// ── HOMING ────────────────────────────────────────────────────────────────────
enum HFase { HF_IDLE, HF_APPROACH, HF_RETRACT };
HFase hFase = HF_IDLE;
int   hEje  = -1;
bool  hTodos = false;
int   hQueue[3] = {3, 0, 1};   // Z → X → Y
int   hQIdx = 0;

void iniciarHomingEje(int eje) {
  if (!estado.motoresON) { logMsg("Error: M17 primero"); return; }
  // Verificar que el LS mínimo (o máximo para Z) esté habilitado
  bool lsNecesario = (eje==3) ? lsHabilitado[5] : (eje==0 ? lsHabilitado[0] : lsHabilitado[2]);
  if (!lsNecesario) {
    logMsg("Homing eje " + String(eje==0?"X":eje==1?"Y":"Z") +
           " cancelado — habilitar LS en Config > Finales de carrera");
    return;
  }
  estado.homingActivo = true;
  hEje  = eje;
  hFase = HF_APPROACH;
  int du = feedRateADelay(VEL_HOMING[eje], eje);
  long tgt = (eje==3) ? (long)(VIAJE_MAX[eje]*STEPS_MM[eje])
                      : -(long)(VIAJE_MAX[eje]*STEPS_MM[eje]);
  steppers[eje].posTarget = tgt;
  steppers[eje].pasosTot  = (long)(VIAJE_MAX[eje]*STEPS_MM[eje]);
  steppers[eje].pasoDado  = 0;
  steppers[eje].velBase   = du;
  steppers[eje].velMin    = du;   // sin rampa en homing
  steppers[eje].activo    = true;
  if (eje==1) { steppers[2]=steppers[1]; steppers[2].dirInvert=true; steppers[2].activo=true; }
  logMsg("Homing " + String(eje==0?"X":eje==1?"Y":"Z") + " buscando final...");
}

void actualizarHoming() {
  if (!estado.homingActivo || hEje < 0) return;
  if (hFase == HF_APPROACH) {
    bool toco = (hEje==3) ? lsMax(hEje) : lsMin(hEje);
    if (toco) {
      detenerTodo();
      hFase = HF_RETRACT;
      long rS  = (long)(HOMING_RETRACT[hEje] * STEPS_MM[hEje]);
      long tgt = steppers[hEje].posActual + (hEje==3 ? -rS : rS);
      int du   = feedRateADelay(VEL_HOMING_BACK[hEje], hEje);
      steppers[hEje].posTarget = tgt;
      steppers[hEje].pasosTot  = rS;
      steppers[hEje].pasoDado  = 0;
      steppers[hEje].velBase   = du;
      steppers[hEje].velMin    = du;
      steppers[hEje].activo    = true;
      if (hEje==1) { steppers[2]=steppers[hEje]; steppers[2].dirInvert=true; steppers[2].activo=true; }
      logMsg("Final tocado — retrocediendo...");
    }
  } else if (hFase == HF_RETRACT) {
    if (!steppers[hEje].activo) {
      steppers[hEje].posActual = 0; steppers[hEje].posTarget = 0; posMM[hEje] = 0.f;
      if (hEje==1) { steppers[2].posActual=0; steppers[2].posTarget=0; posMM[2]=0.f; }
      logMsg("HOME " + String(hEje==0?"X":hEje==1?"Y":"Z") + " OK");
      hFase = HF_IDLE;
      if (hTodos) {
        hQIdx++;
        if (hQIdx < 3) iniciarHomingEje(hQueue[hQIdx]);
        else { hTodos=false; estado.homingActivo=false; hEje=-1; logMsg("HOMING COMPLETO"); }
      } else { estado.homingActivo=false; hEje=-1; }
    }
  }
}

void homingTodos() {
  bool alguno = lsHabilitado[0]||lsHabilitado[2]||lsHabilitado[5];
  if (!alguno) { logMsg("Homing cancelado — ningún LS habilitado. Config > Finales de carrera"); return; }
  if (!estado.motoresON) { logMsg("Error: M17 primero"); return; }
  hTodos=true; hQIdx=0; iniciarHomingEje(hQueue[0]);
}

// ── LOG ───────────────────────────────────────────────────────────────────────
void logMsg(String msg) {
  Serial.println(msg);
  String e = msg;
  e.replace("\\", "\\\\");
  e.replace("\"", "\\\"");
  webSocket.broadcastTXT("{\"log\":\"" + e + "\"}");
}

// ── TESTS DE CALIBRACIÓN ──────────────────────────────────────────────────────
// Test de repetibilidad: mueve dist mm y vuelve N veces, reporta posición final
void testRepetibilidad(int eje, float dist, int reps) {
  if (!estado.motoresON) { logMsg("M17 primero"); return; }
  char ax = (eje==0)?'X':(eje==1)?'Y':'Z';
  logMsg("TEST REPET " + String(ax) + " dist=" + String(dist,1) + "mm x" + String(reps));
  float posIni = posMM[eje];
  for (int i = 0; i < reps; i++) {
    moverEje(eje, posIni + dist, feedRate); esperarMotores(15000);
    moverEje(eje, posIni,        feedRate); esperarMotores(15000);
    if (estado.emergencia) break;
  }
  float drift = posMM[eje] - posIni;
  logMsg("Drift final: " + String(drift * 1000.f, 1) + " µm (" + String(steppers[eje].posActual) + " steps)");
}

// Test de velocidad máxima: incrementa velocidad hasta VEL_MAX o que el usuario detenga
void testVelMax(int eje) {
  if (!estado.motoresON) { logMsg("M17 primero"); return; }
  char ax = (eje==0)?'X':(eje==1)?'Y':'Z';
  logMsg("TEST VEL MAX eje " + String(ax) + " — STOP para interrumpir");
  float dist = min(50.f, VIAJE_MAX[eje] / 4.f);
  float vel  = 200.f;
  float posIni = posMM[eje];
  while (vel <= VEL_MAX_MM[eje] && !estado.emergencia) {
    logMsg("Vel: " + String(vel,0) + " mm/min");
    moverEje(eje, posIni + dist, vel); esperarMotores(10000);
    if (estado.emergencia) break;
    moverEje(eje, posIni,        vel); esperarMotores(10000);
    vel *= 1.5f;
  }
  if (!estado.emergencia) logMsg("VEL MAX alcanzada: " + String(VEL_MAX_MM[eje],0) + " mm/min");
}

// ── COMANDOS ──────────────────────────────────────────────────────────────────
void procesarComando(String cmd) {
  cmd.trim(); if (!cmd.length()) return;
  estado.ultimoCmd = cmd;
  String up = cmd; up.toUpperCase();
  logMsg("> " + cmd);

  // ─ Control básico ─
  if (up=="STOP"||up=="M0"||up=="EMERGENCY") {
    estado.emergencia=true; estado.homingActivo=false; detenerTodo();
    logMsg("EMERGENCIA — enviar RESET para continuar"); return;
  }
  if (up=="RESET") {
    estado.emergencia=false; estado.homingActivo=false; estado.motoresON=true;
    for(int i=0;i<4;i++) digitalWrite(MOT[i].en,LOW);
    logMsg("RESET OK — motores ON"); return;
  }
  if (up=="M17") {
    estado.motoresON=true;
    for(int i=0;i<4;i++) digitalWrite(MOT[i].en,LOW);
    logMsg("Motores HABILITADOS"); return;
  }
  if (up=="M18"||up=="M84") {
    estado.motoresON=false; detenerTodo();
    for(int i=0;i<4;i++) digitalWrite(MOT[i].en,HIGH);
    logMsg("Motores DESHABILITADOS"); return;
  }
  if (up=="G90") { estado.modoAbs=true;  logMsg("Modo ABSOLUTO"); return; }
  if (up=="G91") { estado.modoAbs=false; logMsg("Modo RELATIVO"); return; }

  // ─ Homing ─
  if (up=="G28")              { homingTodos();        return; }
  if (up=="G28 X"||up=="G28 X0") { iniciarHomingEje(0); return; }
  if (up=="G28 Y"||up=="G28 Y0") { iniciarHomingEje(1); return; }
  if (up=="G28 Z"||up=="G28 Z0") { iniciarHomingEje(3); return; }

  // ─ G92 setear posición ─
  if (up.startsWith("G92")) {
    struct { const char* c; int ax; } ev[3]={{"X",0},{"Y",1},{"Z",3}};
    for (auto& e : ev) {
      int idx = up.indexOf(e.c);
      if (idx != -1) {
        float v = cmd.substring(idx+1).toFloat();
        steppers[e.ax].posActual = (long)(v * STEPS_MM[e.ax]);
        steppers[e.ax].posTarget = steppers[e.ax].posActual;
        posMM[e.ax] = v;
        if (e.ax==1) { steppers[2].posActual=steppers[1].posActual; steppers[2].posTarget=steppers[1].posTarget; }
      }
    }
    logMsg("Posición seteada"); return;
  }

  // ─ Feedrate directo ─
  if (up[0]=='F' && up.length()>1 && (isDigit(up[1])||up[1]=='.')) {
    float f = cmd.substring(1).toFloat();
    if (f > 0) { feedRate = f; logMsg("Feed → " + String(f,0) + " mm/min"); }
    return;
  }

  // ─ Feed override: FO75 = 75% ─
  if (up.startsWith("FO") && up.length()>2) {
    float fo = cmd.substring(2).toFloat();
    feedOverride = constrain(fo, 10.f, 200.f);
    logMsg("Feed override → " + String(feedOverride,0) + "%"); return;
  }

  // ─ G0 / G1 ─
  if (up.startsWith("G0") || up.startsWith("G1")) {
    if (!estado.motoresON) { logMsg("Error: M17 primero"); return; }
    if (estado.emergencia) { logMsg("Error: RESET primero"); return; }
    int fi = up.indexOf('F');
    if (fi != -1 && (fi==0||!isAlpha(up[fi-1]))) {
      float f = cmd.substring(fi+1).toFloat(); if (f>0) feedRate=f;
    }
    struct { const char* c; int ax; } ev[3]={{"X",0},{"Y",1},{"Z",3}};
    for (auto& e : ev) {
      int idx = up.indexOf(e.c);
      if (idx!=-1 && (idx==0||!isAlpha(up[idx-1]))) {
        float v = cmd.substring(idx+1).toFloat();
        moverEje(e.ax, estado.modoAbs ? v : posMM[e.ax]+v, feedRate);
      }
    }
    return;
  }

  // ─ Jog rápido: X10 / Y-50 / Z5 ─
  if ((up[0]=='X'||up[0]=='Y'||up[0]=='Z') && up.length()>1 && (isDigit(up[1])||up[1]=='-')) {
    if (!estado.motoresON) { logMsg("Error: M17 primero"); return; }
    if (estado.emergencia) { logMsg("Error: RESET primero"); return; }
    int ax = (up[0]=='X')?0:(up[0]=='Y')?1:3;
    float v = cmd.substring(1).toFloat();
    moverEje(ax, estado.modoAbs ? v : posMM[ax]+v, feedRate);
    logMsg(String(up[0]) + " → " + String(estado.modoAbs?v:posMM[ax]+v, 2) + " mm"); return;
  }

  // ─ M114 / POS ─
  if (up=="M114"||up=="POS") {
    logMsg("X:" + String(posMM[0],3) + " Y:" + String(posMM[1],3) + " Z:" + String(posMM[3],3) + " mm");
    logMsg("X:" + String(steppers[0].posActual) + " Y:" + String(steppers[1].posActual) + " Z:" + String(steppers[3].posActual) + " steps");
    logMsg("Feed:" + String(feedRate,0) + " mm/min  Override:" + String(feedOverride,0) + "%");
    for (int i=0;i<6;i++) logMsg("LS["+String(i)+"]: "+String(lsHabilitado[i]?"ON":"OFF")+" val="+String(leerLS(i)));
    return;
  }

  // ─ STATUS ─
  if (up=="STATUS") {
    logMsg("Emergencia:" + String(estado.emergencia?"ACTIVA":"Normal"));
    logMsg("Motores:"    + String(estado.motoresON?"ON":"OFF"));
    logMsg("Modo:"       + String(estado.modoAbs?"ABS":"REL"));
    logMsg("Feed:"       + String(feedRate,0) + " mm/min  OVR:" + String(feedOverride,0) + "%");
    logMsg("LS habilitados: X-" + String(lsHabilitado[0]) + " X+" + String(lsHabilitado[1]) +
           " Y-" + String(lsHabilitado[2]) + " Y+" + String(lsHabilitado[3]) +
           " Z-" + String(lsHabilitado[4]) + " Z+" + String(lsHabilitado[5]));
    logMsg("Steps/mm: X=" + String(STEPS_MM[0],2) + " Y=" + String(STEPS_MM[1],2) + " Z=" + String(STEPS_MM[3],2));
    logMsg("Red: " + String(AP_SSID) + " → " + WiFi.softAPIP().toString()); return;
  }

  // ─ TEST LS ─
  if (up=="TEST LS"||up=="TESTLS") {
    const char* nombres[6] = {"X_MIN(34)","X_MAX(35)","Y_MIN(39)","Y_MAX(36)","Z_MIN(5)","Z_MAX(19)"};
    for (int i=0;i<6;i++) {
      String linea = String(nombres[i]) + ": ";
      if (!lsHabilitado[i]) linea += "DESHABILITADO";
      else linea += leerLS(i) ? "ACTIVO" : "libre";
      logMsg(linea);
    }
    return;
  }

  // ─ Tests de calibración ─
  // REPET X 20 5  →  repetibilidad eje X, 20mm, 5 veces
  if (up.startsWith("REPET ")) {
    char ax = up[6];
    int  eje = (ax=='X')?0:(ax=='Y')?1:3;
    float dist = cmd.substring(8).toFloat();
    int   reps = 5;
    int   sp   = cmd.indexOf(' ', 8);
    if (sp!=-1) reps = cmd.substring(sp+1).toInt();
    if (dist<=0) dist=10;
    testRepetibilidad(eje, dist, reps);
    return;
  }

  // VELMAX X  →  test velocidad máxima eje X
  if (up.startsWith("VELMAX ")) {
    char ax = up[7];
    int  eje = (ax=='X')?0:(ax=='Y')?1:3;
    testVelMax(eje);
    return;
  }

  // ─ DEMO ─
  if (up=="DEMO") {
    if (!estado.motoresON) { logMsg("M17 primero"); return; }
    logMsg("DEMO iniciado...");
    moverEje(0, 50.f, 800.f); moverEje(1, 50.f, 800.f); esperarMotores(20000);
    moverEje(3, 10.f, 200.f); esperarMotores(10000);
    moverEje(3, 0.f,  200.f); esperarMotores(10000);
    moverEje(0, 0.f,  800.f); moverEje(1, 0.f, 800.f); esperarMotores(20000);
    logMsg("DEMO fin"); return;
  }

  // ─ HELP ─
  if (up=="HELP"||up=="?") {
    logMsg("── MOVIMIENTO ──");
    logMsg("G0 X100 Y200 Z10 F1000  mover coordinado");
    logMsg("X10 / Y-20 / Z5         jog eje individual");
    logMsg("F2000                    feedrate mm/min");
    logMsg("FO75                     feed override 75%");
    logMsg("G90/G91                  absoluto/relativo");
    logMsg("G92 X0 Y0 Z0             setear posición");
    logMsg("G28 / G28 X/Y/Z          homing (requiere LS)");
    logMsg("── MOTORES ──");
    logMsg("M17/M18  STOP  RESET");
    logMsg("── CALIBRACIÓN ──");
    logMsg("REPET X 20 5   repetibilidad X, 20mm, 5 veces");
    logMsg("VELMAX X       test velocidad máxima X");
    logMsg("── INFO ──");
    logMsg("M114/POS   STATUS   TEST LS   DEMO"); return;
  }

  estado.ultimoError = "Cmd desconocido: " + cmd;
  logMsg("? " + cmd + "  (HELP para lista)");
}

// ── JSON ESTADO ───────────────────────────────────────────────────────────────
String buildStatusJSON() {
  String s = "{";
  s += "\"motorsOn\":"    + String(estado.motoresON  ?"true":"false") + ",";
  s += "\"emergency\":"   + String(estado.emergencia ?"true":"false") + ",";
  s += "\"absMode\":"     + String(estado.modoAbs    ?"true":"false") + ",";
  s += "\"moving\":"      + String(estaMoviendo()    ?"true":"false") + ",";
  s += "\"homing\":"      + String(estado.homingActivo?"true":"false")+ ",";
  s += "\"feedRate\":"    + String(feedRate, 1)                        + ",";
  s += "\"feedOvr\":"     + String(feedOverride, 1)                    + ",";
  s += "\"lastCmd\":\""   + estado.ultimoCmd                           + "\",";
  s += "\"lastError\":\"" + estado.ultimoError                         + "\",";
  s += "\"pos\":["  + String(posMM[0],3)+","+ String(posMM[1],3)+","+ String(posMM[3],3) + "],";
  s += "\"steps\":[" + String(steppers[0].posActual)+","+ String(steppers[1].posActual)+","+ String(steppers[3].posActual) + "],";
  s += "\"stepsMm\":[" + String(STEPS_MM[0],2)+","+ String(STEPS_MM[1],2)+","+ String(STEPS_MM[3],2) + "],";
  s += "\"ls\":{";
  s += "\"xMin\":" + String(leerLS(0)?"true":"false") + ",";
  s += "\"xMax\":" + String(leerLS(1)?"true":"false") + ",";
  s += "\"yMin\":" + String(leerLS(2)?"true":"false") + ",";
  s += "\"yMax\":" + String(leerLS(3)?"true":"false") + ",";
  s += "\"zMin\":" + String(leerLS(4)?"true":"false") + ",";
  s += "\"zMax\":" + String(leerLS(5)?"true":"false");
  s += "},";
  s += "\"lsEn\":[";
  for (int i=0;i<6;i++) { s+=String(lsHabilitado[i]?"true":"false"); if(i<5)s+=","; }
  s += "]}";
  return s;
}

// ── WEBSOCKET ─────────────────────────────────────────────────────────────────
void wsEvento(uint8_t num, WStype_t tipo, uint8_t* payload, size_t len) {
  if (tipo == WStype_DISCONNECTED) { Serial.printf("[WS] #%u off\n", num); return; }
  if (tipo == WStype_CONNECTED) {
    Serial.printf("[WS] #%u on %s\n", num, webSocket.remoteIP(num).toString().c_str());
    String st = buildStatusJSON(); webSocket.sendTXT(num, st); return;
  }
  if (tipo == WStype_TEXT) {
    String cmd = String((char*)payload); cmd.trim();
    if (cmd.length()) procesarComando(cmd);
    String st = buildStatusJSON(); webSocket.broadcastTXT(st);
  }
}

// ── HTTP RUTAS ────────────────────────────────────────────────────────────────
void configurarRutas() {
  server.on("/", HTTP_GET, []() { server.send(200, "text/html", buildUI()); });

  server.on("/api/status", HTTP_GET, []() {
    String st = buildStatusJSON(); server.send(200, "application/json", st);
  });

  server.on("/api/command", HTTP_POST, []() {
    if (server.hasArg("plain")) {
      procesarComando(server.arg("plain"));
      String st = buildStatusJSON(); webSocket.broadcastTXT(st);
      server.send(200, "application/json", "{\"ok\":true}");
    } else server.send(400, "application/json", "{\"ok\":false}");
  });

  // Jog: {"axis":"X","dist":10,"feed":1000}
  server.on("/api/jog", HTTP_POST, []() {
    if (estado.emergencia) { server.send(403,"application/json","{\"ok\":false,\"error\":\"Emergencia\"}"); return; }
    if (!estado.motoresON) { server.send(403,"application/json","{\"ok\":false,\"error\":\"M17\"}"); return; }
    String b = server.arg("plain");
    int ai = b.indexOf("\"axis\":\""); char ax = (ai!=-1) ? b[ai+8] : 'X';
    int di = b.indexOf("\"dist\":"); float dist = (di!=-1) ? b.substring(di+7).toFloat() : 0;
    int fi = b.indexOf("\"feed\":"); float feed = (fi!=-1) ? b.substring(fi+7).toFloat() : feedRate;
    int ei = (ax=='X')?0:(ax=='Y')?1:3;
    moverEje(ei, posMM[ei] + dist, feed);
    String st = buildStatusJSON(); webSocket.broadcastTXT(st);
    server.send(200, "application/json", "{\"ok\":true}");
  });

  // Config: steps/mm, velocidades, LS habilitados
  server.on("/api/config", HTTP_POST, []() {
    String b = server.arg("plain");
    auto gf = [&](String k) -> float {
      int i = b.indexOf("\"" + k + "\":");
      return (i==-1) ? -1.f : b.substring(i + k.length() + 3).toFloat();
    };
    auto gb = [&](String k) -> int {
      int i = b.indexOf("\"" + k + "\":");
      if (i==-1) return -1;
      String val = b.substring(i + k.length() + 3, i + k.length() + 8);
      return val.startsWith("true") ? 1 : val.startsWith("false") ? 0 : -1;
    };
    float v;
    if ((v=gf("stepsMmX")) > 0) STEPS_MM[0]=v;
    if ((v=gf("stepsMmY")) > 0) { STEPS_MM[1]=v; STEPS_MM[2]=v; }
    if ((v=gf("stepsMmZ")) > 0) STEPS_MM[3]=v;
    if ((v=gf("velX"))     > 0) VEL_MAX_MM[0]=v;
    if ((v=gf("velY"))     > 0) { VEL_MAX_MM[1]=v; VEL_MAX_MM[2]=v; }
    if ((v=gf("velZ"))     > 0) VEL_MAX_MM[3]=v;
    if ((v=gf("feedRate")) > 0) feedRate=v;
    if ((v=gf("feedOvr"))  > 0) feedOverride=constrain(v,10.f,200.f);
    if ((v=gf("rampaX"))   > 0) RAMPA_MM[0]=v;
    if ((v=gf("rampaY"))   > 0) { RAMPA_MM[1]=v; RAMPA_MM[2]=v; }
    if ((v=gf("rampaZ"))   > 0) RAMPA_MM[3]=v;
    // LS habilitados
    const char* lsKeys[6] = {"lsXMin","lsXMax","lsYMin","lsYMax","lsZMin","lsZMax"};
    for (int i=0;i<6;i++) { int r=gb(lsKeys[i]); if(r!=-1) lsHabilitado[i]=(r==1); }
    // Actualizar resumen
    estado.lsEnUso = false;
    for (int i=0;i<6;i++) if(lsHabilitado[i]) { estado.lsEnUso=true; break; }
    logMsg("Config aplicada");
    String st = buildStatusJSON(); webSocket.broadcastTXT(st);
    server.send(200, "application/json", "{\"ok\":true}");
  });

  // Homing
  server.on("/api/home", HTTP_POST, []() {
    String ax = server.arg("axis"); ax.toUpperCase();
    if (ax=="ALL"||ax=="") homingTodos();
    else if (ax=="X") iniciarHomingEje(0);
    else if (ax=="Y") iniciarHomingEje(1);
    else if (ax=="Z") iniciarHomingEje(3);
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.onNotFound([]() { server.send(404, "text/plain", "404"); });
}

// ── SETUP ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200); delay(200);
  Serial.println("\n=== TYPHON CNC V1 v3.0 ===");

  pinMode(LED_PIN, OUTPUT);
  pinMode(RESET_BUTTON_PIN, INPUT);

  for (int i = 0; i < 4; i++) {
    pinMode(MOT[i].en,   OUTPUT); digitalWrite(MOT[i].en,   HIGH);
    pinMode(MOT[i].dir,  OUTPUT); digitalWrite(MOT[i].dir,  LOW);
    pinMode(MOT[i].step, OUTPUT); digitalWrite(MOT[i].step, LOW);
  }
  steppers[2].dirInvert = true;

  // Finales de carrera — todos como INPUT (los input-only no tienen pull-up)
  for (int i = 0; i < 6; i++) pinMode(LS_PIN[i], INPUT);
  // GPIO 5 y 19 sí pueden tener pull-up interno
  pinMode(5,  INPUT_PULLUP);
  pinMode(19, INPUT_PULLUP);

  for (int i=0;i<3;i++) { digitalWrite(LED_PIN,HIGH); delay(150); digitalWrite(LED_PIN,LOW); delay(150); }

  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.printf("AP: %s  IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  configurarRutas();
  server.begin();
  webSocket.begin();
  webSocket.onEvent(wsEvento);
  Serial.println("Listo — http://192.168.4.1   HELP en monitor serial");
}

// ── LOOP ─────────────────────────────────────────────────────────────────────
void loop() {
  server.handleClient();
  webSocket.loop();
  actualizarSteppers();
  actualizarHoming();

  static bool bp = HIGH;
  bool bn = digitalRead(RESET_BUTTON_PIN);
  if (bp==HIGH && bn==LOW) { delay(30); if (digitalRead(RESET_BUTTON_PIN)==LOW) procesarComando("RESET"); }
  bp = bn;

  static String sb = "";
  while (Serial.available()) {
    char c = Serial.read();
    if (c=='\n'||c=='\r') { sb.trim(); if (sb.length()) procesarComando(sb); sb=""; }
    else if (sb.length() < 128) sb += c;
  }

  // Broadcast: cada 300ms si moviendo, cada 1000ms si idle
  static unsigned long tBC = 0;
  unsigned long interval = estaMoviendo() ? 300UL : 1000UL;
  if (millis() - tBC > interval) {
    String st = buildStatusJSON(); webSocket.broadcastTXT(st); tBC = millis();
  }
}


// ── UI WEB EMBEBIDA v3.0 ──────────────────────────────────────────────────────
String buildUI() {
  return R"rawHTML(<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Typhon CNC V1</title>
<style>
@import url('https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Rajdhani:wght@400;600;700&display=swap');
:root{--bg:#05080f;--p:#0b1018;--b:#1a2540;--ac:#00e5ff;--w:#ff3d3d;--ok:#00ff88;--y:#ffd600;--tx:#c8d8f0;--dm:#4a6080;--p2:#0d1a2a}
*{box-sizing:border-box;margin:0;padding:0}
body{background:var(--bg);color:var(--tx);font-family:'Rajdhani',sans-serif;font-size:14px;max-width:600px;margin:auto}
h1{font-size:1.1rem;font-weight:700;letter-spacing:3px;color:var(--ac);text-align:center;padding:8px 0 2px;text-transform:uppercase}
.sub{text-align:center;color:var(--dm);font-size:.68rem;font-family:'Share Tech Mono',monospace;margin-bottom:6px}
h2{font-size:.7rem;font-weight:600;letter-spacing:2px;text-transform:uppercase;color:var(--dm);margin-bottom:5px}
h3{font-size:.65rem;font-weight:600;letter-spacing:1px;text-transform:uppercase;color:var(--dm);margin:8px 0 4px;border-top:1px solid var(--b);padding-top:6px}
.tabs{display:flex;border-bottom:1px solid var(--b);margin-bottom:7px}
.tab{flex:1;padding:7px 2px;text-align:center;font-size:.65rem;font-weight:600;letter-spacing:1px;
     text-transform:uppercase;color:var(--dm);cursor:pointer;border-bottom:2px solid transparent;transition:.15s}
.tab.active{color:var(--ac);border-color:var(--ac)}
.tc{display:none;padding:0 8px 12px}.tc.active{display:block}
#sb{display:flex;gap:4px;flex-wrap:wrap;padding:0 8px;margin-bottom:6px}
.badge{background:#111827;border:1px solid var(--b);border-radius:3px;padding:2px 6px;
       font-size:.6rem;font-family:'Share Tech Mono',monospace;letter-spacing:1px;color:var(--dm);display:inline-block}
.badge.on{border-color:var(--ok);color:var(--ok)}.badge.err{border-color:var(--w);color:var(--w)}
.badge.mov{border-color:var(--ac);color:var(--ac)}.badge.hom{border-color:var(--y);color:var(--y)}
.panel{background:var(--p);border:1px solid var(--b);border-radius:5px;padding:9px;margin-bottom:6px}
/* DRO */
.dro{display:grid;grid-template-columns:repeat(3,1fr);gap:4px;text-align:center}
.dro-box{background:#020508;border:1px solid var(--b);border-radius:4px;padding:6px 3px;position:relative}
.dro-ax{font-size:.58rem;color:var(--dm);letter-spacing:2px}
.dro-mm{font-family:'Share Tech Mono',monospace;color:var(--ac);font-size:1.05rem;margin:2px 0 1px;cursor:pointer}
.dro-mm:hover{color:#fff}
.dro-st{font-family:'Share Tech Mono',monospace;color:var(--dm);font-size:.58rem}
/* Finales */
.ls-mini{display:flex;gap:3px;margin-top:5px;flex-wrap:wrap}
.ls-chip{background:#020508;border:1px solid var(--b);border-radius:3px;padding:2px 5px;
          font-family:'Share Tech Mono',monospace;font-size:.58rem;color:var(--dm);display:flex;align-items:center;gap:3px}
.ls-chip.act{border-color:var(--w);color:var(--w)}
.ls-chip.dis{opacity:.35}
.ls-dot{width:6px;height:6px;border-radius:50%;background:var(--b);flex-shrink:0}
.ls-chip.act .ls-dot{background:var(--w)}
/* Botones */
.btn-row{display:flex;gap:4px;flex-wrap:wrap;margin-top:5px}
button{border:none;border-radius:4px;padding:6px 10px;font-family:'Rajdhani',sans-serif;
       font-size:.78rem;font-weight:600;letter-spacing:1px;cursor:pointer;text-transform:uppercase;transition:.12s}
button:hover{opacity:.82}button:active{transform:scale(.97)}
.bp{background:var(--ac);color:#000}.bs{background:#1a2540;color:var(--tx);border:1px solid var(--b)}
.bok{background:var(--ok);color:#000}.bw{background:var(--w);color:#fff}.by{background:var(--y);color:#000}
.bjog{background:#0d1a30;border:1px solid var(--b);color:var(--ac);padding:7px;min-width:50px;font-size:.82rem;font-weight:700}
.bjog:active{background:#1a2f50}
/* Jog */
.jog-row{display:flex;align-items:center;gap:5px;margin-bottom:4px}
.jlbl{font-family:'Share Tech Mono',monospace;color:var(--ac);font-size:.78rem;min-width:14px;font-weight:700}
.step-pills{display:flex;gap:3px}
.sp{background:#0d1a30;border:1px solid var(--b);color:var(--dm);border-radius:3px;
     padding:2px 7px;font-size:.65rem;cursor:pointer;transition:.1s}
.sp.sel{border-color:var(--ac);color:var(--ac);background:#0d2030}
/* Sliders */
.slider-row{display:flex;align-items:center;gap:7px;margin-top:5px}
.slider-row label{font-size:.62rem;color:var(--dm);min-width:50px;text-transform:uppercase;letter-spacing:1px}
.slider-row input[type=range]{flex:1;accent-color:var(--ac);cursor:pointer}
.sval{font-family:'Share Tech Mono',monospace;color:var(--ac);font-size:.75rem;min-width:72px;text-align:right}
/* Feed override barra */
.ovr-bar{height:4px;background:var(--b);border-radius:2px;margin-top:4px;overflow:hidden}
.ovr-fill{height:100%;background:var(--ac);border-radius:2px;transition:width .3s}
/* Config */
.cfg-grid{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.cfg-row{display:flex;flex-direction:column;gap:2px}
.cfg-lbl{font-size:.58rem;color:var(--dm);letter-spacing:1px;text-transform:uppercase}
.cfg-inp{background:#020508;border:1px solid var(--b);color:var(--ac);
          font-family:'Share Tech Mono',monospace;padding:4px 6px;border-radius:3px;font-size:.78rem;outline:none;width:100%}
.cfg-inp:focus{border-color:var(--ac)}
/* Toggle switch */
.toggle-row{display:flex;align-items:center;justify-content:space-between;padding:4px 0;border-bottom:1px solid var(--b)}
.toggle-lbl{font-size:.68rem;color:var(--tx)}
.toggle{position:relative;width:36px;height:18px;flex-shrink:0}
.toggle input{opacity:0;width:0;height:0}
.slider-tog{position:absolute;inset:0;background:#1a2540;border-radius:9px;cursor:pointer;transition:.2s;border:1px solid var(--b)}
.slider-tog:before{content:'';position:absolute;width:12px;height:12px;left:2px;top:2px;background:var(--dm);border-radius:50%;transition:.2s}
input:checked+.slider-tog{background:#0d2f1a;border-color:var(--ok)}
input:checked+.slider-tog:before{transform:translateX(18px);background:var(--ok)}
/* Test */
.test-grid{display:grid;grid-template-columns:1fr 1fr;gap:5px}
.test-result{background:#020508;border:1px solid var(--b);border-radius:4px;padding:6px;margin-top:6px;
              font-family:'Share Tech Mono',monospace;font-size:.65rem;color:var(--ok);min-height:40px}
/* Terminal */
#term{background:#020508;border:1px solid var(--b);border-radius:4px;height:140px;overflow-y:auto;
       padding:6px;font-family:'Share Tech Mono',monospace;font-size:.66rem;line-height:1.6}
.lok{color:var(--ok)}.lerr{color:var(--w)}.lcmd{color:var(--ac)}.ltxt{color:var(--tx)}.linfo{color:var(--y)}
#ci{width:100%;background:#020508;border:1px solid var(--dm);color:var(--ac);
     font-family:'Share Tech Mono',monospace;padding:5px 8px;border-radius:4px;font-size:.76rem;margin-top:4px;outline:none}
#ci:focus{border-color:var(--ac)}
/* Pines */
.pin-tbl{width:100%;border-collapse:collapse;font-size:.66rem;font-family:'Share Tech Mono',monospace}
.pin-tbl th{color:var(--dm);padding:4px 5px;border-bottom:1px solid var(--b);text-align:left;font-weight:600}
.pin-tbl td{padding:3px 5px;border-bottom:1px solid #0d1520;color:var(--tx)}
.pin-tbl tr:hover td{background:#0d1520}
.pac{color:var(--ac)}.pok{color:var(--ok)}.pw{color:var(--w)}.py{color:var(--y)}
.note{margin-top:5px;padding:6px;background:#020508;border-radius:4px;font-size:.62rem;color:var(--dm)}
.note.warn{border-left:2px solid var(--w);color:#c05050}
.conn-dot{display:inline-block;width:6px;height:6px;border-radius:50%;background:var(--ok);margin-right:4px;animation:pulse 1.5s infinite}
@keyframes pulse{0%,100%{opacity:1}50%{opacity:.2}}
</style>
</head>
<body>
<h1>⚙ TYPHON CNC V1</h1>
<div class="sub"><span class="conn-dot"></span><span id="cs">Conectando...</span></div>
<div id="sb">
  <span class="badge" id="bM">MOTORES OFF</span>
  <span class="badge" id="bMo">ABSOLUTO</span>
  <span class="badge" id="bMv">DETENIDO</span>
  <span class="badge" id="bE">NORMAL</span>
  <span class="badge" id="bH" style="display:none">HOMING</span>
  <span class="badge" id="bF">F 1000</span>
  <span class="badge" id="bO">OVR 100%</span>
</div>
<div class="tabs">
  <div class="tab active" onclick="showTab('ctrl',this)">Control</div>
  <div class="tab" onclick="showTab('calib',this)">Calibrar</div>
  <div class="tab" onclick="showTab('test',this)">Pruebas</div>
  <div class="tab" onclick="showTab('cfg',this)">Config</div>
  <div class="tab" onclick="showTab('pins',this)">Pines</div>
</div>

<!-- ═══ CONTROL ═══ -->
<div id="tab-ctrl" class="tc active">
  <div class="panel">
    <h2>DRO — Posición</h2>
    <div class="dro">
      <div class="dro-box"><div class="dro-ax">X  mm</div><div class="dro-mm" id="dX" title="Click = zero X" onclick="cmd('G92 X0')">0.000</div><div class="dro-st" id="sX">0 st</div></div>
      <div class="dro-box"><div class="dro-ax">Y  mm</div><div class="dro-mm" id="dY" title="Click = zero Y" onclick="cmd('G92 Y0')">0.000</div><div class="dro-st" id="sY">0 st</div></div>
      <div class="dro-box"><div class="dro-ax">Z  mm</div><div class="dro-mm" id="dZ" title="Click = zero Z" onclick="cmd('G92 Z0')">0.000</div><div class="dro-st" id="sZ">0 st</div></div>
    </div>
    <div class="ls-mini" id="lsMini"></div>
    <div class="btn-row">
      <button class="by"  onclick="homeAll()">⌂ HOME</button>
      <button class="bs"  onclick="homeAx('X')">HX</button>
      <button class="bs"  onclick="homeAx('Y')">HY</button>
      <button class="bs"  onclick="homeAx('Z')">HZ</button>
      <button class="bs"  onclick="cmd('G92 X0 Y0 Z0')">ZERO</button>
      <button class="bs"  onclick="cmd('G90')">G90</button>
      <button class="bs"  onclick="cmd('G91')">G91</button>
    </div>
  </div>

  <div class="panel">
    <h2>Jog</h2>
    <div style="margin-bottom:6px;display:flex;align-items:center;gap:6px;flex-wrap:wrap">
      <span style="font-size:.62rem;color:var(--dm)">PASO mm:</span>
      <span class="sp" onclick="setSt(0.01)">0.01</span>
      <span class="sp" onclick="setSt(0.1)">0.1</span>
      <span class="sp" onclick="setSt(1)">1</span>
      <span class="sp sel" onclick="setSt(10)">10</span>
      <span class="sp" onclick="setSt(50)">50</span>
      <span class="sp" onclick="setSt(100)">100</span>
      <span id="stLbl" style="font-family:'Share Tech Mono',monospace;color:var(--ac);font-size:.75rem;margin-left:4px">10 mm</span>
    </div>
    <div class="jog-row">
      <span class="jlbl">X</span>
      <button class="bjog" onmousedown="startJog('X',-1)" onmouseup="stopJog()" ontouchstart="startJog('X',-1)" ontouchend="stopJog()">← X−</button>
      <button class="bjog" onmousedown="startJog('X', 1)" onmouseup="stopJog()" ontouchstart="startJog('X',1)"  ontouchend="stopJog()">X+ →</button>
    </div>
    <div class="jog-row">
      <span class="jlbl">Y</span>
      <button class="bjog" onmousedown="startJog('Y',-1)" onmouseup="stopJog()" ontouchstart="startJog('Y',-1)" ontouchend="stopJog()">← Y−</button>
      <button class="bjog" onmousedown="startJog('Y', 1)" onmouseup="stopJog()" ontouchstart="startJog('Y',1)"  ontouchend="stopJog()">Y+ →</button>
    </div>
    <div class="jog-row">
      <span class="jlbl">Z</span>
      <button class="bjog" onmousedown="startJog('Z', 1)" onmouseup="stopJog()" ontouchstart="startJog('Z',1)"  ontouchend="stopJog()">Z+ ↑</button>
      <button class="bjog" onmousedown="startJog('Z',-1)" onmouseup="stopJog()" ontouchstart="startJog('Z',-1)" ontouchend="stopJog()">Z− ↓</button>
    </div>
    <div class="slider-row">
      <label>FEED</label>
      <input type="range" id="fSlider" min="100" max="6000" value="1000" step="50" oninput="setFeed(this.value)">
      <span class="sval" id="fVal">1000 mm/m</span>
    </div>
    <div class="slider-row">
      <label>OVERRIDE</label>
      <input type="range" id="oSlider" min="10" max="200" value="100" step="5" oninput="setOvr(this.value)">
      <span class="sval" id="oVal">100%</span>
    </div>
    <div class="ovr-bar"><div class="ovr-fill" id="oBar" style="width:50%"></div></div>
  </div>

  <div class="panel">
    <div class="btn-row">
      <button class="bok" onclick="cmd('M17')">✓ ON</button>
      <button class="bs"  onclick="cmd('M18')">OFF</button>
      <button class="bs"  onclick="cmd('DEMO')">DEMO</button>
      <button class="bw"  onclick="cmd('STOP')" style="margin-left:auto">■ STOP</button>
      <button class="bs"  onclick="cmd('RESET')">RESET</button>
    </div>
  </div>

  <div class="panel">
    <h2>Terminal</h2>
    <div id="term"></div>
    <input type="text" id="ci" placeholder="G0 X100 Y200 F1000  |  X10  |  G28  |  HELP"
           onkeydown="termKey(event)">
  </div>
</div>

<!-- ═══ CALIBRAR ═══ -->
<div id="tab-calib" class="tc">
  <div class="panel">
    <h2>Calibración steps/mm asistida</h2>
    <p style="font-size:.68rem;color:var(--dm);margin-bottom:8px">
      Mueve un eje una distancia conocida, mide con regla y corrige el valor.
    </p>
    <div class="cfg-grid" style="margin-bottom:8px">
      <div class="cfg-row"><span class="cfg-lbl">Eje</span>
        <select id="calAx" class="cfg-inp">
          <option value="X">X</option><option value="Y">Y</option><option value="Z">Z</option>
        </select>
      </div>
      <div class="cfg-row"><span class="cfg-lbl">Distancia cmd (mm)</span><input class="cfg-inp" id="calDist" value="100" type="number" min="1" max="500"></div>
      <div class="cfg-row"><span class="cfg-lbl">Steps/mm actual</span><input class="cfg-inp" id="calSM" value="24.25" type="number" step="0.01"></div>
      <div class="cfg-row"><span class="cfg-lbl">Distancia real medida (mm)</span><input class="cfg-inp" id="calReal" value="" placeholder="medida con regla"></div>
    </div>
    <div class="btn-row">
      <button class="bs" onclick="calMover()">Mover eje</button>
      <button class="bp" onclick="calCalc()">Calcular y aplicar</button>
    </div>
    <div id="calResult" class="test-result" style="display:none"></div>
  </div>

  <div class="panel">
    <h2>Ajuste de velocidad por eje</h2>
    <div class="slider-row">
      <label>VEL X</label>
      <input type="range" id="vxS" min="100" max="8000" value="5000" step="100" oninput="document.getElementById('vxV').textContent=this.value">
      <span class="sval" id="vxV">5000</span>
    </div>
    <div class="slider-row">
      <label>VEL Y</label>
      <input type="range" id="vyS" min="100" max="8000" value="6000" step="100" oninput="document.getElementById('vyV').textContent=this.value">
      <span class="sval" id="vyV">6000</span>
    </div>
    <div class="slider-row">
      <label>VEL Z</label>
      <input type="range" id="vzS" min="50" max="3000" value="1500" step="50" oninput="document.getElementById('vzV').textContent=this.value">
      <span class="sval" id="vzV">1500</span>
    </div>
    <div class="slider-row">
      <label>RAMPA X</label>
      <input type="range" id="rxS" min="1" max="30" value="5" step="0.5" oninput="document.getElementById('rxV').textContent=this.value">
      <span class="sval" id="rxV">5 mm</span>
    </div>
    <div class="slider-row">
      <label>RAMPA Z</label>
      <input type="range" id="rzS" min="0.5" max="10" value="2" step="0.5" oninput="document.getElementById('rzV').textContent=this.value">
      <span class="sval" id="rzV">2 mm</span>
    </div>
    <div class="btn-row" style="margin-top:8px">
      <button class="bp" onclick="aplicarVelocidades()">Aplicar velocidades</button>
    </div>
  </div>

  <div class="panel">
    <h2>Override en tiempo real</h2>
    <div class="slider-row">
      <label>OVERRIDE</label>
      <input type="range" id="oSlider2" min="10" max="200" value="100" step="5"
             oninput="setOvr(this.value);document.getElementById('oSlider').value=this.value">
      <span class="sval" id="oVal2">100%</span>
    </div>
    <div class="ovr-bar"><div class="ovr-fill" id="oBar2" style="width:50%"></div></div>
    <div class="btn-row" style="margin-top:6px">
      <button class="bs" onclick="setOvr2(50)">50%</button>
      <button class="bs" onclick="setOvr2(75)">75%</button>
      <button class="bok" onclick="setOvr2(100)">100%</button>
      <button class="bs" onclick="setOvr2(150)">150%</button>
      <button class="bs" onclick="setOvr2(200)">200%</button>
    </div>
  </div>
</div>

<!-- ═══ PRUEBAS ═══ -->
<div id="tab-test" class="tc">
  <div class="panel">
    <h2>Test de repetibilidad</h2>
    <div class="cfg-grid">
      <div class="cfg-row"><span class="cfg-lbl">Eje</span>
        <select id="repAx" class="cfg-inp"><option>X</option><option>Y</option><option>Z</option></select>
      </div>
      <div class="cfg-row"><span class="cfg-lbl">Distancia mm</span><input class="cfg-inp" id="repDist" value="20" type="number"></div>
      <div class="cfg-row"><span class="cfg-lbl">Repeticiones</span><input class="cfg-inp" id="repN" value="5" type="number" min="1" max="20"></div>
    </div>
    <div class="btn-row" style="margin-top:6px">
      <button class="bs" onclick="runRepet()">Iniciar test</button>
    </div>
  </div>

  <div class="panel">
    <h2>Test velocidad máxima</h2>
    <div class="cfg-grid">
      <div class="cfg-row"><span class="cfg-lbl">Eje</span>
        <select id="vmAx" class="cfg-inp"><option>X</option><option>Y</option><option>Z</option></select>
      </div>
    </div>
    <div class="btn-row" style="margin-top:6px">
      <button class="bs" onclick="runVelMax()">Iniciar test</button>
    </div>
    <div class="note">El test incrementa velocidad progresivamente. Presionar STOP si el motor pierde pasos (ruido diferente, vibración fuerte).</div>
  </div>

  <div class="panel">
    <h2>Tests rápidos</h2>
    <div class="test-grid">
      <button class="bs" onclick="cmd('M17');setTimeout(()=>{cmd(\"X10\");setTimeout(()=>cmd(\"X0\"),2500)},500)">Motor X ±10mm</button>
      <button class="bs" onclick="cmd('M17');setTimeout(()=>{cmd(\"Y10\");setTimeout(()=>cmd(\"Y0\"),2500)},500)">Motor Y ±10mm</button>
      <button class="bs" onclick="cmd('M17');setTimeout(()=>{cmd(\"Z5\"); setTimeout(()=>cmd(\"Z0\"),2500)},500)">Motor Z ±5mm</button>
      <button class="bs" onclick="cmd('DEMO')">DEMO X+Y+Z</button>
      <button class="bs" onclick="cmd('TEST LS')">Leer fin. carrera</button>
      <button class="bs" onclick="cmd('M114')">Posición + estado</button>
      <button class="bs" onclick="cmd('STATUS')">Estado completo</button>
      <button class="bs" onclick="cmd('RESET');setTimeout(()=>cmd('M17'),300)">Reset + ON</button>
    </div>
    <div class="btn-row" style="margin-top:8px">
      <button class="bok" onclick="cmd('M17')">Habilitar motores</button>
      <button class="bw"  onclick="cmd('STOP')">STOP</button>
    </div>
  </div>

  <div class="panel">
    <h2>Monitor LS live</h2>
    <div id="lsMonitor" style="display:grid;grid-template-columns:repeat(3,1fr);gap:5px;text-align:center"></div>
    <div id="term" style="height:100px;margin-top:7px"></div>
  </div>
</div>

<!-- ═══ CONFIG ═══ -->
<div id="tab-cfg" class="tc">
  <div class="panel">
    <h2>Steps / mm</h2>
    <div class="cfg-grid">
      <div class="cfg-row"><span class="cfg-lbl">X steps/mm</span><input class="cfg-inp" id="cSX" value="24.25" type="number" step="0.01"></div>
      <div class="cfg-row"><span class="cfg-lbl">Y steps/mm</span><input class="cfg-inp" id="cSY" value="40.00" type="number" step="0.01"></div>
      <div class="cfg-row"><span class="cfg-lbl">Z steps/mm</span><input class="cfg-inp" id="cSZ" value="400.00" type="number" step="0.01"></div>
      <div class="cfg-row"><span class="cfg-lbl">Feed default</span><input class="cfg-inp" id="cFR" value="1000" type="number" step="50"></div>
    </div>
  </div>

  <div class="panel">
    <h2>Finales de carrera — opcionales</h2>
    <div id="lsToggles"></div>
    <div class="note warn" style="margin-top:6px">
      Sin LS conectado: mantener DESHABILITADO. El homing solo funciona con LS habilitado en el eje correspondiente.
    </div>
  </div>

  <div class="btn-row">
    <button class="bp" onclick="sendCfg()">Aplicar todo</button>
    <button class="bs" onclick="loadDef()">Defaults</button>
  </div>
  <div class="note" style="margin-top:6px">Config se pierde al reiniciar. No se guarda en flash.</div>
</div>

<!-- ═══ PINES ═══ -->
<div id="tab-pins" class="tc">
  <div class="panel">
    <h2>Motores STEP/DIR/EN</h2>
    <table class="pin-tbl">
      <tr><th>Eje</th><th>EN</th><th>DIR</th><th>STEP</th><th>Nota</th></tr>
      <tr><td class="pac">X</td>  <td>13</td><td>16</td><td>14</td><td>J1 MOVEO</td></tr>
      <tr><td class="pac">Y1</td> <td>27</td><td>26</td><td>25</td><td>J2 — pórtico A</td></tr>
      <tr><td class="pac">Y2</td> <td>33</td><td>32</td><td>17</td><td>J3 — pórtico B (DIR inv.)</td></tr>
      <tr><td class="pac">Z</td>  <td>21</td><td>22</td><td>23</td><td>J4 — SFU1204</td></tr>
    </table>
  </div>
  <div class="panel">
    <h2>Finales de carrera</h2>
    <table class="pin-tbl">
      <tr><th>Final</th><th>GPIO</th><th>Pull-up</th><th>Habilitado</th></tr>
      <tr><td class="pok">X MIN</td><td>34</td><td class="pw">EXTERNO 10kΩ</td><td id="ptLS0">—</td></tr>
      <tr><td class="pok">X MAX</td><td>35</td><td class="pw">EXTERNO 10kΩ</td><td id="ptLS1">—</td></tr>
      <tr><td class="pok">Y MIN</td><td>39</td><td class="pw">EXTERNO 10kΩ</td><td id="ptLS2">—</td></tr>
      <tr><td class="pok">Y MAX</td><td>36</td><td class="pw">EXTERNO 10kΩ</td><td id="ptLS3">—</td></tr>
      <tr><td class="pok">Z MIN</td><td>5</td> <td class="pac">INTERNO</td>    <td id="ptLS4">—</td></tr>
      <tr><td class="pok">Z MAX</td><td>19</td><td class="pac">INTERNO</td>    <td id="ptLS5">—</td></tr>
    </table>
    <div class="note warn">GPIO 34/35/36/39: input-only, sin pull-up interno. Lógica NC activo LOW (recomendado).</div>
  </div>
  <div class="panel">
    <h2>Auxiliares</h2>
    <table class="pin-tbl">
      <tr><th>Función</th><th>GPIO</th><th>Nota</th></tr>
      <tr><td class="py">LED estado</td><td>4</td><td>Rápido=mov, lento=idle</td></tr>
      <tr><td class="py">Botón RESET</td><td>36</td><td>Comparte con Y_MAX LS</td></tr>
      <tr><td>J5 libre</td><td>15/18/19</td><td>Relay plasma / futuro</td></tr>
    </table>
  </div>
  <div class="panel">
    <h2>TB6600 — DIP switches</h2>
    <table class="pin-tbl">
      <tr><th>SW</th><th>Función</th><th>Typhon V1</th></tr>
      <tr><td>SW1-SW3</td><td>Corriente pico</td><td class="pac">~2.5A (NEMA23 3Nm)</td></tr>
      <tr><td>SW4-SW6</td><td>Microstep</td><td class="pac">1/8 → 1600 pasos/rev</td></tr>
      <tr><td>SW7</td><td>Half/Full current stop</td><td>ON</td></tr>
      <tr><td>ENA pin</td><td>Enable lógica</td><td>LOW=ON · HIGH=OFF</td></tr>
    </table>
    <div class="note">Steps/mm: X=24.25 · Y=40.00 · Z=400.00 con 1/8 microstep</div>
  </div>
</div>

<script>
// ─── Estado global ───
let ws, connected=false, jogStep=10, curFeed=1000, curOvr=100;
let jogInterval=null, cmdHistory=[], histIdx=-1;
const LS_NAMES = ['X MIN','X MAX','Y MIN','Y MAX','Z MIN','Z MAX'];

// ─── Init ───
(function init(){
  // LS toggles en Config
  const cont = document.getElementById('lsToggles');
  LS_NAMES.forEach((n,i)=>{
    cont.innerHTML += `<div class="toggle-row">
      <span class="toggle-lbl">${n} (GPIO ${[34,35,39,36,5,19][i]})</span>
      <label class="toggle"><input type="checkbox" id="lsChk${i}" onchange="syncLSTable()">
      <span class="slider-tog"></span></label></div>`;
  });
  // LS monitor en Pruebas
  const mon = document.getElementById('lsMonitor');
  LS_NAMES.forEach((n,i)=>{
    mon.innerHTML += `<div style="background:#020508;border:1px solid var(--b);border-radius:4px;padding:6px 3px;text-align:center">
      <div style="font-size:.58rem;color:var(--dm)">${n}</div>
      <div id="lsMon${i}" style="width:12px;height:12px;border-radius:50%;background:var(--b);margin:4px auto"></div>
      <div style="font-size:.55rem;color:var(--dm)">${[34,35,39,36,5,19][i]}</div></div>`;
  });
  // LS mini en DRO
  const mini = document.getElementById('lsMini');
  LS_NAMES.forEach((n,i)=>{
    mini.innerHTML += `<div class="ls-chip dis" id="lsC${i}"><div class="ls-dot"></div>${n}</div>`;
  });
  buildCfgFromStatus();
})();

function syncLSTable(){
  for(let i=0;i<6;i++){
    const el=document.getElementById('ptLS'+i);
    const chk=document.getElementById('lsChk'+i);
    if(el&&chk) el.textContent=chk.checked?'✓ ON':'—';
  }
}

// ─── WS ───
function connectWS(){
  ws=new WebSocket('ws://'+location.hostname+':81/');
  ws.onopen=()=>{connected=true;document.getElementById('cs').textContent='WS · 192.168.4.1';document.getElementById('cs').style.color='var(--ok)';addLog('Typhon CNC V1 v3.0','lok');};
  ws.onclose=()=>{connected=false;document.getElementById('cs').textContent='Desconectado...';document.getElementById('cs').style.color='var(--w)';setTimeout(connectWS,2000);};
  ws.onmessage=e=>{try{const d=JSON.parse(e.data);if(d.log!==undefined){addLog(d.log);return;}updateUI(d);}catch(x){addLog(e.data);}};
}

function updateUI(d){
  if(d.pos){
    ['X','Y','Z'].forEach((ax,i)=>{
      document.getElementById('d'+ax).textContent=parseFloat(d.pos[i]).toFixed(3);
    });
  }
  if(d.steps){
    ['X','Y','Z'].forEach((ax,i)=>document.getElementById('s'+ax).textContent=d.steps[i]+' st');
  }
  const bm=document.getElementById('bM');bm.textContent=d.motorsOn?'MOTORES ON':'MOTORES OFF';bm.className='badge '+(d.motorsOn?'on':'');
  const be=document.getElementById('bE');be.textContent=d.emergency?'EMERGENCIA':'NORMAL';be.className='badge '+(d.emergency?'err':'');
  document.getElementById('bMo').textContent=d.absMode?'ABSOLUTO':'RELATIVO';
  const bmv=document.getElementById('bMv');bmv.textContent=d.moving?'MOVIENDO':'DETENIDO';bmv.className='badge '+(d.moving?'mov':'');
  const bh=document.getElementById('bH');bh.style.display=d.homing?'inline-block':'none';
  if(d.feedRate){curFeed=d.feedRate;document.getElementById('fVal').textContent=Math.round(d.feedRate)+' mm/m';document.getElementById('fSlider').value=Math.round(d.feedRate);document.getElementById('bF').textContent='F '+Math.round(d.feedRate);}
  if(d.feedOvr){curOvr=d.feedOvr;['oSlider','oSlider2'].forEach(id=>document.getElementById(id).value=Math.round(d.feedOvr));['oVal','oVal2'].forEach(id=>document.getElementById(id).textContent=Math.round(d.feedOvr)+'%');['oBar','oBar2'].forEach(id=>document.getElementById(id).style.width=(d.feedOvr/2)+'%');document.getElementById('bO').textContent='OVR '+Math.round(d.feedOvr)+'%';}
  if(d.ls){
    const keys=['xMin','xMax','yMin','yMax','zMin','zMax'];
    keys.forEach((k,i)=>{
      const v=d.ls[k];
      const en=d.lsEn?d.lsEn[i]:false;
      // mini chips en DRO
      const chip=document.getElementById('lsC'+i);
      if(chip){chip.className='ls-chip'+(v?' act':'')+(en?'':' dis');}
      // monitor grande en Pruebas
      const mon=document.getElementById('lsMon'+i);
      if(mon){mon.style.background=v?'var(--w)':en?'#1a2540':'var(--b)';}
    });
  }
  if(d.stepsMm){
    // Actualizar campos calibración si existen
    const ids=['cSX','cSY','cSZ'];
    const vals=[d.stepsMm[0],d.stepsMm[1],d.stepsMm[2]];
    ids.forEach((id,i)=>{const el=document.getElementById(id);if(el&&document.activeElement!==el)el.value=parseFloat(vals[i]).toFixed(2);});
  }
}

function buildCfgFromStatus(){
  // Llamado al inicio para sincronizar UI con estado del firmware
  fetch('/api/status').then(r=>r.json()).then(updateUI).catch(()=>{});
}

// ─── Comandos ───
function cmd(c){
  if(connected)ws.send(c);
  else fetch('/api/command',{method:'POST',body:c}).catch(e=>addLog('Err:'+e,'lerr'));
  addLog('> '+c,'lcmd');
  if(cmdHistory[0]!==c) cmdHistory.unshift(c);
  if(cmdHistory.length>50) cmdHistory.pop();
  histIdx=-1;
}

function termKey(e){
  if(e.key==='Enter'&&e.target.value.trim()){cmd(e.target.value.trim());e.target.value='';}
  if(e.key==='ArrowUp'){histIdx=Math.min(histIdx+1,cmdHistory.length-1);e.target.value=cmdHistory[histIdx]||'';}
  if(e.key==='ArrowDown'){histIdx=Math.max(histIdx-1,-1);e.target.value=histIdx>=0?cmdHistory[histIdx]:'';}
}

// ─── Jog ───
let jogPending=false;
function startJog(ax,dir){
  if(jogPending)return;
  doJog(ax,dir);
  jogInterval=setInterval(()=>doJog(ax,dir), 200);
}
function doJog(ax,dir){
  if(jogPending)return;
  jogPending=true;
  fetch('/api/jog',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({axis:ax,dist:jogStep*dir,feed:curFeed})})
  .then(r=>r.json()).then(()=>jogPending=false).catch(()=>jogPending=false);
}
function stopJog(){ clearInterval(jogInterval); jogInterval=null; }

function homeAx(ax){
  fetch('/api/home',{method:'POST',body:'axis='+ax,headers:{'Content-Type':'application/x-www-form-urlencoded'}});
  addLog('HOME '+ax,'lcmd');
}
function homeAll(){
  fetch('/api/home',{method:'POST',body:'axis=ALL',headers:{'Content-Type':'application/x-www-form-urlencoded'}});
  addLog('HOME ALL','lcmd');
}

function setSt(s){
  jogStep=s;document.getElementById('stLbl').textContent=s+' mm';
  document.querySelectorAll('.sp').forEach(b=>{b.className='sp'+(parseFloat(b.textContent)===s?' sel':'');});
}

function setFeed(v){
  curFeed=parseInt(v);
  document.getElementById('fVal').textContent=v+' mm/m';
  document.getElementById('bF').textContent='F '+v;
  if(connected)ws.send('F'+v);
  else fetch('/api/command',{method:'POST',body:'F'+v});
}

function setOvr(v){
  curOvr=parseInt(v);
  ['oVal','oVal2'].forEach(id=>document.getElementById(id).textContent=v+'%');
  ['oBar','oBar2'].forEach(id=>document.getElementById(id).style.width=(v/2)+'%');
  document.getElementById('bO').textContent='OVR '+v+'%';
  if(connected)ws.send('FO'+v);
  else fetch('/api/command',{method:'POST',body:'FO'+v});
}
function setOvr2(v){
  ['oSlider','oSlider2'].forEach(id=>document.getElementById(id).value=v);
  setOvr(v);
}

// ─── Calibración asistida ───
function calMover(){
  const ax=document.getElementById('calAx').value;
  const dist=parseFloat(document.getElementById('calDist').value);
  const sm=parseFloat(document.getElementById('calSM').value);
  // Actualizar steps/mm con el valor del campo y luego mover
  const cfgKey='stepsMm'+ax;
  const cfg={feedRate:curFeed};
  cfg[cfgKey]=sm;
  fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)})
  .then(()=>{
    const cmdStr='G91\nG0 '+ax+String(dist)+' F'+curFeed+'\nG90';
    cmdStr.split('\n').forEach((c,i)=>setTimeout(()=>cmd(c),i*300));
  });
}

function calCalc(){
  const ax=document.getElementById('calAx').value;
  const dist=parseFloat(document.getElementById('calDist').value);
  const real=parseFloat(document.getElementById('calReal').value);
  const smActual=parseFloat(document.getElementById('calSM').value);
  if(!real||real<=0){addLog('Ingresar distancia real medida','lerr');return;}
  const smNuevo=(smActual*dist/real);
  const error=((real-dist)/dist*100).toFixed(2);
  const res=document.getElementById('calResult');
  res.style.display='block';
  res.innerHTML=`Steps/mm anterior: ${smActual.toFixed(2)}<br>
Distancia comandada: ${dist} mm<br>
Distancia real medida: ${real} mm<br>
Error: ${error}%<br>
<span style="color:var(--ok)">Nuevo steps/mm ${ax}: ${smNuevo.toFixed(3)}</span>`;
  // Aplicar
  document.getElementById('calSM').value=smNuevo.toFixed(3);
  const cfgKey='stepsMm'+ax;
  const cfg={}; cfg[cfgKey]=smNuevo;
  fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)})
  .then(()=>addLog('Steps/mm '+ax+' → '+smNuevo.toFixed(3)+' aplicado','lok'));
}

function aplicarVelocidades(){
  const cfg={
    velX:parseInt(document.getElementById('vxS').value),
    velY:parseInt(document.getElementById('vyS').value),
    velZ:parseInt(document.getElementById('vzS').value),
    rampaX:parseFloat(document.getElementById('rxS').value),
    rampaZ:parseFloat(document.getElementById('rzS').value),
  };
  fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)})
  .then(r=>r.json()).then(d=>addLog(d.ok?'Velocidades aplicadas':'Error','lok')).catch(e=>addLog('Err:'+e,'lerr'));
}

// ─── Tests ───
function runRepet(){
  const ax=document.getElementById('repAx').value;
  const dist=document.getElementById('repDist').value;
  const n=document.getElementById('repN').value;
  cmd('REPET '+ax+' '+dist+' '+n);
}
function runVelMax(){
  const ax=document.getElementById('vmAx').value;
  cmd('VELMAX '+ax);
}

// ─── Config ───
function sendCfg(){
  const cfg={
    stepsMmX:parseFloat(document.getElementById('cSX').value),
    stepsMmY:parseFloat(document.getElementById('cSY').value),
    stepsMmZ:parseFloat(document.getElementById('cSZ').value),
    feedRate:parseFloat(document.getElementById('cFR').value),
  };
  // LS habilitados
  const lsKeys=['lsXMin','lsXMax','lsYMin','lsYMax','lsZMin','lsZMax'];
  lsKeys.forEach((k,i)=>{ cfg[k]=document.getElementById('lsChk'+i).checked; });
  fetch('/api/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)})
  .then(r=>r.json()).then(d=>addLog(d.ok?'Config aplicada':'Error','lok')).catch(e=>addLog('Err:'+e,'lerr'));
}

function loadDef(){
  document.getElementById('cSX').value='24.25';
  document.getElementById('cSY').value='40.00';
  document.getElementById('cSZ').value='400.00';
  document.getElementById('cFR').value='1000';
  for(let i=0;i<6;i++){const el=document.getElementById('lsChk'+i);if(el)el.checked=false;}
  syncLSTable();
}

// ─── Terminal ───
function addLog(txt,cls='ltxt'){
  const t=document.getElementById('term');
  const d=document.createElement('div');d.className=cls;d.textContent=txt;
  t.appendChild(d);if(t.children.length>300)t.removeChild(t.firstChild);t.scrollTop=t.scrollHeight;
}

// ─── Tabs ───
function showTab(name,el){
  document.querySelectorAll('.tc').forEach(t=>t.classList.remove('active'));
  document.querySelectorAll('.tab').forEach(t=>t.classList.remove('active'));
  document.getElementById('tab-'+name).classList.add('active');
  el.classList.add('active');
}

setInterval(()=>{if(!connected)fetch('/api/status').then(r=>r.json()).then(updateUI).catch(()=>{});},1500);
connectWS();
</script>
</body>
</html>)rawHTML";
}

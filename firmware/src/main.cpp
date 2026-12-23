/* 
/////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////// ESTACION 3 - ControlPID /////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
Descripcion:
Control de 2 motores DC con PID + 2 servos controlados por comandos por Serial o conexion TCP 
- ESP32 de 32 pines
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClient.h>
#include <ESP32Servo.h>
#include <math.h>

// ---------------- CONEXION WI-FI -----------------
const char* ssid     = "TU_RED_WIFI";
const char* password = "TU_CONTRASENA";

WiFiServer tcpServer(5000);   // PUERTO TCP REAL
WiFiClient tcpClient;
String tcpBuf = "";

// --- Cliente para conectar al servidor de visión ---
WiFiClient visionClient;
String visionIP = "";  // IP del servidor de visión (se configura con comando CONNECT)
const int VISION_PORT = 6001;

// =======================================================
// =============== PINES DE HARDWARE (ESP32) ==============
// =======================================================

// --- Relé / vacío ---
const int relePin = 22;

// --- Motor 1 (Q1) ---
const int DireccionMotor1   = 25;
const int M1_PWM   = 26;
const int Motor1EncA = 34;
const int Motor1EncB = 35;

// --- Motor 2 (Q2) ---
const int DireccionMotor2   = 18;
const int M2_PWM   = 19;
const int Motor2EncA = 5;
const int Motor2EncB = 17;

// --- Servos ---
const int SERVO_Q3_PIN = 14;
const int SERVO_Q4_PIN = 27;

// ======================================================
// ================= ACTUADORES =========================
// ======================================================

Servo servoQ3;
Servo servoQ4;

// Posiciones iniciales de las articulaciones 3 y 4 (los servos)
int q3Pos = 160;   
int q4Pos = 0;     

// ===== Parametros de desaceleración cerca del objetivo =====
const float DECEL_START_DEG  = 15.0f;  // cuando esta a menos de 15 grados del objetivo comienzo a desacelerar
const float DECEL_MIN_FACTOR = 0.30f;  // factor de disminucion de velocidad cuando se acerca al objetivo

// =======================================================
// ================= PWM / DRIVERS =======================
// =======================================================

const int CanalPWMMotor1 = 8; // canal de PWM del motor DC de Q1
const int CanalPWMMotor2 = 9; // canal de PWM del motor DC de Q2

const int PWM_FREQ    = 20000;  // Frecuencia del PWM - 20 kHz
const int PWM_RES_BIT = 8;      // Resolucion en bits del PWM, va de 0 a 255 la velocidad

// =======================================================
// ============== MECÁNICA / ENCODERS ====================
// =======================================================

// Resolucion angular: CPR = 360/(11*110*4) =  0,07438 grados por cuenta
const float PPR_MOTOR  = 11.0f; // Número de pulsos por revolución del encoder del motor
const float GEAR_RATIO = 110.0f; // Reducción de velocidad del gearbox
const float CPR = PPR_MOTOR * GEAR_RATIO * 4.0f;  // Conteos totales por revolución

// Direccion de movimiento del encoder
const int SignoDirMotor1 = -1;
const int SignoDirMotor2 = -1;

// =======================================================
// ================= CONTROL (PID) =======================
// =======================================================

struct PID_State {
  float ePrev = 0.0f; // Error previo
  float uI    = 0.0f; // entrada integral
  float dFilt = 0.0f; // derivada filtrada
  uint32_t tPrev_us = 0; // tiempo previo
};

// Ganancias del PID
float Kp = 0.18f;
float Ki = 0.028f;
float Kd = 0.0f;

// Anti-windup por clamp: limite el valor acumulado que puede tener el error integral
const float LimiteIntegral = 60.0f;

// Filtro derivativo discreto pasa bajo
const float alphaD = 0.30f; // define que % es la derivada nueva y el % restante es la derivada anterior

// Tolerancia permitida: el error permitido en el regimen estacionario, que tanto puede fallar el objetivo
const float errorpermitido = 0.2f;

// Filtro PWM: porcentaje del valor actual que se tiene en cuenta, que se suma con el anterior para evitar cambios bruscos
const float ALPHA_PWM = 0.25f;

// PWM mínimo y máximo por motor para la desaceleracion cerca del obetivo 
int PWM1_MIN = 35;
int PWM1_MAX = 55;

int PWM2_MIN = 30;
int PWM2_MAX = 45;

// Boost fricción estática: para vencer la friccion mecanica que presenta el hardware
const int   PWM_STATIC    = 19; // PWM extra que se le añade para vencer la friccion
const float BOOST_OFF_DEG = 25.0f; // angulo donde se apaga el boost (no se le suma el PWM extra)

// =======================================================
// ================= ESTADO DEL SISTEMA ==================
// =======================================================

PID_State pid1;  // Motor 1 de Q1
PID_State pid2;  // Motor 2 de Q2

volatile long enc1Count = 0; // inicializamos el contador del encoder 1
volatile long enc2Count = 0; // inicializamos el contador del encoder 2

long  enc1Prev = 0; // Valor anterior del encoder 1
long  enc2Prev = 0; // Valor anterior del encoder 1

float pwmF1 = 0.0f;
float pwmF2 = 0.0f;

float target1Deg = 0.0f; // Setpoint motor 1 de Q1
float target2Deg = 0.0f; // Setpoint motor 2 de Q2

// =======================================================
// ================ FUNCIONES AUXILIARES =================
// =======================================================

void moverLento(Servo &servo, int objetivo, int velocidad); 
float closestAngle(float target, float current);
bool ObtencionValoresQ_4(const String &s, float &q1, float &q2, float &q3, float &q4);
float wrapTo180(float a);
inline float cuentas_a_grados(long c);
inline float errorangulo(float tgt,float act);
bool ObtencionValoresQ_2(const String &s, float &a, float &b);
int DesaceleracionCercaObjetivo(int pwm, float errAbsDeg, int pwmMin, int pwmMax);

// =======================================================
// ============== FUNCIONES INTERRUPCIONES ===============
// =======================================================

// ===== ISRs Motor 1 (ENC A/B) =====
void IRAM_ATTR isr1A(){
  bool a = digitalRead(Motor1EncA);
  bool b = digitalRead(Motor1EncB);
  enc1Count += (a == b) ? SignoDirMotor1 : -SignoDirMotor1;
}

void IRAM_ATTR isr1B(){
  bool a = digitalRead(Motor1EncA);
  bool b = digitalRead(Motor1EncB);
  enc1Count += (a != b) ? SignoDirMotor1 : -SignoDirMotor1;
}

// ===== ISRs Motor 2 (ENC A/B) =====
void IRAM_ATTR isr2A(){
  bool a = digitalRead(Motor2EncA);
  bool b = digitalRead(Motor2EncB);
  enc2Count += (a == b) ? SignoDirMotor2 : -SignoDirMotor2;
}

void IRAM_ATTR isr2B(){
  bool a = digitalRead(Motor2EncA);
  bool b = digitalRead(Motor2EncB);
  enc2Count += (a != b) ? SignoDirMotor2 : -SignoDirMotor2;
}

// =======================================================
// ================ FUNCIONES CONTROL PID ================
// =======================================================

void PID_Control(PID_State &pid, long encNow, long &encPrev, float &pwmFiltrado,
                 int pinDir, int pwmChannel, float targetDeg,
                 int pwmMin, int pwmMax)
{
  // Ts real desde el clock del ESP32
  uint32_t tNow_us = micros();
  float Ts = (tNow_us - pid.tPrev_us) * 1e-6f;
  pid.tPrev_us = tNow_us;

  // Limite periodo de muestreo
  if (Ts <= 0.0f) Ts = 0.001f; // 1ms
  if (Ts > 0.01f) Ts = 0.01f; // 10ms

  float ang = cuentas_a_grados(encNow); // angulo actual que lee el encoder
  float e   = errorangulo(targetDeg, ang); // error
  float error_absoluto  = fabsf(e); // valor absoluto del error

  if (error_absoluto < errorpermitido){
    pid.uI = 0.0f;
    pid.dFilt = 0.0f;
    pwmFiltrado = 0.0f;
    ledcWrite(pwmChannel, 0);
  } else {
    // Integral discreta pura
    pid.uI += Ki * Ts * e;

    // Anti-windup por clamp
    if(pid.uI >  LimiteIntegral) pid.uI =  LimiteIntegral;
    if(pid.uI < -LimiteIntegral) pid.uI = -LimiteIntegral;

    // Derivada discreta pura
    float dRaw = (e - pid.ePrev) / Ts;

    // Filtro discreto de derivada
    pid.dFilt = alphaD * dRaw + (1.0f - alphaD) * pid.dFilt;

    // PID discreto
    float u = Kp * e + pid.uI + Kd * pid.dFilt;

    // Boost fricción
    float boost = 0.0f;
    if(error_absoluto > errorpermitido){
      float k = (error_absoluto >= BOOST_OFF_DEG) ? 1.0f : (error_absoluto - errorpermitido)/(BOOST_OFF_DEG - errorpermitido);
      if(k < 0.0f) k = 0.0f;
      if(k > 1.0f) k = 1.0f;
      boost = PWM_STATIC * k;
    }

    int pwm = (int)(fabsf(u) + boost);

    //Desaceleración cerca del objetivo (inercia/backlash)
    pwm = DesaceleracionCercaObjetivo(pwm, error_absoluto, pwmMin, pwmMax);

    // Saturación final
    if(pwm > pwmMax) pwm = pwmMax;
    if(pwm < pwmMin) pwm = pwmMin;

    // Filtro PWM
    pwmFiltrado = ALPHA_PWM * pwm + (1.0f - ALPHA_PWM) * pwmFiltrado;

    // Dirección de giro
    if (u >= 0) digitalWrite(pinDir, LOW); // positivo antihorario
    else        digitalWrite(pinDir, HIGH); // negativo horario

    ledcWrite(pwmChannel, (int)pwmFiltrado);
  }

  pid.ePrev = e;
  encPrev = encNow;
}

// =======================================================
// ============ FUNCIONES COMANDOS POR SERIAL ============
// =======================================================

void procesarLinea(const String &s);

void leerComandos(){
  static String buf="";
  while(Serial.available()){
    char c = Serial.read();
    Serial.print(c); // eco
    if(c=='\r') continue;
    if(c=='\n'){
      buf.trim();
      if(buf.length()) procesarLinea(buf);
      buf="";
    } else buf += c;
  }
}

void procesarLinea(const String &s){
  if (s.startsWith("Q ")) {
    float q1, q2, q3, q4;
    if (!ObtencionValoresQ_4(s, q1, q2, q3, q4)) {
      Serial.println("Formato invalido para Q. Uso: Q q1 q2 q3 q4");
      return;
    }

    // Limites de las articulaciones
    if (q1 < -90.0f) q1 = -90.0f;
    if (q1 >  90.0f) q1 =  90.0f;
    if (q2 < -100.0f) q2 = -110.0f;
    if (q2 >  100.0f) q2 =  90.0f;

    if (q3 < 5.0f)   q3 = 0.0f;
    if (q3 > 160.0f) q3 = 160.0f;
    if (q4 < 0.0f)   q4 = 0.0f;
    if (q4 > 180.0f) q4 = 180.0f;

  float q1_now = cuentas_a_grados(enc1Count);
  float q2_now = cuentas_a_grados(enc2Count);

  target1Deg = closestAngle(q1, q1_now);
  target2Deg = closestAngle(q2, q2_now);

    q3Pos = (int)q3;
    q4Pos = (int)q4;
    moverLento(servoQ3, q3Pos, 30);
    moverLento(servoQ4, q4Pos, 12);

    Serial.print(">> Q: tgt1=");
    Serial.print(target1Deg);
    Serial.print(" tgt2=");
    Serial.print(target2Deg);
    Serial.print(" q3=");
    Serial.print(q3Pos);
    Serial.print(" q4=");
    Serial.println(q4Pos);
    return;
  }

  if(s=="?"){
    Serial.print("M1 ang="); Serial.print(cuentas_a_grados(enc1Count));
    Serial.print(" tgt1=");  Serial.print(target1Deg);
    Serial.print(" | M2 ang="); Serial.print(cuentas_a_grados(enc2Count));
    Serial.print(" tgt2=");  Serial.print(target2Deg);
    Serial.print(" | q3=");  Serial.print(q3Pos);
    Serial.print(" q4=");    Serial.println(q4Pos);
    return;
  }

  if(s=="ZERO"){
    noInterrupts(); enc1Count=0; enc2Count=0; interrupts();
    target1Deg=target2Deg=0;
    pid1.uI = pid2.uI = 0.0f;
    pid1.ePrev = pid2.ePrev = 0.0f;
    pid1.dFilt = pid2.dFilt = 0.0f;
    pwmF1=pwmF2=0;
    Serial.println(">> Cero ambos");
    return;
  }

  if(s=="ZERO1"){
    noInterrupts(); enc1Count=0; interrupts();
    target1Deg=0;
    pid1.uI = 0.0f; pid1.ePrev = 0.0f; pid1.dFilt = 0.0f;
    pwmF1 = 0.0f;
    Serial.println(">> Cero M1");
    return;
  }

  if(s=="ZERO2"){
    noInterrupts(); enc2Count=0; interrupts();
    target2Deg=0;
    pid2.uI = 0.0f; pid2.ePrev = 0.0f; pid2.dFilt = 0.0f;
    pwmF2 = 0.0f;
    Serial.println(">> Cero M2");
    return;
  }

  if(s=="STOP"){
    target1Deg = cuentas_a_grados(enc1Count);
    target2Deg = cuentas_a_grados(enc2Count);
    pid1.uI = pid2.uI = 0.0f;
    pid1.dFilt = pid2.dFilt = 0.0f;
    pwmF1=pwmF2=0;
    Serial.println(">> Stop ambos");
    return;
  }

  if (s == "HOME"){
    target1Deg = 0.0f;
    target2Deg = 0.0f;
    pid1.uI = 0.0f;
    pid2.uI = 0.0f;
    Serial.println(">> HOME: moviendo q1/q2 a 0°");
    return;
  }

  if (s == "SEARCH"){
    target1Deg = 90.0f;
    target2Deg = 0.0f;
    pid1.uI = 0.0f; pid2.uI = 0.0f;
    pid1.dFilt = 0.0f; pid2.dFilt = 0.0f;
    Serial.println(">> SEARCH: moviendo q1=90°, q2=0°");
    return;
  }

  if (s.startsWith("PUMP")) {
    int v = atoi(s.c_str() + 4);
    if (v == 1) {
      digitalWrite(relePin, HIGH);
      Serial.println(">> RELAY ON");
    } else if (v == 0) {
      digitalWrite(relePin, LOW);
      Serial.println(">> RELAY OFF");
    } else {
      Serial.println("Valor fuera de rango (0 ó 1)");
    }
    return;
  }

  if (s == "ENCODER") {
    float q1_ang = cuentas_a_grados(enc1Count);
    float q2_ang = cuentas_a_grados(enc2Count);
    Serial.print(">> ENCODER: q1="); Serial.print(q1_ang, 3);
    Serial.print("° q2="); Serial.print(q2_ang, 3); Serial.println("°");
    return;
  }

  if (s == "STATE") {
    float q1_now = cuentas_a_grados(enc1Count);
    float q2_now = cuentas_a_grados(enc2Count);

    String msg = "STATE ";
    msg += String(q1_now, 2); msg += " ";
    msg += String(q2_now, 2); msg += " ";
    msg += String(q3Pos);     msg += " ";
    msg += String(q4Pos);

    Serial.println(msg);

    if (tcpClient && tcpClient.connected()) {
      tcpClient.println(msg);
    }
    return;
  }

  if(s.startsWith("q1 ")){
    const char* p = s.c_str() + 3;
    while(*p==' ') p++;
    float v = atof(p);
    if(v < -90.0f || v > 90.0f){
      Serial.println("Valor fuera de rango (-90..90)");
      return;
    }
    float q1_now = cuentas_a_grados(enc1Count);
    target1Deg = closestAngle(v, q1_now);
    Serial.print(">> tgt1="); Serial.println(target1Deg);
    return;
  }

  if(s.startsWith("q2 ")){
    const char* p = s.c_str() + 3;
    while(*p==' ') p++;
    float v = atof(p);
    if(v < -90.0f || v > 90.0f){
      Serial.println("Valor fuera de rango (-90..90)");
      return;
    }
    float q2_now = cuentas_a_grados(enc2Count);
    target2Deg = closestAngle(v, q2_now);
    Serial.print(">> tgt2="); Serial.println(target2Deg);
    return;
  }

  if(s.startsWith("m ")){
    float a,b;
    if(ObtencionValoresQ_2(s,a,b)){
      if (a < -90.0f || a > 90.0f || b < -90.0f || b > 90.0f) {
        Serial.println("Valor fuera de rango (-90..90)");
        return;
      }
      target1Deg = a;
      target2Deg = b;
      Serial.print(">> tgt1="); Serial.print(target1Deg);
      Serial.print(" tgt2=");   Serial.println(target2Deg);
    }
    return;
  }

  if(s.startsWith("q3 ")){
    int v = atoi(s.c_str() + 3);
    if(v>=0 && v<=180){
      q3Pos=v;
      moverLento(servoQ3, v, 30);
      Serial.print(">> q3="); Serial.println(v);
    } else {
      Serial.println("Valor fuera de rango (0-180)");
    }
    return;
  }

  if(s.startsWith("q4 ")){
    int v = atoi(s.c_str() + 3);
    if(v>=0 && v<=180){
      q4Pos=v;
      servoQ4.write(v);
      Serial.print(">> q4="); Serial.println(v);
    } else {
      Serial.println("Valor fuera de rango (0-180)");
    }
    return;
  }

  if(s.startsWith("CONNECT ")){
    const char* p = s.c_str() + 8;
    while(*p==' ') p++;
    visionIP = String(p);
    visionIP.trim();
    Serial.print(">> IP de vision configurada: ");
    Serial.println(visionIP);
    return;
  }

  if(s=="DETECT"){
    if(visionIP.length() == 0){
      Serial.println("Error: IP de vision no configurada. Usa CONNECT <IP>");
      return;
    }
    if(visionClient.connect(visionIP.c_str(), VISION_PORT)){
      visionClient.println("DETECT");
      Serial.println(">> Enviado DETECT al servidor de vision");
      // Esperar respuesta
      unsigned long start = millis();
      while(!visionClient.available() && (millis() - start) < 5000){
        delay(10);
      }
      if(visionClient.available()){
        String resp = visionClient.readStringUntil('\n');
        resp.trim();
        Serial.print(">> Respuesta: ");
        Serial.println(resp);
        // Parsear OBJ x y phi tipo
        if(resp.startsWith("OBJ ")){
          // OBJ 0.00 0.00 0.00 NONE o OBJ Ymm Xmm ang color
          int p1 = resp.indexOf(' ', 4);
          if(p1 > 0){
            int p2 = resp.indexOf(' ', p1+1);
            if(p2 > 0){
              int p3 = resp.indexOf(' ', p2+1);
              if(p3 > 0){
                float Ymm = resp.substring(4, p1).toFloat();
                float Xmm = resp.substring(p1+1, p2).toFloat();
                float ang = resp.substring(p2+1, p3).toFloat();
                String tipo = resp.substring(p3+1);
                Serial.print(">> Detectado: X=");
                Serial.print(Xmm);
                Serial.print(" Y=");
                Serial.print(Ymm);
                Serial.print(" ang=");
                Serial.print(ang);
                Serial.print(" tipo=");
                Serial.println(tipo);
              }
            }
          }
        }
      } else {
        Serial.println(">> No respuesta del servidor");
      }
      visionClient.stop();
    } else {
      Serial.println(">> Error conectando al servidor de vision");
    }
    return;
  }

  Serial.println("Comando invalido");
  Serial.println(s);
}

// =======================================================
// ===================== SETUP ===========================
// =======================================================

void setup(){
  Serial.begin(115200);

  // --- WIFI ---
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  Serial.print("Conectando a WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Conectado! IP: ");
  Serial.println(WiFi.localIP());

  // --- TCP SERVER ---
  tcpServer.begin();
  tcpServer.setNoDelay(true);
  Serial.println("TCP server activo en puerto 5000");

  // Servos: articulaciones Q3 y Q4
  servoQ3.attach(SERVO_Q3_PIN);
  servoQ4.attach(SERVO_Q4_PIN);
  delay(100);
  servoQ3.write(q3Pos);
  servoQ4.write(q4Pos);

  // Motores DC: articulaciones Q1 y Q2
  pinMode(DireccionMotor1,OUTPUT);
  pinMode(DireccionMotor2,OUTPUT);

  // Definciones de LEDC para el PWM
  ledcSetup(CanalPWMMotor1, PWM_FREQ, PWM_RES_BIT);
  ledcAttachPin(M1_PWM, CanalPWMMotor1);
  ledcSetup(CanalPWMMotor2, PWM_FREQ, PWM_RES_BIT);
  ledcAttachPin(M2_PWM, CanalPWMMotor2);

  digitalWrite(DireccionMotor1,LOW); ledcWrite(CanalPWMMotor1,0);
  digitalWrite(DireccionMotor2,LOW); ledcWrite(CanalPWMMotor2,0);

  // Definiciones de los pines de los Encoders
  pinMode(Motor1EncA,INPUT);
  pinMode(Motor1EncB,INPUT);
  pinMode(Motor2EncA,INPUT);
  pinMode(Motor2EncB,INPUT);

  attachInterrupt(Motor1EncA, isr1A, CHANGE);
  attachInterrupt(Motor1EncB, isr1B, CHANGE);
  attachInterrupt(Motor2EncA, isr2A, CHANGE);
  attachInterrupt(Motor2EncB, isr2B, CHANGE);

  enc1Prev = enc1Count;
  enc2Prev = enc2Count;

  // Definimos pin del Rele
  pinMode(relePin, OUTPUT);
  digitalWrite(relePin, LOW);

  // Inicializar clocks del PID (evita Ts gigante en el primer ciclo)
  pid1.tPrev_us = micros();
  pid2.tPrev_us = micros();

  Serial.println("SCARA JFXV - Pingui con control mediante ESP32 listo.");
}

// =======================================================
// ====================== LOOP ===========================
// =======================================================

void loop(){
  // -------------------- USB SERIAL --------------------
  leerComandos();

  // --- Aceptar cliente TCP ---
  if (!tcpClient.connected()) {
    tcpClient.stop();
    tcpClient = tcpServer.available();
    tcpBuf = "";
  }

  // --- Leer comandos desde TCP ---
  if (tcpClient && tcpClient.connected()) {
    while (tcpClient.available()) {
      char c = tcpClient.read();

      if (c == '\n') {
        tcpBuf.trim();
        if (tcpBuf.length() > 0) procesarLinea(tcpBuf);
        tcpBuf = "";
      }
      else if (c != '\r') {
        tcpBuf += c;
      }
    }
  }

  // -------------------- CONTROL M1/M2 --------------------
  long enc1Now = enc1Count;
  PID_Control(pid1, enc1Now, enc1Prev, pwmF1,
              DireccionMotor1, CanalPWMMotor1, target1Deg,
              PWM1_MIN, PWM1_MAX);

  long enc2Now = enc2Count;
  PID_Control(pid2, enc2Now, enc2Prev, pwmF2,
              DireccionMotor2, CanalPWMMotor2, target2Deg,
              PWM2_MIN, PWM2_MAX);
}


// Funciones auxiliares
void moverLento(Servo &servo, int objetivo, int velocidad) {
    int pos = servo.read();   // Lee la posición actual
    if (pos < objetivo) {
        for (int i = pos; i <= objetivo; i++) {
            servo.write(i);
            delay(velocidad);  // Espera antes de mover el siguiente paso
        }
    } else {
        for (int i = pos; i >= objetivo; i--) {
            servo.write(i);
            delay(velocidad);  // Espera antes de mover el siguiente paso
        }
    }
}

inline float cuentas_a_grados(long c){
  return (float)c * 360.0f / CPR;
}

inline float errorangulo(float tgt,float act){
  return tgt - act;
}

bool ObtencionValoresQ_2(const String &s, float &a, float &b) {
  int start = s.indexOf(' ');
  if (start < 0) return false;

  String rest = s.substring(start + 1);
  rest.trim();

  int sep = rest.indexOf(' ');
  if (sep < 0) return false;

  a = rest.substring(0, sep).toFloat();
  b = rest.substring(sep + 1).toFloat();
  return true;
}

bool ObtencionValoresQ_4(const String &s, float &q1, float &q2, float &q3, float &q4) {
  int firstSpace = s.indexOf(' ');
  if (firstSpace < 0) return false;

  String rest = s.substring(firstSpace + 1);
  rest.trim();

  int p1 = rest.indexOf(' ');
  if (p1 < 0) return false;

  int p2 = rest.indexOf(' ', p1 + 1);
  if (p2 < 0) return false;

  int p3 = rest.indexOf(' ', p2 + 1);
  if (p3 < 0) return false;

  q1 = rest.substring(0, p1).toFloat();
  q2 = rest.substring(p1 + 1, p2).toFloat();
  q3 = rest.substring(p2 + 1, p3).toFloat();
  q4 = rest.substring(p3 + 1).toFloat();
  return true;
}

float wrapTo180(float a){
  while(a > 180) a -= 360;
  while(a < -180) a += 360;
  return a;
}

float closestAngle(float target, float current){
  float t = wrapTo180(target);
  float c = wrapTo180(current);
  float diff = wrapTo180(t - c);
  return current + diff;
}

int DesaceleracionCercaObjetivo(int pwm, float errAbsDeg, int pwmMin, int pwmMax)
{
  if (errAbsDeg >= DECEL_START_DEG) return pwm; // si el error absoluto es mayor a DECEL_START_DEG velocidad es pwm

  float t = errAbsDeg / DECEL_START_DEG;   // valor normalizado que si es: 1 lejos del objetivo, 0 cerca del objetivo
  if (t < 0.0f) t = 0.0f;
  if (t > 1.0f) t = 1.0f;

  float factor = DECEL_MIN_FACTOR + (1.0f - DECEL_MIN_FACTOR) * t;
  int pwmMaxDyn = (int)(pwmMax * factor); // es el PWM maximo dinamico aplicado que va disminuyendo a medida que se acerca al valor

  if (pwmMaxDyn < pwmMin) pwmMaxDyn = pwmMin;
  if (pwm > pwmMaxDyn) pwm = pwmMaxDyn;
  return pwm;
}
/*
  PÉNDULO PID – ESP32 (proyecto PlatformIO / VS Code)
  ===================================================
    - Sensor de corriente ACS712-30A (salida analógica a D34)
    - Sensor FC-51 que ve la marca del péndulo (D19)
    - AUTOCALIBRACIÓN del encoder con el FC-51 (con "c", "autocal" o el botón BOOT)
    - 9 PERFILES de velocidad para graficar
    - Telemetría para el programa de gráficas (herramientas/graficar.py) o Teleplot
    - Pruebas de cada componente (t todo, t enc, t fc, t acs, t motor, t lcd, t i2c)

  Pines (L298N canal A, motor en OUT1/OUT2, SIN jumper en ENA):
         ENA->D25 (PWM) | IN1->D26 | IN2->D27
         Encoder C1 (A)->D32, C2 (B)->D33 (encoder a 3.3 V)
         FC-51 OUT->D19 (a 3.3 V) | ACS712 OUT->D34 (ACS712 a 5 V)
         LCD I2C: SDA->D21, SCL->D22 (0x27 o 0x3F)

  Escribe "h" para ver todos los comandos.
*/
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>

// ============================================================
//                        AJUSTES
// ============================================================
const float RPM_MAX = 130.0;
const float CPR_FABRICA = 1131.0;   // GA25-370 de 140 RPM: ~1131 cuentas por vuelta (medido; afínalo con 'c')
float CPR           = CPR_FABRICA;
float RAMPA         = 40.0;   // RPM por segundo (modo velocidad normal)
int   PWM_MIN_MOV   = 250;    // PWM mínimo para que arranque
float VEL_POS       = 30.0;   // RPM máximas al moverse en modo posición
const float KP_POS  = 1.0;    // RPM por grado de error
const float TOL_DEG = 1.5;    // tolerancia para "llegó"
const float VEL_MIN_POS = 4.0; // RPM mínimas al acercarse (para que no se quede atorado cerca del objetivo)
float Kp = 2.0, Ki = 15.0;    // PI de velocidad

float VEL_CAL  = 15.0;        // RPM durante la autocalibración / búsqueda de cero
float I_LIM    = 2000;        // mA: para el motor si lo pasa (el L298N aguanta ~2 A)
const float V_FUENTE = 12.0;  // V de la fuente (el ACS712 no mide voltaje; se usa para la energía)

// ============================================================
//                  ACS712 CALIBRACIÓN (divisor 10k/20k = 2/3)
// ============================================================
const float ACS_MV_POR_A_NOMINAL = 66.0f * (2.0f / 3.0f);  // 44.0 mV/A en ADC (con divisor)
const float ACS_CERO_MV_NOMINAL  = 2500.0f * (2.0f / 3.0f); // 1667 mV en ADC (con divisor)
float ACS_MV_POR_A_CAL = ACS_MV_POR_A_NOMINAL;   // mV/A calibrado en entrada ADC
float ACS_CERO_MV_CAL  = ACS_CERO_MV_NOMINAL;    // mV en ADC a corriente cero (se mide al encender)
float ACS_KT           = 10.0;                   // Constante de par del motor Kt (mNm/A) - AJUSTAR

// PI Corriente / Par (Fase 2)
float Kp_I = 0.5;                // Ganancia proporcional lazo corriente
float Ki_I = 10.0;               // Ganancia integral lazo corriente
float integ_I = 0;               // Término integral lazo corriente

// ============================================================
//                         PINES
// ============================================================
const int PIN_ENC_A = 32;          // C1 (fase A)
const int PIN_ENC_B = 33;          // C2 (fase B)
const int PIN_ENA   = 25;          // PWM del L298N (quita el jumper de ENA)
const int PIN_IN1   = 26;          // dirección
const int PIN_IN2   = 27;          // dirección
const int PIN_SDA   = 21;
const int PIN_SCL   = 22;
const int PIN_SENSOR = 19;         // FC-51: LOW = detecta la marca
const int PIN_ACS   = 34;          // ACS712 OUT (ADC1)
const int PIN_BOOT  = 0;           // botón BOOT del ESP32: presionarlo inicia la calibración

const int PWM_FREQ = 2000;
const int PWM_RES  = 10;
const int PWM_MAX  = 1023;
const uint32_t TS_MS = 10;         // periodo de control: 100 Hz
const float ALPHA_RPM = 0.3;

Preferences prefs;

// ============================================================
//                         ESTADO
// ============================================================
float FACTOR_LA  = 1.0;     // corrección de grados en lazo abierto
float ultimoGiro = 0;
bool  calManual  = false;

float refTeclado = 0, refRampa = 0;
bool  usarEncoder = true;
float integ = 0;

bool  modoPos = false, moviendo = false;
float objetivoDeg = 0, posEst = 0, vCmd = 0;

float rpm = 0;
float refAplicada = 0, refAnterior = 0, aceleracion = 0;   // para graficar

// ACS712
bool  corrOk = false;
float voltios = V_FUENTE, miliamps = 0;

// ACS712 Filtrado mejorado: media móvil + EMA
const int ACS_VENTANA = 32;           // ventana media móvil
float acsBuffer[ACS_VENTANA] = {0};
int   acsIdx = 0;
bool  acsBufferFull = false;
float acsMovingAvg = 0;
float acsFiltered = 0;
const float ACS_EMA_ALPHA = 0.15;     // factor EMA (menor = más suave)

// Control de Corriente / Par
float torqueEstimado = 0;        // mNm = miliamps * Kt / 1000
float torqueObjetivo = 0;        // mNm (consigna usuario)
float corrienteObjetivo = 0;     // mA = torqueObjetivo * 1000 / Kt
bool  modoCorriente = false;     // true = modo control par/corriente
bool  modoTorque = true;         // true = tc (par mNm), false = ti (corriente mA)

bool  motorInvertido = false;      // se cambia con 'x' (se guarda)

// Sensor FC-51 con antirrebote. La marca se toma en el CENTRO (entre que empieza y termina de detectar)
int   sensCrudo = HIGH, sensEstable = HIGH, sensCuenta = 0;
long  cuentaCambio = 0;            // cuenta del encoder en el último cambio del sensor
long  cuentaIniMarca = 0;          // cuenta cuando empezó a detectar
bool  iniValido = false;
long  ultimaMarca = 0;             // cuenta del CENTRO de la última marca detectada
bool  hayMarca = false, marcaNueva = false;
float anchoMarcaDeg = 0;
float OFFSET_DEG = 0;              // grados entre el centro del sensor y tu 0 real (se guarda)

// Autocalibración / búsqueda de cero
enum EstadoCal { CAL_NO, CAL_CERO, CAL_AUTO };
EstadoCal estCal = CAL_NO;
int   flancosCal = 0;
long  flancoCal[3];
long  inicioCal = 0;               // dónde estaba al empezar la autocalibración
uint32_t tCal = 0;
bool  autoInicio = false;          // autocalibrar al encender (apagado: tú decides con 'c' o el botón BOOT)
uint32_t tAutoInicio = 0;
bool  autoPendiente = false;

// Perfiles
enum TipoPerfil { P_NADA, P_CONST, P_RAMPA, P_TRAP, P_SENO, P_ESCALON, P_EXP, P_GAUSS, P_SIERRA, P_RUIDO };
const char *NOMBRE_PERFIL[] = { "nada", "const", "rampa", "trap", "seno", "escalon", "exp", "gauss", "sierra", "ruido" };
TipoPerfil perfil = P_NADA;
float pA = 100, pT = 10, p3 = 0;   // valores del perfil (se cambian con pa, pt, px)
uint32_t tPerfil0 = 0;
float ruidoValor = 0; uint32_t tRuido = 0;

// Telemetría
int  formatoTx = 0;                // 0 = CSV (graficar.py), 1 = Serial Plotter de Arduino, 2 = Teleplot
int  periodoTx = 0;                // datos para gráficas: 0 = apagado (terminal quieta). graficar.py lo prende solo
const int PERIODO_TX_PERFIL = 20;  // ms durante un perfil (50 datos por segundo)
bool monitorOn = false;            // 'm': muestra los sensores en texto en tiempo real

// ============================================================
//                 LCD sin librería (PCF8574)
// ============================================================
uint8_t lcdAddr = 0;
bool lcdOk = false;
const uint8_t LCD_RS = 0x01, LCD_EN = 0x04, LCD_BL = 0x08;

void lcdNibble(uint8_t datos, uint8_t modo) {
  uint8_t v = (datos & 0xF0) | modo | LCD_BL;
  Wire.beginTransmission(lcdAddr);
  Wire.write(v | LCD_EN);
  Wire.write(v & ~LCD_EN);
  Wire.endTransmission();
  delayMicroseconds(50);
}
void lcdSend(uint8_t b, uint8_t modo) { lcdNibble(b & 0xF0, modo); lcdNibble((b << 4) & 0xF0, modo); }
void lcdCmd(uint8_t c) { lcdSend(c, 0); if (c <= 0x02) delay(2); }
void lcdSetCursor(uint8_t col, uint8_t fila) { lcdCmd(0x80 | (col + (fila ? 0x40 : 0))); }
void lcdPrint(const char *s) { while (*s) lcdSend(*s++, LCD_RS); }
bool hayDispositivo(uint8_t d) { Wire.beginTransmission(d); return Wire.endTransmission() == 0; }

bool lcdInit() {
  const uint8_t tipicas[] = { 0x27, 0x3F };
  for (uint8_t d : tipicas) if (hayDispositivo(d)) { lcdAddr = d; break; }
  if (!lcdAddr) return false;
  delay(50);
  lcdNibble(0x30, 0); delay(5);
  lcdNibble(0x30, 0); delay(1);
  lcdNibble(0x30, 0);
  lcdNibble(0x20, 0);
  lcdCmd(0x28); lcdCmd(0x0C); lcdCmd(0x06); lcdCmd(0x01);
  return true;
}

// ============================================================
//            ACS712-30A con divisor 10k/20k (2/3) en D34 (ADC1)
//            66 mV/A en sensor -> 44 mV/A en ADC
//            2500 mV cero en sensor -> 1667 mV en ADC
// ============================================================
const int   ACS_MUESTRAS = 16;     // promedio por lectura raw (ruido ADC)

// Lee voltaje raw en ADC (promedio de ACS_MUESTRAS muestras)
float acsLeerMvRaw() {
  uint32_t suma = 0;
  for (int i = 0; i < ACS_MUESTRAS; i++) suma += analogReadMilliVolts(PIN_ACS);
  return (float)suma / ACS_MUESTRAS;
}

// Mide el cero (¡con el motor PARADO!). Tarda ~0.2 s. Guarda en Preferences.
void calibrarCeroACS() {
  float suma = 0;
  for (int i = 0; i < 100; i++) { suma += acsLeerMvRaw(); delay(2); }
  ACS_CERO_MV_CAL = suma / 100;
  acsMovingAvg = ACS_CERO_MV_CAL;
  acsFiltered = 0;
  miliamps = 0;
  // Rango válido con divisor 2/3: 1667 ± ~300 mV
  corrOk = (ACS_CERO_MV_CAL > 1300 && ACS_CERO_MV_CAL < 2000);
  prefs.putFloat("acs0", ACS_CERO_MV_CAL);
  Serial.printf("# ACS712 cero calibrado: %.0f mV (esperado ~1667 mV con divisor 2/3)\\n", ACS_CERO_MV_CAL);
}

// Calibra sensibilidad: pasar corriente conocida (mA) por el ACS712 y ejecutar: acscal <mA>
// Ejemplo: acscal 1000  (con 1A conocida)
void calibrarSensibilidadACS(float corrienteConocida_mA) {
  if (corrienteConocida_mA <= 0) {
    Serial.println("# Uso: acscal <mA_conocidos>  (ej. acscal 1000 para 1A)");
    return;
  }
  float suma = 0;
  for (int i = 0; i < 200; i++) { suma += acsLeerMvRaw(); delay(2); }
  float mvConCorriente = suma / 200;
  float mvPorA_enADC = (mvConCorriente - ACS_CERO_MV_CAL) / (corrienteConocida_mA / 1000.0f);
  ACS_MV_POR_A_CAL = mvPorA_enADC;
  prefs.putFloat("acs_mv_a", ACS_MV_POR_A_CAL);
  Serial.printf("# ACS712 sensibilidad calibrada: %.1f mV/A (en ADC, nominal 44.0)\\n", ACS_MV_POR_A_CAL);
  Serial.printf("#   Cero: %.0f mV  |  Con %.0f mA: %.0f mV\\n", ACS_CERO_MV_CAL, corrienteConocida_mA, mvConCorriente);
}

// Lectura de corriente con media móvil (32 muestras) + EMA (alpha=0.15)
void leerCorriente() {
  float mv = acsLeerMvRaw();

  // Media móvil
  acsMovingAvg -= acsBufferFull ? acsBuffer[acsIdx] : 0;
  acsBuffer[acsIdx] = mv;
  acsMovingAvg += mv;
  acsIdx = (acsIdx + 1) % ACS_VENTANA;
  if (acsIdx == 0) acsBufferFull = true;

  float mvAvg = acsMovingAvg / (acsBufferFull ? ACS_VENTANA : acsIdx);

  // Conversión a mA usando valores calibrados (en ADC)
  float maRaw = (mvAvg - ACS_CERO_MV_CAL) / ACS_MV_POR_A_CAL * 1000.0f;

  // Filtro EMA
  acsFiltered += ACS_EMA_ALPHA * (maRaw - acsFiltered);
  miliamps = acsFiltered;
  voltios = V_FUENTE;
}

// ============================================================
//                         ENCODER
// ============================================================
volatile long encCount = 0;
long cuentaPrev = 0;               // última cuenta leída en el loop
volatile uint8_t encState = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrEncoder() {
  static const int8_t tabla[16] = { 0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0 };
  uint8_t s = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  portENTER_CRITICAL_ISR(&mux);
  encCount += tabla[(encState << 2) | s];
  encState = s;
  portEXIT_CRITICAL_ISR(&mux);
}
long leerEncoder() { portENTER_CRITICAL(&mux); long c = encCount; portEXIT_CRITICAL(&mux); return c; }
void moverCeroEncoder(long cuentaQueSeraCero) {           // esa cuenta pasa a ser 0
  portENTER_CRITICAL(&mux); encCount -= cuentaQueSeraCero; portEXIT_CRITICAL(&mux);
  cuentaPrev -= cuentaQueSeraCero;
  cuentaCambio -= cuentaQueSeraCero; cuentaIniMarca -= cuentaQueSeraCero; ultimaMarca -= cuentaQueSeraCero;
  inicioCal -= cuentaQueSeraCero;
  for (int i = 0; i < 3; i++) flancoCal[i] -= cuentaQueSeraCero;
}
float gradosEncoder() { return leerEncoder() / CPR * 360.0f; }
float posicionActual() { return usarEncoder ? gradosEncoder() : posEst; }

// ============================================================
//                    MOTOR (compatible core 2.x y 3.x)
// ============================================================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmIniciar() { ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES); }
void pwmEscribir(int d) { ledcWrite(PIN_ENA, d); }
#else
void pwmIniciar() { ledcSetup(0, PWM_FREQ, PWM_RES); ledcAttachPin(PIN_ENA, 0); }
void pwmEscribir(int d) { ledcWrite(0, d); }
#endif

// u > 0 adelante, u < 0 atrás, 0 = motor libre. ENA lleva el PWM, IN1/IN2 el sentido.
void setMotor(float u) {
  int duty = constrain((int)fabsf(u), 0, PWM_MAX);
  if (u == 0) {
    pwmEscribir(0); digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);
    return;
  }
  bool adelante = (u > 0) != motorInvertido;
  digitalWrite(PIN_IN1, adelante ? HIGH : LOW);
  digitalWrite(PIN_IN2, adelante ? LOW : HIGH);
  pwmEscribir(duty);
}

float pwmParaRPM(float r) {
  if (r <= 0) return 0;
  return PWM_MIN_MOV + r / RPM_MAX * (PWM_MAX - PWM_MIN_MOV);
}

// ============================================================
//                     PI DE VELOCIDAD
// ============================================================
float control(float ref, float medida, float dt) {
  float ff = pwmParaRPM(ref);
  if (!usarEncoder) return ff;
  float e = ref - medida;
  float iNew = integ + Ki * e * dt;
  float u = ff + Kp * e + iNew;
  if (u > PWM_MAX) { u = PWM_MAX; if (e < 0) integ = iNew; }
  else if (u < 0)  { u = 0;       if (e > 0) integ = iNew; }
  else integ = iNew;
  return u;
}

// ============================================================
//                    PI DE CORRIENTE / PAR
// ============================================================
// Conversión par (mNm) <-> corriente (mA)
float corrienteATorque(float corriente_mA) {
  if (ACS_KT <= 0) return 0;
  return corriente_mA * ACS_KT / 1000.0f;  // tau(mNm) = I(mA) * Kt(mNm/A) / 1000
}

float torqueACorriente(float torque_mNm) {
  if (ACS_KT <= 0) return 0;
  return torque_mNm * 1000.0f / ACS_KT;    // I(mA) = tau(mNm) * 1000 / Kt(mNm/A)
}

// PI de corriente: ref_mA y medida_mA en mA, devuelve PWM (-1023..1023)
float controlCorriente(float ref_mA, float medida_mA, float dt) {
  float e = ref_mA - medida_mA;
  float iNew = integ_I + Ki_I * e * dt;
  float u = Kp_I * e + iNew;   // Sin feedforward en lazo de corriente
  
  // Anti-windup
  if (u > PWM_MAX) { u = PWM_MAX; if (e < 0) integ_I = iNew; }
  else if (u < -PWM_MAX) { u = -PWM_MAX; if (e > 0) integ_I = iNew; }
  else integ_I = iNew;
  
  return u;
}

// ============================================================
//                         PERFILES
// ============================================================
float gauss01() {                                 // ruido blanco normal (media 0, desviación 1)
  float u1 = (random(1, 1000001)) / 1000001.0f;
  float u2 = (random(0, 1000000)) / 1000000.0f;
  return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI * u2);
}

// Referencia de velocidad (RPM) del perfil en el tiempo t (s). A = amplitud, T = duración.
float refPerfil(float t) {
  float r = 0;
  switch (perfil) {
    case P_CONST:   r = pA; break;
    case P_RAMPA:   r = pA * t / pT; break;                                   // 0 -> A lineal
    case P_TRAP: {                                                            // sube, se mantiene, baja
      float ta = (p3 > 0) ? p3 : pT / 4;
      if (t < ta)            r = pA * t / ta;
      else if (t < pT - ta)  r = pA;
      else                   r = pA * (pT - t) / ta;
      break;
    }
    case P_SENO: {                                                            // de 0 a A, empieza en 0
      float f = (p3 > 0) ? p3 : 0.2f;
      r = pA / 2 * (1 - cosf(2 * PI * f * t));
      break;
    }
    case P_ESCALON: {                                                         // escalera de n escalones
      int n = (p3 >= 1) ? (int)p3 : 5;
      int k = min(n, (int)(t / (pT / n)) + 1);
      r = pA * k / n;
      break;
    }
    case P_EXP: {                                                             // A(1 - e^(-t/tau))
      float tau = (p3 > 0) ? p3 : pT / 5;
      r = pA * (1 - expf(-t / tau));
      break;
    }
    case P_GAUSS: {                                                           // campana centrada
      float sg = (p3 > 0) ? p3 : pT / 8;
      float x = t - pT / 2;
      r = pA * expf(-(x * x) / (2 * sg * sg));
      break;
    }
    case P_SIERRA: {                                                          // sube de 0 a A y cae
      float P = (p3 > 0) ? p3 : pT / 4;
      r = pA * fmodf(t, P) / P;
      break;
    }
    case P_RUIDO: {                                                           // A + ruido blanco
      float amp = (p3 > 0) ? p3 : pA * 0.2f;
      uint32_t ahora = millis();
      if (ahora - tRuido >= 100) { tRuido = ahora; ruidoValor = amp * gauss01(); }  // cambia cada 100 ms
      r = pA + ruidoValor;
      break;
    }
    default: r = 0;
  }
  return constrain(r, 0.0f, RPM_MAX);
}

void iniciarPerfil(TipoPerfil tp, float A, float T, float x3) {
  perfil = tp; pA = constrain(A, 0.0f, RPM_MAX); pT = max(1.0f, T); p3 = x3;
  modoPos = false; moviendo = false; vCmd = 0; estCal = CAL_NO;
  refTeclado = 0; refRampa = 0; integ = 0; refAnterior = 0;
  tPerfil0 = millis(); tRuido = 0;
  Serial.printf("# PERFIL_INICIO,%s,%.1f,%.1f,%.2f\n", NOMBRE_PERFIL[tp], pA, pT, p3);
}
void terminarPerfil(const char *motivo) {
  if (perfil == P_NADA) return;
  Serial.printf("# PERFIL_FIN,%s,%s\n", NOMBRE_PERFIL[perfil], motivo);
  refRampa = refAplicada; refTeclado = 0;     // baja suave con la rampa
  perfil = P_NADA;
}

// ============================================================
//                   AUTOCALIBRACIÓN CON FC-51
// ============================================================
void pararTodo() {
  refTeclado = 0; refRampa = 0; integ = 0; moviendo = false; vCmd = 0;
  if (perfil != P_NADA) terminarPerfil("parado");
  estCal = CAL_NO;
}

void iniciarCal(EstadoCal tipo) {
  if (!usarEncoder) { Serial.println("# Necesito el encoder para calibrar"); return; }
  pararTodo();
  modoPos = false; estCal = tipo; flancosCal = 0; tCal = millis(); inicioCal = leerEncoder();
  Serial.println(tipo == CAL_AUTO ? "# AUTOCAL: mido 2 vueltas con el sensor y REGRESO a donde estaba (ese es tu 0)"
                                  : "# Buscando el cero con el FC-51 (centro de la marca + offset)...");
}

void guardarCal() {
  prefs.putFloat("cpr", CPR);
  prefs.putFloat("fla", FACTOR_LA);
  Serial.printf("# [CAL] Guardado: CPR=%.1f, factor lazo abierto=%.3f\n", CPR, FACTOR_LA);
}

// Termina la calibración: 'cuentaCero' pasa a ser 0° (se elige la vuelta más cercana) y va hacia allá
void finCal(long cuentaCero, const char *que) {
  long rel = leerEncoder() - cuentaCero;
  long k = lround((double)rel / CPR);
  moverCeroEncoder(cuentaCero + lround(k * (double)CPR));
  estCal = CAL_NO; integ = 0;
  modoPos = true; objetivoDeg = 0; moviendo = true; vCmd = 0; posEst = 0;
  Serial.printf("# CERO listo (%s): estoy en %.1f grados, regreso a 0 (modo posicion)\n", que, gradosEncoder());
}

// Se llama en cada ciclo mientras estCal != CAL_NO. Devuelve el PWM.
float pasoCalibracion(float dt) {
  if (millis() - tCal > 30000) {
    estCal = CAL_NO;
    Serial.println("# No vi la marca en 30 s: acerca el FC-51 a la marca o ajusta su potenciometro (prueba: t fc)");
    return 0;
  }
  if (marcaNueva) {
    // descarta rebotes: la marca debe estar al menos 1/4 de vuelta después de la anterior
    if (flancosCal > 0 && labs(ultimaMarca - flancoCal[flancosCal - 1]) < 300) return control(VEL_CAL, rpm, dt);
    flancoCal[flancosCal++] = ultimaMarca;
    Serial.printf("# Marca %d: centro en cuenta %ld (ancho %.1f grados)\n", flancosCal, ultimaMarca, anchoMarcaDeg);

    if (estCal == CAL_CERO) {
      finCal(ultimaMarca + lround(OFFSET_DEG / 360.0 * CPR), "sensor + offset");
      return 0;
    }
    if (estCal == CAL_AUTO && flancosCal >= 3) {
      float nuevo = fabsf((float)(flancoCal[2] - flancoCal[0])) / 2.0f;
      if (nuevo < 300 || nuevo > 50000) {
        Serial.printf("# AUTOCAL fallo: midio %.0f cuentas por vuelta (no tiene sentido)\n", nuevo);
      } else {
        Serial.printf("# AUTOCAL listo: CPR %.1f -> %.1f\n", CPR, nuevo);
        CPR = nuevo; FACTOR_LA = 1.0; guardarCal();
      }
      finCal(inicioCal, "posicion inicial");
      return 0;
    }
  }
  return control(VEL_CAL, rpm, dt);
}

// ============================================================
//                        COMANDOS
// ============================================================
void imprimirEstado() {
  Serial.printf("# MODO %s | %s | rampa=%.0f | PWM min=%d | vel. posicion=%.0f RPM\n",
                perfil != P_NADA ? "PERFIL" : modoPos ? "POSICION" : "VELOCIDAD",
                usarEncoder ? "con encoder" : "LAZO ABIERTO (aproximado)", RAMPA, PWM_MIN_MOV, VEL_POS);
  Serial.printf("# [CAL] CPR=%.1f | factor lazo abierto=%.3f | autocal al encender=%d | offset sensor=%.1f grados\n",
                CPR, FACTOR_LA, autoInicio, OFFSET_DEG);
  if (hayMarca) Serial.printf("# Ultima marca del sensor: %.1f grados (ancho %.1f)\n", ultimaMarca / CPR * 360.0f, anchoMarcaDeg);
  Serial.printf("# ACS712: %s  cero %.0f mV  sens %.1f mV/A  %.0f mA (limite %.0f mA) | FC-51: %s | LCD: %s | motor invertido: %s\n",
                corrOk ? "OK" : "REVISA", ACS_CERO_MV_CAL, ACS_MV_POR_A_CAL, miliamps, I_LIM,
                digitalRead(PIN_SENSOR) == LOW ? "DETECTA" : "libre", lcdOk ? "OK" : "no",
                motorInvertido ? "si" : "no");
  Serial.printf("# Kt: %.1f mNm/A | Telemetria: formato %d (0 CSV, 1 Arduino, 2 Teleplot), cada %d ms\n", ACS_KT, formatoTx, periodoTx);
}

void imprimirAyuda() {
  Serial.println("# ================= COMANDOS (escribe y presiona Enter) =================");
  Serial.println("# MODOS:    v = velocidad | p = posicion | s = parar");
  Serial.println("#           velocidad: 60 = 60 RPM     posicion: 90 = girar 90 grados (-45, 360...)");
  Serial.println("# CALIBRAR: c (o boton BOOT) = calibrar: mide CPR y regresa a donde estaba (pon el brazo en 0 antes)");
  Serial.println("# CERO:     r o z = contador de grados a 0 | cero = ir al 0 con el sensor (+offset)");
  Serial.println("#           of = aprender offset | of 10 = offset a mano | ai 1/0 = calibrar solo al encender");
  Serial.println("#           cal + ok = calibrar a mano | re <grados reales> | borrar");
  Serial.println("# MONITOR:  m = sensores en texto en tiempo real (m otra vez = apagar)");
  Serial.println("# GRAFICAS: tx 50 = mandar datos | tx 0 = apagar | fm 0/1/2 = graficar.py / Arduino / Teleplot");
  Serial.println("# PERFILES: pf <tipo> [A rpm] [T s] [extra]   (ej. pf trap 100 10)");
  Serial.println("#           const | rampa | trap [t_acel] | seno [f Hz] | escalon [n] | exp [tau]");
  Serial.println("#           gauss [sigma] | sierra [periodo] | ruido [amplitud]");
  Serial.println("#           pa 100 = amplitud | pt 10 = duracion | px 2 = extra | perf = ver valores");
  Serial.println("# PRUEBAS:  t todo | t i2c | t lcd | t acs | t enc | t fc | t motor   (s = salir)");
  Serial.println("# MOTOR:    x = invertir sentido | ac = cero del ACS712 (motor parado)");
  Serial.println("# ACS712:   acscal <mA> = calibrar sensibilidad (ej. acscal 1000 con 1A) | acsof <mV> = offset cero");
  Serial.println("# PAR/CORR: tc = modo par (mNm) | ti = modo corriente (mA) | s = parar");
  Serial.println("# PAR:      kt <mNm/A> = constante de par motor (ej. kt 12.5) | kpi <val> | kii <val> = PI corriente");
  Serial.println("# AJUSTES:  pm ra vp kp ki il  (ej. kp 2, il 1500)");
  Serial.println("# g = estado  h = ayuda");
}

void imprimirPerfil() {
  Serial.printf("# PERFIL: A = %.1f RPM (pa) | T = %.1f s (pt) | extra = %.2f (px, 0 = automatico)\n", pA, pT, p3);
  Serial.println("#   extra: trap = t_acel s | seno = f Hz | escalon = n | exp = tau s | gauss = sigma s | sierra = periodo s | ruido = amplitud RPM");
  Serial.println("#   ejemplo: pa 120, pt 15, luego  pf trap   (o todo junto: pf trap 120 15 3)");
}

// ============================================================
//                 PRUEBAS DE CADA COMPONENTE
// ============================================================
bool pidioSalir() {
  while (Serial.available()) { char c = Serial.read(); if (c == 's' || c == 'S') return true; }
  return false;
}
const char *OKF(bool ok) { return ok ? "OK   " : "FALLA"; }

bool testI2C(bool verbose) {
  int n = 0; bool lcd = false;
  for (uint8_t d = 1; d < 127; d++) if (hayDispositivo(d)) {
    n++;
    if (d == 0x27 || d == 0x3F) lcd = true;
    if (verbose) Serial.printf("#   encontrado 0x%02X %s\n", d, (d == 0x27 || d == 0x3F) ? "<- LCD" : "");
  }
  if (verbose && !n) Serial.println("#   Nada en I2C: revisa SDA->D21, SCL->D22, VCC y GND");
  Serial.printf("# [%s] I2C: LCD %s\n", OKF(lcd), lcd ? "si" : "NO");
  return lcd;
}

bool testLCD() {
  if (!lcdOk) lcdOk = lcdInit();
  if (!lcdOk) { Serial.println("# [FALLA] LCD: no responde (revisa cables o gira el contraste)"); return false; }
  lcdSetCursor(0, 0); lcdPrint("Prueba LCD:  OK ");
  lcdSetCursor(0, 1); lcdPrint("Hola Francisco! ");
  Serial.println("# [OK   ] LCD: debe decir 'Prueba LCD: OK'. Si ves cuadros o nada, gira el tornillito de contraste");
  delay(1500);
  return true;
}

bool testACS(uint32_t ms) {
  setMotor(0); delay(200);
  calibrarCeroACS();
  Serial.printf("#   cero del ACS712 = %.0f mV (debe salir ~1667 con divisor 2/3)\n", ACS_CERO_MV_CAL);
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    leerCorriente();
    Serial.printf("#   %6.0f mV   %6.0f mA\n", acsLeerMvRaw(), miliamps);
    if (pidioSalir()) break;
    delay(300);
  }
  Serial.printf("# [%s] ACS712: %s\n", OKF(corrOk), corrOk ? "cero correcto (ruido normal +-100 mA)" :
                "el cero no esta cerca de 1667 mV: revisa VCC 5V, GND, divisor 10k/20k y OUT->D34");
  return corrOk;
}

void testEncoderMano() {
  setMotor(0);
  long c0 = leerEncoder(), ant = c0 - 1;
  Serial.println("# Gira el eje A MANO. Una vuelta completa debe dar ~CPR cuentas. (s = salir, max 30 s)");
  uint32_t t0 = millis();
  while (millis() - t0 < 30000 && !pidioSalir()) {
    long c = leerEncoder();
    if (c != ant) {
      Serial.printf("#   cuentas %6ld  = %7.1f grados   A=%d B=%d\n", c - c0, (c - c0) / CPR * 360.0f,
                    digitalRead(PIN_ENC_A), digitalRead(PIN_ENC_B));
      ant = c;
    }
    delay(80);
  }
  long tot = leerEncoder() - c0;
  Serial.printf("# [%s] Encoder: conto %ld cuentas (%.1f grados)\n", OKF(tot != 0), tot, tot / CPR * 360.0f);
}

void testFC51() {
  setMotor(0);
  Serial.println("# Pasa el brazo (o tu dedo) frente al sensor. (s = salir, max 30 s)");
  int ant = -1; long ini = 0; uint32_t t0 = millis();
  while (millis() - t0 < 30000 && !pidioSalir()) {
    int v = digitalRead(PIN_SENSOR);
    long c = leerEncoder();
    if (v != ant) {
      if (v == LOW) { ini = c; Serial.printf("#   DETECTA   en %.1f grados\n", c / CPR * 360.0f); }
      else if (ant == LOW) Serial.printf("#   libre     en %.1f grados  -> centro de la marca %.1f grados, ancho %.1f\n",
                                         c / CPR * 360.0f, (ini + c) / 2.0f / CPR * 360.0f, labs(c - ini) / CPR * 360.0f);
      ant = v;
    }
    delay(5);
  }
  Serial.println("# [INFO ] FC-51: si nunca dijo DETECTA, acercalo o gira su potenciometro (su LED se prende al detectar)");
}

bool testMotor() {
  const int PWM_T = 500;
  float maxmA = 0;
  long c0 = leerEncoder();
  Serial.println("# Motor ADELANTE 1.5 s...");
  setMotor(PWM_T);
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) { leerCorriente(); maxmA = max(maxmA, fabsf(miliamps)); delay(20); }
  setMotor(0); delay(600);
  long adelante = leerEncoder() - c0;
  c0 = leerEncoder();
  Serial.println("# Motor ATRAS 1.5 s...");
  setMotor(-PWM_T);
  t0 = millis();
  while (millis() - t0 < 1500) { leerCorriente(); maxmA = max(maxmA, fabsf(miliamps)); delay(20); }
  setMotor(0); delay(600);
  long atras = leerEncoder() - c0;

  bool encOk = labs(adelante) > 50 && labs(atras) > 50;
  bool sentidoOk = adelante > 0 && atras < 0;
  bool iOk = maxmA > 100;
  Serial.printf("#   adelante: %ld cuentas (%.0f grados) | atras: %ld cuentas (%.0f grados) | corriente max %.0f mA\n",
                adelante, adelante / CPR * 360.0f, atras, atras / CPR * 360.0f, maxmA);
  Serial.printf("# [%s] Motor + encoder: %s\n", OKF(encOk), encOk ? "gira y el encoder cuenta" :
                "el encoder casi no cuenta (revisa C1->D32, C2->D33, 3.3V, GND) o el motor no gira (quita el jumper de ENA, revisa L298N)");
  if (encOk) Serial.printf("# [%s] Sentido: %s\n", OKF(sentidoOk), sentidoOk ? "adelante = cuentas positivas" :
                           "INVERTIDO: escribe x (invierte el motor) y repite t motor");
  Serial.printf("# [%s] Corriente: %s\n", OKF(iOk), iOk ? "el ACS712 ve la corriente del motor" :
                "no ve corriente: el motor debe pasar por IP+/IP- del ACS712");
  return encOk && sentidoOk && iOk;
}

void ejecutarTest(String q) {
  pararTodo(); modoPos = false;
  setMotor(0);
  if (q == "i2c")        testI2C(true);
  else if (q == "lcd")   testLCD();
  else if (q == "acs" || q == "ina")  testACS(10000);
  else if (q == "enc")   testEncoderMano();
  else if (q == "fc" || q == "tcrt")  testFC51();
  else if (q == "motor") testMotor();
  else if (q == "todo") {
    Serial.println("# ======= PRUEBA COMPLETA =======");
    bool a = testI2C(false);
    bool b = testLCD();
    bool c = testACS(1000);
    Serial.printf("# [INFO ] FC-51 ahora: %s\n", digitalRead(PIN_SENSOR) == LOW ? "DETECTA" : "libre");
    bool d = testMotor();
    Serial.printf("# ======= RESULTADO: %s =======\n", (a && b && c && d) ? "TODO OK" :
                  "hay fallas (arriba dice cuales). Para el sensor usa: t fc");
  }
  else Serial.println("# Pruebas: t todo | t i2c | t lcd | t acs | t enc | t fc | t motor");
  setMotor(0);
  cuentaPrev = leerEncoder(); rpm = 0; integ = 0;
  objetivoDeg = posicionActual(); moviendo = false;
}

TipoPerfil perfilPorNombre(const String &n) {
  for (int i = 1; i <= (int)P_RUIDO; i++) if (n == NOMBRE_PERFIL[i]) return (TipoPerfil)i;
  if (n == "trapezoidal" || n == "trapecio") return P_TRAP;
  if (n == "senoidal" || n == "sen") return P_SENO;
  if (n == "escalonada" || n == "escalera") return P_ESCALON;
  if (n == "exponencial") return P_EXP;
  if (n == "gaussiano" || n == "gaussiana") return P_GAUSS;
  if (n == "diente" || n == "sierra") return P_SIERRA;
  if (n == "constante") return P_CONST;
  return P_NADA;
}

void leerComandos() {
  // junta las letras hasta que llegue Enter (el monitor de PlatformIO manda letra por letra)
  static String linea = "";
  bool completa = false;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (linea.length()) { completa = true; break; } }
    else if (ch == 8 || ch == 127) { if (linea.length()) linea.remove(linea.length() - 1); }   // borrar
    else if (linea.length() < 60) linea += ch;
  }
  if (!completa) return;
  String cmd = linea;
  linea = "";
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;
  if (autoPendiente && !cmd.startsWith("tx") && !cmd.startsWith("fm")) {
    autoPendiente = false; Serial.println("# Autocalibracion al encender cancelada");
  }

  // ---------- Perfiles: pf <tipo> <A> <T> [extra] ----------
  if (cmd.startsWith("pf ")) {
    String resto = cmd.substring(3); resto.trim();
    String partes[4]; int n = 0;
    while (resto.length() && n < 4) {
      int sp = resto.indexOf(' ');
      if (sp < 0) { partes[n++] = resto; break; }
      partes[n++] = resto.substring(0, sp);
      resto = resto.substring(sp + 1); resto.trim();
    }
    TipoPerfil tp = perfilPorNombre(partes[0]);
    if (tp == P_NADA) { Serial.println("# Perfil desconocido. Usa: const rampa trap seno escalon exp gauss sierra ruido"); return; }
    float A = n > 1 ? partes[1].toFloat() : pA;    // si no lo escribes, usa pa / pt / px
    float T = n > 2 ? partes[2].toFloat() : pT;
    float x = n > 3 ? partes[3].toFloat() : (n > 1 ? 0 : p3);
    iniciarPerfil(tp, A, T, x);
    return;
  }

  // ---------- Pruebas ----------
  if (cmd == "t" || cmd == "test") { ejecutarTest(""); return; }
  if (cmd.startsWith("t ")) { String q = cmd.substring(2); q.trim(); ejecutarTest(q); return; }

  // ---------- Calibrar / monitor / perfil ----------
  if (cmd == "c") { iniciarCal(CAL_AUTO); return; }
  if (cmd == "x") {
    pararTodo(); setMotor(0);
    motorInvertido = !motorInvertido; prefs.putBool("inv", motorInvertido);
    Serial.printf("# Motor invertido: %s (guardado)\n", motorInvertido ? "si" : "no");
    return;
  }
  if (cmd == "ac") {
    pararTodo(); setMotor(0); delay(300);
    calibrarCeroACS();
    Serial.printf("# ACS712: cero = %.0f mV %s\n", ACS_CERO_MV_CAL, corrOk ? "" : "(raro: deberia ser ~1667)");
    return;
  }
  if (cmd == "m") { monitorOn = !monitorOn; Serial.println(monitorOn ? "# Monitor ENCENDIDO (m = apagar)" : "# Monitor apagado"); return; }
  if (cmd == "perf") { imprimirPerfil(); return; }

  // ---------- Cero ----------
  if (cmd == "z" || cmd == "r") {
    moverCeroEncoder(leerEncoder()); posEst = 0; objetivoDeg = 0; moviendo = false; vCmd = 0;
    Serial.println("# Este punto ahora es 0 grados");
    return;
  }
  if (cmd == "of") {
    if (!hayMarca) { Serial.println("# Primero haz que el brazo pase por el sensor (ej. p y luego 360)"); return; }
    float m = ultimaMarca / CPR * 360.0f;
    m = fmodf(m, 360.0f); if (m > 180) m -= 360; if (m <= -180) m += 360;
    OFFSET_DEG = -m; prefs.putFloat("of", OFFSET_DEG);
    Serial.printf("# Offset guardado: el sensor esta a %.1f grados de tu 0 -> offset %.1f. Ahora 'cero' llega a tu 0.\n", m, OFFSET_DEG);
    return;
  }

  // ---------- Calibración ----------
  if (cmd == "autocal") { iniciarCal(CAL_AUTO); return; }
  if (cmd == "cero")    { iniciarCal(CAL_CERO); return; }
  if (cmd == "cal") {
    pararTodo();
    moverCeroEncoder(leerEncoder());
    calManual = true;
    Serial.println("# [CAL] Motor apagado. Gira el eje A MANO exactamente 1 vuelta y escribe ok");
    return;
  }
  if (cmd == "ok") {
    if (!calManual) { Serial.println("# [CAL] Primero escribe cal"); return; }
    calManual = false;
    long c = labs(leerEncoder());
    if (c < 20) { Serial.println("# [CAL] El encoder casi no conto: revisa sus cables."); return; }
    CPR = c; guardarCal();
    posEst = gradosEncoder(); objetivoDeg = posicionActual();
    return;
  }
  if (cmd == "borrar") { CPR = CPR_FABRICA; FACTOR_LA = 1.0; guardarCal(); return; }

  // ---------- Modos ----------
  if (cmd == "p") {
    pararTodo();
    modoPos = true; posEst = gradosEncoder(); objetivoDeg = posicionActual();
    Serial.println("# MODO POSICION: escribe los grados a girar (ej. 90, 180, -45)");
    return;
  }
  if (cmd == "v") {
    pararTodo(); modoPos = false; modoCorriente = false;
    Serial.println("# MODO VELOCIDAD: escribe RPM (1..130)");
    return;
  }
  if (cmd == "tc") {  // Torque Control mode (mNm)
    pararTodo(); modoPos = false; modoCorriente = true; modoTorque = true; integ_I = 0;
    torqueObjetivo = 0; corrienteObjetivo = 0;
    Serial.println("# MODO PAR: escribe objetivo en mNm (ej. 50, -30, 0)");
    Serial.printf("# Kt = %.1f mNm/A  ->  1 mNm = %.1f mA\n", ACS_KT, 1000.0f/ACS_KT);
    return;
  }
  if (cmd == "ti") {  // Current Control mode (mA direct)
    pararTodo(); modoPos = false; modoCorriente = true; modoTorque = false; integ_I = 0;
    corrienteObjetivo = 0; torqueObjetivo = 0;
    Serial.println("# MODO CORRIENTE DIRECTA: escribe objetivo en mA (ej. 500, -300, 0)");
    return;
  }
  if (cmd == "s") {
    if (perfil != P_NADA) terminarPerfil("s");
    if (estCal != CAL_NO) { estCal = CAL_NO; Serial.println("# Calibracion cancelada"); }
    if (modoPos) { moviendo = false; objetivoDeg = posicionActual(); Serial.println("# Movimiento detenido"); }
    else if (modoCorriente) { modoCorriente = false; torqueObjetivo = 0; corrienteObjetivo = 0; integ_I = 0; Serial.println("# Modo par/corriente detenido"); }
    else         { refTeclado = 0; Serial.println("# Parando con rampa"); }
    return;
  }

  // ---------- Números ----------
  char c0 = cmd.charAt(0);
  if (isDigit(c0) || ((c0 == '-' || c0 == '+') && cmd.length() > 1)) {
    float v = cmd.toFloat();
    if (perfil != P_NADA) terminarPerfil("nuevo comando");
    if (modoPos) {
      objetivoDeg = posicionActual() + v;
      moviendo = (fabsf(v) > 0);
      ultimoGiro = v;
      Serial.printf("# Girando %.1f grados%s\n", v, usarEncoder ? "" : " (aproximado, sin encoder)");
    } else if (modoCorriente) {
      // En modo corriente/par: número = objetivo
      if (modoTorque) {
        // Modo TC: v es par en mNm
        torqueObjetivo = v;
        corrienteObjetivo = torqueACorriente(torqueObjetivo);
        Serial.printf("# Par objetivo: %.1f mNm  (-> %.1f mA)\n", torqueObjetivo, corrienteObjetivo);
      } else {
        // Modo TI: v es corriente en mA
        corrienteObjetivo = v;
        torqueObjetivo = corrienteATorque(corrienteObjetivo);
        Serial.printf("# Corriente objetivo: %.1f mA  (-> %.1f mNm)\n", corrienteObjetivo, torqueObjetivo);
      }
    } else {
      refTeclado = constrain(v, 0, RPM_MAX);
      Serial.printf("# Objetivo: %.0f RPM\n", refTeclado);
    }
    return;
  }
  if (cmd == "g") { imprimirEstado(); return; }
  if (cmd == "h") { imprimirAyuda(); return; }

  // ---------- ACS712 / Torque calibration commands ----------
  if (cmd.startsWith("acscal ")) {
    float v = cmd.substring(7).toFloat();
    calibrarSensibilidadACS(v);
    return;
  }
  if (cmd.startsWith("acsof ")) {
    float v = cmd.substring(6).toFloat();
    ACS_CERO_MV_CAL = v;
    prefs.putFloat("acs0", ACS_CERO_MV_CAL);
    calibrarCeroACS();
    return;
  }
  if (cmd.startsWith("kt ")) {
    float v = cmd.substring(3).toFloat();
    ACS_KT = max(0.1f, v);
    prefs.putFloat("kt", ACS_KT);
    Serial.printf("# Kt = %.1f mNm/A (guardado)\n", ACS_KT);
    imprimirEstado();
    return;
  }
  if (cmd.startsWith("kpi ")) {
    float v = cmd.substring(4).toFloat();
    Kp_I = v; integ_I = 0;
    prefs.putFloat("kpi", Kp_I);
    Serial.printf("# Kp_I = %.3f (guardado)\n", Kp_I);
    imprimirEstado();
    return;
  }
  if (cmd.startsWith("kii ")) {
    float v = cmd.substring(4).toFloat();
    Ki_I = v; integ_I = 0;
    prefs.putFloat("kii", Ki_I);
    Serial.printf("# Ki_I = %.3f (guardado)\n", Ki_I);
    imprimirEstado();
    return;
  }

  // ---------- Ajustes "xx valor" ----------
  if (cmd.length() > 3 && cmd.charAt(2) == ' ') {
    String k = cmd.substring(0, 2);
    float v = cmd.substring(3).toFloat();
    if      (k == "pm") PWM_MIN_MOV = constrain((int)v, 0, PWM_MAX - 1);
    else if (k == "ra") RAMPA = max(1.0f, v);
    else if (k == "vp") VEL_POS = constrain(v, 1.0f, RPM_MAX);
    else if (k == "kp") Kp = v;
    else if (k == "ki") { Ki = v; integ = 0; }
    else if (k == "il") I_LIM = max(100.0f, v);
    else if (k == "tx") periodoTx = max(0, (int)v);
    else if (k == "fm") formatoTx = constrain((int)v, 0, 2);
    else if (k == "ai") { autoInicio = (v != 0); prefs.putBool("ai", autoInicio); }
    else if (k == "of") { OFFSET_DEG = v; prefs.putFloat("of", OFFSET_DEG); }
    else if (k == "pa") { pA = constrain(v, 0.0f, RPM_MAX); imprimirPerfil(); return; }
    else if (k == "pt") { pT = max(1.0f, v); imprimirPerfil(); return; }
    else if (k == "px") { p3 = max(0.0f, v); imprimirPerfil(); return; }
    else if (k == "re") {
      if (ultimoGiro == 0 || v == 0) { Serial.println("# [CAL] Primero haz un giro en modo posicion (ej. 360) y luego re <grados reales>"); return; }
      float real = fabsf(v), pedido = fabsf(ultimoGiro);
      if (usarEncoder) CPR = CPR * pedido / real;
      else             FACTOR_LA = FACTOR_LA * real / pedido;
      guardarCal();
      posEst = gradosEncoder(); objetivoDeg = posicionActual();
      ultimoGiro = 0;
      return;
    }
    // ACS712 / Torque calibration
    else if (k == "kt") { ACS_KT = max(0.1f, v); prefs.putFloat("kt", ACS_KT); Serial.printf("# Kt = %.1f mNm/A (guardado)\\n", ACS_KT); }
    else if (k == "ac") {  // acsmv / acsof - need 3+ chars to distinguish from "ac" command
      if (cmd.length() > 5 && cmd.charAt(5) == ' ') {
        String k3 = cmd.substring(0, 5);
        float v3 = cmd.substring(6).toFloat();
        if (k3 == "acs_m") { ACS_MV_POR_A_CAL = max(1.0f, v3); prefs.putFloat("acs_mv_a", ACS_MV_POR_A_CAL); Serial.printf("# ACS mV/A = %.1f (guardado)\\n", ACS_MV_POR_A_CAL); }
        else if (k3 == "acs_o") { ACS_CERO_MV_CAL = v3; prefs.putFloat("acs0", ACS_CERO_MV_CAL); calibrarCeroACS(); }
        else { Serial.println("# Comando no reconocido (h = ayuda)"); return; }
      } else { Serial.println("# Uso: acsmv <mV/A>  o  acsof <mV>"); return; }
    }
    else { Serial.println("# Comando no reconocido (h = ayuda)"); return; }
    imprimirEstado();
    return;
  }
  Serial.println("# Comando no reconocido (h = ayuda)");
}

// ============================================================
//                       LCD y TELEMETRÍA
// ============================================================
void actualizarLCD(float u) {
  if (!lcdOk) return;
  char l1[17], l2[17];
  if (calManual) {
    snprintf(l1, sizeof(l1), "CAL: 1 vuelta   ");
    snprintf(l2, sizeof(l2), "Cuentas:%8ld", labs(leerEncoder()));
  } else if (estCal != CAL_NO) {
    snprintf(l1, sizeof(l1), "%-16s", estCal == CAL_AUTO ? "AUTOCALIBRANDO" : "BUSCANDO CERO");
    snprintf(l2, sizeof(l2), "Marcas: %d       ", flancosCal);
  } else if (perfil != P_NADA) {
    snprintf(l1, sizeof(l1), "%-7s r:%6.1f", NOMBRE_PERFIL[perfil], refAplicada);
    snprintf(l2, sizeof(l2), "rpm:%5.1f %4.0fmA", rpm, miliamps);
  } else if (modoCorriente) {
    if (modoTorque) {
      snprintf(l1, sizeof(l1), "Par Obj:%7.1f", torqueObjetivo);
      snprintf(l2, sizeof(l2), "Par Est:%7.1f", torqueEstimado);
    } else {
      snprintf(l1, sizeof(l1), "I  Obj:%7.1f", corrienteObjetivo);
      snprintf(l2, sizeof(l2), "I  Est:%7.1f", miliamps);
    }
  } else if (modoPos) {
    snprintf(l1, sizeof(l1), "Obj:%8.1f gr ", objetivoDeg);
    snprintf(l2, sizeof(l2), "Pos:%8.1f%s", posicionActual(), usarEncoder ? " gr " : " LA ");
  } else {
    snprintf(l1, sizeof(l1), "SP (rpm):%7.0f", refRampa);
    snprintf(l2, sizeof(l2), "PV:%5.1f %5.0fmA", rpm, miliamps);
  }
  lcdSetCursor(0, 0); lcdPrint(l1);
  lcdSetCursor(0, 1); lcdPrint(l2);
}

int modoNumero() {
  if (estCal != CAL_NO) return 3;
  if (perfil != P_NADA) return 2;
  if (modoCorriente) return 4;  // 4 = modo corriente/par
  return modoPos ? 1 : 0;
}

void enviarTelemetria(float u, int sens) {
  float pos = posicionActual();
  int s = (sens == LOW) ? 1 : 0;
  if (formatoTx == 0) {
    // D,t_ms,modo,ref_rpm,rpm,obj_deg,pos_deg,pwm,mA,V,sensor,acel_ref,tau_obj,tau_est,I_obj,I_est
    Serial.printf("D,%lu,%d,%.2f,%.2f,%.2f,%.2f,%.0f,%.1f,%.3f,%d,%.2f,%.2f,%.2f,%.1f,%.1f\n",
                  (unsigned long)millis(), modoNumero(), refAplicada, rpm, objetivoDeg, pos, u,
                  miliamps, voltios, s, aceleracion,
                  torqueObjetivo, torqueEstimado, corrienteObjetivo, miliamps);
  } else if (formatoTx == 1) {
    if (modoPos) Serial.printf("obj:%.1f,pos:%.1f,pwm:%.0f,mA:%.0f\n", objetivoDeg, pos, u, miliamps);
    else if (modoCorriente) Serial.printf("tau_obj:%.1f,tau_est:%.1f,I_obj:%.1f,I_est:%.1f,pwm:%.0f\n", torqueObjetivo, torqueEstimado, corrienteObjetivo, miliamps, u);
    else         Serial.printf("ref:%.1f,rpm:%.1f,pwm:%.0f,mA:%.0f,acel:%.1f\n", refAplicada, rpm, u, miliamps, aceleracion);
  } else {
    Serial.printf(">ref:%.2f\n>rpm:%.2f\n>pos:%.2f\n>obj:%.2f\n>pwm:%.0f\n>mA:%.1f\n>V:%.2f\n>sensor:%d\n>acel:%.2f\n",
                  refAplicada, rpm, pos, objetivoDeg, u, miliamps, voltios, s, aceleracion);
    Serial.printf(">tau_obj:%.2f\n>tau_est:%.2f\n>I_obj:%.1f\n>I_est:%.1f\n",
                  torqueObjetivo, torqueEstimado, corrienteObjetivo, miliamps);
  }
}

// ============================================================
//                          SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  delay(300);

  prefs.begin("pendulo2", false);   // nombre nuevo: empieza limpio con el CPR de este motor
  CPR             = prefs.getFloat("cpr", CPR_FABRICA);
  FACTOR_LA       = prefs.getFloat("fla", 1.0);
  autoInicio      = prefs.getBool("ai", false);
  OFFSET_DEG      = prefs.getFloat("of", 0.0);
  motorInvertido  = prefs.getBool("inv", false);
  ACS_CERO_MV_CAL = prefs.getFloat("acs0", ACS_CERO_MV_NOMINAL);
  ACS_MV_POR_A_CAL = prefs.getFloat("acs_mv_a", ACS_MV_POR_A_NOMINAL);
  ACS_KT          = prefs.getFloat("kt", 10.0);
  Kp_I            = prefs.getFloat("kpi", 0.5);
  Ki_I            = prefs.getFloat("kii", 10.0);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pwmIniciar();
  setMotor(0);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  encState = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), isrEncoder, CHANGE);
  pinMode(PIN_SENSOR, INPUT);
  pinMode(PIN_BOOT, INPUT_PULLUP);
  sensCrudo = sensEstable = digitalRead(PIN_SENSOR);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  lcdOk = lcdInit();

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_ACS, ADC_11db);   // rango ~0..3.1 V
  delay(200);
  calibrarCeroACS();                            // motor parado
  randomSeed(micros() ^ (uint32_t)(ACS_CERO_MV_CAL * 10));

  Serial.println("\n# ===== PENDULO PID (PlatformIO) =====");
  Serial.printf("# LCD: %s | ACS712: %s (cero %.0f mV, sens %.1f mV/A @ADC)\n", 
                lcdOk ? "OK" : "no conectada",
                corrOk ? "OK" : "REVISA (cero fuera de rango)", 
                ACS_CERO_MV_CAL, ACS_MV_POR_A_CAL);
  imprimirAyuda();
  imprimirEstado();

  if (autoInicio) {
    autoPendiente = true; tAutoInicio = millis();
    Serial.println("# Autocalibracion en 3 s (escribe s para cancelar, ai 0 para no hacerlo al encender)");
  } else {
    Serial.println("# LISTO. Pon el brazo en tu 0 y escribe  c  (o presiona el boton BOOT) para calibrar.");
  }
}

// ============================================================
//                           LOOP
// ============================================================
void loop() {
  static uint32_t tPrev = millis(), tPrint = 0, tLcd = 0, tSinSenal = 0, tIna = 0, tSobreI = 0;

  uint32_t ahora = millis();
  if (ahora - tPrev < TS_MS) return;
  float dt = (ahora - tPrev) / 1000.0f;
  if (dt > 0.1f) dt = TS_MS / 1000.0f;          // después de una prueba larga
  tPrev = ahora;

  leerComandos();

  // ---------- mediciones ----------
  long cuenta = leerEncoder();
  long delta = cuenta - cuentaPrev;
  cuentaPrev = cuenta;
  rpm += ALPHA_RPM * (fabsf((delta / CPR) / dt * 60.0f) - rpm);
  if (ahora - tIna >= 20) { tIna = ahora; leerCorriente(); }

  // sensor FC-51 con antirrebote (3 lecturas iguales = 30 ms); la marca vale en su CENTRO
  int lectura = digitalRead(PIN_SENSOR);
  marcaNueva = false;
  if (lectura != sensCrudo) { sensCrudo = lectura; sensCuenta = 0; cuentaCambio = cuenta; }
  else if (sensCrudo != sensEstable && ++sensCuenta >= 3) {
    sensEstable = sensCrudo;
    if (sensEstable == LOW) { cuentaIniMarca = cuentaCambio; iniValido = true; }
    else if (iniValido) {                                     // terminó de pasar la marca
      long ancho = labs(cuentaCambio - cuentaIniMarca);
      iniValido = false;
      if (ancho > 0 && ancho < CPR / 4) {
        ultimaMarca = (cuentaIniMarca + cuentaCambio) / 2;
        anchoMarcaDeg = ancho / CPR * 360.0f;
        hayMarca = true; marcaNueva = true;
      }
    }
  }

  // ---------- botón BOOT: inicia la calibración ----------
  static uint32_t tBoot = 0; static bool bootSuelto = true;
  if (digitalRead(PIN_BOOT) == LOW) {
    if (!tBoot) tBoot = ahora;
    if (bootSuelto && ahora - tBoot > 50) {
      bootSuelto = false;
      if (estCal == CAL_NO) { Serial.println("# Boton BOOT: calibrando desde aqui"); iniciarCal(CAL_AUTO); }
    }
  } else { tBoot = 0; bootSuelto = true; }

  // ---------- autocalibración al encender ----------
  if (autoPendiente) {
    if (ahora - tAutoInicio > 3000) {
      autoPendiente = false;
      iniciarCal(CAL_AUTO);
    }
  }

  // ---------- calibración a mano: motor apagado ----------
  if (calManual) {
    setMotor(0);
    if (ahora - tLcd >= 250) { tLcd = ahora; actualizarLCD(0); }
    return;
  }

  float u = 0;
  refAplicada = 0;

  if (estCal != CAL_NO) {
    // ================= AUTOCAL / BUSCAR CERO =================
    u = pasoCalibracion(dt);
    refAplicada = (estCal != CAL_NO) ? VEL_CAL : 0;

  } else if (perfil != P_NADA) {
    // ================= PERFIL =================
    float t = (ahora - tPerfil0) / 1000.0f;
    if (t >= pT) { terminarPerfil("completo"); }
    else {
      refAplicada = refPerfil(t);
      u = (refAplicada > 0) ? control(refAplicada, rpm, dt) : 0;
      if (refAplicada <= 0) integ = 0;
    }

  } else if (modoCorriente) {
    // ================= CONTROL DE CORRIENTE / PAR =================
    leerCorriente();  // Asegurar corriente actualizada
    torqueEstimado = corrienteATorque(miliamps);
    // corrienteObjetivo ya viene seteado por el usuario (tc: calculado de torque, ti: directo)
    
    float u_corr = controlCorriente(corrienteObjetivo, miliamps, dt);
    u = u_corr;
    refAplicada = torqueObjetivo;  // Para telemetría: mostrar par objetivo

  } else if (modoPos) {
    // ================= POSICIÓN =================
    float pos = posicionActual();
    float err = objetivoDeg - pos;
    float vDes = 0;
    if (moviendo) {
      if (usarEncoder) {
        if (fabsf(err) < TOL_DEG) { moviendo = false; Serial.printf("# Llego: %.1f grados\n", pos); }
        else {
          vDes = constrain(KP_POS * err, -VEL_POS, VEL_POS);
          if (fabsf(vDes) < VEL_MIN_POS) vDes = (err > 0 ? VEL_MIN_POS : -VEL_MIN_POS);
        }
      } else {
        if (fabsf(err) < 0.5f) { moviendo = false; Serial.printf("# Llego (aprox.): %.1f grados\n", pos); }
        else vDes = (err > 0 ? VEL_POS : -VEL_POS);
      }
    }
    // si el error crece en vez de bajar, el encoder cuenta al revés: para y avisa
    static float errMin = 1e9;
    if (!moviendo) errMin = 1e9;
    else if (usarEncoder) {
      errMin = min(errMin, fabsf(err));
      if (fabsf(err) > errMin + 45) {
        moviendo = false; vDes = 0; errMin = 1e9;
        Serial.println("# PARADO: me alejo del objetivo. El motor gira al reves del encoder: escribe x y vuelve a intentar");
      }
    }
    if (usarEncoder) {
      float paso = RAMPA * dt;
      if (vCmd < vDes) vCmd = min(vCmd + paso, vDes);
      else if (vCmd > vDes) vCmd = max(vCmd - paso, vDes);
      if (!moviendo) vCmd = 0;
    } else {
      vCmd = vDes;
      float avance = vCmd * 6.0f * dt * FACTOR_LA;
      if (fabsf(avance) > fabsf(err)) avance = err;
      posEst += avance;
    }
    static int signoAnt = 0;
    int signo = (vCmd > 0) ? 1 : (vCmd < 0 ? -1 : 0);
    if (signo != signoAnt) integ = 0;                  // cambia de sentido: reinicia el integral
    signoAnt = signo;
    if (signo == 0) u = 0;
    else if (usarEncoder) u = signo * control(fabsf(vCmd), rpm, dt);   // lazo cerrado: empuja hasta que se mueva
    else u = signo * pwmParaRPM(fabsf(vCmd));
    refAplicada = vCmd;

  } else {
    // ================= VELOCIDAD =================
    float paso = RAMPA * dt;
    if (refRampa < refTeclado) refRampa = min(refRampa + paso, refTeclado);
    else if (refRampa > refTeclado) refRampa = max(refRampa - paso, refTeclado);
    u = (refRampa > 0) ? control(refRampa, rpm, dt) : 0;
    if (refRampa <= 0) integ = 0;
    refAplicada = refRampa;
  }

  aceleracion = (refAplicada - refAnterior) / dt;     // RPM/s de la referencia
  refAnterior = refAplicada;

  // ---------- encoder sin señal -> lazo abierto ----------
  if (usarEncoder && fabsf(u) > PWM_MIN_MOV + 100 && labs(delta) == 0) {
    if (tSinSenal == 0) tSinSenal = ahora;
    if (ahora - tSinSenal > 1500) {
      usarEncoder = false; integ = 0; posEst = gradosEncoder();
      if (estCal != CAL_NO) { estCal = CAL_NO; u = 0; Serial.println("# Calibracion cancelada: el encoder no cuenta"); }
      Serial.println("# Encoder sin senal -> sigo en LAZO ABIERTO (aproximado)");
    }
  } else if (labs(delta) > 0) tSinSenal = 0;

  // ---------- protección de corriente (ACS712) ----------
  if (corrOk) {
    if (fabsf(miliamps) > I_LIM) {
      if (!tSobreI) tSobreI = ahora;
      if (ahora - tSobreI > 500) {
        u = 0; pararTodo(); objetivoDeg = posicionActual();
        Serial.printf("# SOBRECORRIENTE (%.0f mA): motor parado\n", miliamps);
        tSobreI = 0;
      }
    } else tSobreI = 0;
  }

  setMotor(u);

  // ---------- telemetría ----------
  int periodo = 0;                                   // con tx 0 no manda datos (la terminal no se mueve)
  if (periodoTx > 0) periodo = (perfil != P_NADA || estCal != CAL_NO) ? PERIODO_TX_PERFIL : periodoTx;
  if (periodo > 0 && ahora - tPrint >= (uint32_t)periodo) {
    tPrint = ahora;
    enviarTelemetria(u, sensEstable);
  }
  if (ahora - tLcd >= 250) { tLcd = ahora; actualizarLCD(u); }

  // ---------- monitor de sensores en texto ----------
  static uint32_t tMon = 0;
  if (monitorOn && ahora - tMon >= 300) {
    tMon = ahora;
    Serial.printf("# RPM %6.1f | Pos %8.1f gr (obj %7.1f) | Sensor %-7s | %5.2f V | %5.0f mA | %4.1f W | PWM %5.0f | %s\n",
                  rpm, posicionActual(), objetivoDeg, sensEstable == LOW ? "DETECTA" : "libre",
                  voltios, miliamps, voltios * miliamps / 1000.0f, u,
                  estCal != CAL_NO ? "CALIBRANDO" : perfil != P_NADA ? NOMBRE_PERFIL[perfil] : modoPos ? "POSICION" : "VELOCIDAD");
  }
}

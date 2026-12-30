// ============================================================
//   SISTEMA DE CONTROL DE INVERNADERO - ESP32-S3  (v2.14 S3)
//   Riego + Puertas + Sensores + Corriente + Pulsadores + Web
//   Compatible con ESP32 core 3.x (Arduino IDE 2.x)
//
//   CAMBIOS v2.14:
//   - Reapertura tras viento: si el viento cierra las puertas que estaban
//     abiertas, se recuerda (cerradaPorViento). Cuando el viento baja del
//     umbral menos la histeresis, las puertas se reabren si la temperatura
//     sigue por encima de (umbral - histeresis), sin esperar a volver a
//     alcanzar el umbral completo.
//   - La marca se borra con una orden manual (web/pulsador), al abrir por
//     horario o cuando las puertas vuelven a estar abiertas.
//
//   CAMBIOS v2.12:
//   - FIX CRITICO: colision de marcadores en paginaHTML() ("ONH"
//     estaba dentro de "PONH", etc.). Ahora todos los marcadores
//     llevan delimitadores %...% y no pueden solaparse.
//   - FIX: franja horaria con inicio == fin ya NO significa 24 h:
//     se trata como franja desactivada (riego y puertas).
//   - FIX: si el RTC pierde la pila, la hora se marca como NO
//     FIABLE hasta que se ajuste desde la web. Mientras tanto no
//     actua ni el riego por horario ni la ventilacion por horario.
//   - FIX: override manual separado: ordenes de la valvula solo
//     pausan el riego, ordenes de puertas solo pausan las puertas.
//   - MEJORA: pulsacion larga estando en ERROR (atasco) lanza un
//     cierre de recuperacion (autohoming).
//   - SEGURIDAD: config y ordenes ahora usan POST (no GET), lo que
//     evita cambios por simples enlaces/imagenes (CSRF) y que los
//     parametros queden en el historial.
//   - MEJORA: la web muestra aviso de hora no fiable, si la franja
//     de puertas esta activa ahora y la cuenta atras del cierre
//     temporal. El serial indica el motivo de cada movimiento.
//   - MEJORA: String de la pagina con reserve() para fragmentar
//     menos el heap.
//
//   CAMBIOS v2.13:
//   - Dos actuadores RS PRO 177-4498 en paralelo: la corriente medida
//     es la conjunta; el final solo se confirma cuando ambos dejan de
//     consumir (sus finales internos han abierto el circuito).
//   - No se confirma un final si nunca se detecto corriente de marcha.
//     Esto evita declarar un final por un sensor IS desconectado/averiado
//     que entregue permanentemente una lectura baja.
//   - Timeout de movimiento: detiene y pasa a PT_ERROR; nunca presume
//     que las puertas llegaron al extremo sin confirmacion de corriente.
//   - Timeout inicial de puertas ajustado a 9 s para la carrera de 50 mm;
//     los antiguos valores de fabrica 20+5 s se migran una sola vez.
//   - Proteccion por viento actualizada con cada lectura y aplicada en
//     el loop, no solo en el chequeo periodico de puertas.
//   - Timeout global de calibracion comprobado antes de cualquier return.
//   - Se conserva el umbral de atasco configurado por el usuario; se
//     valida que sea coherente con cMin. La escala IS depende del modulo
//     BTS7960 y debe contrastarse con la corriente real.
//
//   (Historial anterior: v2.12 correcciones web/horarios/RTC, v2.11
//    franja de puertas + pulsacion larga, v2.10 decimales anemometro,
//    v2.9 hora local, v2.8 raw suelo, v2.7 ajuste de hora web,
//    v2.6 SHT31, v2.5/2.4 anemometro.)
//
//   NOTA S3: para ver el monitor serie por el USB nativo activa
//   "USB CDC On Boot" en el menu Herramientas del IDE.
// ============================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <RTClib.h>
#include <Preferences.h>
#include <Adafruit_SHT31.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <string.h>

// ============================================================
//   PINES  (ESP32-S3)
// ============================================================
const int MOSFET_ABRIR  = 8;
const int MOSFET_CERRAR = 9;

const int BTS_RPWM = 10;
const int BTS_LPWM = 11;
const int BTS_REN  = 12;
const int BTS_LEN  = 13;

const int PIN_SUELO      = 1;    // ADC1_CH0
const int PIN_ANEMOMETRO = 2;    // reed switch, INPUT_PULLUP
const int PIN_R_IS       = 4;    // ADC1_CH3
const int PIN_L_IS       = 5;    // ADC1_CH4

const int PIN_PULSADOR_EXTERIOR = 6;
const int PIN_PULSADOR_INTERIOR = 7;

const int PIN_SDA = 16;
const int PIN_SCL = 17;

const int PWM_FREQ = 20000;
const int PWM_RES  = 8;

// Red WiFi (punto de acceso). La pagina web no pide usuario/clave.
const char* AP_SSID  = "InvernaderoESP";
const char* AP_PASS  = "CambiaMe_2026";   // minimo 8 caracteres

#define SHT31_ADDR 0x44   // cambia a 0x45 si tu modulo tiene el pin ADDR a VCC
Adafruit_SHT31 sht31 = Adafruit_SHT31();

RTC_DS3231 rtc;
WebServer server(80);
Preferences prefs;

// Prototipos
String estadoValvulaTxt();
String estadoPuertasTxt();
void guardarConfig();

// ============================================================
//   CONFIGURACIÓN PERSISTENTE
// ============================================================
int onHora = 10, onMin = 0;
int offHora = 11, offMin = 0;
int duracionValvula    = 20;
int umbralHumedad      = 40;
int histeresisHumedad  = 5;

int umbralTemperatura   = 28;
int histeresisTemp      = 2;
int umbralVientoPuertas = 15;
int histeresisViento    = 3;
int minTempMovSeg       = 180;
int tiempoRecorrido     = 6;   // valor inicial para actuador 50 mm
int margenSeguridad     = 3;   // timeout total inicial: 9 s
int velocidadPuertas    = 200;
int rampaMs             = 400;

float voltsPorAmp     = 0.085;
float corrienteMinima = 0.3;
float corrienteAtasco = 6.0;  // umbral conjunto, verificar con medicion real
int   tiempoAtascoMs  = 500;
int   reintentosAtasco = 2;

int aperturaTemporalSeg = 30;
int manualOverrideSeg = 120;

int   sueloDry = 4095;
int   sueloWet = 1200;
float mpsPorHz  = 0.0875;
float offsetMps = 0.0;
int   vientoSuavizado = 30;

int intervaloCheckRiego   = 5000;
int intervaloCheckPuertas = 5000;
int intervaloSensores     = 2000;
int intervaloWebRefresco  = 1500;

// Franja horaria de puertas (ventilacion forzada)
bool puertasPorHorario = false;
int  pOnHora  = 10, pOnMin  = 0;
int  pOffHora = 18, pOffMin = 0;

const unsigned long PULSADOR_LARGO_MS = 5000;

// ============================================================
//   ESTADOS
// ============================================================
enum EstadoValvula {
  VALV_DETENIDA_CERRADA,
  VALV_DETENIDA_ABIERTA,
  VALV_DETENIDA_INDEFINIDA,
  VALV_ABRIENDO,
  VALV_CERRANDO,
  VALV_PAUSA_ANTES_ABRIR,
  VALV_PAUSA_ANTES_CERRAR
};
EstadoValvula estadoValvula = VALV_DETENIDA_CERRADA;
unsigned long inicioMovValvula = 0;
const unsigned long DEAD_TIME_VALV = 500;

enum EstadoPuertas {
  PT_CERRADAS,
  PT_ABIERTAS,
  PT_ABRIENDO,
  PT_CERRANDO,
  PT_PAUSA_ANTES_MOVER,
  PT_ERROR
};
EstadoPuertas estadoPuertas = PT_CERRADAS;
EstadoPuertas movPendiente  = PT_CERRADAS;
unsigned long inicioMovPuertas = 0;
const unsigned long DEAD_TIME_PUERT = 50;
const unsigned long DEAD_TIME_INVERSION = 300;
const unsigned long TIEMPO_FIN_CARRERA_MS = 300;
const unsigned long TIMEOUT_SHT31_MS = 30000;
unsigned long pausaPuertasMs = DEAD_TIME_PUERT;

int reintentosRestantes = 0;
int pwmActualPuertas    = 0;

unsigned long inicioCorrienteAlta = 0;
unsigned long inicioCorrienteBaja = 0;
bool corrienteMovimientoDetectada = false; // requiere corriente real antes de aceptar fin de carrera

// Pulsadores (pulsacion larga + toggle)
unsigned long inicioPulsado1 = 0, inicioPulsado2 = 0;
bool estadoP1Anterior = HIGH, estadoP2Anterior = HIGH;
bool pulsador1Disparado = false, pulsador2Disparado = false;

unsigned long cierreTemporalEn = 0;
bool cierreTemporalPendiente = false;

// v2.12: overrides separados (riego / puertas)
struct OverrideManual {
  unsigned long hasta;
  bool flag;
};
OverrideManual ovRiego   = {0, false};
OverrideManual ovPuertas = {0, false};

int   humedadActual     = 0;
int   sueloRawActual    = 0;
float vientoActual      = 0.0;
volatile unsigned long pulsosAnemometro = 0;
volatile unsigned long ultimoPulsoUs    = 0;
unsigned long ultimaMedicionVientoMs    = 0;
const unsigned long DEBOUNCE_ANEM_US = 2000;

portMUX_TYPE muxAnem = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR isrAnemometro() {
  unsigned long ahoraUs = micros();
  if (ahoraUs - ultimoPulsoUs >= DEBOUNCE_ANEM_US) {
    pulsosAnemometro++;
    ultimoPulsoUs = ahoraUs;
  }
}

float vientoFiltrado    = 0.0;
float temperaturaActual = 0.0;
float temperaturaFiltrada = 0.0;
bool  tempInicializada  = false;
bool  vientoInicializado = false;
bool  tempValida        = false;
unsigned long ultimaTempValida = 0;
bool  vientoAlto        = false;
bool  cerradaPorViento  = false;   // v2.14: el viento cerro puertas que estaban abiertas
bool  hayMovTemp        = false;
unsigned long ultimoMovTempPuertas = 0;
float humedadAmbiente   = 0.0;
float corrienteActual   = 0.0;

bool rtcOK = false;
bool rtcHoraFiable = false;   // v2.12: false si el RTC perdio la pila y nadie ajusto la hora

bool  calibrando       = false;
int   calibFase        = 0;
float calibMin         = 999.0;
float calibMax         = 0.0;
double calibSuma       = 0.0;
unsigned long calibN   = 0;
unsigned long calibInicio = 0;

unsigned long ultimoCheckRiego   = 0;
unsigned long ultimoCheckPuertas = 0;
unsigned long ultimaLecturaSens  = 0;

// ============================================================
//   HELPERS
// ============================================================
int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline bool vencido(unsigned long t) { return (long)(millis() - t) >= 0; }

// --- Overrides ---
bool overrideActivo(OverrideManual &o) {
  if (!o.flag) return false;
  if ((long)(o.hasta - millis()) > 0) return true;
  o.flag = false;
  return false;
}
void activarOverrideMs(OverrideManual &o, unsigned long ms) {
  o.hasta = millis() + ms;
  o.flag = true;
}
int overrideRestaSeg(OverrideManual &o) {
  if (!overrideActivo(o)) return 0;
  return (int)((long)(o.hasta - millis()) / 1000);
}

// --- Hora ---
// Devuelve true si hay una hora utilizable para automatismos por horario.
bool horaUtilizable(DateTime &now) {
  if (!rtcOK || !rtcHoraFiable) return false;
  now = rtc.now();
  return now.year() >= 2024;
}

// Franja [on, off). Si on == off se considera DESACTIVADA (v2.12).
// Soporta franjas que cruzan medianoche.
bool enFranja(int hOn, int mOn, int hOff, int mOff, int minActual) {
  int minOn  = hOn  * 60 + mOn;
  int minOff = hOff * 60 + mOff;
  if (minOn == minOff) return false;
  if (minOn < minOff) return (minActual >= minOn && minActual < minOff);
  return (minActual >= minOn || minActual < minOff);
}

// ============================================================
//   PERSISTENCIA
// ============================================================
void sanearConfig() {
  if (sueloDry <= sueloWet) {
    int t = sueloDry; sueloDry = sueloWet; sueloWet = t;
    if (sueloDry == sueloWet) sueloDry = sueloWet + 100;
  }
  if (histeresisViento  >= umbralVientoPuertas) histeresisViento  = max(0, umbralVientoPuertas  - 1);
  if (histeresisTemp    >= umbralTemperatura)   histeresisTemp    = max(0, umbralTemperatura    - 1);
  if (histeresisHumedad >= umbralHumedad)       histeresisHumedad = max(0, umbralHumedad       - 1);

  // Con dos actuadores en paralelo se mide la corriente total.
  corrienteMinima = clampf(corrienteMinima, 0.05, 5.0);
  corrienteAtasco = clampf(corrienteAtasco, 1.0, 30.0);
  if (corrienteAtasco <= corrienteMinima + 0.1) {
    corrienteAtasco = min(30.0f, corrienteMinima + 0.5f);
  }
}

void cargarConfig() {
  prefs.begin("config", false);
  onHora              = prefs.getInt("onH", 10);
  onMin               = prefs.getInt("onM", 0);
  offHora             = prefs.getInt("offH", 11);
  offMin              = prefs.getInt("offM", 0);
  duracionValvula     = prefs.getInt("durV", 20);
  umbralHumedad       = prefs.getInt("uHum", 40);
  histeresisHumedad   = prefs.getInt("hHum", 5);

  umbralTemperatura   = prefs.getInt("uTemp", 28);
  histeresisTemp      = prefs.getInt("hTemp", 2);
  umbralVientoPuertas = prefs.getInt("uViento", 15);
  histeresisViento    = prefs.getInt("hVien", 3);
  minTempMovSeg       = prefs.getInt("minT", 180);
  tiempoRecorrido     = prefs.getInt("tRec", 6);
  margenSeguridad     = prefs.getInt("mSeg", 3);
  velocidadPuertas    = prefs.getInt("velP", 200);
  rampaMs             = prefs.getInt("rampP", 400);

  voltsPorAmp         = prefs.getFloat("vAmp", 0.085);
  corrienteMinima     = prefs.getFloat("cMin", 0.3);
  corrienteAtasco     = prefs.getFloat("cAtas", 6.0);
  tiempoAtascoMs      = prefs.getInt("tAtas", 500);
  reintentosAtasco    = prefs.getInt("rAtas", 2);

  aperturaTemporalSeg = prefs.getInt("aTemp", 30);
  manualOverrideSeg   = prefs.getInt("mOver", 120);

  sueloDry            = prefs.getInt("sDry", 4095);
  sueloWet            = prefs.getInt("sWet", 1200);
  mpsPorHz            = prefs.getFloat("vMps", 0.0875);
  offsetMps           = prefs.getFloat("vOff", 0.0);
  vientoSuavizado     = prefs.getInt("vWind", 30);

  intervaloCheckRiego   = prefs.getInt("iRiego", 5000);
  intervaloCheckPuertas = prefs.getInt("iPuert", 5000);
  intervaloSensores     = prefs.getInt("iSens", 2000);
  intervaloWebRefresco  = prefs.getInt("iWeb", 1500);

  puertasPorHorario = prefs.getBool("pPHor", false);
  pOnHora           = prefs.getInt("pOnH", 10);
  pOnMin            = prefs.getInt("pOnM", 0);
  pOffHora          = prefs.getInt("pOffH", 18);
  pOffMin           = prefs.getInt("pOffM", 0);

  int est = prefs.getInt("estV", 0);
  estadoValvula = (est == 1) ? VALV_DETENIDA_ABIERTA : VALV_DETENIDA_CERRADA;
  prefs.end();

  // Migrar solo los antiguos valores de fabrica de v2.12 (20 + 5 s).
  // El actuador de 50 mm tarda aprox. 3,7 s a plena carga segun la ficha;
  // 9 s deja margen amplio sin mantener un atasco durante 25 s.
  bool tiempoMigrado = false;
  if (tiempoRecorrido == 20 && margenSeguridad == 5) {
    tiempoRecorrido = 6;
    margenSeguridad = 3;
    tiempoMigrado = true;
    Serial.println("Config v2.13: timeout de puertas de fabrica ajustado a 9 s (6 + 3)");
  }

  // Se conservan los umbrales de corriente guardados por el usuario. En dos
  // actuadores en paralelo, cAtas se refiere a la corriente total del BTS7960.
  sanearConfig();
  if (tiempoMigrado) guardarConfig();
}

void guardarConfig() {
  prefs.begin("config", false);
  prefs.putInt("onH", onHora);
  prefs.putInt("onM", onMin);
  prefs.putInt("offH", offHora);
  prefs.putInt("offM", offMin);
  prefs.putInt("durV", duracionValvula);
  prefs.putInt("uHum", umbralHumedad);
  prefs.putInt("hHum", histeresisHumedad);

  prefs.putInt("uTemp", umbralTemperatura);
  prefs.putInt("hTemp", histeresisTemp);
  prefs.putInt("uViento", umbralVientoPuertas);
  prefs.putInt("hVien", histeresisViento);
  prefs.putInt("minT", minTempMovSeg);
  prefs.putInt("tRec", tiempoRecorrido);
  prefs.putInt("mSeg", margenSeguridad);
  prefs.putInt("velP", velocidadPuertas);
  prefs.putInt("rampP", rampaMs);

  prefs.putFloat("vAmp", voltsPorAmp);
  prefs.putFloat("cMin", corrienteMinima);
  prefs.putFloat("cAtas", corrienteAtasco);
  prefs.putInt("tAtas", tiempoAtascoMs);
  prefs.putInt("rAtas", reintentosAtasco);

  prefs.putInt("aTemp", aperturaTemporalSeg);
  prefs.putInt("mOver", manualOverrideSeg);

  prefs.putInt("sDry", sueloDry);
  prefs.putInt("sWet", sueloWet);
  prefs.putFloat("vMps", mpsPorHz);
  prefs.putFloat("vOff", offsetMps);
  prefs.putInt("vWind", vientoSuavizado);

  prefs.putInt("iRiego", intervaloCheckRiego);
  prefs.putInt("iPuert", intervaloCheckPuertas);
  prefs.putInt("iSens", intervaloSensores);
  prefs.putInt("iWeb", intervaloWebRefresco);

  prefs.putBool("pPHor", puertasPorHorario);
  prefs.putInt("pOnH", pOnHora);
  prefs.putInt("pOnM", pOnMin);
  prefs.putInt("pOffH", pOffHora);
  prefs.putInt("pOffM", pOffMin);
  prefs.end();
}

void guardarEstadoValvula(bool abierta) {
  prefs.begin("config", false);
  prefs.putInt("estV", abierta ? 1 : 0);
  prefs.end();
}

// ============================================================
//   SENSORES
// ============================================================
int leerHumedadSuelo() {
  long suma = 0;
  for (int i = 0; i < 10; i++) { suma += analogRead(PIN_SUELO); delayMicroseconds(100); }
  int raw = suma / 10;
  sueloRawActual = raw;
  if (sueloDry <= sueloWet) return (raw <= sueloWet) ? 100 : 0;
  int pct = map(raw, sueloDry, sueloWet, 0, 100);
  return constrain(pct, 0, 100);
}

float leerViento() {
  unsigned long ahora = millis();
  unsigned long pulsos;
  portENTER_CRITICAL(&muxAnem);
  pulsos = pulsosAnemometro;
  pulsosAnemometro = 0;
  portEXIT_CRITICAL(&muxAnem);

  unsigned long dtMs = ahora - ultimaMedicionVientoMs;
  ultimaMedicionVientoMs = ahora;
  if (dtMs == 0) return vientoActual;

  float hz = pulsos * 1000.0 / dtMs;
  float v = hz * mpsPorHz + offsetMps;
  return v < 0 ? 0 : v;
}

// Convierte la salida IS del modulo BTS7960 usando el factor medido/configurado
// en la web. voltsPorAmp depende del modulo concreto y debe calibrarse; no se
// puede asumir que todos los BTS7960 entregan la misma escala.
float leerCorriente(int pin) {
  long suma = 0;
  for (int i = 0; i < 20; i++) { suma += analogReadMilliVolts(pin); delayMicroseconds(200); }
  float voltaje = (suma / 20.0) / 1000.0;
  return voltaje / voltsPorAmp;
}

// ============================================================
//   VÁLVULA DE RIEGO
// ============================================================
void solicitarAbrirValvula() {
  if (estadoValvula == VALV_ABRIENDO || estadoValvula == VALV_DETENIDA_ABIERTA ||
      estadoValvula == VALV_PAUSA_ANTES_ABRIR) return;
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);
  estadoValvula = VALV_PAUSA_ANTES_ABRIR;
  inicioMovValvula = millis();
}

void solicitarCerrarValvula() {
  if (estadoValvula == VALV_CERRANDO || estadoValvula == VALV_DETENIDA_CERRADA ||
      estadoValvula == VALV_PAUSA_ANTES_CERRAR) return;
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);
  estadoValvula = VALV_PAUSA_ANTES_CERRAR;
  inicioMovValvula = millis();
}

void solicitarDetenerValvula() {
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);
  estadoValvula = VALV_DETENIDA_INDEFINIDA;
}

void actualizarValvula() {
  unsigned long t = millis() - inicioMovValvula;
  switch (estadoValvula) {
    case VALV_ABRIENDO:
      if (t >= (unsigned long)duracionValvula * 1000) {
        digitalWrite(MOSFET_ABRIR, LOW);
        estadoValvula = VALV_DETENIDA_ABIERTA;
        guardarEstadoValvula(true);
      }
      break;
    case VALV_CERRANDO:
      if (t >= (unsigned long)duracionValvula * 1000) {
        digitalWrite(MOSFET_CERRAR, LOW);
        estadoValvula = VALV_DETENIDA_CERRADA;
        guardarEstadoValvula(false);
      }
      break;
    case VALV_PAUSA_ANTES_ABRIR:
      if (t >= DEAD_TIME_VALV) {
        digitalWrite(MOSFET_ABRIR, HIGH);
        estadoValvula = VALV_ABRIENDO;
        inicioMovValvula = millis();
      }
      break;
    case VALV_PAUSA_ANTES_CERRAR:
      if (t >= DEAD_TIME_VALV) {
        digitalWrite(MOSFET_CERRAR, HIGH);
        estadoValvula = VALV_CERRANDO;
        inicioMovValvula = millis();
      }
      break;
    default: break;
  }
}

void checkRiego() {
  if (overrideActivo(ovRiego)) return;

  DateTime now;
  if (!horaUtilizable(now)) return;   // sin hora fiable no se riega

  int minActual = now.hour() * 60 + now.minute();
  bool dentro = enFranja(onHora, onMin, offHora, offMin, minActual);

  bool abierta = (estadoValvula == VALV_DETENIDA_ABIERTA || estadoValvula == VALV_ABRIENDO);

  if (!dentro) {
    solicitarCerrarValvula();
    return;
  }
  if (!abierta && humedadActual < (umbralHumedad - histeresisHumedad)) {
    solicitarAbrirValvula();
  } else if (abierta && humedadActual > (umbralHumedad + histeresisHumedad)) {
    solicitarCerrarValvula();
  }
}

// ============================================================
//   PUERTAS (BTS7960)
// ============================================================
void puertasDetener() {
  ledcWrite(BTS_RPWM, 0);
  ledcWrite(BTS_LPWM, 0);
  digitalWrite(BTS_REN, LOW);
  digitalWrite(BTS_LEN, LOW);
  inicioCorrienteAlta = 0;
  inicioCorrienteBaja = 0;
  corrienteMovimientoDetectada = false;
}

bool puertasAbiertasOAbriendo() {
  return estadoPuertas == PT_ABIERTAS || estadoPuertas == PT_ABRIENDO ||
         (estadoPuertas == PT_PAUSA_ANTES_MOVER && movPendiente == PT_ABRIENDO);
}

void puertasSolicitarMover(bool abrir) {
  EstadoPuertas destino       = abrir ? PT_ABIERTAS : PT_CERRADAS;
  EstadoPuertas moviendoHacia = abrir ? PT_ABRIENDO : PT_CERRANDO;

  if (estadoPuertas == destino) return;
  if (estadoPuertas == moviendoHacia) return;
  if (estadoPuertas == PT_PAUSA_ANTES_MOVER && movPendiente == moviendoHacia) return;
  if (estadoPuertas == PT_ERROR && abrir) return;

  bool invirtiendo = (estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO);
  puertasDetener();
  pausaPuertasMs = invirtiendo ? DEAD_TIME_INVERSION : DEAD_TIME_PUERT;
  movPendiente  = moviendoHacia;
  estadoPuertas = PT_PAUSA_ANTES_MOVER;
  inicioMovPuertas = millis();
}

void puertasAbrir()  { puertasSolicitarMover(true); }
void puertasCerrar() { puertasSolicitarMover(false); }

void puertasEscribirPWM(int duty) {
  pwmActualPuertas = constrain(duty, 0, velocidadPuertas);
  if (estadoPuertas == PT_ABRIENDO) {
    ledcWrite(BTS_LPWM, 0);
    ledcWrite(BTS_RPWM, pwmActualPuertas);
  } else {
    ledcWrite(BTS_RPWM, 0);
    ledcWrite(BTS_LPWM, pwmActualPuertas);
  }
}

void moverMotorPuertas(bool abriendo) {
  digitalWrite(BTS_REN, HIGH);
  digitalWrite(BTS_LEN, HIGH);
  pwmActualPuertas = 0;
  inicioCorrienteAlta = 0;
  inicioCorrienteBaja = 0;
  corrienteMovimientoDetectada = false;
  ledcWrite(BTS_LPWM, 0);
  ledcWrite(BTS_RPWM, 0);
  if (abriendo) {
    estadoPuertas = PT_ABRIENDO;
    Serial.println("Puertas ABRIENDO");
  } else {
    estadoPuertas = PT_CERRANDO;
    Serial.println("Puertas CERRANDO");
  }
  inicioMovPuertas = millis();
}

void actualizarPuertas() {
  if (estadoPuertas == PT_PAUSA_ANTES_MOVER) {
    if (millis() - inicioMovPuertas >= pausaPuertasMs) {
      moverMotorPuertas(movPendiente == PT_ABRIENDO);
    }
    return;
  }

  if (estadoPuertas != PT_ABRIENDO && estadoPuertas != PT_CERRANDO) return;

  unsigned long transcurrido = millis() - inicioMovPuertas;

  if (rampaMs > 0) {
    if (pwmActualPuertas < velocidadPuertas) {
      int duty = map(min(transcurrido, (unsigned long)rampaMs), 0, rampaMs, 0, velocidadPuertas);
      puertasEscribirPWM(duty);
    }
  } else if (pwmActualPuertas != velocidadPuertas) {
    puertasEscribirPWM(velocidadPuertas);
  }

  unsigned long tiempoMax = (unsigned long)(tiempoRecorrido + margenSeguridad) * 1000UL;
  int pinIS = (estadoPuertas == PT_ABRIENDO) ? PIN_R_IS : PIN_L_IS;
  corrienteActual = leerCorriente(pinIS);

  // No evaluar corriente durante el arranque/rampa. Se exige haber
  // observado corriente de marcha antes de interpretar una caida como
  // final de carrera: ambos actuadores comparten el BTS7960 y su medida.
  unsigned long guardCorrienteMs = (unsigned long)max(0, rampaMs) + 500UL;
  bool corrienteEstable = transcurrido >= guardCorrienteMs;

  if (corrienteEstable && corrienteActual >= corrienteMinima) {
    corrienteMovimientoDetectada = true;
  }

  // Sobrecorriente: se evalua sobre la corriente TOTAL de ambos actuadores.
  // cAtas es el umbral configurado para la corriente total; calibrarlo con la lectura real del modulo.
  if (corrienteEstable && corrienteActual > corrienteAtasco) {
    if (inicioCorrienteAlta == 0) inicioCorrienteAlta = millis();
    else if (millis() - inicioCorrienteAlta >= (unsigned long)tiempoAtascoMs) {
      bool eraAbriendo = (estadoPuertas == PT_ABRIENDO);
      float corrienteFallo = corrienteActual;
      puertasDetener();
      Serial.printf("ATASCO/sobrecorriente: %.2f A (umbral %.2f A)\n",
                    corrienteFallo, corrienteAtasco);
      if (reintentosRestantes > 0) {
        reintentosRestantes--;
        Serial.printf("Reintento en sentido contrario (%d restantes)\n", reintentosRestantes);
        pausaPuertasMs = DEAD_TIME_INVERSION;
        movPendiente = eraAbriendo ? PT_CERRANDO : PT_ABRIENDO;
        estadoPuertas = PT_PAUSA_ANTES_MOVER;
        inicioMovPuertas = millis();
      } else {
        estadoPuertas = PT_ERROR;
      }
      return;
    }
  } else {
    inicioCorrienteAlta = 0;
  }

  // Final de recorrido conjunto: si un actuador llega antes, el otro
  // sigue consumiendo. La caida por debajo de cMin solo se acepta tras
  // haber detectado corriente de marcha y mantenerse 300 ms.
  if (corrienteEstable && corrienteMovimientoDetectada && corrienteActual < corrienteMinima) {
    if (inicioCorrienteBaja == 0) {
      inicioCorrienteBaja = millis();
    } else if (millis() - inicioCorrienteBaja >= TIEMPO_FIN_CARRERA_MS) {
      bool eraAbriendo = (estadoPuertas == PT_ABRIENDO);
      float corrienteFin = corrienteActual;
      float segundos = transcurrido / 1000.0f;
      puertasDetener();
      estadoPuertas = eraAbriendo ? PT_ABIERTAS : PT_CERRADAS;
      reintentosRestantes = reintentosAtasco;
      Serial.printf("Final de carrera conjunto confirmado: puertas %s (%.2f A, %.1f s)\n",
                    eraAbriendo ? "ABIERTAS" : "CERRADAS",
                    corrienteFin, segundos);
      return;
    }
  } else {
    inicioCorrienteBaja = 0;
  }

  // El timeout NO confirma que se haya alcanzado el extremo. Puede haber
  // un sensor de corriente defectuoso, un atasco o un problema mecanico.
  if (transcurrido >= tiempoMax) {
    bool eraAbriendo = (estadoPuertas == PT_ABRIENDO);
    float corrienteTimeout = corrienteActual;
    puertasDetener();
    estadoPuertas = PT_ERROR;
    reintentosRestantes = 0;
    Serial.printf("ERROR: timeout %s tras %.1f s; final de carrera no confirmado (%.2f A).\n",
                  eraAbriendo ? "abriendo" : "cerrando",
                  transcurrido / 1000.0f, corrienteTimeout);
  }
}

// Indica si ahora mismo estamos dentro de la franja de ventilacion de puertas.
bool franjaPuertasActiva() {
  if (!puertasPorHorario) return false;
  DateTime now;
  if (!horaUtilizable(now)) return false;
  int minActual = now.hour() * 60 + now.minute();
  return enFranja(pOnHora, pOnMin, pOffHora, pOffMin, minActual);
}

void actualizarEstadoViento() {
  if (vientoFiltrado >= umbralVientoPuertas) vientoAlto = true;
  else if (vientoFiltrado < (umbralVientoPuertas - histeresisViento)) vientoAlto = false;
}

void aplicarProteccionViento() {
  // Se llama en cada vuelta del loop para que una lectura nueva de viento
  // no espere al intervalo periodico de automatismos de puertas.
  if (vientoAlto && estadoPuertas != PT_ERROR && puertasAbiertasOAbriendo()) {
    Serial.println("[SEGURIDAD] viento fuerte: orden inmediata de cierre");
    cerradaPorViento = true;
    puertasCerrar();
  }
}

void checkPuertas() {
  // Viento con histeresis (siempre, incluso en modo manual)
  actualizarEstadoViento();

  if (calibrando) return;
  if (estadoPuertas == PT_ERROR) return;

  bool abierta = puertasAbiertasOAbriendo();

  // VIENTO: prioridad maxima
  if (vientoAlto) {
    if (abierta) {
      Serial.println("[PUERTAS] cerrar por viento");
      cerradaPorViento = true;
      puertasCerrar();
    }
    return;
  }

  // Si las puertas estan abiertas y no hay viento, la marca ya no aplica
  if (abierta) cerradaPorViento = false;

  // Modo manual de puertas: pausa temp Y horario.
  // Una orden manual cancela tambien la reapertura pendiente por viento.
  if (overrideActivo(ovPuertas)) {
    cerradaPorViento = false;
    return;
  }

  // FRANJA HORARIA DE VENTILACION
  if (franjaPuertasActiva()) {
    if (!abierta) {
      Serial.println("[PUERTAS] abrir por horario");
      cerradaPorViento = false;
      puertasAbrir();
    }
    return;   // durante la franja no se evalua la temperatura
  }

  if (!tempValida) return;

  bool tempBloqueada = hayMovTemp &&
      (millis() - ultimoMovTempPuertas) < (unsigned long)minTempMovSeg * 1000UL;
  if (tempBloqueada) return;

  // Tras un cierre por viento se reabre mientras la temperatura siga en la
  // banda caliente (por encima de umbral - histeresis), sin exigir volver
  // a alcanzar el umbral completo.
  bool pedirAbrir = temperaturaFiltrada >= umbralTemperatura ||
      (cerradaPorViento && temperaturaFiltrada > (umbralTemperatura - histeresisTemp));

  if (!abierta && pedirAbrir) {
    Serial.println(cerradaPorViento ? "[PUERTAS] reabrir tras viento (sigue caliente)"
                                    : "[PUERTAS] abrir por temperatura");
    cerradaPorViento = false;
    puertasAbrir();
    if (estadoPuertas == PT_PAUSA_ANTES_MOVER) {
      ultimoMovTempPuertas = millis();
      hayMovTemp = true;
    }
  } else if (abierta && temperaturaFiltrada <= (umbralTemperatura - histeresisTemp)) {
    Serial.println("[PUERTAS] cerrar por temperatura");
    puertasCerrar();
    if (estadoPuertas == PT_PAUSA_ANTES_MOVER) {
      ultimoMovTempPuertas = millis();
      hayMovTemp = true;
    }
  }
}

// ============================================================
//   PULSADORES  (pulsacion larga 5 s + toggle)
//   - Pulsacion < 5 s  -> ignorar
//   - Pulsacion >= 5 s -> alternar:
//       * CERRADAS          -> abrir con cierre temporal
//       * ABIERTAS/ABRIENDO -> cerrar
//       * ERROR (v2.12)     -> cierre de recuperacion (autohoming)
//       * otro estado       -> ignorar
//   - Activa override manual de PUERTAS.
//   - Viento: bloquea solo apertura, no cierre.
// ============================================================
void pulsarAccion(const char* nombre) {
  int overrideSeg = max(manualOverrideSeg, aperturaTemporalSeg + 10);
  unsigned long overrideMs = (unsigned long)overrideSeg * 1000UL;

  if (estadoPuertas == PT_CERRADAS) {
    if (vientoAlto) {
      Serial.printf("Pulsador %s ignorado: viento fuerte (no se abre)\n", nombre);
      return;
    }
    puertasAbrir();
    cierreTemporalPendiente = true;
    activarOverrideMs(ovPuertas, overrideMs);
    Serial.printf("Pulsador %s -> apertura temporal %d s (override %d s)\n",
                  nombre, aperturaTemporalSeg, overrideSeg);
  } else if (puertasAbiertasOAbriendo()) {
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    activarOverrideMs(ovPuertas, overrideMs);
    Serial.printf("Pulsador %s -> cierre (override %d s)\n", nombre, overrideSeg);
    puertasCerrar();
  } else if (estadoPuertas == PT_ERROR) {
    // Recuperacion: cerrar es el unico movimiento permitido desde ERROR
    reintentosRestantes = 0;
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    activarOverrideMs(ovPuertas, overrideMs);
    Serial.printf("Pulsador %s -> recuperacion de ERROR: cerrando\n", nombre);
    puertasCerrar();
  } else {
    Serial.printf("Pulsador %s ignorado (estado: %s)\n",
                  nombre, estadoPuertasTxt().c_str());
  }
}

void checkPulsadores() {
  if (calibrando) return;

  unsigned long ahora = millis();

  // ---- Pulsador EXTERIOR ----
  bool p1 = digitalRead(PIN_PULSADOR_EXTERIOR);
  if (p1 == LOW) {
    if (estadoP1Anterior == HIGH) {
      inicioPulsado1 = ahora;
      pulsador1Disparado = false;
    } else if (!pulsador1Disparado &&
               (ahora - inicioPulsado1) >= PULSADOR_LARGO_MS) {
      pulsador1Disparado = true;
      pulsarAccion("EXTERIOR");
    }
  } else {
    inicioPulsado1 = 0;
    pulsador1Disparado = false;
  }
  estadoP1Anterior = p1;

  // ---- Pulsador INTERIOR ----
  bool p2 = digitalRead(PIN_PULSADOR_INTERIOR);
  if (p2 == LOW) {
    if (estadoP2Anterior == HIGH) {
      inicioPulsado2 = ahora;
      pulsador2Disparado = false;
    } else if (!pulsador2Disparado &&
               (ahora - inicioPulsado2) >= PULSADOR_LARGO_MS) {
      pulsador2Disparado = true;
      pulsarAccion("INTERIOR");
    }
  } else {
    inicioPulsado2 = 0;
    pulsador2Disparado = false;
  }
  estadoP2Anterior = p2;
}

void checkCierreTemporal() {
  if (estadoPuertas == PT_ERROR || estadoPuertas == PT_CERRADAS) {
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    return;
  }
  if (cierreTemporalPendiente && estadoPuertas == PT_ABIERTAS) {
    cierreTemporalEn = millis() + (unsigned long)aperturaTemporalSeg * 1000UL;
    cierreTemporalPendiente = false;
    Serial.printf("Puerta abierta: cierre temporal en %d s\n", aperturaTemporalSeg);
  }
  if (cierreTemporalEn == 0) return;
  if (estadoPuertas == PT_ABIERTAS && vencido(cierreTemporalEn)) {
    cierreTemporalEn = 0;
    Serial.println("Cierre temporal: tiempo cumplido, cerrando");
    puertasCerrar();
  }
}

// ============================================================
//   CALIBRACIÓN DE CORRIENTE
// ============================================================
void calibImprimirFase(const char* nombre) {
  if (calibN == 0) {
    Serial.printf("[CALIB] %s: sin muestras\n", nombre);
    return;
  }
  Serial.printf("[CALIB] %s: min=%.2f A  media=%.2f A  max=%.2f A  (n=%lu)\n",
                nombre, calibMin, calibSuma / calibN, calibMax, calibN);
}

void calibReiniciarStats() {
  calibMin = 999.0; calibMax = 0.0; calibSuma = 0.0; calibN = 0;
}

void calibIniciar() {
  Serial.println("[CALIB] Iniciando ciclo CERRAR -> ABRIR -> CERRAR...");
  Serial.println("[CALIB] ASEGURATE DE QUE EL RECORRIDO ESTA DESPEJADO");
  calibrando = true;
  calibFase = 0;
  calibReiniciarStats();
  reintentosRestantes = 0;
  cierreTemporalPendiente = false;
  cierreTemporalEn = 0;
  activarOverrideMs(ovPuertas, 15UL * 60 * 1000);
  calibInicio = millis();
  puertasCerrar();
}

void calibTerminar(bool ok, const char* causa) {
  calibrando = false;
  puertasDetener();
  estadoPuertas = ok ? PT_CERRADAS : PT_ERROR;
  reintentosRestantes = reintentosAtasco;
  cierreTemporalPendiente = false;
  cierreTemporalEn = 0;
  ovPuertas.flag = false;
  Serial.printf("[CALIB] FIN (%s)\n", causa);
  Serial.println("[CALIB] Con dos actuadores en paralelo, IS mide la corriente conjunta.");
  Serial.println("[CALIB] Ajusta cMin por debajo de la marcha de UN actuador (cuando el otro ya paro).");
  Serial.println("[CALIB] Ajusta cAtas por encima de la marcha normal conjunta y valida con carga.");
}

void actualizarCalibracion() {
  if (!calibrando) return;

  unsigned long timeoutFase = (unsigned long)(tiempoRecorrido + margenSeguridad + 10) * 1000UL;
  // Esta comprobacion va antes de todos los returns, tambien durante el
  // movimiento; en v2.12 quedaba omitida en las fases de movimiento.
  if (millis() - calibInicio > 3UL * timeoutFase) {
    calibTerminar(false, "timeout global");
    return;
  }

  if (vientoAlto) {
    calibTerminar(false, "viento fuerte durante calibracion");
    reintentosRestantes = 0;
    puertasCerrar();
    return;
  }

  if (estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO) {
    int pinIS = (estadoPuertas == PT_ABRIENDO) ? PIN_R_IS : PIN_L_IS;
    float c = leerCorriente(pinIS);
    calibMin = min(calibMin, c);
    calibMax = max(calibMax, c);
    calibSuma += c;
    calibN++;
    return;
  }

  if (estadoPuertas == PT_ERROR) {
    const char* faseTxt = (calibFase == 0) ? "CERRANDO (inicial, interrumpido)" :
                          (calibFase == 1) ? "ABRIENDO (interrumpido)" :
                                             "CERRANDO (final, interrumpido)";
    calibImprimirFase(faseTxt);
    calibTerminar(false, "ERROR/atasco durante calibracion");
    return;
  }

  if (estadoPuertas == PT_PAUSA_ANTES_MOVER) return;

  if (estadoPuertas == PT_ABIERTAS) {
    if (calibFase == 1) {
      calibImprimirFase("ABRIENDO");
      calibReiniciarStats();
      calibFase = 2;
      delay(1000);
      puertasCerrar();
    } else if (calibFase == 0) {
      Serial.println("[CALIB] Puertas abiertas en fase inicial: cerrando primero");
      calibReiniciarStats();
      puertasCerrar();
    }
    return;
  }

  if (estadoPuertas == PT_CERRADAS) {
    if (calibFase == 0) {
      if (calibN > 0) calibImprimirFase("CERRANDO (inicial)");
      else Serial.println("[CALIB] Ya estaba cerrada: fase inicial omitida");
      calibReiniciarStats();
      calibFase = 1;
      delay(1000);
      puertasAbrir();
    } else if (calibFase == 2) {
      calibImprimirFase("CERRANDO (final)");
      calibTerminar(true, "ciclo completo");
    }
    return;
  }

}

// ============================================================
//   HANDLERS: hora y calibracion
// ============================================================
void handlePonerHora() {
  if (!rtcOK) {
    server.send(409, "text/plain", "No hay RTC detectado: no se puede ajustar la hora");
    return;
  }
  if (!server.hasArg("t")) {
    server.send(400, "text/plain", "Falta el parametro t (segundos unix)");
    return;
  }
  unsigned long epoch = strtoul(server.arg("t").c_str(), nullptr, 10);
  if (epoch < 1700000000UL) {
    server.send(400, "text/plain", "Marca de tiempo invalida");
    return;
  }
  rtc.adjust(DateTime((uint32_t)epoch));
  rtcHoraFiable = true;   // v2.12: ahora la hora es de fiar
  Serial.println("Hora del RTC ajustada desde la web (hora marcada como fiable)");
  server.send(200, "text/plain", "Hora ajustada correctamente");
}

void handleCalibrar() {
  if (vientoAlto) {
    server.send(409, "text/plain", "Calibracion bloqueada: viento fuerte");
    return;
  }
  if (calibrando) {
    server.send(200, "text/plain", "Ya hay una calibracion en curso");
    return;
  }
  calibIniciar();
  server.send(200, "text/plain",
    "Calibracion iniciada (CERRAR -> ABRIR -> CERRAR). Abre el monitor serie a 115200 y observa los valores [CALIB].");
}

// ============================================================
//   WEB - PÁGINA HTML
//   Todos los marcadores van entre %...% para que no se solapen.
// ============================================================
String paginaHTML() {
  String h;
  h.reserve(15000);
  h = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Invernadero</title>
<style>
body{font-family:Arial;background:#1e1e1e;color:#eee;margin:0;padding:15px}
.card{background:#2a2a2a;border-radius:10px;padding:15px;margin:10px 0;box-shadow:0 2px 8px #000}
h1,h2{color:#4CAF50;margin-top:0}
h2{font-size:1.1em}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px}
.val{font-size:1.5em;font-weight:bold;color:#4CAF50}
.lbl{font-size:0.85em;color:#aaa}
input,button{padding:6px;border-radius:5px;border:1px solid #444;background:#1e1e1e;color:#eee;font-size:0.95em}
button{background:#4CAF50;color:#000;font-weight:bold;cursor:pointer;border:none;padding:8px 14px}
button:hover{background:#45a049}
.btn-red{background:#e74c3c;color:#fff}
.btn-red:hover{background:#c0392b}
small{color:#aaa}
input[type=number]{width:80px}
.row{margin:6px 0}
#modo{color:#ff9800;font-weight:bold}
#aviso{color:#ff5252;font-weight:bold}
</style></head><body>
<h1>🌱 Invernadero</h1>
<div id="aviso"></div>
<div id="modo"></div>

<div class="card">
<h2>📊 Lecturas</h2>
<div class="grid">
  <div><div class="lbl">Hora</div><div class="val" id="hora">--</div></div>
  <div><div class="lbl">Suelo</div><div class="val" id="suelo">--%</div><div class="lbl" style="font-size:11px">raw: <span id="sueloRaw">--</span></div></div>
  <div><div class="lbl">Viento</div><div class="val" id="viento">-- m/s</div></div>
  <div><div class="lbl">Temp amb.</div><div class="val" id="temp">--°C</div></div>
  <div><div class="lbl">Hum. amb.</div><div class="val" id="humAmb">--%</div></div>
  <div><div class="lbl">Válvula</div><div class="val" id="valvula">--</div></div>
  <div><div class="lbl">Puertas</div><div class="val" id="puertas">--</div><div class="lbl" style="font-size:11px" id="franjaTxt"></div></div>
  <div><div class="lbl">Corriente</div><div class="val" id="corr">-- A</div></div>
</div>
</div>

<div class="card">
<h2>🎛️ Control manual <small>(el riego y las puertas se pausan %MOVER% s tras cada orden sobre cada uno; el viento sigue protegiendo)</small></h2>
<button onclick="cmd('abrirValvula')">💧 Abrir válvula</button>
<button class="btn-red" onclick="cmd('cerrarValvula')">💧 Cerrar válvula</button>
<button onclick="cmd('detenerValvula')">⏸️ Parar válvula</button>
<br><br>
<button onclick="cmd('abrirPuertas')">🔼 Abrir puertas</button>
<button class="btn-red" onclick="cmd('cerrarPuertas')">🔽 Cerrar puertas</button>
<button onclick="cmd('detenerPuertas')">⏸️ Parar puertas</button>
<br><br>
<button style="background:#ff9800" onclick="post('/calibrar')">📈 Calibrar corriente (ver monitor serie)</button>
</div>

<div class="card">
<h2>🕒 Hora del sistema (RTC)</h2>
<button onclick="ajustarHoraNavegador()">🕒 Poner la hora de este dispositivo</button>
<div class="row" style="margin-top:10px">
  O elige una hora concreta:
  <input type="datetime-local" id="horaManual" step="1">
  <button onclick="ajustarHoraManual()">Ajustar</button>
</div>
</div>

<form action="/config" method="POST">

<div class="card">
<h2>💧 Riego</h2>
<div class="row">Encendido: <input type="number" name="onH" min="0" max="23" value="%ONH%"> :
<input type="number" name="onM" min="0" max="59" value="%ONM%"></div>
<div class="row">Apagado: <input type="number" name="offH" min="0" max="23" value="%OFFH%"> :
<input type="number" name="offM" min="0" max="59" value="%OFFM%"></div>
<small>Si encendido y apagado son iguales, el riego por horario queda desactivado.</small>
<div class="row">Umbral humedad (%): <input type="number" name="uHum" min="0" max="100" value="%UHUM%"></div>
<div class="row">Histéresis humedad (%): <input type="number" name="hHum" min="0" max="20" value="%HHUM%"></div>
<div class="row">Duración válvula (s): <input type="number" name="durV" min="1" max="120" value="%DURV%"></div>
</div>

<div class="card">
<h2>🚪 Puertas</h2>
<div class="row">Temp. apertura (°C): <input type="number" name="uTemp" min="0" max="50" value="%UTEMP%"></div>
<div class="row">Histéresis temp. (°C): <input type="number" name="hTemp" min="0" max="10" value="%HTEMP%"></div>
<div class="row">Tiempo mín. entre movim. por temp. (s): <input type="number" name="minT" min="30" max="3600" value="%MINT%"></div>
<div class="row">Viento máx. (m/s): <input type="number" name="uViento" min="0" max="50" value="%UVIENTO%"></div>
<div class="row">Histéresis viento (m/s): <input type="number" name="hVien" min="0" max="20" value="%HVIEN%"></div>
<div class="row">Tiempo recorrido (s): <input type="number" name="tRec" min="1" max="120" value="%TREC%"></div>
<div class="row">Margen seguridad (s): <input type="number" name="mSeg" min="0" max="30" value="%MSEG%"></div>
<small>Para el actuador de 50 mm (13,5 mm/s a plena carga), el recorrido nominal es de unos 3,7 s. El valor inicial combinado es 9 s; ajústalo solo si el movimiento real de las puertas lo requiere.</small>
<div class="row">Velocidad motor (0-255): <input type="number" name="velP" min="50" max="255" value="%VELP%"></div>
<div class="row">Arranque suave (ms, 0=off): <input type="number" name="rampP" min="0" max="5000" value="%RAMPP%"></div>
</div>

<div class="card">
<h2>🕒 Puertas por horario (ventilación forzada)</h2>
<div class="row">
  <label><input type="checkbox" name="pPHor" value="1" %PPHORCHK%> Activar apertura por horario</label>
</div>
<div class="row">Abrir: <input type="number" name="pOnH" min="0" max="23" value="%PONH%"> :
<input type="number" name="pOnM" min="0" max="59" value="%PONM%"></div>
<div class="row">Cerrar: <input type="number" name="pOffH" min="0" max="23" value="%POFFH%"> :
<input type="number" name="pOffM" min="0" max="59" value="%POFFM%"></div>
<small>Dentro de esta franja las puertas se fuerzan <b>abiertas</b> aunque la
temperatura diga "cerrado". Solo el viento puede cerrarlas antes de tiempo.
El modo manual de puertas y la calibración también la pausan.
Si abrir y cerrar son iguales, la franja queda desactivada.
Requiere que la hora del RTC esté ajustada.</small>
</div>

<div class="card">
<h2>⚡ Detección de corriente</h2>
<div class="row">Volts por amperio: <input type="number" name="vAmp" step="0.0001" min="0.001" max="1" value="%VAMP%"></div>
<div class="row">Corriente mínima (A): <input type="number" name="cMin" step="0.1" min="0.1" max="5" value="%CMIN%"></div>
<div class="row">Corriente atasco (A): <input type="number" name="cAtas" step="0.1" min="1" max="30" value="%CATAS%"></div>
<div class="row">Tiempo atasco (ms): <input type="number" name="tAtas" min="100" max="5000" value="%TATAS%"></div>
<div class="row">Reintentos tras atasco: <input type="number" name="rAtas" min="0" max="5" value="%RATAS%"></div>
<small>La lectura del BTS7960 es conjunta para los dos actuadores en paralelo. El final de recorrido solo se confirma cuando ambos dejan de consumir. Ajusta cMin por debajo de la corriente que queda cuando solo uno sigue moviéndose y cAtas por encima de la corriente normal conjunta. La escala IS depende del módulo BTS7960: comprueba la lectura real durante la calibración.</small>
</div>

<div class="card">
<h2>🔘 Pulsadores y manual</h2>
<div class="row">Apertura temporal tras pulsar (s): <input type="number" name="aTemp" min="5" max="900" value="%ATEMP%"></div>
<small>Pulsación larga (5 s) para actuar:<br>
&bull; Si las puertas están cerradas: abre y se cierra automáticamente tras el tiempo configurado.<br>
&bull; Si están abiertas o abriéndose: cierra.<br>
&bull; Si están en ERROR (atasco): intenta cerrar para recuperar la referencia.<br>
El temporizador empieza a contar cuando la puerta termina de abrirse.</small>
</div>

<div class="card">
<h2>🖐️ Modo manual</h2>
<div class="row">Override manual (s): <input type="number" name="mOver" min="10" max="3600" value="%MOVER%"></div>
<small>Tras cada orden manual (web o pulsador), el automático de ese elemento (riego o puertas) queda pausado este tiempo.</small>
</div>

<div class="card">
<h2>📐 Calibración sensores</h2>
<div class="row" style="font-size:12px;color:#666">Mira el valor "raw" en Lecturas: anota el número con el sensor
al aire (seco) y con el sensor en agua/tierra muy mojada (húmedo), y pon esos números abajo.</div>
<div class="row">Suelo DRY (raw en aire, seco): <input type="number" name="sDry" min="0" max="4095" value="%SDRY%"></div>
<div class="row">Suelo WET (raw en agua, húmedo): <input type="number" name="sWet" min="0" max="4095" value="%SWET%"></div>
<div class="row">Viento: m/s por Hz <input type="number" name="vMps" step="0.0001" min="0.001" max="10" value="%VMPS%"></div>
<div class="row">Viento: offset m/s <input type="number" name="vOff" step="0.01" min="-10" max="10" value="%VOFF%"></div>
<div class="row">Suavizado viento (%): <input type="number" name="vWind" min="0" max="100" value="%VWIND%"></div>
<small>0 = reacción inmediata a ráfagas; 30 = ignora ráfagas de ~5-10 s (recomendado); 100 = muy lento.</small>
</div>

<div class="card">
<h2>⏱️ Tiempos del sistema</h2>
<div class="row">Check riego (ms): <input type="number" name="iRiego" min="1000" max="60000" value="%IRIEGO%"></div>
<div class="row">Check puertas (ms): <input type="number" name="iPuert" min="1000" max="60000" value="%IPUERT%"></div>
<div class="row">Lectura sensores (ms): <input type="number" name="iSens" min="2000" max="30000" value="%ISENS%"></div>
<div class="row">Refresco web (ms): <input type="number" name="iWeb" min="500" max="10000" value="%IWEB%"></div>
</div>

<div style="text-align:center;margin:20px 0">
<button type="submit">💾 Guardar configuración</button>
</div>
</form>

<script>
function post(url){
  return fetch(url,{method:'POST'}).then(r=>r.text()).then(alert);
}
function cmd(a){
  fetch('/manual?accion='+a,{method:'POST'}).then(r=>r.text().then(t=>{ if(!r.ok) alert(t); }));
}
function enviarHora(epochSeg){
  fetch('/ponerHora?t='+epochSeg,{method:'POST'}).then(r=>r.text()).then(t=>{ alert(t); actualizar(); });
}
function epochNaivoDeFecha(d){
  return Math.floor(Date.UTC(d.getFullYear(), d.getMonth(), d.getDate(),
                              d.getHours(), d.getMinutes(), d.getSeconds()) / 1000);
}
function ajustarHoraNavegador(){
  enviarHora(epochNaivoDeFecha(new Date()));
}
function ajustarHoraManual(){
  var v = document.getElementById('horaManual').value;
  if(!v){ alert('Elige primero una fecha y hora'); return; }
  enviarHora(epochNaivoDeFecha(new Date(v)));
}
function actualizar(){
  fetch('/datos').then(r=>r.json()).then(d=>{
    document.getElementById('hora').innerText = d.hora;
    document.getElementById('suelo').innerText = d.suelo + '%';
    document.getElementById('sueloRaw').innerText = d.sueloRaw;
    document.getElementById('viento').innerText = d.viento + ' m/s';
    document.getElementById('temp').innerText = (d.tempOK ? d.temp : '--') + '°C';
    document.getElementById('humAmb').innerText = d.humAmb + '%';
    document.getElementById('valvula').innerText = d.valvula;
    document.getElementById('puertas').innerText = d.puertas;
    document.getElementById('corr').innerText = d.corriente + ' A';
    document.getElementById('franjaTxt').innerText = d.franja ? 'ventilación por horario ACTIVA' : '';
    document.getElementById('aviso').innerText = d.horaOK ? '' :
      '⚠️ Hora del RTC sin ajustar: riego y puertas por horario DESACTIVADOS hasta que la pongas en hora';
    var m = '';
    if (d.manualRiego > 0) m += '⚠️ MANUAL RIEGO (' + d.manualRiego + 's) ';
    if (d.manualPuertas > 0) m += '⚠️ MANUAL PUERTAS (' + d.manualPuertas + 's) ';
    if (d.cierreTemp > 0) m += '⏳ Cierre temporal en ' + d.cierreTemp + 's';
    document.getElementById('modo').innerText = m;
  }).catch(e=>{});
}
setInterval(actualizar, %IWEBJS%);
actualizar();
</script>
</body></html>
)rawliteral";

  h.replace("%PPHORCHK%", puertasPorHorario ? "checked" : "");
  h.replace("%PONH%",  String(pOnHora));
  h.replace("%PONM%",  String(pOnMin));
  h.replace("%POFFH%", String(pOffHora));
  h.replace("%POFFM%", String(pOffMin));

  h.replace("%ONH%",  String(onHora));
  h.replace("%ONM%",  String(onMin));
  h.replace("%OFFH%", String(offHora));
  h.replace("%OFFM%", String(offMin));
  h.replace("%UHUM%", String(umbralHumedad));
  h.replace("%HHUM%", String(histeresisHumedad));
  h.replace("%DURV%", String(duracionValvula));

  h.replace("%UTEMP%",   String(umbralTemperatura));
  h.replace("%HTEMP%",   String(histeresisTemp));
  h.replace("%MINT%",    String(minTempMovSeg));
  h.replace("%UVIENTO%", String(umbralVientoPuertas));
  h.replace("%HVIEN%",   String(histeresisViento));
  h.replace("%TREC%",    String(tiempoRecorrido));
  h.replace("%MSEG%",    String(margenSeguridad));
  h.replace("%VELP%",    String(velocidadPuertas));
  h.replace("%RAMPP%",   String(rampaMs));

  h.replace("%VAMP%",  String(voltsPorAmp, 4));
  h.replace("%CMIN%",  String(corrienteMinima, 1));
  h.replace("%CATAS%", String(corrienteAtasco, 1));
  h.replace("%TATAS%", String(tiempoAtascoMs));
  h.replace("%RATAS%", String(reintentosAtasco));

  h.replace("%ATEMP%", String(aperturaTemporalSeg));
  h.replace("%MOVER%", String(manualOverrideSeg));

  h.replace("%SDRY%",  String(sueloDry));
  h.replace("%SWET%",  String(sueloWet));
  h.replace("%VMPS%",  String(mpsPorHz, 4));
  h.replace("%VOFF%",  String(offsetMps, 2));
  h.replace("%VWIND%", String(vientoSuavizado));

  h.replace("%IRIEGO%", String(intervaloCheckRiego));
  h.replace("%IPUERT%", String(intervaloCheckPuertas));
  h.replace("%ISENS%",  String(intervaloSensores));
  h.replace("%IWEBJS%", String(intervaloWebRefresco));
  h.replace("%IWEB%",   String(intervaloWebRefresco));

  return h;
}

// ============================================================
//   HANDLERS WEB
// ============================================================
void handleRoot() {
  server.send(200, "text/html", paginaHTML());
}

void handleConfig() {
  if (server.hasArg("onH"))    onHora = clampi(server.arg("onH").toInt(), 0, 23);
  if (server.hasArg("onM"))    onMin = clampi(server.arg("onM").toInt(), 0, 59);
  if (server.hasArg("offH"))   offHora = clampi(server.arg("offH").toInt(), 0, 23);
  if (server.hasArg("offM"))   offMin = clampi(server.arg("offM").toInt(), 0, 59);
  if (server.hasArg("uHum"))   umbralHumedad = clampi(server.arg("uHum").toInt(), 0, 100);
  if (server.hasArg("hHum"))   histeresisHumedad = clampi(server.arg("hHum").toInt(), 0, 20);
  if (server.hasArg("durV"))   duracionValvula = clampi(server.arg("durV").toInt(), 1, 120);

  if (server.hasArg("uTemp"))  umbralTemperatura = clampi(server.arg("uTemp").toInt(), 0, 50);
  if (server.hasArg("hTemp"))  histeresisTemp = clampi(server.arg("hTemp").toInt(), 0, 10);
  if (server.hasArg("uViento")) umbralVientoPuertas = clampi(server.arg("uViento").toInt(), 0, 50);
  if (server.hasArg("hVien"))   histeresisViento    = clampi(server.arg("hVien").toInt(),   0, 20);
  if (server.hasArg("minT"))   minTempMovSeg = clampi(server.arg("minT").toInt(), 30, 3600);
  if (server.hasArg("tRec"))   tiempoRecorrido = clampi(server.arg("tRec").toInt(), 1, 120);
  if (server.hasArg("mSeg"))   margenSeguridad = clampi(server.arg("mSeg").toInt(), 0, 30);
  if (server.hasArg("velP"))   velocidadPuertas = clampi(server.arg("velP").toInt(), 50, 255);
  if (server.hasArg("rampP"))  rampaMs = clampi(server.arg("rampP").toInt(), 0, 5000);

  // Franja de puertas. El checkbox solo cuenta si llega el formulario completo
  // (si falta pOnH, p.ej. un script parcial, se conserva el valor actual).
  if (server.hasArg("pOnH")) puertasPorHorario = server.hasArg("pPHor");
  if (server.hasArg("pOnH"))  pOnHora  = clampi(server.arg("pOnH").toInt(),  0, 23);
  if (server.hasArg("pOnM"))  pOnMin   = clampi(server.arg("pOnM").toInt(),  0, 59);
  if (server.hasArg("pOffH")) pOffHora = clampi(server.arg("pOffH").toInt(), 0, 23);
  if (server.hasArg("pOffM")) pOffMin  = clampi(server.arg("pOffM").toInt(), 0, 59);

  if (server.hasArg("vAmp"))   voltsPorAmp = clampf(server.arg("vAmp").toFloat(), 0.001, 1.0);
  if (server.hasArg("cMin"))   corrienteMinima = clampf(server.arg("cMin").toFloat(), 0.05, 5.0);
  if (server.hasArg("cAtas"))  corrienteAtasco = clampf(server.arg("cAtas").toFloat(), 1.0, 30.0);
  if (server.hasArg("tAtas"))  tiempoAtascoMs = clampi(server.arg("tAtas").toInt(), 100, 5000);
  if (server.hasArg("rAtas"))  reintentosAtasco = clampi(server.arg("rAtas").toInt(), 0, 5);

  if (server.hasArg("aTemp"))  aperturaTemporalSeg = clampi(server.arg("aTemp").toInt(), 5, 900);
  if (server.hasArg("mOver"))  manualOverrideSeg = clampi(server.arg("mOver").toInt(), 10, 3600);

  if (server.hasArg("sDry"))   sueloDry = clampi(server.arg("sDry").toInt(), 0, 4095);
  if (server.hasArg("sWet"))   sueloWet = clampi(server.arg("sWet").toInt(), 0, 4095);
  if (server.hasArg("vMps"))   mpsPorHz  = clampf(server.arg("vMps").toFloat(), 0.001, 10.0);
  if (server.hasArg("vOff"))   offsetMps = clampf(server.arg("vOff").toFloat(), -10.0, 10.0);
  if (server.hasArg("vWind"))  vientoSuavizado = clampi(server.arg("vWind").toInt(), 0, 100);

  if (server.hasArg("iRiego")) intervaloCheckRiego = clampi(server.arg("iRiego").toInt(), 1000, 60000);
  if (server.hasArg("iPuert")) intervaloCheckPuertas = clampi(server.arg("iPuert").toInt(), 1000, 60000);
  if (server.hasArg("iSens"))  intervaloSensores = clampi(server.arg("iSens").toInt(), 2000, 30000);
  if (server.hasArg("iWeb"))   intervaloWebRefresco = clampi(server.arg("iWeb").toInt(), 500, 10000);

  sanearConfig();
  guardarConfig();

  server.sendHeader("Location", "/");
  server.send(303);
}

String estadoValvulaTxt() {
  switch (estadoValvula) {
    case VALV_DETENIDA_CERRADA: return "CERRADA";
    case VALV_DETENIDA_ABIERTA: return "ABIERTA";
    case VALV_DETENIDA_INDEFINIDA: return "PARADA";
    case VALV_ABRIENDO:         return "ABRIENDO";
    case VALV_CERRANDO:         return "CERRANDO";
    case VALV_PAUSA_ANTES_ABRIR:
    case VALV_PAUSA_ANTES_CERRAR: return "CAMBIANDO";
  }
  return "?";
}

String estadoPuertasTxt() {
  switch (estadoPuertas) {
    case PT_CERRADAS:  return "CERRADAS";
    case PT_ABIERTAS:  return "ABIERTAS";
    case PT_ABRIENDO:  return "ABRIENDO";
    case PT_CERRANDO:  return "CERRANDO";
    case PT_ERROR:     return "ERROR (atasco)";
    case PT_PAUSA_ANTES_MOVER: return "CAMBIANDO";
  }
  return "?";
}

void handleDatos() {
  char hora[9];
  bool horaOK = false;
  if (rtcOK) {
    DateTime now = rtc.now();
    if (now.year() >= 2024) {
      sprintf(hora, "%02d:%02d:%02d", now.hour(), now.minute(), now.second());
      horaOK = rtcHoraFiable;
    } else {
      strcpy(hora, "--:--:--");
    }
  } else {
    strcpy(hora, "--:--:--");
  }

  int restaRiego   = overrideRestaSeg(ovRiego);
  int restaPuertas = overrideRestaSeg(ovPuertas);
  int restaCierre  = 0;
  if (cierreTemporalEn != 0 && !vencido(cierreTemporalEn))
    restaCierre = (int)((long)(cierreTemporalEn - millis()) / 1000);

  String json = "{";
  json += "\"hora\":\"" + String(hora) + "\",";
  json += "\"horaOK\":" + String(horaOK ? "true" : "false") + ",";
  json += "\"suelo\":" + String(humedadActual) + ",";
  json += "\"sueloRaw\":" + String(sueloRawActual) + ",";
  json += "\"viento\":" + String(vientoActual, 1) + ",";
  json += "\"vientoF\":" + String(vientoFiltrado, 1) + ",";
  json += "\"temp\":" + String(temperaturaActual, 1) + ",";
  json += "\"tempOK\":" + String(tempValida ? "true" : "false") + ",";
  json += "\"tempF\":" + String(temperaturaFiltrada, 1) + ",";
  json += "\"humAmb\":" + String(humedadAmbiente, 0) + ",";
  json += "\"valvula\":\"" + estadoValvulaTxt() + "\",";
  json += "\"puertas\":\"" + estadoPuertasTxt() + "\",";
  json += "\"corriente\":" + String(corrienteActual, 2) + ",";
  json += "\"franja\":" + String(franjaPuertasActiva() ? "true" : "false") + ",";
  json += "\"manualRiego\":" + String(restaRiego) + ",";
  json += "\"manualPuertas\":" + String(restaPuertas) + ",";
  json += "\"cierreTemp\":" + String(restaCierre);
  json += "}";
  server.send(200, "application/json", json);
}

void handleManual() {
  if (calibrando) {
    server.send(409, "text/plain", "Calibracion en curso: orden ignorada");
    return;
  }
  unsigned long ovMs = (unsigned long)manualOverrideSeg * 1000UL;
  String accion = server.arg("accion");
  if (accion == "abrirValvula")        { solicitarAbrirValvula();   activarOverrideMs(ovRiego, ovMs); }
  else if (accion == "cerrarValvula")  { solicitarCerrarValvula();  activarOverrideMs(ovRiego, ovMs); }
  else if (accion == "detenerValvula") { solicitarDetenerValvula(); activarOverrideMs(ovRiego, ovMs); }
  else if (accion == "abrirPuertas") {
    if (estadoPuertas == PT_ERROR) {
      server.send(409, "text/plain", "Posicion desconocida: pulsa primero 'Cerrar puertas'");
      return;
    }
    if (vientoAlto) {
      server.send(409, "text/plain", "Viento fuerte: apertura bloqueada");
      return;
    }
    reintentosRestantes = reintentosAtasco;
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    puertasAbrir();
    activarOverrideMs(ovPuertas, ovMs);
  }
  else if (accion == "cerrarPuertas")  {
    reintentosRestantes = reintentosAtasco;
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    puertasCerrar();
    activarOverrideMs(ovPuertas, ovMs);
  }
  else if (accion == "detenerPuertas") {
    puertasDetener();
    estadoPuertas = PT_ERROR;
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    activarOverrideMs(ovPuertas, ovMs);
  }
  else {
    server.send(400, "text/plain", "Accion desconocida");
    return;
  }
  server.send(200, "text/plain", "OK");
}

// ============================================================
//   SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n\n=== INVERNADERO ESP32-S3 v2.14 ===");

  // Watchdog: reinicia si el loop se bloquea mas de 5 s
  esp_task_wdt_config_t wdtCfg = {
    .timeout_ms = 5000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  esp_err_t wdtErr = esp_task_wdt_reconfigure(&wdtCfg);
  if (wdtErr == ESP_ERR_INVALID_STATE) wdtErr = esp_task_wdt_init(&wdtCfg);
  if (wdtErr != ESP_OK) Serial.printf("AVISO: watchdog no configurado (err %d)\n", (int)wdtErr);
  wdtErr = esp_task_wdt_add(NULL);
  if (wdtErr != ESP_OK && wdtErr != ESP_ERR_INVALID_ARG)
    Serial.printf("AVISO: loop sin vigilar por watchdog (err %d)\n", (int)wdtErr);

  Wire.begin(PIN_SDA, PIN_SCL);

  pinMode(MOSFET_ABRIR, OUTPUT);
  pinMode(MOSFET_CERRAR, OUTPUT);
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);

  pinMode(BTS_REN, OUTPUT);
  pinMode(BTS_LEN, OUTPUT);
  digitalWrite(BTS_REN, LOW);
  digitalWrite(BTS_LEN, LOW);

  ledcAttach(BTS_RPWM, PWM_FREQ, PWM_RES);
  ledcAttach(BTS_LPWM, PWM_FREQ, PWM_RES);
  ledcWrite(BTS_RPWM, 0);
  ledcWrite(BTS_LPWM, 0);

  pinMode(PIN_PULSADOR_EXTERIOR, INPUT_PULLUP);
  pinMode(PIN_PULSADOR_INTERIOR, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);   // rango ~0-3,1 V

  pinMode(PIN_ANEMOMETRO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ANEMOMETRO), isrAnemometro, FALLING);
  ultimaMedicionVientoMs = millis();

  if (!sht31.begin(SHT31_ADDR)) {
    Serial.println("AVISO: SHT31 no responde en el bus I2C (revisa direccion/cableado)");
  }

  rtcOK = rtc.begin();
  if (!rtcOK) {
    Serial.println("DS3231 no encontrado: el riego y las puertas por horario quedan DESACTIVADOS");
    rtcHoraFiable = false;
  } else if (rtc.lostPower()) {
    // v2.12: se pone la hora de compilacion solo como punto de partida,
    // pero se marca como NO fiable hasta que se ajuste desde la web.
    Serial.println("RTC sin bateria: hora NO fiable. Ajustala desde la web.");
    rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    rtcHoraFiable = false;
  } else {
    rtcHoraFiable = true;
  }

  cargarConfig();
  reintentosRestantes = reintentosAtasco;

  // Tras un reinicio la posicion fisica de las puertas es desconocida:
  // arrancamos en PT_ERROR y al final del setup se lanza un cierre
  // automatico (autohoming) para recuperar la referencia.
  estadoPuertas = PT_ERROR;

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/config", HTTP_POST, handleConfig);
  server.on("/datos", HTTP_GET, handleDatos);
  server.on("/manual", HTTP_POST, handleManual);
  server.on("/calibrar", HTTP_POST, handleCalibrar);
  server.on("/ponerHora", HTTP_POST, handlePonerHora);
  server.begin();

  // Autohoming: cerrar es el unico movimiento permitido desde PT_ERROR.
  reintentosRestantes = 0;
  puertasCerrar();
  Serial.println("Sistema listo - cerrando puertas (autohoming)");
}

// ============================================================
//   LOOP
// ============================================================
void loop() {
  esp_task_wdt_reset();

  server.handleClient();
  actualizarValvula();
  actualizarPuertas();
  actualizarCalibracion();
  aplicarProteccionViento();
  checkPulsadores();
  checkCierreTemporal();

  unsigned long ahora = millis();

  if (ahora - ultimaLecturaSens >= (unsigned long)intervaloSensores) {
    ultimaLecturaSens = ahora;

    humedadActual = leerHumedadSuelo();
    vientoActual  = leerViento();
    if (vientoSuavizado > 0) {
      float alfa = vientoSuavizado / 100.0;
      if (!vientoInicializado) { vientoFiltrado = vientoActual; vientoInicializado = true; }
      else vientoFiltrado += alfa * (vientoActual - vientoFiltrado);
    } else {
      vientoFiltrado = vientoActual;
      vientoInicializado = true;
    }
    actualizarEstadoViento();

    float t = sht31.readTemperature();
    float h = sht31.readHumidity();
    if (!isnan(t)) {
      temperaturaActual = t;
      if (!tempInicializada) { temperaturaFiltrada = t; tempInicializada = true; }
      else temperaturaFiltrada += 0.3 * (t - temperaturaFiltrada);
      ultimaTempValida = ahora;
      if (!tempValida) Serial.println("SHT31: lectura valida");
      tempValida = true;
    }
    if (!isnan(h)) humedadAmbiente = h;

    if (tempValida && (ahora - ultimaTempValida) > TIMEOUT_SHT31_MS) {
      tempValida = false;
      Serial.println("ERROR: SHT31 sin lecturas validas, control por temperatura en pausa");
    }

    if (estadoPuertas == PT_ABRIENDO) {
      corrienteActual = leerCorriente(PIN_R_IS);
    } else if (estadoPuertas == PT_CERRANDO) {
      corrienteActual = leerCorriente(PIN_L_IS);
    } else {
      corrienteActual = 0.0;
    }
  }

  if (ahora - ultimoCheckRiego >= (unsigned long)intervaloCheckRiego) {
    ultimoCheckRiego = ahora;
    checkRiego();
  }

  if (ahora - ultimoCheckPuertas >= (unsigned long)intervaloCheckPuertas) {
    ultimoCheckPuertas = ahora;
    checkPuertas();
  }
}

// ============================================================
//   SISTEMA DE CONTROL DE INVERNADERO - ESP32-S3  (v2.28 S3)
//   Riego + Puertas + Sensores + Corriente + Pulsadores + Web
//   Compatible con ESP32 core 3.x (Arduino IDE 2.x)
//
//   CAMBIOS v2.28:
//   - Riego automatico con PID por pulsos en vez de histeresis: riega unos
//     minutos, espera a ver el efecto en el sensor y vuelve a calcular.
//     Aprende solo cuanto sube la humedad por minuto y cuanto tarda.
//   - Limite de agua al dia configurable, y bloqueo si el riego no se nota.
//
//   CAMBIOS v2.27:
//   - El anemometro se lee por VOLTAJE (sale de 0 a 3,8 V), no por pulsos:
//     desde la v2.14 o antes se contaban pulsos que ese sensor no da.
//     Cada segundo se promedian muchas lecturas, asi que sirve igual si la
//     salida es continua o alterna. El asistente de calibracion es nuevo.
//     OJO: 3,8 V es mas de lo que admite el ESP32: necesita un divisor.
//
//   CAMBIOS v2.26:
//   - La comprobacion del cierre (abrir un poco y volver a cerrar) se hace
//     siempre igual, tambien con viento fuerte.
//
//   CAMBIOS v2.24:
//   - La web muestra y pide el viento en km/h. Por dentro se sigue midiendo
//     en m/s, y la configuracion guardada sirve tambien para versiones
//     anteriores.
//
//   CAMBIOS v2.23:
//   - Asistente web para calibrar el anemometro: comprueba los pulsos por
//     vuelta y calcula los m/s por Hz comparando con otro anemometro, con el
//     dato del fabricante o con el tamano de las cazoletas.
//
//   CAMBIOS v2.21:
//   - Al arrancar, cuando las puertas terminan de comprobar que estan
//     cerradas, se abren una vez como con el pulsador: apertura temporal,
//     cierre y vuelta al automatico. Con viento fuerte o error no se abren.
//
//   CAMBIOS v2.20:
//   - Fuera de la web dos ajustes de la valvula que sobraban: el tiempo de
//     recorrido (con rele es inmediato) y el maximo seguido con agua, que
//     ahora es la duracion del horario de riego mas 5 min.
//
//   CAMBIOS v2.19:
//   - Valvula abierta a mano: se cierra al ordenarlo o al pasar el tiempo
//     configurado en la web. Despues espera el override y vuelve al automatico.
//     El riego automatico no cambia: horario y humedad. (La v2.18, con riego
//     automatico por tiempo, se descarto.)
//
//   CAMBIOS v2.17:
//   - Valvula de rele: la senal se mantiene en abierta y en cerrada, desde el
//     primer instante. Al arrancar se cierra siempre.
//   - Valvula: pines de abrir y cerrar intercambiados, segun el cableado real.
//     El estado guardado antes no se usa: el primer arranque cierra.
//   - Mensajes de la web: cada fallo de puertas explica el motivo y que hacer.
//     Avisos de viento fuerte, sensor de temperatura, reloj y calibracion.
//     Las respuestas salen en la pagina, sin ventanas emergentes.
//
//   CAMBIOS v2.16 (hallazgos 05-13 de docs/invernadero/README.md):
//   - Las ordenes web exigen la cabecera X-Invernadero, para rechazar las
//     que envien otras paginas.
//   - La web corre en su propia tarea: una conexion lenta no retrasa el control.
//   - Riego: no abre sin una lectura de suelo valida y reciente.
//   - RTC: ya no se graba la hora de compilacion; se comprueba que avanza.
//   - Viento: medido cada segundo. Tres segundos seguidos sobre el umbral
//     cierran, sea cual sea el suavizado. Sin medida de viento no se abre.
//   - Configuracion: se valida completa, se guarda de una vez y se rechaza
//     si es incoherente o si las puertas estan en movimiento.
//   - Panel: avisa de datos caducados y muestra la ultima maniobra y su causa.
//
//   CAMBIOS v2.15 (correcciones 01-04 de docs/invernadero/README.md):
//   - Las paradas y las ordenes de la valvula se atienden siempre, tambien
//     durante la calibracion. Un toque de pulsador detiene la calibracion.
//   - La sobrecorriente se vigila desde los 200 ms, tambien en la rampa.
//     Los atascos se cuentan por objetivo; solo una persona rearma el fallo.
//   - Busqueda de referencia: si la posicion es desconocida se cierra, se
//     abre un instante para comprobar que hay consumo y se vuelve a cerrar.
//     La posicion sigue siendo ESTIMADA: con una sola medida de corriente no
//     se detecta que falte uno de los dos actuadores.
//   - La valvula se marca como desconocida ANTES de moverse, se cierra al
//     arrancar si no consta cerrada y tiene un limite de tiempo con agua
//     independiente del RTC.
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
// Segun el cableado real: hasta la v2.17 inicial estaban al reves (8 abrir, 9 cerrar)
const int MOSFET_ABRIR  = 9;
const int MOSFET_CERRAR = 8;
// La valvula va con un rele y no conserva la posicion: la senal se mantiene
// todo el tiempo. Comprobado en el montaje: GPIO 8 a 1 corta el agua y a 0 la
// abre (rele que se excita con 0). Cada pin es el contrario del otro.
// Poner false solo con una valvula motorizada que conserve la posicion.
const bool VALV_MANTENER_SENAL = true;

const int BTS_RPWM = 10;
const int BTS_LPWM = 11;
const int BTS_REN  = 12;
const int BTS_LEN  = 13;

const int PIN_SUELO      = 1;    // ADC1_CH0
const int PIN_ANEMOMETRO = 2;    // ADC1_CH1, voltaje (con divisor: maximo 3,3 V)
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
bool guardarConfig();
void puertasParar();

// ============================================================
//   CONFIGURACIÓN PERSISTENTE
// ============================================================
int onHora = 10, onMin = 0;
int offHora = 11, offMin = 0;
int duracionValvula    = 20;   // solo para valvulas motorizadas (ver VALV_MANTENER_SENAL)
int limiteDiarioMin    = 30;   // riego automatico: maximo de minutos al dia
int tiempoManualMin    = 30;   // valvula abierta a mano: se cierra al pasar este tiempo
int umbralHumedad      = 40;
int histeresisHumedad  = 5;    // sin uso con PID: se conserva para poder volver a la v2.20

int umbralTemperatura   = 28;
int histeresisTemp      = 2;
int vientoMaxKmh        = 54;
int vientoHistKmh       = 11;
int umbralVientoPuertas = 15;  // los dos anteriores en m/s enteros: solo para el bloque
int histeresisViento    = 3;   // guardado, que tambien leen las versiones anteriores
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
// Duracion del recorrido completo medida al calibrar (0 = sin calibrar)
int   recorridoAbrirMs  = 0;
int   recorridoCerrarMs = 0;

int aperturaTemporalSeg = 30;
int manualOverrideSeg = 120;

int   sueloDry = 4095;
int   sueloWet = 1200;
float mpsPorHz  = 0.0875;      // estos dos, sin uso: conservan el formato guardado
float offsetMps = 0.0;
float kmhPorVoltio = 0;        // en el pin; 0 = sin calibrar
float anemCeroV    = 0;        // voltios con las cazoletas quietas
// Sin calibrar se supone 3,8 V = 60 m/s, el rango mas alto de sensores
// parecidos: si se equivoca, marca de mas y cierra antes.
const float KMH_POR_VOLTIO_PROVISIONAL = 57;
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

// Unica descripcion de cada ajuste: la usan la carga, el guardado y la web.
// La clave es a la vez el nombre del campo del formulario. web=false: interno.
struct CampoInt   { const char* clave; int* valor;   int def, lo, hi; bool web; };
// La web puede usar otro nombre y otra unidad: valor en la web = valor * escala.
struct CampoFloat {
  const char* clave; float* valor; float def, lo, hi;
  const char* web; float escala;
};
const float KMH = 3.6f;   // km/h por cada m/s

const CampoInt CAMPOS_INT[] = {
  {"onH", &onHora, 10, 0, 23, true},             {"onM", &onMin, 0, 0, 59, true},
  {"offH", &offHora, 11, 0, 23, true},           {"offM", &offMin, 0, 0, 59, true},
  {"durV", &duracionValvula, 20, 1, 120, false},  {"maxD", &limiteDiarioMin, 30, 1, 720, true},
  {"uHum", &umbralHumedad, 40, 0, 98, true},     {"hHum", &histeresisHumedad, 5, 0, 20, false},
  {"uTemp", &umbralTemperatura, 28, 0, 50, true}, {"hTemp", &histeresisTemp, 2, 0, 10, true},
  {"uViento", &umbralVientoPuertas, 15, 0, 50, false}, {"hVien", &histeresisViento, 3, 0, 20, false},
  {"minT", &minTempMovSeg, 180, 30, 3600, true},
  {"tRec", &tiempoRecorrido, 6, 1, 120, true},   {"mSeg", &margenSeguridad, 3, 0, 30, true},
  {"velP", &velocidadPuertas, 200, 50, 255, true}, {"rampP", &rampaMs, 400, 0, 5000, true},
  {"tAtas", &tiempoAtascoMs, 500, 100, 5000, true}, {"rAtas", &reintentosAtasco, 2, 0, 5, true},
  {"recAbr", &recorridoAbrirMs, 0, 0, 200000, false}, {"recCer", &recorridoCerrarMs, 0, 0, 200000, false},
  {"aTemp", &aperturaTemporalSeg, 30, 5, 900, true}, {"mOver", &manualOverrideSeg, 120, 10, 3600, true},
  {"sDry", &sueloDry, 4095, 0, 4095, true},      {"sWet", &sueloWet, 1200, 0, 4095, true},
  {"vWind", &vientoSuavizado, 30, 0, 100, true},
  {"iRiego", &intervaloCheckRiego, 5000, 1000, 60000, true}, {"iPuert", &intervaloCheckPuertas, 5000, 1000, 60000, true},
  {"iSens", &intervaloSensores, 2000, 2000, 30000, true}, {"iWeb", &intervaloWebRefresco, 1500, 500, 10000, true},
  {"pOnH", &pOnHora, 10, 0, 23, true},           {"pOnM", &pOnMin, 0, 0, 59, true},
  {"pOffH", &pOffHora, 18, 0, 23, true},         {"pOffM", &pOffMin, 0, 0, 59, true},
  {"tMan", &tiempoManualMin, 30, 1, 720, true},
};
const CampoFloat CAMPOS_FLOAT[] = {
  {"vAmp", &voltsPorAmp, 0.085f, 0.001f, 1.0f, "vAmp", 1},
  {"cMin", &corrienteMinima, 0.3f, 0.05f, 5.0f, "cMin", 1},
  {"cAtas", &corrienteAtasco, 6.0f, 1.0f, 30.0f, "cAtas", 1},
  {"vMps", &mpsPorHz, 0.0875f, 0.001f, 10.0f, NULL, 1},
  {"vOff", &offsetMps, 0.0f, -10.0f, 10.0f, NULL, 1},
};
// En km/h y con clave propia en NVS: en m/s enteros 45 km/h pasaria a ser 47.
// Nombres nuevos: una pagina abierta de antes enviaria m/s.
const CampoInt CAMPOS_KMH[] = {
  {"uVienK", &vientoMaxKmh, 54, 0, 180, true}, {"hVienK", &vientoHistKmh, 11, 0, 72, true},
};
// Tambien con clave propia, para no cambiar el bloque guardado.
const CampoFloat CAMPOS_ANEM[] = {
  {"vKmhV", &kmhPorVoltio, 0, 0, 1000, "vKmhV", 1},
  {"vCeroV", &anemCeroV, 0, 0, 2, "vCeroV", 1},
};
const int N_INT = sizeof(CAMPOS_INT) / sizeof(CAMPOS_INT[0]);
const int N_FLOAT = sizeof(CAMPOS_FLOAT) / sizeof(CAMPOS_FLOAT[0]);
const int SUELO_RANGO_MIN = 200;   // diferencia minima entre seco y mojado

// Se guarda en NVS como un solo bloque: o entra entero o queda el anterior.
// Al anadir, quitar o reordenar campos hay que subir CONFIG_VERSION y migrar.
const int32_t CONFIG_VERSION = 3;   // 1 y 2: sin tMan; en la 2, maxR era otra cosa
struct ConfigGuardada {
  int32_t version;
  int32_t porHorario;
  int32_t enteros[N_INT];
  float   decimales[N_FLOAT];
};

// Respuesta que prepara cada handler; se envia con el cerrojo ya libre.
struct RespuestaWeb { int codigo; const char* tipo; String cuerpo; };
RespuestaWeb respuesta = {500, "text/plain", ""};
SemaphoreHandle_t cerrojo = NULL;   // protege todo el estado del control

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
unsigned long duracionMovValvulaMs = 0;   // fijada al energizar: la web no la altera en marcha

// Ultimo dato guardado en NVS ("estV3"). Se graba DESCONOCIDA antes de mover.
const int VALV_NVS_CERRADA = 0;
const int VALV_NVS_ABIERTA = 1;
const int VALV_NVS_DESCONOCIDA = 2;

bool aguaActiva = false;          // la valvula no consta cerrada
unsigned long aguaDesde = 0;
bool riegoBloqueado = false;      // se ha regado varias veces y el sensor no lo nota
bool riegoManual = false;         // abierta por una persona
unsigned long riegoManualDesde = 0;

// Riego automatico: un PID calcula los minutos de cada pulso. La valvula solo
// abre o cierra y el agua tarda en llegar al sensor, asi que tras cada pulso se
// espera a que la humedad se asiente antes de volver a calcular.
enum FaseRiego { RIEGO_REPOSO, RIEGO_PULSO, RIEGO_ESPERA };
FaseRiego faseRiego = RIEGO_REPOSO;
// Ganancias en % de humedad; se pasan a minutos con la respuesta aprendida.
const float PID_P = 0.7, PID_I = 0.2, PID_D = 0.5;
const float PID_I_MAX = 10.0;              // % como mucho acumulados en el integral
const float PID_BANDA = 1.0;               // no se riega por menos de esto
const unsigned long PULSO_MIN_MS = 10000UL, PULSO_MAX_MS = 10UL * 60000UL;
const unsigned long ESPERA_MIN_MS = 5UL * 60000UL, ESPERA_MAX_MS = 60UL * 60000UL;
const float PULSO_SUBE_MAX = 5.0;          // % por pulso: lo que falte, en los siguientes
const float SUBIDA_VISIBLE = 1.0;          // % que distingue el riego del ruido
const float GANANCIA_MIN = 0.05, GANANCIA_MAX = 20.0;

// Aprendido (en NVS): % que sube por minuto de agua (0 = aun no se sabe) y
// cuanto tarda en asentarse desde que se cierra.
float gananciaRiego = 0;
unsigned long esperaRiegoMs = 20UL * 60000UL;
int diaRiego = 0, regadoHoySeg = 0;        // gasto del dia, tambien en NVS
bool diaRiegoVisto = false;

float humedadFina = 0;                     // % con decimales y filtrada
bool humedadFinaLista = false;
float pidIntegral = 0, pidTendencia = 0;   // % y %/h
int pidObjetivo = -1;
unsigned long pulsoDesde = 0, pulsoMs = 0, pulsoFin = 0, pulsoRealMs = 0;
bool pulsoAprender = false, pulsoRecortado = false;
float pulsoHumIni = 0, pulsoHumMax = 0;
unsigned long pulsoMaxEn = 0;
int riegosSinRespuesta = 0;
float minutosSinRespuesta = 0;

enum EstadoPuertas {
  PT_CERRADAS,
  PT_ABIERTAS,
  PT_ABRIENDO,
  PT_CERRANDO,
  PT_PAUSA_ANTES_MOVER,
  PT_ERROR                // bloqueado hasta que una persona ordene cerrar
};
EstadoPuertas estadoPuertas = PT_CERRADAS;
EstadoPuertas movPendiente  = PT_CERRADAS;
unsigned long inicioMovPuertas = 0;
const unsigned long DEAD_TIME_PUERT = 50;
const unsigned long DEAD_TIME_INVERSION = 300;
const unsigned long TIEMPO_FIN_CARRERA_MS = 300;
const unsigned long TIMEOUT_SHT31_MS = 30000;
const unsigned long ARRANQUE_MOTOR_MS = 200;    // pico de arranque: no se evalua corriente
const unsigned long MARCHA_MINIMA_MS = 100;     // consumo sostenido que se acepta como marcha
const unsigned long ESPERA_CONSUMO_MS = 1000;   // tras la rampa, plazo para ver consumo
const unsigned long RECORRIDO_MINIMO_MS = 1500; // 50 mm no se recorren en menos tiempo

// Busqueda de referencia: CERRANDO -> ESPERA -> SONDEO (abre) -> CONFIRMANDO (cierra)
enum FaseReferencia { REF_NINGUNA, REF_CERRANDO, REF_SONDEO, REF_CONFIRMANDO };
FaseReferencia refFase = REF_NINGUNA;

enum CausaPuertas {
  CAUSA_NINGUNA, CAUSA_PARADA, CAUSA_ATASCO, CAUSA_SIN_CONSUMO,
  CAUSA_AMBIGUA, CAUSA_TIEMPO, CAUSA_CALIBRACION, CAUSA_PWM
};
CausaPuertas causaPuertas = CAUSA_NINGUNA;
// Solo informativos, para los mensajes de la web
bool  falloAbriendo  = false;        // sentido del movimiento que fallo
float falloCorriente = 0.0;          // ultima corriente medida al fallar
const char* calibResultado = "";     // resultado de la ultima calibracion

// Atascos por objetivo. Solo se borran al alcanzarlo o por orden de una persona.
int  fallosAbrir = 0, fallosCerrar = 0;
bool pwmOK = false;

// Diagnostico para el panel
const char* motivoPuertas = "";
char ultimaManiobra[96] = "";
unsigned long ultimaManiobraMs = 0;
unsigned long cicloMaxMs = 0;     // mayor hueco entre controles con el motor en marcha
bool retrocediendo = false;       // alejandose de un atasco
bool desdeExtremo = false;        // el movimiento partio de un extremo conocido
unsigned long esperadoMs = 0;     // duracion prevista del movimiento (0 = desconocida)
unsigned long ultimoRecorridoMs = 0;

// Ultimo sentido con tension, para respetar la pausa de inversion
bool haMovidoPuertas = false, ultimoSentidoAbrir = false;
unsigned long motorPuertasApagadoEn = 0;

int pwmActualPuertas    = 0;

unsigned long inicioCorrienteAlta = 0;
unsigned long inicioCorrienteBaja = 0;
unsigned long inicioCorrienteMarcha = 0;
bool corrienteMovimientoDetectada = false; // requiere corriente real antes de aceptar fin de carrera

// Pulsadores (pulsacion larga + toggle)
unsigned long inicioPulsado1 = 0, inicioPulsado2 = 0;
bool estadoP1Anterior = HIGH, estadoP2Anterior = HIGH;
bool pulsador1Disparado = false, pulsador2Disparado = false;
const unsigned long PULSADOR_PARADA_MS = 50;   // durante la calibracion basta un toque

unsigned long cierreTemporalEn = 0;
bool cierreTemporalPendiente = false;
bool aperturaArranque = false;      // falta la apertura temporal del arranque

// v2.12: overrides separados (riego / puertas)
struct OverrideManual {
  unsigned long hasta;
  bool flag;
};
OverrideManual ovRiego   = {0, false};
OverrideManual ovPuertas = {0, false};

int   humedadActual     = 0;
int   sueloRawActual    = 0;
bool  sueloValido       = false;
int   sueloMalas        = 0;      // lecturas seguidas fuera de rango
unsigned long ultimoSueloMs = 0;
float vientoActual      = 0.0;
unsigned long ultimaMedicionVientoMs    = 0;
// Lecturas del anemometro en la ventana en curso
uint64_t anemSuma = 0;
uint32_t anemLecturas = 0;
unsigned long anemUltimaLectura = 0;
float anemMv = 0;                      // media de la ultima ventana, en el pin
unsigned long anemMvTotal = 0;         // suma de medias y cuantas: las usa el
unsigned long anemVentanas = 0;        // asistente para promediar lo que quiera
const float ANEM_TOPE_MV = 2950;       // el ADC no mide mas: viento desconocido pero alto

// Las funciones van despues de los tipos: el IDE inserta aqui sus prototipos.
float vientoFiltrado    = 0.0;
float temperaturaActual = 0.0;
float temperaturaFiltrada = 0.0;
bool  tempInicializada  = false;
bool  vientoInicializado = false;
int   ventanasVientoAlto = 0;
unsigned long ultimoGiroMs = 0;
const unsigned long VENTANA_VIENTO_MS = 1000;
const int VENTANAS_CIERRE = 3;    // plazo maximo de reaccion: 3 s
bool  tempValida        = false;
unsigned long ultimaTempValida = 0;
bool  vientoAlto        = false;
bool  cerradaPorViento  = false;   // v2.14: el viento cerro puertas que estaban abiertas
bool  hayMovTemp        = false;
unsigned long ultimoMovTempPuertas = 0;
float humedadAmbiente   = 0.0;
bool  humValida         = false;
unsigned long ultimaHumValida = 0;
float corrienteActual   = 0.0;

bool rtcOK = false;
bool rtcAvanza = true;        // false si el reloj no progresa o deja de responder
bool relojBase = false;       // hay una referencia para medir el avance
uint32_t relojBaseSeg = 0;
unsigned long relojBaseMs = 0;
const unsigned long RELOJ_CHEQUEO_MS = 60000;
bool rtcHoraFiable = false;   // v2.12: false si el RTC perdio la pila y nadie ajusto la hora

bool  calibrando       = false;
int   calibFase        = 0;
float calibMin         = 999.0;
float calibMax         = 0.0;
double calibSuma       = 0.0;
unsigned long calibN   = 0;
unsigned long calibInicio = 0;
bool calibEsperando = false;      // pausa entre fases, sin bloquear el loop
unsigned long calibEsperaDesde = 0;
const unsigned long CALIB_ESPERA_MS = 1000;
unsigned long calibAbrirMs = 0;

unsigned long ultimoCheckRiego   = 0;
unsigned long ultimoCheckPuertas = 0;
unsigned long ultimaLecturaSens  = 0;

// ============================================================
//   HELPERS
// ============================================================
void responder(int codigo, const char* tipo, const String &cuerpo) {
  respuesta.codigo = codigo;
  respuesta.tipo = tipo;
  respuesta.cuerpo = cuerpo;
}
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
bool fechaValida(const DateTime &f) {
  return f.year() >= 2024 && f.year() < 2100 && f.month() >= 1 && f.month() <= 12 &&
         f.day() >= 1 && f.day() <= 31 && f.hour() < 24 && f.minute() < 60 && f.second() < 60;
}

// RTClib no avisa si falla la lectura: se comprueba antes que el DS3231 responde.
bool leerReloj(DateTime &f) {
  if (!rtcOK) return false;
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() != 0) return false;
  f = rtc.now();
  return fechaValida(f);
}

bool horaUtilizable(DateTime &now) {
  return rtcHoraFiable && rtcAvanza && leerReloj(now);
}

// Cada minuto compara el avance del RTC con millis(). Un reloj parado o que
// salta deja los horarios en pausa hasta que vuelve a avanzar bien.
void vigilarReloj() {
  if (!rtcOK || (relojBase && millis() - relojBaseMs < RELOJ_CHEQUEO_MS)) return;
  unsigned long ahora = millis();
  DateTime f;
  bool leido = leerReloj(f);
  if (relojBase) {
    long esperado = (long)((ahora - relojBaseMs) / 1000);
    long avance = leido ? (long)(f.unixtime() - relojBaseSeg) : -1;
    bool bien = leido && avance >= esperado - 5 && avance <= esperado + 5;
    if (bien != rtcAvanza) Serial.println(bien ? "RTC: vuelve a avanzar bien" : "ERROR: el RTC no avanza o no responde");
    rtcAvanza = bien;
  }
  if (leido) relojBaseSeg = f.unixtime();
  relojBase = true;
  relojBaseMs = ahora;
}

void textoHora(char* destino, size_t largo) {
  DateTime f;
  if (leerReloj(f)) snprintf(destino, largo, "%02d:%02d:%02d", f.hour(), f.minute(), f.second());
  else snprintf(destino, largo, "--:--:--");
}

void registrarManiobra(const char* que, const char* porque) {
  char hora[16];
  textoHora(hora, sizeof(hora));
  snprintf(ultimaManiobra, sizeof(ultimaManiobra), "%s %s (%s)", hora, que, porque);
  ultimaManiobraMs = millis();
  Serial.printf("[PUERTAS] %s\n", ultimaManiobra);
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
  if (sueloDry < sueloWet) { int t = sueloDry; sueloDry = sueloWet; sueloWet = t; }
  if (sueloDry - sueloWet < SUELO_RANGO_MIN) { sueloDry = 4095; sueloWet = 1200; }
  // El cierre por humedad tiene que poder alcanzarse por debajo del 100 %
  umbralHumedad = clampi(umbralHumedad, 0, 98);
  histeresisHumedad = clampi(histeresisHumedad, 0, 99 - umbralHumedad);
  if (histeresisViento  >= umbralVientoPuertas) histeresisViento  = max(0, umbralVientoPuertas  - 1);
  if (histeresisTemp    >= umbralTemperatura)   histeresisTemp    = max(0, umbralTemperatura    - 1);
  if (vientoHistKmh     >= vientoMaxKmh)        vientoHistKmh     = max(0, vientoMaxKmh        - 1);
  if (histeresisHumedad >= umbralHumedad)       histeresisHumedad = max(0, umbralHumedad       - 1);

  // Tiempos de puertas coherentes: la rampa y la proteccion de atasco tienen
  // que caber en la mitad del tiempo maximo de movimiento.
  if (tiempoRecorrido + margenSeguridad < 3) tiempoRecorrido = 3 - margenSeguridad;
  int mitadMs = (tiempoRecorrido + margenSeguridad) * 500;
  rampaMs = clampi(rampaMs, 0, mitadMs);
  tiempoAtascoMs = clampi(tiempoAtascoMs, 100, mitadMs - (int)ARRANQUE_MOTOR_MS);

  // Con dos actuadores en paralelo se mide la corriente total.
  corrienteMinima = clampf(corrienteMinima, 0.05, 5.0);
  corrienteAtasco = clampf(corrienteAtasco, 1.0, 30.0);
  if (corrienteAtasco <= corrienteMinima + 0.1) {
    corrienteAtasco = min(30.0f, corrienteMinima + 0.5f);
  }
}

// Combinaciones que la web rechaza. Devuelve NULL si la configuracion es coherente.
const char* errorConfig() {
  int totalMs = (tiempoRecorrido + margenSeguridad) * 1000;
  if (sueloDry - sueloWet < SUELO_RANGO_MIN) return "No se ha guardado. Suelo: el valor DRY debe superar al WET en 200 o más.";
  if (histeresisTemp > 0 && histeresisTemp >= umbralTemperatura) return "No se ha guardado. Temperatura: la histéresis debe ser menor que la de apertura.";
  if (vientoHistKmh > 0 && vientoHistKmh >= vientoMaxKmh) return "No se ha guardado. Viento: la histéresis debe ser menor que el viento máximo.";
  if (corrienteAtasco <= corrienteMinima + 0.1f) return "No se ha guardado. Corriente: la de atasco debe superar a la mínima en más de 0,1 A.";
  if (totalMs < 3000) return "No se ha guardado. Puertas: recorrido más margen debe ser de 3 s o más.";
  if (rampaMs > totalMs / 2) return "No se ha guardado. Puertas: el arranque suave no puede pasar de la mitad de recorrido más margen.";
  if (tiempoAtascoMs > totalMs / 2 - (int)ARRANQUE_MOTOR_MS) return "No se ha guardado. Puertas: «Tiempo atasco» es demasiado largo para el recorrido; redúcelo.";
  return NULL;
}

// Limites de viento en m/s enteros a partir de los de km/h.
void vientoAMps(int maxKmh, int histKmh, int &maxMps, int &histMps) {
  maxMps  = (int)lroundf(maxKmh / KMH);
  histMps = max(0, min((int)lroundf(histKmh / KMH), maxMps - 1));
}

void copiarConfig(ConfigGuardada &c) {
  vientoAMps(vientoMaxKmh, vientoHistKmh, umbralVientoPuertas, histeresisViento);
  c.version = CONFIG_VERSION;
  c.porHorario = puertasPorHorario ? 1 : 0;
  for (int i = 0; i < N_INT; i++)   c.enteros[i] = *CAMPOS_INT[i].valor;
  for (int i = 0; i < N_FLOAT; i++) c.decimales[i] = *CAMPOS_FLOAT[i].valor;
}

// Aplica los mismos limites que la web, venga de donde venga el dato.
void aplicarConfig(const ConfigGuardada &c) {
  puertasPorHorario = c.porHorario != 0;
  for (int i = 0; i < N_INT; i++) *CAMPOS_INT[i].valor = clampi(c.enteros[i], CAMPOS_INT[i].lo, CAMPOS_INT[i].hi);
  for (int i = 0; i < N_FLOAT; i++) {
    float v = c.decimales[i];
    *CAMPOS_FLOAT[i].valor = isfinite(v) ? clampf(v, CAMPOS_FLOAT[i].lo, CAMPOS_FLOAT[i].hi) : CAMPOS_FLOAT[i].def;
  }
}

// Versiones 1 y 2: el mismo bloque sin el ultimo entero (tMan).
bool leerConfigAnterior(ConfigGuardada &c) {
  const size_t largo = sizeof(c) - sizeof(int32_t);
  uint8_t datos[sizeof(c)];
  if (prefs.getBytesLength("cfg") != largo || prefs.getBytes("cfg", datos, largo) != largo) return false;
  const size_t cabeza = largo - sizeof(c.decimales);
  memcpy(&c, datos, cabeza);
  memcpy(c.decimales, datos + cabeza, sizeof(c.decimales));
  if (c.version != 1 && c.version != 2) return false;
  c.enteros[N_INT - 1] = CAMPOS_INT[N_INT - 1].def;
  return true;
}

void cargarConfig() {
  ConfigGuardada c;
  prefs.begin("config", false);
  bool actual = prefs.getBytesLength("cfg") == sizeof(c) &&
                prefs.getBytes("cfg", &c, sizeof(c)) == sizeof(c) && c.version == CONFIG_VERSION;
  bool anterior = !actual && leerConfigAnterior(c);
  if (!actual && !anterior) {
    // Hasta v2.15 cada ajuste tenia su propia clave. Se migran una sola vez.
    c.porHorario = prefs.getBool("pPHor", false) ? 1 : 0;
    for (int i = 0; i < N_INT; i++)   c.enteros[i] = prefs.getInt(CAMPOS_INT[i].clave, CAMPOS_INT[i].def);
    for (int i = 0; i < N_FLOAT; i++) c.decimales[i] = prefs.getFloat(CAMPOS_FLOAT[i].clave, CAMPOS_FLOAT[i].def);
  }
  // "estV" (hasta v2.14) podia decir "cerrada" tras una apertura interrumpida:
  // no se migra, ni "estV2", guardada con los pines al reves. Sin "estV3" la posicion es desconocida y setup() cierra.
  int est = prefs.getInt("estV3", VALV_NVS_DESCONOCIDA);
  estadoValvula = (est == VALV_NVS_CERRADA) ? VALV_DETENIDA_CERRADA :
                  (est == VALV_NVS_ABIERTA) ? VALV_DETENIDA_ABIERTA : VALV_DETENIDA_INDEFINIDA;
  // En la v2.20 ese hueco del bloque guardaba otra cosa, sin uso
  bool estrenaPid = prefs.getInt("pidV", 0) != 1;
  int g = prefs.getInt("pidG", 0);
  gananciaRiego = g <= 0 ? 0 : clampf(g / 1000.0f, GANANCIA_MIN, GANANCIA_MAX);
  esperaRiegoMs = (unsigned long)clampi(prefs.getInt("pidT", 1200), ESPERA_MIN_MS / 1000, ESPERA_MAX_MS / 1000) * 1000UL;
  diaRiego = prefs.getInt("pidDia", 0);
  regadoHoySeg = clampi(prefs.getInt("pidSeg", 0), 0, 86400);
  int maxKmh  = clampi(prefs.getInt(CAMPOS_KMH[0].clave, CAMPOS_KMH[0].def), CAMPOS_KMH[0].lo, CAMPOS_KMH[0].hi);
  int histKmh = clampi(prefs.getInt(CAMPOS_KMH[1].clave, CAMPOS_KMH[1].def), CAMPOS_KMH[1].lo, CAMPOS_KMH[1].hi);
  for (const CampoFloat &a : CAMPOS_ANEM) {
    float v = prefs.getFloat(a.clave, a.def);
    *a.valor = isfinite(v) ? clampf(v, a.lo, a.hi) : a.def;
  }
  prefs.end();

  aplicarConfig(c);
  if (estrenaPid) limiteDiarioMin = 30;
  // 20 + 5 s eran los valores de fabrica de v2.12, excesivos para 50 mm. Solo
  // se corrigen al migrar: elegidos en esta version, se respetan.
  if (!actual && !anterior && tiempoRecorrido == 20 && margenSeguridad == 5) {
    tiempoRecorrido = 6;
    margenSeguridad = 3;
  }
  // Los km/h exactos solo valen si cuadran con el bloque: una version anterior
  // pudo cambiar los m/s sin saber de ellos.
  int maxMps, histMps;
  vientoAMps(maxKmh, histKmh, maxMps, histMps);
  bool cuadran = maxMps == umbralVientoPuertas && histMps == histeresisViento;
  vientoMaxKmh  = cuadran ? maxKmh  : (int)lroundf(umbralVientoPuertas * KMH);
  vientoHistKmh = cuadran ? histKmh : (int)lroundf(histeresisViento * KMH);
  sanearConfig();
  if (!actual || estrenaPid) {
    bool ok = guardarConfig();
    if (ok && estrenaPid && prefs.begin("config", false)) {
      prefs.putInt("pidV", 1);
      prefs.end();
    }
  }
}

bool guardarConfig() {
  ConfigGuardada c;
  copiarConfig(c);
  if (!prefs.begin("config", false)) return false;
  // Antes que el bloque: si falla a medias, no cuadran y manda el bloque
  bool ok = true;
  for (const CampoInt &k : CAMPOS_KMH) ok = prefs.putInt(k.clave, *k.valor) > 0 && ok;
  for (const CampoFloat &a : CAMPOS_ANEM) ok = prefs.putFloat(a.clave, *a.valor) > 0 && ok;
  ok = ok && prefs.putBytes("cfg", &c, sizeof(c)) == sizeof(c);
  prefs.end();
  if (!ok) Serial.println("ERROR: no se pudo guardar la configuracion");
  return ok;
}

// Lo aprendido y el agua gastada hoy: un corte de luz no regala otro cupo.
bool guardarRiego() {
  if (!prefs.begin("config", false)) return false;
  bool ok = prefs.putInt("pidG", (int)(gananciaRiego * 1000)) > 0;
  ok = prefs.putInt("pidT", (int)(esperaRiegoMs / 1000)) > 0 && ok;
  ok = prefs.putInt("pidDia", diaRiego) > 0 && ok;
  ok = prefs.putInt("pidSeg", regadoHoySeg) > 0 && ok;
  prefs.end();
  if (!ok) Serial.println("ERROR: no se pudo guardar el estado del riego");
  return ok;
}

bool guardarEstadoValvula(int est) {
  if (!prefs.begin("config", false)) return false;
  bool ok = prefs.putInt("estV3", est) > 0;
  prefs.end();
  if (!ok) Serial.println("ERROR: no se pudo guardar el estado de la valvula");
  return ok;
}

// ============================================================
//   SENSORES
// ============================================================
int leerHumedadSuelo() {
  long suma = 0;
  for (int i = 0; i < 10; i++) { suma += analogRead(PIN_SUELO); delayMicroseconds(100); }
  int raw = suma / 10;
  sueloRawActual = raw;
  // Un cable cortado o en corto da lecturas muy fuera de lo calibrado. Con el
  // seco calibrado cerca de 4095 no se distingue un cable cortado de tierra seca.
  int margen = (sueloDry - sueloWet) / 4;
  bool creible = raw <= sueloDry + margen && raw >= sueloWet - margen;
  if (creible) {
    float fina = clampf((sueloDry - raw) * 100.0f / (sueloDry - sueloWet), 0, 100);
    float dt = (millis() - ultimoSueloMs) / 1000.0f;
    if (!humedadFinaLista || !sueloValido) humedadFina = fina;
    else humedadFina += (fina - humedadFina) * dt / (20.0f + dt);   // filtro de 20 s
    humedadFinaLista = true;
    sueloMalas = 0;
    sueloValido = true;
    ultimoSueloMs = millis();
  } else if (++sueloMalas >= 3) {
    sueloValido = false;
  }
  int pct = map(raw, sueloDry, sueloWet, 0, 100);
  return constrain(pct, 0, 100);
}

float leerViento() {
  unsigned long ahora = millis();
  ultimaMedicionVientoMs = ahora;
  if (anemLecturas > 0) anemMv = (float)anemSuma / anemLecturas;
  anemSuma = 0;
  anemLecturas = 0;
  anemMvTotal += (unsigned long)lroundf(anemMv);
  anemVentanas++;
  float voltios = max(0.0f, anemMv / 1000.0f - anemCeroV);
  if (voltios > 0.02f) ultimoGiroMs = ahora;
  return voltios * (kmhPorVoltio > 0 ? kmhPorVoltio : KMH_POR_VOLTIO_PROVISIONAL) / KMH;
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
unsigned long tiempoMovValvulaMs() {
  return VALV_MANTENER_SENAL ? 1000UL : (unsigned long)duracionValvula * 1000UL;
}

bool valvulaCerrando() {
  return estadoValvula == VALV_CERRANDO || estadoValvula == VALV_PAUSA_ANTES_CERRAR;
}

// Devuelve false si no se puede dejar constancia del movimiento: sin ella, un
// corte de luz haria creer que la valvula sigue cerrada.
bool solicitarAbrirValvula() {
  if (estadoValvula == VALV_ABRIENDO || estadoValvula == VALV_DETENIDA_ABIERTA ||
      estadoValvula == VALV_PAUSA_ANTES_ABRIR) return true;
  if (!guardarEstadoValvula(VALV_NVS_DESCONOCIDA)) return false;
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);
  estadoValvula = VALV_PAUSA_ANTES_ABRIR;
  inicioMovValvula = millis();
  if (!aguaActiva) {
    aguaActiva = true;
    aguaDesde = millis();
  }
  return true;
}

void solicitarCerrarValvula() {
  if (valvulaCerrando() || estadoValvula == VALV_DETENIDA_CERRADA) return;
  digitalWrite(MOSFET_ABRIR, LOW);
  // Si ya estaba cerrada no se suelta la senal: abriria un instante
  if (!VALV_MANTENER_SENAL) digitalWrite(MOSFET_CERRAR, LOW);
  guardarEstadoValvula(VALV_NVS_DESCONOCIDA);   // aunque falle, cerrar es prioritario
  estadoValvula = VALV_PAUSA_ANTES_CERRAR;
  inicioMovValvula = millis();
}

// Orden de una persona: energiza el cierre aunque ya conste cerrada.
void forzarCierreValvula() {
  if (estadoValvula == VALV_DETENIDA_CERRADA) estadoValvula = VALV_DETENIDA_INDEFINIDA;
  solicitarCerrarValvula();
}

// Detiene el motor de la valvula. NO corta el agua.
void solicitarDetenerValvula() {
  // Con rele no hay motor que parar, y soltar la senal abriria el agua: se cierra
  if (VALV_MANTENER_SENAL) {
    solicitarCerrarValvula();
    return;
  }
  bool enMarcha = estadoValvula == VALV_ABRIENDO || estadoValvula == VALV_PAUSA_ANTES_ABRIR ||
                  valvulaCerrando();
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, LOW);
  if (!enMarcha) return;
  estadoValvula = VALV_DETENIDA_INDEFINIDA;
  aguaActiva = true;
  aguaDesde = millis();   // se respeta la parada; el limite vuelve a contar desde aqui
}

// Devuelve la valvula al automatico: cierra y espera el tiempo de override,
// contado desde que termina de cerrar.
void terminarManualValvula() {
  riegoManual = false;
  forzarCierreValvula();
  activarOverrideMs(ovRiego, (unsigned long)manualOverrideSeg * 1000UL + tiempoMovValvulaMs());
}

// Segundos que faltan para cerrar la valvula abierta a mano (0 = no aplica).
int riegoManualRestaSeg() {
  if (!riegoManual) return 0;
  unsigned long t = millis() - riegoManualDesde, total = (unsigned long)tiempoManualMin * 60000UL;
  return t >= total ? 0 : (int)((total - t + 999) / 1000);
}

// Limites de tiempo con agua, en manual y en automatico. No dependen del RTC.
void vigilarTiempoAgua() {
  if (riegoManual) {
    if (riegoManualRestaSeg() == 0) {
      Serial.printf("[RIEGO] %d min abierta a mano: cerrando\n", tiempoManualMin);
      terminarManualValvula();
    }
    return;
  }
  if (estadoValvula == VALV_DETENIDA_CERRADA) {
    aguaActiva = false;
    return;
  }
  if (valvulaCerrando() || !aguaActiva) return;
  // Fin del pulso. Con agua y sin pulso en marcha tambien se cierra.
  if (faseRiego != RIEGO_PULSO || millis() - aguaDesde >= pulsoMs) solicitarCerrarValvula();
}

void actualizarValvula() {
  unsigned long t = millis() - inicioMovValvula;
  switch (estadoValvula) {
    case VALV_ABRIENDO:
      if (t >= duracionMovValvulaMs) {
        if (!VALV_MANTENER_SENAL) digitalWrite(MOSFET_ABRIR, LOW);
        estadoValvula = VALV_DETENIDA_ABIERTA;
        guardarEstadoValvula(VALV_NVS_ABIERTA);
      }
      break;
    case VALV_CERRANDO:
      if (t >= duracionMovValvulaMs) {
        if (!VALV_MANTENER_SENAL) digitalWrite(MOSFET_CERRAR, LOW);
        estadoValvula = VALV_DETENIDA_CERRADA;
        guardarEstadoValvula(VALV_NVS_CERRADA);
      }
      break;
    case VALV_PAUSA_ANTES_ABRIR:
      if (t >= DEAD_TIME_VALV) {
        digitalWrite(MOSFET_ABRIR, HIGH);
        estadoValvula = VALV_ABRIENDO;
        duracionMovValvulaMs = tiempoMovValvulaMs();
        inicioMovValvula = millis();
      }
      break;
    case VALV_PAUSA_ANTES_CERRAR:
      if (t >= DEAD_TIME_VALV) {
        digitalWrite(MOSFET_CERRAR, HIGH);
        estadoValvula = VALV_CERRANDO;
        duracionMovValvulaMs = tiempoMovValvulaMs();
        inicioMovValvula = millis();
      }
      break;
    default: break;
  }
}

bool sueloFiable() {
  unsigned long limite = max(3UL * (unsigned long)intervaloSensores, 10000UL);
  return sueloValido && millis() - ultimoSueloMs <= limite;
}

bool valvulaDandoAgua() {
  return estadoValvula == VALV_DETENIDA_ABIERTA || estadoValvula == VALV_ABRIENDO ||
         estadoValvula == VALV_PAUSA_ANTES_ABRIR;
}

int restoHoySeg() { return max(0, limiteDiarioMin * 60 - regadoHoySeg); }

void riegoEsperar(bool aprender) {
  faseRiego = RIEGO_ESPERA;
  pulsoAprender = aprender;
  pulsoFin = millis();
}

// En cada vuelta: detecta el final del pulso, lo cierre quien lo cierre.
void vigilarPulso() {
  if (riegoManual) {            // ese riego no sirve para aprender
    if (faseRiego == RIEGO_PULSO) regadoHoySeg = max(0, regadoHoySeg - (int)((pulsoMs - min(pulsoMs, millis() - pulsoDesde)) / 1000));
    riegoEsperar(false);
    return;
  }
  if (faseRiego != RIEGO_PULSO || valvulaDandoAgua()) return;
  pulsoRealMs = min(pulsoMs, millis() - pulsoDesde);
  if (pulsoRealMs < pulsoMs) pulsoRecortado = true;
  regadoHoySeg = max(0, regadoHoySeg - (int)((pulsoMs - pulsoRealMs) / 1000));
  riegoEsperar(pulsoRealMs >= PULSO_MIN_MS / 2);
  guardarRiego();
}

// Ajusta el modelo con lo que ha subido la humedad en el ultimo pulso.
void aprenderRiego() {
  float minutos = pulsoRealMs / 60000.0f;
  // Con el maximo: mientras se espera, la tierra ya se esta secando
  float subida = max(humedadFina, pulsoHumMax) - pulsoHumIni;
  if (pulsoHumMax - pulsoHumIni >= SUBIDA_VISIBLE) {
    riegosSinRespuesta = 0;
    minutosSinRespuesta = 0;
    // En subidas pequenas pesan demasiado el ruido y la evaporacion
    if (pulsoHumMax < 99 && (gananciaRiego == 0 || subida >= 2 * SUBIDA_VISIBLE)) {
      float medida = subida / minutos;
      // Cada riego corrige una parte: una medida rara no cambia el modelo de golpe
      if (gananciaRiego == 0) gananciaRiego = medida;
      else gananciaRiego += 0.3f * (clampf(medida, gananciaRiego / 2.5f, gananciaRiego * 2.5f) - gananciaRiego);
      gananciaRiego = clampf(gananciaRiego, GANANCIA_MIN, GANANCIA_MAX);
      long tardo = (long)(pulsoMaxEn - pulsoFin);   // negativo: se asento regando
      float objetivo = clampf(tardo * 1.2f, ESPERA_MIN_MS, ESPERA_MAX_MS);
      esperaRiegoMs = (unsigned long)(esperaRiegoMs + 0.3f * (objetivo - (float)esperaRiegoMs));
    }
  } else if (gananciaRiego == 0 || gananciaRiego * minutos >= 3 * SUBIDA_VISIBLE) {
    // Se esperaba notarlo y no se ha notado
    gananciaRiego = gananciaRiego == 0 ? 0 : max(GANANCIA_MIN, gananciaRiego / 2);
    minutosSinRespuesta += minutos;
    if (++riegosSinRespuesta >= 3 && minutosSinRespuesta >= 5) {
      riegoBloqueado = true;
      Serial.println("[RIEGO] el sensor no nota el agua: automatico bloqueado");
    }
  }
  Serial.printf("[RIEGO] %.1f min: %.1f -> %.1f %%. Aprendido: %.2f %%/min, espera %d min\n",
                minutos, pulsoHumIni, humedadFina, gananciaRiego, (int)(esperaRiegoMs / 60000UL));
  guardarRiego();
}

// Con cada lectura del suelo: sigue la respuesta y decide cuando se ha asentado.
void observarRiego() {
  static unsigned long muestraEn = 0;
  static float muestra = 0;
  static bool hayMuestra = false;
  if (!sueloFiable()) {
    pulsoAprender = false;
    hayMuestra = false;
    pidTendencia = 0;
    return;
  }
  unsigned long ahora = millis();
  if (!hayMuestra || ahora - muestraEn >= 5UL * 60000UL) {
    pidTendencia = hayMuestra ? (humedadFina - muestra) * 3600000.0f / (ahora - muestraEn) : 0;
    muestra = humedadFina;
    muestraEn = ahora;
    hayMuestra = true;
  }
  if (faseRiego == RIEGO_REPOSO) return;
  if (humedadFina > pulsoHumMax + 0.3f) {
    pulsoHumMax = humedadFina;
    pulsoMaxEn = ahora;
  }
  if (faseRiego != RIEGO_ESPERA || ahora - pulsoFin < esperaRiegoMs) return;
  if (pulsoAprender && ahora - pulsoFin < ESPERA_MAX_MS) {
    bool visto = pulsoHumMax - pulsoHumIni >= SUBIDA_VISIBLE;
    unsigned long quieto = esperaRiegoMs / 3;
    if (visto && ahora - pulsoMaxEn < quieto) return;    // aun sube
    bool debiaVerse = gananciaRiego == 0 || gananciaRiego * pulsoRealMs / 60000.0f >= 3 * SUBIDA_VISIBLE;
    if (!visto && debiaVerse) return;                    // puede ser lento
  }
  if (pulsoAprender) {
    aprenderRiego();
    // El integral corrige lo que falta siempre (evaporacion, drenaje). No crece
    // si al pulso le faltaron minutos: no seria culpa del calculo.
    float error = umbralHumedad - humedadFina;
    if (error < 0 || !pulsoRecortado) pidIntegral = clampf(pidIntegral + PID_I * error, 0, PID_I_MAX);
  }
  faseRiego = RIEGO_REPOSO;
}

// Milisegundos de agua que tocan ahora; 0 = no regar.
unsigned long calcularPulso() {
  if (pidObjetivo != umbralHumedad) {
    pidObjetivo = umbralHumedad;
    pidIntegral = 0;
  }
  float error = umbralHumedad - humedadFina;
  if (error < PID_BANDA) return 0;
  float minutos;
  if (gananciaRiego == 0) {
    minutos = 2 << min(riegosSinRespuesta, 2);   // pulsos de prueba: 2, 4 y 8 min
  } else {
    float derivada = clampf(-PID_D * pidTendencia * (esperaRiegoMs / 3600000.0f), -3, 3);
    minutos = (PID_P * error + pidIntegral + derivada) / gananciaRiego;
  }
  float ms = minutos * 60000.0f;
  if (ms < PULSO_MIN_MS) return 0;
  float tope = min((float)PULSO_MAX_MS, restoHoySeg() * 1000.0f);
  if (gananciaRiego > 0) tope = min(tope, max((float)PULSO_MIN_MS, PULSO_SUBE_MAX / gananciaRiego * 60000.0f));
  pulsoRecortado = ms > tope;
  if (pulsoRecortado) ms = tope;
  return ms < PULSO_MIN_MS ? 0 : (unsigned long)ms;
}

void checkRiego() {
  if (riegoManual || overrideActivo(ovRiego)) return;

  // Un cierre en curso se completa siempre antes de decidir otra cosa
  if (valvulaCerrando()) return;
  if (estadoValvula == VALV_DETENIDA_INDEFINIDA) {
    solicitarCerrarValvula();
    return;
  }

  DateTime now;
  if (!horaUtilizable(now)) {   // sin hora fiable no se riega
    solicitarCerrarValvula();
    return;
  }

  int hoy = (now.year() * 100 + now.month()) * 100 + now.day();
  if (hoy != diaRiego) {
    diaRiego = hoy;
    regadoHoySeg = 0;
  }
  // Tras reiniciar no se sabe si el ultimo riego de hoy ya ha llegado al sensor
  if (!diaRiegoVisto && regadoHoySeg > 0 && faseRiego == RIEGO_REPOSO) riegoEsperar(false);
  diaRiegoVisto = true;

  int minActual = now.hour() * 60 + now.minute();
  if (!enFranja(onHora, onMin, offHora, offMin, minActual)) {
    riegoBloqueado = false;   // la siguiente franja hace otro intento
    solicitarCerrarValvula();
    return;
  }
  if (!sueloFiable()) {       // sin medida no se sabe cuando parar
    solicitarCerrarValvula();
    return;
  }
  if (faseRiego == RIEGO_PULSO) {
    if (humedadFina >= umbralHumedad) solicitarCerrarValvula();   // ya ha llegado
    return;
  }
  if (valvulaDandoAgua()) {
    solicitarCerrarValvula();
    return;
  }
  if (riegoBloqueado || faseRiego != RIEGO_REPOSO) return;

  unsigned long ms = calcularPulso();
  if (ms == 0) return;
  // El gasto se apunta antes de abrir, por si se va la luz a mitad
  int antes = regadoHoySeg;
  regadoHoySeg += (int)(ms / 1000);
  pulsoMs = ms;
  if (!guardarRiego() || !solicitarAbrirValvula()) {
    regadoHoySeg = antes;
    return;
  }
  Serial.printf("[RIEGO] pulso de %d s (humedad %.1f, objetivo %d)\n", (int)(ms / 1000), humedadFina, umbralHumedad);
  pulsoDesde = pulsoMaxEn = millis();
  pulsoHumIni = pulsoHumMax = humedadFina;
  faseRiego = RIEGO_PULSO;
}

int pulsoRestaSeg() {
  return faseRiego == RIEGO_PULSO ? (int)((pulsoMs - min(pulsoMs, millis() - pulsoDesde)) / 1000) : 0;
}

// Que esta haciendo el riego automatico, para la web. Sin comillas.
String riegoTxt() {
  if (riegoManual) return "";
  if (faseRiego == RIEGO_PULSO) {
    return "Regando: quedan " + String(pulsoRestaSeg()) + " s";
  }
  if (faseRiego == RIEGO_ESPERA) return "Esperando a que el agua llegue al sensor";
  return "";
}

String riegoAprendidoTxt() {
  String t = "Hoy ha regado " + String(max(0, regadoHoySeg - pulsoRestaSeg()) / 60.0f, 1) + " de " + String(limiteDiarioMin) + " min. ";
  if (gananciaRiego == 0) return t + "Todavía está aprendiendo cómo responde la tierra.";
  return t + "Ha aprendido que la humedad sube " + String(gananciaRiego, 1) + " % por minuto de agua y que hay que esperar " +
         String((int)((esperaRiegoMs + 30000UL) / 60000UL)) + " min para notarlo.";
}

// ============================================================
//   PUERTAS (BTS7960)
// ============================================================
void puertasDetener() {
  ledcWrite(BTS_RPWM, 0);
  ledcWrite(BTS_LPWM, 0);
  digitalWrite(BTS_REN, LOW);
  digitalWrite(BTS_LEN, LOW);
  if (estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO) {
    haMovidoPuertas = true;
    ultimoSentidoAbrir = (estadoPuertas == PT_ABRIENDO);
    motorPuertasApagadoEn = millis();
  }
  pwmActualPuertas = 0;
  inicioCorrienteAlta = 0;
  inicioCorrienteBaja = 0;
  inicioCorrienteMarcha = 0;
  corrienteMovimientoDetectada = false;
}

bool buscandoReferencia() { return refFase != REF_NINGUNA; }

const char* causaPuertasTxt() {
  switch (causaPuertas) {
    case CAUSA_PARADA:      return "PARADAS por orden";
    case CAUSA_ATASCO:      return "ERROR: atasco";
    case CAUSA_SIN_CONSUMO: return "ERROR: motor sin consumo";
    case CAUSA_AMBIGUA:     return "ERROR: posicion dudosa";
    case CAUSA_TIEMPO:      return "ERROR: tiempo excedido";
    case CAUSA_CALIBRACION: return "ERROR: calibracion interrumpida";
    case CAUSA_PWM:         return "ERROR: control del motor (PWM)";
    default:                return "ERROR: posicion desconocida";
  }
}

// Corta el motor y bloquea las puertas. Ningun automatismo sale de PT_ERROR.
void puertasFallo(CausaPuertas causa) {
  falloAbriendo  = (estadoPuertas == PT_ABRIENDO);
  falloCorriente = corrienteActual;
  puertasDetener();
  estadoPuertas = PT_ERROR;
  causaPuertas = causa;
  refFase = REF_NINGUNA;
  retrocediendo = false;
  desdeExtremo = false;
  registrarManiobra("detenidas", causaPuertasTxt());
}

// Parada pedida por una persona: cancela tambien secuencias y temporizadores.
void puertasParar() {
  if (calibrando) calibResultado = "❌ Calibración cancelada: se han parado las puertas.";
  calibrando = false;
  calibEsperando = false;
  cierreTemporalEn = 0;
  cierreTemporalPendiente = false;
  cerradaPorViento = false;
  puertasFallo(CAUSA_PARADA);
  activarOverrideMs(ovPuertas, (unsigned long)manualOverrideSeg * 1000UL);
}

// Solo por orden de una persona
void puertasRearmar() {
  fallosAbrir = 0;
  fallosCerrar = 0;
}

bool puertasAbiertasOAbriendo() {
  return estadoPuertas == PT_ABIERTAS || estadoPuertas == PT_ABRIENDO ||
         (estadoPuertas == PT_PAUSA_ANTES_MOVER && movPendiente == PT_ABRIENDO);
}

void puertasProgramar(bool abrir) {
  puertasDetener();
  movPendiente  = abrir ? PT_ABRIENDO : PT_CERRANDO;
  estadoPuertas = PT_PAUSA_ANTES_MOVER;
  inicioMovPuertas = millis();
}

// Deduce de donde parte el movimiento y cuanto deberia durar.
// Cerrar sin conocer la posicion inicia la busqueda de referencia.
// parado: tiempo que el motor llevaba atascado, que no cuenta como avance.
void puertasPreparar(bool abrir, unsigned long parado) {
  bool enExtremo = (estadoPuertas == PT_CERRADAS || estadoPuertas == PT_ABIERTAS);
  bool moviendo  = (estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO);
  esperadoMs = 0;
  if (enExtremo) {
    // Al calibrar no se usa la medida anterior: puede haber cambiado el montaje
    if (calibrando) esperadoMs = abrir ? 0 : calibAbrirMs;
    else esperadoMs = abrir ? recorridoAbrirMs : recorridoCerrarMs;
  } else if (moviendo && desdeExtremo) {
    unsigned long avance = millis() - inicioMovPuertas;
    esperadoMs = (avance > parado) ? avance - parado : 0;
  } else if (!abrir) {
    refFase = REF_CERRANDO;
  }
  desdeExtremo = enExtremo;
}

void puertasSolicitarMover(bool abrir, const char* motivo) {
  EstadoPuertas destino       = abrir ? PT_ABIERTAS : PT_CERRADAS;
  EstadoPuertas moviendoHacia = abrir ? PT_ABRIENDO : PT_CERRANDO;

  if (buscandoReferencia()) return;   // nada interrumpe la busqueda salvo parar
  if (estadoPuertas == destino) return;
  if (estadoPuertas == moviendoHacia) return;
  if (estadoPuertas == PT_PAUSA_ANTES_MOVER && movPendiente == moviendoHacia) return;
  if (abrir && (estadoPuertas == PT_ERROR || !vientoInicializado || vientoAlto)) return;
  if (estadoPuertas == PT_PAUSA_ANTES_MOVER && desdeExtremo) {
    estadoPuertas = destino;          // aun no habia salido del extremo
    return;
  }

  puertasPreparar(abrir, 0);
  retrocediendo = false;
  motivoPuertas = motivo;
  puertasProgramar(abrir);
}

void puertasAbrir(const char* motivo)  { puertasSolicitarMover(true, motivo); }
void puertasCerrar(const char* motivo) { puertasSolicitarMover(false, motivo); }

void puertasEscribirPWM(int duty) {
  pwmActualPuertas = constrain(duty, 0, velocidadPuertas);
  if (estadoPuertas == PT_ABRIENDO) {
    ledcWrite(BTS_LPWM, 0);
    if (!ledcWrite(BTS_RPWM, pwmActualPuertas)) pwmOK = false;
  } else {
    ledcWrite(BTS_RPWM, 0);
    if (!ledcWrite(BTS_LPWM, pwmActualPuertas)) pwmOK = false;
  }
}

void moverMotorPuertas(bool abriendo) {
  if (!pwmOK) {
    puertasFallo(CAUSA_PWM);
    return;
  }
  digitalWrite(BTS_REN, HIGH);
  digitalWrite(BTS_LEN, HIGH);
  pwmActualPuertas = 0;
  inicioCorrienteAlta = 0;
  inicioCorrienteBaja = 0;
  inicioCorrienteMarcha = 0;
  corrienteMovimientoDetectada = false;
  ledcWrite(BTS_LPWM, 0);
  ledcWrite(BTS_RPWM, 0);
  if (abriendo) {
    estadoPuertas = PT_ABRIENDO;
    registrarManiobra("abriendo", motivoPuertas);
  } else {
    estadoPuertas = PT_CERRANDO;
    registrarManiobra("cerrando", motivoPuertas);
  }
  inicioMovPuertas = millis();
}

void puertasFinalizar(bool abiertas, unsigned long duracion) {
  puertasDetener();
  estadoPuertas = abiertas ? PT_ABIERTAS : PT_CERRADAS;
  ultimoRecorridoMs = desdeExtremo ? duracion : 0;
  refFase = REF_NINGUNA;
  retrocediendo = false;
  causaPuertas = CAUSA_NINGUNA;
  if (abiertas) fallosAbrir = 0;
  else fallosCerrar = 0;
  registrarManiobra(abiertas ? "abiertas" : "cerradas", motivoPuertas);
  Serial.printf("[PUERTAS] posicion estimada, recorrido %.1f s\n", duracion / 1000.0f);
}

// Cierre dudoso: se comprueba abriendo un poco y volviendo a cerrar. Es igual
// con viento fuerte: dura unos 2 s y termina cerrando.
void puertasComprobarCierre() {
  Serial.println("[REF] cierre sin verificar: se comprueba con una apertura breve");
  desdeExtremo = false;
  refFase = REF_SONDEO;
  puertasProgramar(true);
}

void puertasAtasco() {
  bool abriendo = (estadoPuertas == PT_ABRIENDO);
  falloCorriente = corrienteActual;
  int fallos = abriendo ? ++fallosAbrir : ++fallosCerrar;
  Serial.printf("ATASCO/sobrecorriente: %.2f A (umbral %.2f A), fallo %d al %s\n",
                corrienteActual, corrienteAtasco, fallos, abriendo ? "abrir" : "cerrar");
  // Sin referencia, calibrando o ya retrocediendo no hay retroceso seguro
  if (calibrando || buscandoReferencia() || retrocediendo || fallos > reintentosAtasco) {
    puertasFallo(CAUSA_ATASCO);
    return;
  }
  puertasPreparar(!abriendo, millis() - inicioCorrienteAlta);
  retrocediendo = true;
  motivoPuertas = "retroceso por atasco";
  puertasProgramar(!abriendo);
}

void actualizarPuertas() {
  if (estadoPuertas == PT_PAUSA_ANTES_MOVER) {
    bool abrir = (movPendiente == PT_ABRIENDO);
    bool invierte = haMovidoPuertas && ultimoSentidoAbrir != abrir;
    if (millis() - inicioMovPuertas >= DEAD_TIME_PUERT &&
        (!invierte || millis() - motorPuertasApagadoEn >= DEAD_TIME_INVERSION)) {
      moverMotorPuertas(abrir);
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
  if (!pwmOK) {
    puertasFallo(CAUSA_PWM);
    return;
  }

  unsigned long tiempoMax = (unsigned long)(tiempoRecorrido + margenSeguridad) * 1000UL;
  int pinIS = (estadoPuertas == PT_ABRIENDO) ? PIN_R_IS : PIN_L_IS;
  corrienteActual = leerCorriente(pinIS);

  bool abriendo = (estadoPuertas == PT_ABRIENDO);
  unsigned long ahora = millis();
  bool arrancado = transcurrido >= ARRANQUE_MOTOR_MS;

  // Consumo de marcha: hace falta sostenido para aceptar despues un final.
  if (arrancado && corrienteActual >= corrienteMinima) {
    if (inicioCorrienteMarcha == 0) inicioCorrienteMarcha = ahora;
    else if (ahora - inicioCorrienteMarcha >= MARCHA_MINIMA_MS) corrienteMovimientoDetectada = true;
  } else {
    inicioCorrienteMarcha = 0;
  }

  // Sobrecorriente TOTAL de ambos actuadores, tambien durante la rampa.
  if (arrancado && corrienteActual > corrienteAtasco) {
    if (inicioCorrienteAlta == 0) inicioCorrienteAlta = ahora;
    else if (ahora - inicioCorrienteAlta >= (unsigned long)tiempoAtascoMs) {
      puertasAtasco();
      return;
    }
  } else {
    inicioCorrienteAlta = 0;
  }

  // La ausencia de consumo solo se interpreta con el PWM ya estable.
  unsigned long estableMs = (unsigned long)max(0, rampaMs) + 500UL;
  bool estable = transcurrido >= estableMs;

  if (estable && corrienteMovimientoDetectada && corrienteActual < corrienteMinima) {
    if (inicioCorrienteBaja == 0) {
      inicioCorrienteBaja = ahora;
    } else if (ahora - inicioCorrienteBaja >= TIEMPO_FIN_CARRERA_MS) {
      unsigned long duracion = inicioCorrienteBaja - inicioMovPuertas;
      if (abriendo) {
        // Demasiado pronto: perdida de senal, o la posicion no era la supuesta
        unsigned long minimo = (esperadoMs > 0) ? esperadoMs * 6 / 10 :
                               (desdeExtremo ? RECORRIDO_MINIMO_MS : 0);
        if (refFase == REF_SONDEO || duracion < minimo) puertasFallo(CAUSA_AMBIGUA);
        else puertasFinalizar(true, duracion);
        return;
      }
      // Un cierre solo se acepta si dura lo previsto. Si no, se comprueba.
      bool dudoso = esperadoMs == 0 || duracion < esperadoMs * 3 / 4 ||
                    duracion > max(esperadoMs * 3 / 2, estableMs + 300UL);
      if (refFase == REF_CONFIRMANDO) {
        if (duracion < esperadoMs * 3 / 4) { puertasFallo(CAUSA_AMBIGUA); return; }
      } else if (refFase == REF_CERRANDO || dudoso) {
        puertasComprobarCierre();
        return;
      }
      // Se mantiene la orden hasta completar el tiempo previsto: en el extremo
      // no circula corriente, y si se perdio la medida se acaba de cerrar.
      if (transcurrido >= esperadoMs * 11 / 10 ||
          (refFase == REF_NINGUNA && transcurrido >= tiempoMax)) {
        puertasFinalizar(false, duracion);
        return;
      }
    }
  } else {
    inicioCorrienteBaja = 0;
  }

  if (transcurrido >= estableMs + ESPERA_CONSUMO_MS) {
    if (!corrienteMovimientoDetectada) {
      // Puede estar ya en el extremo o no haber motor/sensor: cero amperios
      // no prueba nada por si solo, asi que el cierre se comprueba.
      if (abriendo || refFase == REF_CONFIRMANDO) puertasFallo(CAUSA_SIN_CONSUMO);
      else puertasComprobarCierre();
      return;
    }
    if (refFase == REF_SONDEO) {
      esperadoMs = transcurrido;
      refFase = REF_CONFIRMANDO;
      puertasProgramar(false);
      return;
    }
  }

  // Si deshacer el sondeo cuesta mucho mas que el sondeo, no estaba cerrada.
  // Esta fase tiene su propio plazo, ligado a la duracion del sondeo.
  if (refFase == REF_CONFIRMANDO) {
    if (transcurrido >= 2 * esperadoMs + 1000UL) puertasFallo(CAUSA_AMBIGUA);
    return;
  }

  // El timeout NO confirma que se haya alcanzado el extremo.
  if (transcurrido >= tiempoMax) puertasFallo(CAUSA_TIEMPO);
}

// Indica si ahora mismo estamos dentro de la franja de ventilacion de puertas.
bool franjaPuertasActiva() {
  if (!puertasPorHorario) return false;
  DateTime now;
  if (!horaUtilizable(now)) return false;
  int minActual = now.hour() * 60 + now.minute();
  return enFranja(pOnHora, pOnMin, pOffHora, pOffMin, minActual);
}

// Mide cada segundo, al margen de los demas sensores. El filtro decide la
// reapertura y el valor mostrado; el cierre no espera al filtro mas de 3 s.
void muestrearViento() {
  if (anemLecturas == 0 || millis() - anemUltimaLectura >= 2) {
    anemUltimaLectura = millis();
    anemSuma += analogReadMilliVolts(PIN_ANEMOMETRO);
    anemLecturas++;
  }
  unsigned long dt = millis() - ultimaMedicionVientoMs;
  if (dt < VENTANA_VIENTO_MS) return;
  vientoActual = leerViento();
  if (!vientoInicializado) {
    vientoFiltrado = vientoActual;
    vientoInicializado = true;
  } else {
    // 0 = sin filtro; 30 = constante de tiempo de 6 s; 100 = 20 s
    float tau = vientoSuavizado * 200.0f;
    vientoFiltrado += (vientoActual - vientoFiltrado) * dt / (tau + dt);
  }
  float maximo = vientoMaxKmh / KMH;
  bool alto = vientoActual >= maximo || anemMv >= ANEM_TOPE_MV;
  ventanasVientoAlto = alto ? min(ventanasVientoAlto + 1, VENTANAS_CIERRE) : 0;

  if (vientoFiltrado >= maximo || ventanasVientoAlto >= VENTANAS_CIERRE) vientoAlto = true;
  else if (!alto &&
           vientoFiltrado < ((vientoMaxKmh - vientoHistKmh) / KMH)) vientoAlto = false;
}

void aplicarProteccionViento() {
  // Se llama en cada vuelta del loop para que una lectura nueva de viento
  // no espere al intervalo periodico de automatismos de puertas.
  if (!vientoAlto) return;
  // La comprobacion del cierre ya acaba cerrando, y el retroceso tras un
  // atasco termina primero: libera lo que obstruye
  if (buscandoReferencia() || retrocediendo) return;
  if (estadoPuertas != PT_ERROR && puertasAbiertasOAbriendo()) {
    Serial.println("[SEGURIDAD] viento fuerte: orden inmediata de cierre");
    cerradaPorViento = true;
    puertasCerrar("viento");
  }
}

void checkPuertas() {
  // La reapertura tras viento solo vale mientras siga haciendo calor
  if (tempValida && temperaturaFiltrada <= (umbralTemperatura - histeresisTemp)) cerradaPorViento = false;

  if (calibrando) return;
  if (estadoPuertas == PT_ERROR) return;
  if (buscandoReferencia() || retrocediendo) return;

  bool abierta = puertasAbiertasOAbriendo();

  // VIENTO: prioridad maxima
  if (vientoAlto) {
    if (abierta) {
      Serial.println("[PUERTAS] cerrar por viento");
      cerradaPorViento = true;
      puertasCerrar("viento");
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
      puertasAbrir("horario");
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
    puertasAbrir(cerradaPorViento ? "sigue caliente tras viento" : "temperatura");
    cerradaPorViento = false;
    if (estadoPuertas == PT_PAUSA_ANTES_MOVER) {
      ultimoMovTempPuertas = millis();
      hayMovTemp = true;
    }
  } else if (abierta && temperaturaFiltrada <= (umbralTemperatura - histeresisTemp)) {
    Serial.println("[PUERTAS] cerrar por temperatura");
    puertasCerrar("temperatura");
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
//   - Calibrando: un toque (50 ms) detiene las puertas.
//   - Activa override manual de PUERTAS.
//   - Viento: bloquea solo apertura, no cierre.
// ============================================================
int overrideTemporalSeg() { return max(manualOverrideSeg, aperturaTemporalSeg + 10); }

// Abre, espera aperturaTemporalSeg y cierra; despues vuelve el automatico.
void abrirTemporal(const char* motivo) {
  puertasAbrir(motivo);
  cierreTemporalPendiente = true;
  activarOverrideMs(ovPuertas, (unsigned long)overrideTemporalSeg() * 1000UL);
}

// Una sola vez por arranque, al quedar las puertas cerradas y comprobadas.
// Cualquier orden de una persona o un fallo la anulan.
void checkAperturaArranque() {
  if (!aperturaArranque || buscandoReferencia()) return;
  if (estadoPuertas != PT_CERRADAS) {
    if (estadoPuertas == PT_ERROR || puertasAbiertasOAbriendo()) aperturaArranque = false;
    return;
  }
  aperturaArranque = false;
  if (vientoAlto) {
    Serial.println("Apertura de arranque anulada: viento fuerte");
    return;
  }
  Serial.printf("Apertura de arranque: %d s\n", aperturaTemporalSeg);
  abrirTemporal("arranque");
}

void pulsarAccion(const char* nombre) {
  if (!buscandoReferencia()) cerradaPorViento = false;
  int overrideSeg = overrideTemporalSeg();
  unsigned long overrideMs = (unsigned long)overrideSeg * 1000UL;

  if (buscandoReferencia()) {
    Serial.printf("Pulsador %s ignorado: buscando referencia\n", nombre);
    return;
  }

  if (estadoPuertas == PT_CERRADAS) {
    if (vientoAlto) {
      Serial.printf("Pulsador %s ignorado: viento fuerte (no se abre)\n", nombre);
      return;
    }
    abrirTemporal("pulsador");
    Serial.printf("Pulsador %s -> apertura temporal %d s (override %d s)\n",
                  nombre, aperturaTemporalSeg, overrideSeg);
  } else if (puertasAbiertasOAbriendo()) {
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    activarOverrideMs(ovPuertas, overrideMs);
    Serial.printf("Pulsador %s -> cierre (override %d s)\n", nombre, overrideSeg);
    puertasCerrar("pulsador");
  } else if (estadoPuertas == PT_ERROR) {
    // Recuperacion: cerrar es el unico movimiento permitido desde ERROR
    puertasRearmar();
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    activarOverrideMs(ovPuertas, overrideMs);
    Serial.printf("Pulsador %s -> recuperacion de ERROR: cerrando\n", nombre);
    puertasCerrar("recuperacion por pulsador");
  } else {
    Serial.printf("Pulsador %s ignorado (estado: %s)\n",
                  nombre, estadoPuertasTxt().c_str());
  }
}

void pulsadorPararCalibracion() {
  // Se anulan ambos: seguir pulsando no debe lanzar la recuperacion a los 5 s
  pulsador1Disparado = true;
  pulsador2Disparado = true;
  Serial.println("Pulsador -> calibracion detenida");
  puertasParar();
}

void checkPulsadores() {
  unsigned long ahora = millis();

  // ---- Pulsador EXTERIOR ----
  bool p1 = digitalRead(PIN_PULSADOR_EXTERIOR);
  if (p1 == LOW) {
    if (estadoP1Anterior == HIGH) {
      inicioPulsado1 = ahora;
      pulsador1Disparado = false;
    } else if (calibrando) {
      if (!pulsador1Disparado && (ahora - inicioPulsado1) >= PULSADOR_PARADA_MS) pulsadorPararCalibracion();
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
    } else if (calibrando) {
      if (!pulsador2Disparado && (ahora - inicioPulsado2) >= PULSADOR_PARADA_MS) pulsadorPararCalibracion();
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
    puertasCerrar("fin de apertura temporal");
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
  aperturaArranque = false;
  calibResultado = "";
  calibFase = 0;
  cerradaPorViento = false;
  calibEsperando = false;
  calibAbrirMs = 0;
  calibReiniciarStats();
  puertasRearmar();
  cierreTemporalPendiente = false;
  cierreTemporalEn = 0;
  activarOverrideMs(ovPuertas, 15UL * 60 * 1000);
  calibInicio = millis();
  puertasCerrar("calibracion");
}

void calibTerminar(bool ok, const char* causa) {
  calibrando = false;
  calibEsperando = false;
  if (!ok && estadoPuertas != PT_ERROR) puertasFallo(CAUSA_CALIBRACION);
  cierreTemporalPendiente = false;
  cierreTemporalEn = 0;
  ovPuertas.flag = false;
  Serial.printf("[CALIB] FIN (%s)\n", causa);
  Serial.println("[CALIB] Con dos actuadores en paralelo, IS mide la corriente conjunta.");
  Serial.println("[CALIB] Ajusta cMin por debajo de la marcha de UN actuador (cuando el otro ya paro).");
  Serial.println("[CALIB] Ajusta cAtas por encima de la marcha normal conjunta y valida con carga.");
}

// Sirven para rechazar despues un final que llegue demasiado pronto.
bool calibGuardarRecorridos(unsigned long abrir, unsigned long cerrar) {
  if (abrir == 0 || cerrar == 0 || abrir > 2 * cerrar || cerrar > 2 * abrir) {
    Serial.println("[CALIB] Recorridos incoherentes: no se guardan");
    return false;
  }
  recorridoAbrirMs = (int)abrir;
  recorridoCerrarMs = (int)cerrar;
  bool ok = guardarConfig();
  Serial.printf("[CALIB] Recorrido completo: abrir %lu ms, cerrar %lu ms\n", abrir, cerrar);
  return ok;
}

void actualizarCalibracion() {
  if (!calibrando) return;

  unsigned long timeoutFase = (unsigned long)(tiempoRecorrido + margenSeguridad + 10) * 1000UL;
  // Esta comprobacion va antes de todos los returns, tambien durante el
  // movimiento; en v2.12 quedaba omitida en las fases de movimiento.
  if (millis() - calibInicio > 3UL * timeoutFase) {
    calibTerminar(false, "timeout global");
    calibResultado = "❌ Calibración cancelada: ha tardado demasiado. Revisa que las puertas se muevan bien y el valor de «Tiempo recorrido».";
    return;
  }

  if (vientoAlto) {
    calibTerminar(false, "viento fuerte durante calibracion");
    calibResultado = "❌ Calibración cancelada por viento fuerte: se ha ordenado cerrar las puertas. Repítela cuando amaine.";
    puertasCerrar("viento");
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
    calibResultado = "❌ Calibración cancelada: falló el movimiento de las puertas. Mira el aviso de la parte superior.";
    return;
  }

  if (estadoPuertas == PT_PAUSA_ANTES_MOVER) return;

  if (calibEsperando) {
    if (millis() - calibEsperaDesde < CALIB_ESPERA_MS) return;
    calibEsperando = false;
    if (calibFase == 1) puertasAbrir("calibracion");
    else puertasCerrar("calibracion");
    return;
  }

  if (estadoPuertas == PT_ABIERTAS) {
    if (calibFase == 1) {
      calibImprimirFase("ABRIENDO");
      calibReiniciarStats();
      calibAbrirMs = ultimoRecorridoMs;
      calibFase = 2;
      calibEsperando = true;
      calibEsperaDesde = millis();
    } else if (calibFase == 0) {
      Serial.println("[CALIB] Puertas abiertas en fase inicial: cerrando primero");
      calibReiniciarStats();
      puertasCerrar("calibracion");
    }
    return;
  }

  if (estadoPuertas == PT_CERRADAS) {
    if (calibFase == 0) {
      if (calibN > 0) calibImprimirFase("CERRANDO (inicial)");
      else Serial.println("[CALIB] Ya estaba cerrada: fase inicial omitida");
      calibReiniciarStats();
      calibFase = 1;
      calibEsperando = true;
      calibEsperaDesde = millis();
    } else if (calibFase == 2) {
      calibImprimirFase("CERRANDO (final)");
      bool guardada = calibGuardarRecorridos(calibAbrirMs, ultimoRecorridoMs);
      calibTerminar(true, "ciclo completo");
      calibResultado = guardada
        ? "✅ Calibración completada y guardada. Las corrientes medidas están en el monitor serie, en las líneas [CALIB]."
        : "⚠️ El ciclo ha terminado, pero no se han guardado los recorridos: son incoherentes o falló la memoria. Comprueba que las puertas abren y cierran con suavidad y repite la calibración.";
    }
    return;
  }

}

// ============================================================
//   HANDLERS: hora y calibracion
// ============================================================
// Numero completo y finito; "12abc", "" o "nan" no valen.
bool leerNumero(const String &texto, double &v) {
  char* fin = NULL;
  v = strtod(texto.c_str(), &fin);
  return fin != texto.c_str() && *fin == 0 && isfinite(v);
}

void handlePonerHora() {
  if (!rtcOK) {
    responder(409, "text/plain", "No se puede ajustar la hora: no se detecta el reloj (DS3231). Revisa su cableado (SDA GPIO 16, SCL GPIO 17) y reinicia el equipo.");
    return;
  }
  if (!server.hasArg("t")) {
    responder(400, "text/plain", "No se ha recibido ninguna hora. Elige una fecha y hora y vuelve a intentarlo.");
    return;
  }
  double epoch;
  if (!leerNumero(server.arg("t"), epoch) || epoch < 1704067200.0 || epoch >= 4102444800.0) {
    responder(400, "text/plain", "La fecha no es válida: debe estar entre 2024 y 2099.");
    return;
  }
  DateTime nueva((uint32_t)epoch), leida;
  rtc.adjust(nueva);
  // adjust() no informa de errores: se relee antes de dar la hora por buena
  bool ok = leerReloj(leida) && !rtc.lostPower() && leida.unixtime() - nueva.unixtime() <= 2;
  rtcHoraFiable = ok;
  rtcAvanza = ok;
  relojBase = false;
  if (!ok) {
    responder(500, "text/plain", "El reloj no ha aceptado la hora. Revisa el cableado del DS3231 (SDA GPIO 16, SCL GPIO 17) y su pila.");
    return;
  }
  Serial.println("Hora del RTC ajustada y verificada");
  responder(200, "text/plain", "Hora ajustada correctamente");
}

void handleCalibrar() {
  if (vientoAlto) {
    responder(409, "text/plain", "No se puede calibrar con viento fuerte, porque hay que abrir las puertas. Espera a que amaine.");
    return;
  }
  if (calibrando) {
    responder(409, "text/plain", "Ya hay una calibración en curso. Espera a que termine.");
    return;
  }
  calibIniciar();
  responder(200, "text/plain",
    "Calibración iniciada: las puertas van a cerrar, abrir y cerrar. Mantén el recorrido despejado. Los valores [CALIB] salen por el monitor serie (115200).");
}

// ============================================================
//   WEB - PÁGINA HTML
//   Todos los marcadores van entre %...% para que no se solapen.
// ============================================================
String paginaHTML() {
  String h;
  h.reserve(26000);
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
.av{border-left:5px solid #ff9800;background:#33291a;border-radius:6px;padding:10px 12px;margin:8px 0;line-height:1.4}
.av.err{border-color:#ff5252;background:#3a2020}
.av b{display:block}
.val.mal{color:#ff5252}
#resp{position:fixed;left:15px;right:15px;bottom:15px;padding:12px 15px;border-radius:8px;background:#2e7d32;color:#fff;box-shadow:0 2px 10px #000;cursor:pointer}
#resp.err{background:#b71c1c}
#asist{position:fixed;inset:0;overflow:auto;background:#1e1e1e;padding:15px}
#asist .card{max-width:560px;margin:0 auto}
#asist p{line-height:1.45}
#asist button{margin:4px 6px 4px 0}
.btn-gris{background:#555;color:#fff}
.btn-gris:hover{background:#666}
.caducado .val{color:#777;text-decoration:line-through}
</style></head><body>
<h1>🌱 Invernadero</h1>
<div id="conexion" role="alert"></div>
<div id="aviso" role="status"></div>
<div id="resp" role="alert" hidden onclick="this.hidden=true"></div>
<div id="modo"></div>

<div class="card">
<h2>📊 Lecturas <small id="edad"></small></h2>
<div class="grid">
  <div><div class="lbl">Hora</div><div class="val" id="hora">--</div></div>
  <div><div class="lbl">Suelo</div><div class="val" id="suelo">--%</div><div class="lbl" style="font-size:11px">raw: <span id="sueloRaw">--</span></div></div>
  <div><div class="lbl">Viento</div><div class="val" id="viento">-- km/h</div><div class="lbl" style="font-size:11px" id="vientoF"></div></div>
  <div><div class="lbl">Temp amb.</div><div class="val" id="temp">--°C</div><div class="lbl" style="font-size:11px" id="tempF"></div></div>
  <div><div class="lbl">Hum. amb.</div><div class="val" id="humAmb">--%</div></div>
  <div><div class="lbl">Válvula</div><div class="val" id="valvula">--</div></div>
  <div><div class="lbl">Puertas</div><div class="val" id="puertas">--</div><div class="lbl" style="font-size:11px" id="franjaTxt"></div><div class="lbl" style="font-size:11px" id="maniobra"></div></div>
  <div><div class="lbl">Corriente</div><div class="val" id="corr">-- A</div><div class="lbl" style="font-size:11px" id="ciclo"></div></div>
</div>
</div>

<div class="card">
<h2>🎛️ Control manual <small>(tras cerrar la válvula o mover las puertas, su automático espera %MOVER% s; el viento sigue protegiendo)</small></h2>
<button onclick="cmd('abrirValvula')">💧 Abrir válvula</button>
<button class="btn-red" onclick="cmd('cerrarValvula')">💧 Cerrar válvula</button>
<br><br>
<button onclick="cmd('abrirPuertas')">🔼 Abrir puertas</button>
<button class="btn-red" onclick="cmd('cerrarPuertas')">🔽 Cerrar puertas</button>
<button onclick="cmd('detenerPuertas')">⏸️ Parar puertas</button>
<br><br>
<button style="background:#ff9800" onclick="post('/calibrar')">📈 Calibrar puertas</button>
<div class="row" id="calib"></div>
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

<form onsubmit="return guardar(this)">

<div class="card">
<h2>💧 Riego</h2>
<div class="row">Encendido: <input type="number" name="onH" min="0" max="23" value="%ONH%"> :
<input type="number" name="onM" min="0" max="59" value="%ONM%"></div>
<div class="row">Apagado: <input type="number" name="offH" min="0" max="23" value="%OFFH%"> :
<input type="number" name="offM" min="0" max="59" value="%OFFM%"></div>
<small>Si encendido y apagado son iguales, el riego por horario queda desactivado.</small>
<div class="row">Humedad objetivo (%): <input type="number" name="uHum" min="0" max="98" value="%UHUM%"></div>
<small>Dentro del horario, si la tierra está por debajo, riega unos minutos, espera a que el agua llegue al sensor y vuelve a calcular. Aprende solo cuánto regar. Deja un horario de varias horas.</small>
<div class="row">Límite de riego automático al día (min): <input type="number" name="maxD" min="1" max="720" value="%MAXD%"></div>
<small id="riegoInfo"></small>
<div class="row">Tiempo máximo abierta a mano (min): <input type="number" name="tMan" min="1" max="720" value="%TMAN%"></div>
<small>Si abres la válvula a mano, se cierra sola al pasar este tiempo o cuando pulses «Cerrar válvula».</small>
</div>

<div class="card">
<h2>🚪 Puertas</h2>
<div class="row">Temp. apertura (°C): <input type="number" name="uTemp" min="0" max="50" value="%UTEMP%"></div>
<div class="row">Histéresis temp. (°C): <input type="number" name="hTemp" min="0" max="10" value="%HTEMP%"></div>
<div class="row">Tiempo mín. entre movim. por temp. (s): <input type="number" name="minT" min="30" max="3600" value="%MINT%"></div>
<div class="row">Viento máx. (km/h): <input type="number" name="uVienK" min="0" max="180" value="%UVIENTO%"></div>
<div class="row">Histéresis viento (km/h): <input type="number" name="hVienK" min="0" max="72" value="%HVIEN%"></div>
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
<div class="row">Corriente mínima (A): <input type="number" name="cMin" step="0.01" min="0.05" max="5" value="%CMIN%"></div>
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
&bull; Si están paradas o en ERROR: cierra para recuperar la referencia. Al terminar abren un instante y vuelven a cerrar.<br>
&bull; Durante la calibración basta un toque para detenerlas.<br>
El temporizador empieza a contar cuando la puerta termina de abrirse.<br>
Al encender el equipo, tras comprobar que están cerradas, las puertas también se abren una vez durante este tiempo (salvo con viento fuerte).</small>
</div>

<div class="card">
<h2>🖐️ Modo manual</h2>
<div class="row">Espera antes de volver al automático (s): <input type="number" name="mOver" min="10" max="3600" value="%MOVER%"></div>
<small>Se aplica a las puertas tras cada orden manual (web o pulsador), y al riego cuando se cierra la válvula.</small>
</div>

<div class="card">
<h2>📐 Calibración sensores</h2>
<div class="row" style="font-size:12px;color:#666">Mira el valor "raw" en Lecturas: anota el número con el sensor
al aire (seco) y con el sensor en agua/tierra muy mojada (húmedo), y pon esos números abajo.</div>
<div class="row">Suelo DRY (raw en aire, seco): <input type="number" name="sDry" min="0" max="4095" value="%SDRY%"></div>
<div class="row">Suelo WET (raw en agua, húmedo): <input type="number" name="sWet" min="0" max="4095" value="%SWET%"></div>
<small>Una lectura muy fuera de estos valores se trata como avería y no se riega. Con el seco cerca de 4095 no se puede detectar un cable cortado.</small>
<div class="row"><button type="button" onclick="anemAbrir()">🌬️ Calibrar anemómetro</button></div>
<div class="row">Viento: km/h por voltio <input type="number" name="vKmhV" step="0.01" min="0" max="1000" value="%VKMHV%"></div>
<div class="row">Viento: voltios en reposo <input type="number" name="vCeroV" step="0.001" min="0" max="2" value="%VCEROV%"></div>
<small>Los rellena el asistente. Con 0 km/h por voltio está sin calibrar y la velocidad es provisional.</small>
<div class="row">Suavizado viento (%): <input type="number" name="vWind" min="0" max="100" value="%VWIND%"></div>
<small>0 = sin filtro; 30 = suave (unos 6 s, recomendado); 100 = muy lento (unos 20 s). Con cualquier valor, 3 segundos seguidos por encima del viento máximo cierran las puertas.</small>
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

<div id="asist" role="dialog" aria-modal="true" aria-labelledby="asT" hidden><div class="card">
<h2 id="asT" tabindex="-1">🌬️ Calibrar anemómetro</h2>

<div data-paso="cero">
<p><b>Paso 1 de 3. Comprobar la señal.</b> Sujeta las cazoletas para que <b>no giren</b> y pulsa «Empezar».</p>
<button type="button" id="asEmpezar" onclick="anemMedir('cero', 4)">Empezar</button>
</div>

<div data-paso="giro">
<p><b>Paso 1 de 3.</b> Ahora <b>gíralo con la mano</b>, rápido, hasta que aparezca la confirmación.</p>
</div>

<div data-paso="metodo">
<p>✅ El anemómetro da señal.</p>
<p><b>Paso 2 de 3. Elige según lo que tengas a mano.</b></p>
<p><button type="button" onclick="anemPaso('ref')">Tengo un anemómetro de mano</button><br><small>Lo más fiable. Hace falta un día con viento.</small></p>
<p><button type="button" onclick="anemPaso('med')">Tengo una cinta métrica</button><br><small>Rápido y sin viento, pero aproximado: puede desviarse un 20 % o más.</small></p>
<p><button type="button" onclick="anemPaso('fab')">Tengo el dato del fabricante</button><br><small>A cuántos km/h corresponde un voltaje.</small></p>
</div>

<div data-paso="ref">
<p>Pon el otro anemómetro al lado y a la misma altura. Pulsa «Medir 30 segundos», fíjate en su <b>velocidad media</b> durante ese tiempo y escríbela al terminar.</p>
<p><small>Haz 2 o 3 medidas con viento de más de 10 km/h. Cuanto más viento, mejor. La protección sigue activa: las puertas pueden cerrarse.</small></p>
<button type="button" id="asMedir" onclick="anemMedir('ref', 30)">Medir 30 segundos</button>
<div id="asRef" hidden><div class="row">Media del otro anemómetro: <input type="number" id="asRefV" min="0" step="0.1">
<select id="asRefU"><option value="1">km/h</option><option value="3.6">m/s</option></select></div>
<button type="button" onclick="anemAnotar()">Añadir medida</button></div>
<div id="asLista"></div>
<div id="asRefFin" hidden><button type="button" onclick="anemRefFin()">Calcular</button>
<button type="button" class="btn-gris" onclick="anemBorrar()">Borrar medidas</button></div>
</div>

<div data-paso="med">
<p>1. Mide en centímetros desde el <b>eje de giro</b> hasta el <b>centro de una cazoleta</b>.</p>
<div class="row">Distancia (cm): <input type="number" id="asMed" min="1" max="50" step="0.1"></div>
<p>2. Pulsa «Empezar a girar» y dale a mano <b>20 vueltas seguidas</b>, a buen ritmo. Una marca de cinta en una cazoleta ayuda a contarlas. En la vuelta 20, pulsa el botón sin parar de girar.</p>
<button type="button" id="asVueltas" onclick="anemVueltas()">Empezar a girar</button>
<button type="button" id="asVueltasFin" onclick="anemVueltasFin()" hidden>He dado 20 vueltas</button>
</div>

<div data-paso="fab">
<p>Copia el dato del fabricante. Por ejemplo: «3,8 V = 30 m/s».</p>
<div class="row"><input type="number" id="asFabN" min="0" step="any"> voltios son <input type="number" id="asFabV" min="0" step="any"> <select id="asFabU"><option value="1">km/h</option><option value="3.6">m/s</option></select></div>
<p>¿Hay un divisor de tensión entre el anemómetro y la placa? Escribe qué parte del voltaje deja pasar.</p>
<div class="row">Llega a la placa (%): <input type="number" id="asFabD" min="1" max="100" step="any" value="100"></div>
<small>100 = conectado directamente. Con resistencias de 10 kΩ y 22 kΩ: 68,75.</small><br>
<button type="button" onclick="anemFab()">Calcular</button>
</div>

<div data-paso="fin">
<p><b>Paso 3 de 3. Revisar y guardar.</b></p>
<p id="asRes"></p>
<button type="button" id="asGuardar" onclick="anemGuardar()">Guardar calibración</button>
</div>

<div data-paso="hecho">
<p>✅ <b>Anemómetro calibrado.</b> Compara el viento de la pantalla con el real durante unos días de viento.</p>
</div>

<p id="asMsg" role="status"></p>
<button type="button" class="btn-gris" id="asAtras" onclick="anemAtras()">Atrás</button>
<button type="button" class="btn-gris" onclick="anemCerrar()" id="asCerrar">Cancelar</button>
</div></div>
<script>
var ultimoOK = Date.now(), REFRESCO = %IWEBJS%;
function el(id){ return document.getElementById(id); }
var respTimer = null;
function mostrar(txt, ok){
  var e = el('resp');
  e.innerText = txt;
  e.className = ok ? '' : 'err';
  e.hidden = false;
  clearTimeout(respTimer);
  respTimer = setTimeout(()=>{ e.hidden = true; }, ok ? 4000 : 12000);
}
// Con limite de tiempo: una WiFi caida dejaria la orden colgada sin avisar
function orden(url, datos){
  var corte = new AbortController();
  var reloj = setTimeout(()=>corte.abort(), 6000);
  return fetch(url,{method:'POST',headers:{'X-Invernadero':'1'},body:datos,signal:corte.signal})
    .then(r=>r.text().then(t=>({ok:r.ok,texto:t})))
    .catch(e=>({ok:false,texto:'No hay respuesta del invernadero y no se sabe si la orden ha llegado. Comprueba que sigues conectado a su WiFi y mira el estado antes de repetirla.'}))
    .finally(()=>clearTimeout(reloj));
}
function post(url){ orden(url).then(r=>{ mostrar(r.texto, r.ok); actualizar(); }); }
function cmd(a){ post('/manual?accion='+a); }
function guardar(f){
  orden('/config', new URLSearchParams(new FormData(f))).then(r=>{
    if (r.ok) { location.replace('/?guardado=1'); return; }
    // El servidor nombra el campo por su clave: se cambia por su etiqueta
    var m = r.texto.match(/en el campo (\w+)$/), c = m && f.elements[m[1]];
    if (c) {
      r.texto = r.texto.replace(m[1], '«' + c.closest('.row').textContent.trim().split(':')[0] + '».');
      c.focus();
    }
    mostrar(r.texto, false);
  });
  return false;
}
function enviarHora(epochSeg){ post('/ponerHora?t='+epochSeg); }
function epochNaivoDeFecha(d){
  return Math.floor(Date.UTC(d.getFullYear(), d.getMonth(), d.getDate(),
                              d.getHours(), d.getMinutes(), d.getSeconds()) / 1000);
}
function ajustarHoraNavegador(){
  enviarHora(epochNaivoDeFecha(new Date()));
}
function ajustarHoraManual(){
  var v = el('horaManual').value;
  if(!v){ mostrar('Elige primero una fecha y una hora.', false); return; }
  enviarHora(epochNaivoDeFecha(new Date(v)));
}
function crearAviso(a){
  var e = document.createElement('div'), b = document.createElement('b');
  e.className = a.err ? 'av err' : 'av';
  b.textContent = (a.err ? '⛔ ' : '⚠️ ') + a.t;
  e.appendChild(b);
  e.appendChild(document.createTextNode(a.d));
  return e;
}
function pintar(id, lista){
  // Solo se repinta si cambia, para no repetirlo en lectores de pantalla
  var c = el(id), clave = JSON.stringify(lista);
  if (c.dataset.clave === clave) return;
  c.dataset.clave = clave;
  c.textContent = '';
  lista.forEach(a=>c.appendChild(crearAviso(a)));
}
function avisosDe(d){
  var l = [];
  if (d.avisoT) l.push({err:d.puertas.startsWith('ERROR'), t:d.avisoT, d:d.avisoD});
  if (d.valvDesc) l.push({err:true, t:'Posición de la válvula desconocida',
    d:'Puede estar pasando agua. Pulsa «Cerrar válvula» para asegurarte.'});
  if (d.riegoBloq) l.push({err:true, t:'Riego automático bloqueado',
    d:'Se ha regado varias veces y la humedad no sube. Comprueba que sale agua y que el sensor está clavado en la tierra. Lo volverá a intentar en el horario siguiente, o si abres la válvula a mano.'});
  if (d.riegoTope) l.push({t:'Límite de riego de hoy alcanzado',
    d:'La tierra sigue por debajo de la humedad objetivo. Si hace falta más agua, sube el límite diario en Riego.'});
  if (d.vientoAlto) l.push({t:'Viento fuerte (máximo ' + d.vientoMax + ' km/h)',
    d:'No se pueden abrir las puertas hasta que baje de ' + d.vientoBaja + ' km/h.'});
  if (!d.vientoOK) l.push({t:'Sin medida de viento', d:'Las puertas no se abren hasta tenerla. Al encender tarda unos segundos.'});
  if (!d.anemCal) l.push({t:'Anemómetro sin calibrar',
    d:'La velocidad del viento es provisional y puede estar muy equivocada. Usa «Calibrar anemómetro», en Calibración sensores.'});
  if (d.sinGiro >= 720) l.push({t:'El anemómetro no gira desde hace ' + Math.floor(d.sinGiro/60) + ' h',
    d:'Comprueba que no esté desconectado: sin él no hay protección contra el viento.'});
  if (!d.tempOK) l.push({err:true, t:'Sin lectura del sensor de temperatura',
    d:'Las puertas no se abren ni cierran por temperatura. Si no desaparece en unos segundos, revisa el cableado del SHT31 (SDA GPIO 16, SCL GPIO 17).'});
  if (!d.sueloOK) l.push({err:true, t:'Sin lectura fiable del suelo',
    d:'El riego automático está en pausa. Si no desaparece en unos segundos, revisa el sensor (GPIO 1) y los valores DRY y WET.'});
  if (!d.rtcOK) l.push({err:true, t:'No se detecta el reloj (DS3231)',
    d:'El riego automático y las puertas por horario no funcionan. Revisa su cableado (SDA GPIO 16, SCL GPIO 17) y reinicia el equipo.'});
  else if (!d.horaOK) l.push({t:'La hora no es fiable',
    d:'El riego automático y las puertas por horario no funcionan. Pulsa «Poner la hora de este dispositivo». Si se repite, revisa la pila y el cableado del reloj.'});
  if (d.calibrando) l.push({t:'Calibración en curso',
    d:'Las puertas se van a mover: mantén el recorrido despejado. Para cancelarla, pulsa «Parar puertas».'});
  else if (!d.calib) l.push({t:'Puertas sin calibrar',
    d:'Cada cierre se comprueba abriendo un poco. Calíbralas para evitarlo.'});
  return l;
}
function actualizar(){
  var corte = new AbortController();
  var reloj = setTimeout(()=>corte.abort(), 4000);
  fetch('/datos',{signal:corte.signal}).then(r=>{ if(!r.ok) throw r.status; return r.json(); }).then(d=>{
    ultimoOK = Date.now();
    comprobarConexion();
    anemDato(d);
    el('hora').innerText = d.hora;
    el('suelo').innerText = d.sueloOK ? d.suelo + '%' : '--%';
    el('sueloRaw').innerText = d.sueloRaw;
    el('viento').innerText = d.vientoOK ? d.viento + ' km/h' : '--';
    el('vientoF').innerText = 'filtrado: ' + d.vientoF + ' km/h · ' + (d.anemMv / 1000).toFixed(2) + ' V';
    el('tempF').innerText = d.tempOK ? 'para decidir: ' + d.tempF + '°C' : 'sin lectura válida';
    el('maniobra').innerText = d.maniobra;
    el('ciclo').innerText = 'ciclo máx. en marcha: ' + d.cicloMax + ' ms';
    el('temp').innerText = (d.tempOK ? d.temp : '--') + '°C';
    el('humAmb').innerText = (d.humOK ? d.humAmb : '--') + '%';
    el('valvula').innerText = d.valvula;
    el('riegoInfo').innerText = d.riegoInfo;
    el('puertas').innerText = d.puertas;
    el('puertas').className = d.puertas.startsWith('ERROR') ? 'val mal' : 'val';
    el('calib').innerText = d.calibMsg;
    el('corr').innerText = d.corriente + ' A';
    el('franjaTxt').innerText = d.franja ? 'ventilación por horario ACTIVA' : '';
    pintar('aviso', avisosDe(d));
    var m = '';
    if (d.manualAbierta > 0) m += '💧 Válvula abierta a mano: se cierra en ' +
      (d.manualAbierta > 60 ? Math.ceil(d.manualAbierta / 60) + ' min ' : d.manualAbierta + ' s ');
    if (d.riegoTxt) m += '💧 ' + d.riegoTxt + ' ';
    if (d.manualRiego > 0) m += '🖐️ Riego automático en pausa (' + d.manualRiego + ' s) ';
    if (d.manualPuertas > 0) m += '🖐️ Puertas automáticas en pausa (' + d.manualPuertas + ' s) ';
    if (d.cierreTemp > 0) m += '⏳ Cierre temporal en ' + d.cierreTemp + 's';
    el('modo').innerText = m;
  }).catch(e=>comprobarConexion()).finally(()=>clearTimeout(reloj));
}
function comprobarConexion(){
  var s = Math.round((Date.now() - ultimoOK) / 1000);
  var viejo = Date.now() - ultimoOK > Math.max(5000, 3 * REFRESCO);
  pintar('conexion', viejo ? [{err:true, t:'Sin conexión con el invernadero',
    d:'Los datos en pantalla no están actualizados. Comprueba que sigues conectado a su WiFi y que el equipo tiene corriente.'}] : []);
  el('edad').innerText = viejo ? 'Datos de hace ' + s + ' s' : '';
  document.body.className = viejo ? 'caducado' : '';
}
// ---- Asistente del anemometro ----
// La placa promedia el voltaje cada segundo y va sumando; aqui se restan dos
// lecturas de /datos. Una WiFi cortada a mitad no estropea la medida.
var an = {paso:'', ult:null, ini:null, modo:'', seg:0, cero:0, medidas:[], v:0, k:0, de:'metodo', t0:0, giros:0};
function anemMsg(t){ el('asMsg').innerText = t || ''; }
function anemNum(x, dec){ return x.toLocaleString('es', {maximumFractionDigits:dec}); }
function anemPaso(p){
  an.paso = p; an.modo = p === 'giro' ? 'giro' : ''; an.ini = null; an.giros = 0;
  document.querySelectorAll('[data-paso]').forEach(e=>{ e.hidden = e.dataset.paso !== p; });
  el('asAtras').hidden = p === 'cero' || p === 'hecho';
  el('asCerrar').innerText = p === 'hecho' ? 'Cerrar' : 'Cancelar';
  el('asEmpezar').disabled = el('asMedir').disabled = false;
  el('asVueltas').hidden = false; el('asVueltasFin').hidden = true;
  el('asRef').hidden = true;
  anemMsg('');
  if (p === 'ref') anemLista();
}
function anemAbrir(){
  an.medidas = [];
  el('asist').hidden = false;
  anemPaso('cero');
  el('asT').focus();
}
function anemCerrar(){ an.paso = ''; an.modo = ''; el('asist').hidden = true; }
function anemAtras(){ anemPaso(an.paso === 'fin' ? an.de : an.paso === 'giro' || an.paso === 'metodo' ? 'cero' : 'metodo'); }
function anemMedir(modo, seg){
  an.modo = modo; an.seg = seg; an.ini = null;
  el('asEmpezar').disabled = el('asMedir').disabled = true;
  el('asRef').hidden = true;
  anemMsg('Preparando…');
}
function anemDato(d){
  var a = {s:d.anemS, n:d.anemN, v:d.anemMv / 1000, max:d.vientoMax};
  an.ult = a;
  if (!an.paso || !an.modo) return;
  if (an.modo === 'giro') {
    var sube = a.v - an.cero;
    if (sube >= 0.05) { if (++an.giros >= 2) { anemPaso('metodo'); return; } }
    else an.giros = 0;
    anemMsg('Voltaje: ' + anemNum(a.v, 3) + ' V (quieto: ' + anemNum(an.cero, 3) + ' V).\nSi no cambia al girarlo, comprueba los cables (GPIO 2 y GND) y prueba a intercambiarlos.');
    return;
  }
  if (!an.ini) { an.ini = a; return; }
  var seg = (a.n - an.ini.n) >>> 0;
  if (seg > 900) {
    anemPaso(an.paso);
    anemMsg('⛔ La medida ha tardado demasiado o el equipo se ha reiniciado. Repítela.');
    return;
  }
  if (seg < 1) return;
  var media = ((a.s - an.ini.s) >>> 0) / seg / 1000;
  if (an.modo === 'vueltas') { anemMsg('👉 Cuenta 20 vueltas… Voltaje medio: ' + anemNum(media, 3) + ' V'); return; }
  if (an.modo === 'vueltasfin') { anemMed(media); return; }
  if (seg < an.seg) { anemMsg('Midiendo… quedan ' + (an.seg - seg) + ' s. Voltaje medio: ' + anemNum(media, 3) + ' V'); return; }
  var modo = an.modo;
  an.modo = '';
  el('asEmpezar').disabled = el('asMedir').disabled = false;
  if (modo === 'cero') {
    if (media > 1) { anemMsg('⛔ Hay ' + anemNum(media, 2) + ' V con el anemómetro quieto. Sujeta las cazoletas; si sigue igual, revisa los cables (GPIO 2 y GND).'); return; }
    an.cero = Math.round(media * 1000) / 1000;
    anemPaso('giro');
    return;
  }
  an.v = media - an.cero;
  if (an.v < 0.05) { anemMsg('⛔ Casi no ha girado. Espera a que haya más viento y repite la medida.'); return; }
  el('asRef').hidden = false; el('asRefV').value = '';
  anemMsg('Medido: ' + anemNum(media, 3) + ' V. Escribe la media del otro anemómetro.');
  el('asRefV').focus();
}
function anemAnotar(){
  var v = parseFloat(el('asRefV').value) * parseFloat(el('asRefU').value);
  if (!(v >= 3 && v <= 216)) { anemMsg('⛔ Escribe la velocidad media, entre 3 y 216 km/h.'); return; }
  an.medidas.push({x:an.v, v:v});
  el('asRef').hidden = true; anemMsg(''); anemLista();
}
function anemLista(){
  el('asLista').innerText = an.medidas.map((m, i)=>'Medida ' + (i + 1) + ': ' + anemNum(m.v, 1) + ' km/h con ' + anemNum(m.x, 3) + ' V').join('\n');
  el('asRefFin').hidden = !an.medidas.length;
}
function anemBorrar(){ an.medidas = []; anemLista(); anemMsg(''); }
function anemRefFin(){
  // Recta por el reposo: quieto, sin viento. Pesa mas el viento fuerte.
  var a = 0, b = 0, ks = an.medidas.map(m=>m.v / m.x), nota = '';
  an.medidas.forEach(m=>{ a += m.v * m.x; b += m.x * m.x; });
  if (Math.max(...ks) / Math.min(...ks) > 1.25) nota = '⚠️ Las medidas no coinciden entre sí. Mejor vuelve atrás y repítelas.';
  else if (ks.length === 1) nota = 'Con una sola medida el resultado es menos fiable.';
  anemFin(a / b, nota);
}
function anemVueltas(){
  var r = parseFloat(el('asMed').value);
  if (!(r >= 1 && r <= 50)) { anemMsg('⛔ Escribe primero la distancia, entre 1 y 50 cm.'); return; }
  an.modo = 'vueltas'; an.ini = null; an.t0 = Date.now();
  el('asVueltas').hidden = true; el('asVueltasFin').hidden = false;
  anemMsg('👉 Empieza a girar y cuenta 20 vueltas.');
}
function anemVueltasFin(){
  an.dt = (Date.now() - an.t0) / 1000;
  el('asVueltasFin').hidden = true;
  if (an.dt < 8) { anemPaso('med'); anemMsg('⛔ Demasiado rápido para medirlo bien. Repite: las 20 vueltas deben durar 8 segundos o más.'); return; }
  an.modo = 'vueltasfin';
  if (an.ini && an.ult.n !== an.ini.n) anemMed(((an.ult.s - an.ini.s) >>> 0) / ((an.ult.n - an.ini.n) >>> 0) / 1000);
}
function anemMed(media){
  var x = media - an.cero, r = parseFloat(el('asMed').value), dt = an.dt;
  if (!(x >= 0.02)) { anemPaso('med'); anemMsg('⛔ Ha dado muy poco voltaje. Repite girándolo más rápido.'); return; }
  // Las cazoletas van unas 3 veces mas despacio que el viento
  anemFin(3.6 * 3 * 2 * Math.PI * r / 100 * 20 / dt / x, 'Es un cálculo aproximado. Deja margen en «Viento máximo».');
}
function anemFab(){
  var n = parseFloat(el('asFabN').value), v = parseFloat(el('asFabV').value) * parseFloat(el('asFabU').value), p = parseFloat(el('asFabD').value);
  if (!(n > 0 && v > 0 && p > 0 && p <= 100)) { anemMsg('⛔ Rellena todos los números; deben ser mayores que 0.'); return; }
  anemFin(v / (n * p / 100), '');
}
function anemFin(k, nota){
  var de = an.paso, antes = parseFloat(document.querySelector('[name=vKmhV]').value);
  k = Math.round(k * 100) / 100;
  if (!(k >= 1 && k <= 1000)) { anemMsg('⛔ El resultado no es razonable (' + k + ' km/h por voltio). Revisa los datos.'); return; }
  an.k = k;
  anemPaso('fin'); an.de = de;
  var t = 'Cada voltio son ' + anemNum(k, 1) + ' km/h' + (antes > 0 ? ' (ahora ' + anemNum(antes, 1) + ')' : ' (hasta ahora, sin calibrar)') + '.\n';
  var c = k / (antes > 0 ? antes : %KPROV%);
  if (Math.abs(c - 1) < 0.02) t += 'El viento marcará casi lo mismo que hasta ahora.';
  else t += 'El viento marcará un ' + anemNum(Math.abs(c - 1) * 100, 0) + ' % ' + (c > 1 ? 'más' : 'menos') + ' que hasta ahora' +
    (c < 1 ? ', así que las puertas se cerrarán con más viento que antes.' : ', así que las puertas se cerrarán antes.');
  if (an.ult) t += '\nLas puertas se cierran a ' + an.ult.max + ' km/h, que son ' + anemNum(an.cero + an.ult.max / k, 2) + ' V en la placa.';
  if (antes > 0 && (c > 3 || c < 1 / 3)) t += '\n⚠️ El cambio es muy grande. Repasa los datos antes de guardar.';
  el('asRes').innerText = t + (nota ? '\n' + nota : '');
}
function anemGuardar(){
  var b = el('asGuardar');
  b.disabled = true; anemMsg('Guardando…');
  orden('/config', new URLSearchParams({vKmhV:an.k.toFixed(2), vCeroV:an.cero.toFixed(3)})).then(r=>{
    b.disabled = false;
    if (an.paso !== 'fin') return;
    if (!r.ok) { anemMsg('⛔ ' + r.texto); return; }
    // El formulario sigue abierto: que no vuelva a guardar los valores viejos
    document.querySelector('[name=vKmhV]').value = an.k.toFixed(2);
    document.querySelector('[name=vCeroV]').value = an.cero.toFixed(3);
    an.medidas = [];
    anemPaso('hecho');
  });
}
if (new URLSearchParams(location.search).has('guardado')) {
  mostrar('Configuración guardada.', true);
  history.replaceState(null, '', '/');
}
setInterval(comprobarConexion, 1000);
setInterval(actualizar, REFRESCO);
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
  h.replace("%MAXD%", String(limiteDiarioMin));
  h.replace("%TMAN%", String(tiempoManualMin));

  h.replace("%UTEMP%",   String(umbralTemperatura));
  h.replace("%HTEMP%",   String(histeresisTemp));
  h.replace("%MINT%",    String(minTempMovSeg));
  h.replace("%UVIENTO%", String(vientoMaxKmh));
  h.replace("%HVIEN%",   String(vientoHistKmh));
  h.replace("%TREC%",    String(tiempoRecorrido));
  h.replace("%MSEG%",    String(margenSeguridad));
  h.replace("%VELP%",    String(velocidadPuertas));
  h.replace("%RAMPP%",   String(rampaMs));

  h.replace("%VAMP%",  String(voltsPorAmp, 4));
  h.replace("%CMIN%",  String(corrienteMinima, 2));
  h.replace("%CATAS%", String(corrienteAtasco, 1));
  h.replace("%TATAS%", String(tiempoAtascoMs));
  h.replace("%RATAS%", String(reintentosAtasco));

  h.replace("%ATEMP%", String(aperturaTemporalSeg));
  h.replace("%MOVER%", String(manualOverrideSeg));

  h.replace("%SDRY%",  String(sueloDry));
  h.replace("%SWET%",  String(sueloWet));
  h.replace("%KPROV%", String(KMH_POR_VOLTIO_PROVISIONAL, 1));
  h.replace("%VKMHV%", String(kmhPorVoltio, 2));
  h.replace("%VCEROV%", String(anemCeroV, 3));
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
  responder(200, "text/html", paginaHTML());
}

bool puertasEnManiobra() {
  return calibrando || estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO ||
         estadoPuertas == PT_PAUSA_ANTES_MOVER;
}

// Todo o nada: ante cualquier error queda la configuracion anterior.
void handleConfig() {
  if (puertasEnManiobra()) {
    responder(409, "text/plain", "No se ha guardado porque las puertas se están moviendo. Espera a que terminen y guarda de nuevo.");
    return;
  }
  ConfigGuardada antes;
  copiarConfig(antes);
  int maxAntes = vientoMaxKmh, histAntes = vientoHistKmh;
  float factorAntes = kmhPorVoltio, ceroAntes = anemCeroV;
  const char* malo = NULL;
  double v;
  for (int i = 0; i < N_INT && !malo; i++) {
    const CampoInt &c = CAMPOS_INT[i];
    if (!c.web || !server.hasArg(c.clave)) continue;
    if (!leerNumero(server.arg(c.clave), v) || v < c.lo || v > c.hi || v != floor(v)) malo = c.clave;
    else *c.valor = (int)v;
  }
  for (const CampoInt &c : CAMPOS_KMH) {
    if (malo || !server.hasArg(c.clave)) continue;
    if (!leerNumero(server.arg(c.clave), v) || v < c.lo || v > c.hi || v != floor(v)) malo = c.clave;
    else *c.valor = (int)v;
  }
  for (const CampoFloat &c : CAMPOS_ANEM) {
    if (malo || !server.hasArg(c.web)) continue;
    if (!leerNumero(server.arg(c.web), v) || (float)v < c.lo || (float)v > c.hi) malo = c.web;
    else *c.valor = (float)v;
  }
  for (int i = 0; i < N_FLOAT && !malo; i++) {
    const CampoFloat &c = CAMPOS_FLOAT[i];
    if (!c.web || !server.hasArg(c.web)) continue;
    bool numero = leerNumero(server.arg(c.web), v);
    v /= c.escala;
    if (!numero || (float)v < c.lo || (float)v > c.hi) malo = c.web;
    else *c.valor = (float)v;
  }
  // El checkbox solo cuenta si llega el formulario completo
  if (server.hasArg("pOnH")) puertasPorHorario = server.hasArg("pPHor");

  const char* incoherente = malo ? NULL : errorConfig();
  if (malo || incoherente) {
    aplicarConfig(antes);
    vientoMaxKmh = maxAntes;
    vientoHistKmh = histAntes;
    kmhPorVoltio = factorAntes;
    anemCeroV = ceroAntes;
    responder(400, "text/plain", malo ? String("No se ha guardado: valor no válido en el campo ") + malo : String(incoherente));
    return;
  }
  for (int i = 0; i < N_INT; i++) {
    // Al cambiar velocidad o rampa, los recorridos medidos ya no valen
    if ((CAMPOS_INT[i].valor == &velocidadPuertas || CAMPOS_INT[i].valor == &rampaMs) &&
        antes.enteros[i] != *CAMPOS_INT[i].valor) recorridoAbrirMs = recorridoCerrarMs = 0;
  }
  if (!guardarConfig()) {
    aplicarConfig(antes);
    vientoMaxKmh = maxAntes;
    vientoHistKmh = histAntes;
    kmhPorVoltio = factorAntes;
    anemCeroV = ceroAntes;
    responder(500, "text/plain", "No se pudo guardar en la memoria: sigue activa la configuración anterior. Inténtalo de nuevo.");
    return;
  }
  responder(200, "text/plain", "Configuración guardada.");
}

String estadoValvulaTxt() {
  switch (estadoValvula) {
    case VALV_DETENIDA_CERRADA: return "CERRADA (estimada)";
    case VALV_DETENIDA_ABIERTA: return "ABIERTA";
    case VALV_DETENIDA_INDEFINIDA: return "DESCONOCIDA";
    case VALV_ABRIENDO:         return "ABRIENDO";
    case VALV_CERRANDO:         return "CERRANDO";
    case VALV_PAUSA_ANTES_ABRIR:
    case VALV_PAUSA_ANTES_CERRAR: return "CAMBIANDO";
  }
  return "?";
}

String estadoPuertasTxt() {
  if (buscandoReferencia()) return "BUSCANDO REFERENCIA";
  switch (estadoPuertas) {
    case PT_CERRADAS:  return "CERRADAS (estimada)";
    case PT_ABIERTAS:  return "ABIERTAS (estimada)";
    case PT_ABRIENDO:  return "ABRIENDO";
    case PT_CERRANDO:  return "CERRANDO";
    case PT_ERROR:     return causaPuertasTxt();
    case PT_PAUSA_ANTES_MOVER: return "CAMBIANDO";
    default: break;
  }
  return "?";
}

// Avisos sobre las puertas para la web. Van dentro de un JSON sin escapar:
// no usar comillas dobles ni barras invertidas en estos textos.
String avisoPuertasTitulo() {
  if (estadoPuertas != PT_ERROR) {
    if (refFase != REF_NINGUNA && refFase != REF_CERRANDO) return "Comprobando la posición de las puertas";
    if (fallosAbrir > 0)  return "Posible atasco al abrir las puertas";
    if (fallosCerrar > 0) return "Posible atasco al cerrar las puertas";
    return "";
  }
  String sentido = falloAbriendo ? "abrir" : "cerrar";
  switch (causaPuertas) {
    case CAUSA_PARADA:      return "Puertas paradas a mano";
    case CAUSA_ATASCO:      return "Puertas bloqueadas al " + sentido;
    case CAUSA_SIN_CONSUMO: return "No se detecta consumo del motor al " + sentido;
    case CAUSA_AMBIGUA:     return "No se ha podido confirmar dónde están las puertas";
    case CAUSA_TIEMPO:      return "Las puertas no han terminado de " + sentido + " a tiempo";
    case CAUSA_CALIBRACION: return "Calibración interrumpida";
    case CAUSA_PWM:         return "Falla el control del motor de las puertas";
    default:                return "Posición de las puertas desconocida";
  }
}

String avisoPuertasDetalle() {
  String consumo = "El consumo llegó a " + String(falloCorriente, 2) + " A (límite " +
                   String(corrienteAtasco, 1) + " A).";
  if (estadoPuertas != PT_ERROR) {
    if (refFase != REF_NINGUNA && refFase != REF_CERRANDO)
      return "Las puertas se abren un poco y vuelven a cerrarse para confirmar que están cerradas.";
    if (fallosAbrir > 0 || fallosCerrar > 0)
      return consumo + " Se ha invertido el movimiento. Comprueba que nada estorbe en el recorrido.";
    return "";
  }

  String t;
  switch (causaPuertas) {
    case CAUSA_PARADA:
      t = "No se sabe en qué posición han quedado. Pulsa Cerrar puertas para recuperar el "
          "funcionamiento normal.";
      break;
    case CAUSA_ATASCO:
      t = consumo + " Retira lo que estorbe y pulsa «Cerrar puertas». Si se mueven sin "
          "obstáculos, sube «Corriente atasco».";
      break;
    case CAUSA_SIN_CONSUMO:
      t = "Se midieron " + String(falloCorriente, 2) + " A (mínimo " + String(corrienteMinima, 2) +
          " A). Si no se movieron, revisa la alimentación y los cables del motor. Si se "
          "movieron, revisa los cables R_IS/L_IS, «Volts por amperio» y «Corriente mínima». "
          "Después pulsa «Cerrar puertas».";
      break;
    case CAUSA_AMBIGUA:
      t = "El movimiento no duró lo previsto: puede haber un obstáculo o haberse perdido la "
          "medida de corriente. Revisa el recorrido y los cables R_IS/L_IS y pulsa «Cerrar "
          "puertas». Si se repite, calibra de nuevo.";
      break;
    case CAUSA_TIEMPO:
      t = "Pasaron " + String(tiempoRecorrido + margenSeguridad) + " s sin confirmar el final (" +
          String(falloCorriente, 2) + " A). Si aún se movían, sube «Tiempo recorrido». Si "
          "estaban bloqueadas, retira el obstáculo. Si ya habían llegado al final, sube un "
          "poco «Corriente mínima». Después pulsa «Cerrar puertas».";
      break;
    case CAUSA_PWM:
      t = "Reinicia el equipo. Si se repite, la placa ESP32 puede estar averiada.";
      break;
    default:
      t = "Pulsa «Cerrar puertas» para recuperar la posición.";
      break;
  }
  return t + " Mientras tanto no se moverán solas, ni siquiera para cerrar por viento.";
}

// Confirmacion de una orden manual ya aceptada.
String respuestaManual(const String &accion) {
  if (accion == "detenerPuertas") return "Puertas paradas.";
  if (accion == "detenerValvula" && VALV_MANTENER_SENAL)
    return estadoValvula == VALV_DETENIDA_CERRADA ? "La válvula ya está cerrada." : "Cerrando válvula...";
  if (accion == "detenerValvula") return "Motor de la válvula parado. Esto no corta el agua.";
  if (accion == "cerrarValvula")  return "Cerrando válvula...";
  if (accion == "abrirValvula")
    return (estadoValvula == VALV_DETENIDA_ABIERTA ? String("Válvula abierta.") : String("Abriendo válvula.")) +
           " Se cerrará sola en " + String(tiempoManualMin) + " min o al pulsar «Cerrar válvula».";
  if (accion == "abrirPuertas")
    return estadoPuertas == PT_ABIERTAS ? "Las puertas ya están abiertas." : "Abriendo puertas...";
  return estadoPuertas == PT_CERRADAS ? "Las puertas ya están cerradas." : "Cerrando puertas...";
}

void handleDatos() {
  char hora[16];
  textoHora(hora, sizeof(hora));
  DateTime now;
  bool horaOK = horaUtilizable(now);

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
  json += "\"viento\":" + String(vientoActual * KMH, 1) + ",";
  json += "\"vientoOK\":" + String(vientoInicializado ? "true" : "false") + ",";
  json += "\"sinGiro\":" + String((int)((millis() - ultimoGiroMs) / 60000UL)) + ",";
  json += "\"sueloOK\":" + String(sueloFiable() ? "true" : "false") + ",";
  json += "\"humOK\":" + String(humValida ? "true" : "false") + ",";
  json += "\"maniobra\":\"" + String(ultimaManiobra) + "\",";
  json += "\"cicloMax\":" + String((int)cicloMaxMs) + ",";
  json += "\"vientoF\":" + String(vientoFiltrado * KMH, 1) + ",";
  json += "\"temp\":" + String(temperaturaActual, 1) + ",";
  json += "\"tempOK\":" + String(tempValida ? "true" : "false") + ",";
  json += "\"tempF\":" + String(temperaturaFiltrada, 1) + ",";
  json += "\"humAmb\":" + String(humedadAmbiente, 0) + ",";
  json += "\"valvula\":\"" + estadoValvulaTxt() + "\",";
  json += "\"calib\":" + String(recorridoCerrarMs > 0 ? "true" : "false") + ",";
  json += "\"valvDesc\":" + String(estadoValvula == VALV_DETENIDA_INDEFINIDA ? "true" : "false") + ",";
  json += "\"riegoBloq\":" + String(riegoBloqueado ? "true" : "false") + ",";
  json += "\"riegoTope\":" + String(restoHoySeg() * 1000UL < PULSO_MIN_MS && faseRiego != RIEGO_PULSO && sueloFiable() &&
                                       umbralHumedad - humedadFina >= PID_BANDA ? "true" : "false") + ",";
  json += "\"riegoTxt\":\"" + riegoTxt() + "\",";
  json += "\"riegoInfo\":\"" + riegoAprendidoTxt() + "\",";
  json += "\"puertas\":\"" + estadoPuertasTxt() + "\",";
  json += "\"avisoT\":\"" + avisoPuertasTitulo() + "\",";
  json += "\"avisoD\":\"" + avisoPuertasDetalle() + "\",";
  json += "\"rtcOK\":" + String(rtcOK ? "true" : "false") + ",";
  json += "\"vientoAlto\":" + String(vientoAlto ? "true" : "false") + ",";
  // Suma y numero de ventanas de 1 s: el asistente resta dos lecturas
  json += "\"anemMv\":" + String((int)anemMv) + ",";
  json += "\"anemS\":" + String((int)anemMvTotal) + ",";
  json += "\"anemN\":" + String((int)anemVentanas) + ",";
  json += "\"anemCal\":" + String(kmhPorVoltio > 0 ? "true" : "false") + ",";
  json += "\"vientoMax\":" + String(vientoMaxKmh) + ",";
  json += "\"vientoBaja\":" + String(vientoMaxKmh - vientoHistKmh) + ",";
  json += "\"calibrando\":" + String(calibrando ? "true" : "false") + ",";
  json += "\"calibMsg\":\"" + String(calibResultado) + "\",";
  json += "\"corriente\":" + String(corrienteActual, 2) + ",";
  json += "\"franja\":" + String(franjaPuertasActiva() ? "true" : "false") + ",";
  json += "\"manualAbierta\":" + String(riegoManualRestaSeg()) + ",";
  json += "\"manualRiego\":" + String(restaRiego) + ",";
  json += "\"manualPuertas\":" + String(restaPuertas) + ",";
  json += "\"cierreTemp\":" + String(restaCierre);
  json += "}";
  responder(200, "application/json", json);
}

void handleManual() {
  unsigned long ovMs = (unsigned long)manualOverrideSeg * 1000UL;
  String accion = server.arg("accion");
  // Las paradas van primero y no dependen de ningun modo ni estado.
  if (accion == "detenerPuertas")      { puertasParar(); }
  else if (accion == "detenerValvula") { riegoManual = false; solicitarDetenerValvula(); activarOverrideMs(ovRiego, ovMs); }
  // La valvula es independiente de la calibracion de las puertas.
  else if (accion == "cerrarValvula")  { terminarManualValvula(); }
  else if (accion == "abrirValvula") {
    riegoBloqueado = false;
    riegosSinRespuesta = 0;
    minutosSinRespuesta = 0;
    if (valvulaCerrando() || estadoValvula == VALV_DETENIDA_INDEFINIDA) aguaActiva = false;  // nuevo plazo
    if (!solicitarAbrirValvula()) {
      responder(500, "text/plain", "No se abre la válvula: no se pudo guardar su estado en la memoria. Inténtalo de nuevo.");
      return;
    }
    riegoManual = true;
    riegoManualDesde = millis();   // pulsar otra vez renueva el tiempo
    ovRiego.flag = false;
  }
  else if (accion == "abrirPuertas" || accion == "cerrarPuertas") {
    bool abrir = (accion == "abrirPuertas");
    if (calibrando) {
      responder(409, "text/plain", "Orden ignorada: hay una calibración en curso. Espera a que termine o pulsa «Parar puertas» para cancelarla.");
      return;
    }
    if (abrir && buscandoReferencia()) {
      responder(409, "text/plain", "Todavía no se puede abrir: se está comprobando que las puertas están cerradas. Espera a que termine.");
      return;
    }
    if (abrir && estadoPuertas == PT_ERROR) {
      responder(409, "text/plain", "No se puede abrir porque no se sabe en qué posición están las puertas. Pulsa antes «Cerrar puertas» y espera a que termine.");
      return;
    }
    if (abrir && !vientoInicializado) {
      responder(409, "text/plain", "Todavía no hay medida de viento. Espera unos segundos y vuelve a intentarlo.");
      return;
    }
    if (abrir && !pwmOK) {
      responder(409, "text/plain", "No se pueden mover las puertas: falla el control del motor. Reinicia el equipo.");
      return;
    }
    if (abrir && vientoAlto) {
      responder(409, "text/plain", "No se abren las puertas: hay viento fuerte. Podrás abrirlas cuando amaine.");
      return;
    }
    puertasRearmar();
    aperturaArranque = false;
    cierreTemporalEn = 0;
    cierreTemporalPendiente = false;
    if (abrir) puertasAbrir("orden web");
    else puertasCerrar("orden web");
    cerradaPorViento = false;
    activarOverrideMs(ovPuertas, ovMs);
  }
  else {
    responder(400, "text/plain", "Orden no reconocida. Recarga la página e inténtalo de nuevo.");
    return;
  }
  responder(200, "text/plain", respuestaManual(accion));
}

// ============================================================
//   TAREA WEB
//   El control (loop, nucleo 1) nunca espera a la red: los handlers trabajan
//   con el cerrojo cogido y la respuesta se envia despues de soltarlo.
// ============================================================
void atender(bool orden, void (*handler)()) {
  // Otra pagina abierta en el navegador puede enviar formularios, pero no
  // anadir esta cabecera.
  if (orden && server.header("X-Invernadero") != "1") {
    server.send(403, "text/plain", "Orden rechazada. Recarga la página del invernadero e inténtalo desde ahí.");
    return;
  }
  xSemaphoreTake(cerrojo, portMAX_DELAY);
  handler();
  xSemaphoreGive(cerrojo);
  server.sendHeader("Cache-Control", "no-store");
  server.send(respuesta.codigo, respuesta.tipo, respuesta.cuerpo);
  respuesta.cuerpo = String("");
}

void iniciarWeb() {
  static const char* cabeceras[] = {"X-Invernadero"};
  server.collectHeaders(cabeceras, 1);
  server.on("/", HTTP_GET, []() { atender(false, handleRoot); });
  server.on("/datos", HTTP_GET, []() { atender(false, handleDatos); });
  server.on("/config", HTTP_POST, []() { atender(true, handleConfig); });
  server.on("/manual", HTTP_POST, []() { atender(true, handleManual); });
  server.on("/calibrar", HTTP_POST, []() { atender(true, handleCalibrar); });
  server.on("/ponerHora", HTTP_POST, []() { atender(true, handlePonerHora); });
  server.begin();
}

void tareaWeb(void*) {
  for (;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ============================================================
//   SETUP
// ============================================================
void setup() {
  // Lo primero: que no salga agua mientras arranca lo demas
  pinMode(MOSFET_ABRIR, OUTPUT);
  pinMode(MOSFET_CERRAR, OUTPUT);
  digitalWrite(MOSFET_ABRIR, LOW);
  digitalWrite(MOSFET_CERRAR, VALV_MANTENER_SENAL ? HIGH : LOW);   // cerrada desde el principio

  Serial.begin(115200);
  delay(500);
  cerrojo = xSemaphoreCreateMutex();
  if (cerrojo == NULL) ESP.restart();
  Serial.println("\n\n=== INVERNADERO ESP32-S3 v2.28 ===");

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

  pinMode(BTS_REN, OUTPUT);
  pinMode(BTS_LEN, OUTPUT);
  digitalWrite(BTS_REN, LOW);
  digitalWrite(BTS_LEN, LOW);

  bool pwmR = ledcAttach(BTS_RPWM, PWM_FREQ, PWM_RES);
  bool pwmL = ledcAttach(BTS_LPWM, PWM_FREQ, PWM_RES);
  pwmOK = pwmR && pwmL;
  ledcWrite(BTS_RPWM, 0);
  ledcWrite(BTS_LPWM, 0);

  if (!pwmOK) Serial.println("ERROR: PWM no disponible, puertas inhibidas");

  pinMode(PIN_PULSADOR_EXTERIOR, INPUT_PULLUP);
  pinMode(PIN_PULSADOR_INTERIOR, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);   // rango ~0-3,1 V

  pinMode(PIN_ANEMOMETRO, INPUT);   // sin pull-up: falsearia el voltaje
  ultimaMedicionVientoMs = millis();

  if (!sht31.begin(SHT31_ADDR)) {
    Serial.println("AVISO: SHT31 no responde en el bus I2C (revisa direccion/cableado)");
  }

  rtcOK = rtc.begin();
  if (!rtcOK) {
    Serial.println("DS3231 no encontrado: el riego y las puertas por horario quedan DESACTIVADOS");
    rtcHoraFiable = false;
  } else if (rtc.lostPower()) {
    // No se graba ninguna hora provisional: hacerlo borraria el aviso del
    // DS3231 y el siguiente arranque la daria por buena.
    Serial.println("RTC sin bateria: hora NO fiable. Ajustala desde la web.");
    rtcHoraFiable = false;
  } else {
    rtcHoraFiable = true;
  }

  cargarConfig();
  // Si la valvula no consta cerrada, se cierra sin esperar al RTC ni a la web.
  // Si no conserva la posicion, lo guardado antes del corte no sirve.
  if (VALV_MANTENER_SENAL || estadoValvula != VALV_DETENIDA_CERRADA) {
    Serial.println("Valvula: cerrando al arrancar");
    forzarCierreValvula();
  }

  // Tras un reinicio la posicion fisica de las puertas es desconocida:
  // arrancamos en PT_ERROR y al final del setup se lanza un cierre
  // automatico (autohoming) para recuperar la referencia.
  estadoPuertas = PT_ERROR;

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  iniciarWeb();

  // Autohoming: busca la referencia. Cerrar es lo unico permitido desde PT_ERROR.
  puertasCerrar("arranque");
  aperturaArranque = true;
  Serial.println("Sistema listo - cerrando puertas (autohoming)");

  // Al final: desde aqui la web comparte el estado con loop()
  if (xTaskCreatePinnedToCore(tareaWeb, "web", 10240, NULL, 1, NULL, 0) != pdPASS)
    Serial.println("ERROR: la web no ha podido arrancar; el control sigue activo");
}

// ============================================================
//   LOOP
// ============================================================
void cicloControl() {
  static unsigned long anterior = 0;
  if (estadoPuertas == PT_ABRIENDO || estadoPuertas == PT_CERRANDO)
    cicloMaxMs = max(cicloMaxMs, (unsigned long)(millis() - anterior));
  anterior = millis();

  vigilarReloj();
  muestrearViento();
  actualizarValvula();
  vigilarTiempoAgua();
  vigilarPulso();
  actualizarPuertas();
  actualizarCalibracion();
  aplicarProteccionViento();
  checkPulsadores();
  checkAperturaArranque();
  checkCierreTemporal();

  unsigned long ahora = millis();

  if (ahora - ultimaLecturaSens >= (unsigned long)intervaloSensores) {
    ultimaLecturaSens = ahora;

    humedadActual = leerHumedadSuelo();
    observarRiego();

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
    if (!isnan(h)) {
      humedadAmbiente = h;
      humValida = true;
      ultimaHumValida = ahora;
    } else if (ahora - ultimaHumValida > TIMEOUT_SHT31_MS) {
      humValida = false;
    }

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

void loop() {
  esp_task_wdt_reset();
  xSemaphoreTake(cerrojo, portMAX_DELAY);
  cicloControl();
  xSemaphoreGive(cerrojo);
  vTaskDelay(1);   // deja paso a la tarea web, que puede estar esperando el cerrojo
}

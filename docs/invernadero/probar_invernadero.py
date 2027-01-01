"""Pruebas de regresión de los hallazgos 01-13 y de los mensajes web (firmware v2.28).
Uso: python3 docs/invernadero/probar_invernadero.py [ruta/a/invernadero.ino]
Requiere g++ con C++17. No se conecta a dispositivos ni utiliza la red.

Ejecuta el sketch contra un modelo de puertas (posición, finales internos,
obstáculos, fallos de medida) y de válvula (posición y NVS que sobrevive a un
corte). millis() es de 32 bits y desborda a los pocos segundos de cada caso.
En cada paso se comprueba además que no se energizan dos sentidos a la vez, que
la inversión respeta 300 ms y que en ERROR el motor está cortado. Las órdenes web
pasan por las rutas registradas, con cabecera y cerrojo simulados.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from reproducir_invernadero import PREAMBULO  # noqa: E402


def cambiar(texto, viejo, nuevo):
    assert texto.count(viejo) == 1, viejo
    return texto.replace(viejo, nuevo)


P = PREAMBULO
P = cambiar(P, "unsigned long ms=0;\nunsigned long millis(){ return ms; }\nunsigned long micros(){return ms*1000;}",
            "uint32_t ms=0xFFFFFFFFu-6000;\nuint32_t millis(){ return ms; }\nuint32_t micros(){return ms*1000;}")
P = cambiar(P, "int digitalRead(int){return HIGH;}",
            "int entrada[32]; struct IniE{IniE(){for(int&e:entrada)e=HIGH;}} iniE;\nint digitalRead(int p){return entrada[p];}")
P = cambiar(P, "int analogReadMilliVolts(int){return milivoltios;}", "int analogReadMilliVolts(int pin);")


def bloque(texto, inicio, fin, nuevo):
    i = texto.index(inicio)
    return texto[:i] + nuevo + texto[texto.index(fin, i) + len(fin):]


P = cambiar(P, "enum { LOW,", "#define pdMS_TO_TICKS(x) (x)\n#define INPUT 1\nusing std::isfinite;\nenum { LOW,")
P = cambiar(P, "void ledcWrite(int p,int v){pwm[p]=v;}", "bool pwmFalla=false, canalFalla=false;\nbool ledcWrite(int p,int v){pwm[p]=v; return !pwmFalla;}")
P = cambiar(P, "void ledcAttach(int,int,int){}", "bool ledcAttach(int,int,int){return !canalFalla;}")
P = cambiar(P, "struct { void begin(int,int){} } Wire;",
            "struct { bool caido=false; void begin(int,int){} void beginTransmission(int){} int endTransmission(){return caido?2:0;} } Wire;")
P = bloque(P, "struct WebServer {", "\n};\n", r"""
// Cerrojo: se comprueba que nunca se coge dos veces ni se envía con él cogido.
using SemaphoreHandle_t=int*; int cogido=0;
enum { portMAX_DELAY, pdPASS=1 };
int* xSemaphoreCreateMutex(){return &cogido;}
void xSemaphoreTake(int*,int){assert(!cogido); cogido=1;}
void xSemaphoreGive(int*){assert(cogido); cogido=0;}
void vTaskDelay(int){assert(!cogido);}
int xTaskCreatePinnedToCore(void(*)(void*),const char*,int,void*,int,void*,int){return pdPASS;}
struct { void restart(){exit(9);} } ESP;
struct WebServer {
    WebServer(int){}
    std::unordered_map<string,String> parametros;
    std::map<string,std::function<void()>> rutas;
    int codigo=0; string cuerpo; String cabecera="1";
    bool hasArg(string k){return parametros.count(k);}
    String arg(string k){return parametros[k];}
    void send(int c,const char* = "",const String& t = ""){assert(!cogido); codigo=c; cuerpo=t;}
    void sendHeader(const char*,const char*){}
    String header(const char*){return cabecera;}
    void collectHeaders(const char**,int){}
    void on(const char* r,int,std::function<void()> f){rutas[r]=f;}
    void begin(){}
    void handleClient(){}
};
""")
P = bloque(P, "struct Preferences {", "\n};\n", r"""
struct Preferences {
    static inline std::map<string,int> valores; static inline std::map<string,float> reales;
    static inline string cfg; static inline bool averiada=false;
    bool begin(const char*,bool){return true;}
    void end(){}
    int getInt(string k,int v){return valores.count(k)?valores.at(k):v;}
    bool getBool(string k,bool v){return getInt(k,v);}
    float getFloat(string k,float v){return reales.count(k)?reales.at(k):v;}
    size_t putFloat(string k,float v){if(averiada)return 0; reales[k]=v; return 4;}
    size_t putInt(string k,int v){if(averiada)return 0; valores[k]=v; return 4;}
    size_t getBytesLength(string){return cfg.size();}
    size_t getBytes(string,void* d,size_t n){memcpy(d,cfg.data(),n); return n;}
    size_t putBytes(string,const void* d,size_t n){if(averiada)return 0; cfg.assign((const char*)d,n); return n;}
};
""")
P = cambiar(P, "float readTemperature(){return 20;}", "float t=20; float readTemperature(){return t;}")
P = cambiar(P, "float readHumidity(){return 50;}", "float h=50; float readHumidity(){return h;}")
P = cambiar(P, "DateTime(uint32_t){}", "uint32_t seg=1790000000; DateTime(uint32_t s):seg(s){}\n    uint32_t unixtime() const {return seg;}")
P = cambiar(P, "int year(){return 2026;}", "int anio=2026; int year() const {return anio;} int month() const {return 12;} static inline int dia=30; int day() const {return dia;}")
for campo in ("hour(){return hora;}", "minute(){return 30;}", "second(){return 0;}"):
    P = cambiar(P, "int " + campo, "int " + campo.replace("()", "() const ", 1))
# El reloj avanza con el tiempo simulado; la hora civil la fija cada caso.
P = cambiar(P, "    bool detenido=false;\n", "    bool detenido=false, parado=false, sordo=false; static inline double segundos=0; double base=0;\n")
P = cambiar(P, "{fecha=d; detenido=false;}", "{ if(sordo) return; d.hora=fecha.hora; fecha=d; base=segundos; detenido=false;}")
P = cambiar(P, "DateTime now(){return fecha;}", "DateTime now(){DateTime d=fecha; if(!parado) d.seg+=(uint32_t)(segundos-base); return d;}")

PRUEBAS = r"""
// ---------- Modelo ----------
double pos=0;                    // puertas: 0 cerradas, 1 abiertas
double obsAbrir=9, obsCerrar=-9; // posición que bloquea cada sentido
int actuadores=2;                // consumo de marcha, 1 A cada uno
bool sinMedida=false;
bool muelle=false;               // válvula que se abre sola sin corriente
double agua=0;                   // válvula: 0 cerrada, 1 abierta, 15 s de carrera
bool simViento=false; double viento=0; // m/s
double kmhV=57, ceroV=0; bool alterna=false; // anemómetro: km/h por voltio en el pin
const double RECORRIDO=3700;

double amperios(){
    int a=pwm[BTS_RPWM], c=pwm[BTS_LPWM];
    if(!gpio[BTS_REN] || (!a && !c) || !actuadores) return 0;
    if(a && pos>=1) return 0;
    if(c && pos<=0) return 0;
    if((a && pos>=obsAbrir) || (c && pos<=obsCerrar)) return 8;
    return actuadores;
}
int analogReadMilliVolts(int pin){
    if(pin==PIN_ANEMOMETRO){
        double v=ceroV+(simViento?20:viento)*3.6/kmhV;
        if(alterna) v*=M_PI*sin(ms*0.2325);   // 37 Hz, misma media con los negativos a cero
        return std::clamp((int)lround(v*1000),0,3100);
    }
    if(sinMedida) return 0;
    bool activo = pin==PIN_R_IS ? pwm[BTS_RPWM]>0 : pwm[BTS_LPWM]>0;
    return activo ? (int)(amperios()*85) : 0;
}
#define COMPRUEBA(x) do{ if(!(x)){ std::cout<<"FALLO línea "<<__LINE__<<": " #x \
    <<" | puertas="<<estadoPuertasTxt()<<" pos="<<pos<<" valvula="<<estadoValvulaTxt() \
    <<" agua="<<agua<<"\n"; exit(1);} }while(0)

// Tierra: el agua llega con retraso, se reparte poco a poco y se evapora.
bool tierra=false; double humTierra=20, subeMin=2, retrasoMin=10, secaHora=0.5, enCamino=0; std::deque<double> tuberia;
double regadoReal=0;             // min de agua
void pasoTierra(){
    regadoReal+=agua/6000;
    static double lote=0; static int n=0;
    lote+=agua*subeMin/6000;
    if(++n<100) return;          // cada segundo
    n=0; tuberia.push_back(lote); lote=0;
    while(tuberia.size()>retrasoMin*60){ enCamino+=tuberia.front(); tuberia.pop_front(); }
    double llega=enCamino/(retrasoMin*20+30); enCamino-=llega;
    humTierra=std::clamp(humTierra+llega-secaHora/3600,0.0,100.0);
    suelo=(int)(sueloDry-humTierra/100*(sueloDry-sueloWet))+rand()%21-10;
}
int ultimoSentido=0; uint32_t apagado=0; int arranquesAbrir=0; bool girando=false;
double maxPos=0;
void paso(){
    ms+=10; if(tierra) pasoTierra();
    RTC_DS3231::segundos+=0.01;
    loop();
    int a=pwm[BTS_RPWM], c=pwm[BTS_LPWM], s=a?1:c?-1:0;
    COMPRUEBA(!(a&&c));
    COMPRUEBA(!(gpio[MOSFET_ABRIR]&&gpio[MOSFET_CERRAR]));
    if(estadoPuertas==PT_ERROR) COMPRUEBA(!s && !gpio[BTS_REN]);
    if(s){
        if(!girando && s==1) arranquesAbrir++;
        if(ultimoSentido && s!=ultimoSentido) COMPRUEBA((uint32_t)(ms-apagado)>=290);
        ultimoSentido=s; apagado=ms;
        bool bloqueo=(a&&pos>=obsAbrir)||(c&&pos<=obsCerrar);
        if(!bloqueo && actuadores) pos=std::clamp(pos+s*(a+c)/200.0*10/RECORRIDO,0.0,1.0);
    }
    girando=s!=0;
    maxPos=max(maxPos,pos);
    if(gpio[MOSFET_ABRIR])  agua=min(1.0,agua+10/15000.0);
    if(gpio[MOSFET_CERRAR]) agua=max(0.0,agua-10/15000.0);
    else if(muelle)         agua=min(1.0,agua+10/5000.0);
}
void corre(double seg){ for(int i=0;i<seg*100;i++) paso(); }
template<class F> bool hasta(F f,double seg){ for(int i=0;i<seg*100;i++){ if(f()) return true; paso(); } return f(); }
int pide(const char* ruta){ server.codigo=0; server.rutas.at(ruta)(); return server.codigo; }
int web(const char* orden){ server.parametros={{"accion",orden}}; return pide("/manual"); }
int config(std::unordered_map<string,String> p){ server.parametros=p; return pide("/config"); }
int calibrarWeb(){ return pide("/calibrar"); }
bool motorPuertas(){ return pwm[BTS_RPWM]||pwm[BTS_LPWM]||gpio[BTS_REN]||gpio[BTS_LEN]; }
// Parada conserva la señal (VALV_MANTENER_SENAL): eso no es un movimiento
bool motorValvula(){ return estadoValvula!=VALV_DETENIDA_CERRADA&&estadoValvula!=VALV_DETENIDA_ABIERTA&&(gpio[MOSFET_ABRIR]||gpio[MOSFET_CERRAR]); }
void arrancar(){ setup(); aperturaArranque=false; } // su apertura inicial tiene casos propios
void arrancarCerradas(){ arrancar(); COMPRUEBA(hasta([]{return estadoPuertas==PT_CERRADAS;},30)); COMPRUEBA(pos==0); }
void calibrar(){ calibrarWeb(); COMPRUEBA(hasta([]{return !calibrando;},40)); COMPRUEBA(estadoPuertas==PT_CERRADAS&&pos==0&&recorridoCerrarMs>0); }
#define ESPERA(estado,seg) COMPRUEBA(hasta([&]{return estadoPuertas==estado;},seg))

int main(int argc,char** argv){
    string caso=argv[1], nvs=argv[2];
    { std::ifstream f(nvs); string k; int v; f>>agua; int n=0; f>>n; f.get(); Preferences::cfg.resize(n); f.read(Preferences::cfg.data(),n); while(f>>k>>v) Preferences::valores[k]=v; }
    rtc.fecha.hora=15; // fuera de la franja de riego
    sueloDry=4095;
    auto apagon=[&]{ std::ofstream f(nvs); f<<agua<<" "<<Preferences::cfg.size()<<" "<<Preferences::cfg<<"\n"; for(auto&[k,v]:Preferences::valores) f<<k<<" "<<v<<"\n"; };

    // ---------- 01 parada ----------
    if(caso=="01_parada_en_cada_fase"){
        // Detiene la calibración cada 100 ms de toda la secuencia, incluidas las esperas
        int instante=atoi(argv[3]);
        arrancarCerradas(); calibrarWeb();
        for(int i=0;i<instante*10;i++) paso();
        if(!calibrando) return 77;
        COMPRUEBA(web("detenerPuertas")==200);
        COMPRUEBA(!motorPuertas() && !calibrando && estadoPuertas==PT_ERROR);
        double p=pos; puertasPorHorario=true; rtc.fecha.hora=12;
        corre(200);                       // vence el modo manual, con demanda horaria
        COMPRUEBA(pos==p && estadoPuertas==PT_ERROR);
    } else if(caso=="01_parada_en_referencia"){
        int instante=atoi(argv[3]); pos=0.4; arrancar();
        for(int i=0;i<instante*10;i++) paso();
        if(estadoPuertas==PT_CERRADAS) return 77;
        web("detenerPuertas"); double p=pos; corre(200);
        COMPRUEBA(!motorPuertas() && pos==p && estadoPuertas==PT_ERROR);
    } else if(caso=="01_parada_y_rearme"){
        arrancarCerradas(); web("abrirPuertas"); corre(2);
        web("detenerPuertas"); COMPRUEBA(web("abrirPuertas")==409);
        COMPRUEBA(web("cerrarPuertas")==200); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
        COMPRUEBA(web("abrirPuertas")==200); ESPERA(PT_ABIERTAS,10); COMPRUEBA(pos==1);
    } else if(caso=="01_valvula_durante_calibracion"){
        arrancarCerradas(); corre(25); calibrarWeb(); corre(2);
        COMPRUEBA(web("abrirPuertas")==409 && calibrando);
        COMPRUEBA(web("abrirValvula")==200); corre(5); COMPRUEBA(agua>0);
        COMPRUEBA(web("detenerValvula")==200 && !gpio[MOSFET_ABRIR]);  // con relé, parar es cerrar
        double q=agua; corre(3); COMPRUEBA(agua<q);
        COMPRUEBA(web("cerrarValvula")==200); corre(21);
        COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
        COMPRUEBA(!calibrando && estadoPuertas==PT_CERRADAS); // terminó por su cuenta
    } else if(caso=="01_pulsador_para_calibracion"){
        arrancarCerradas(); calibrarWeb(); corre(3); COMPRUEBA(motorPuertas());
        entrada[PIN_PULSADOR_INTERIOR]=LOW; corre(0.1);
        COMPRUEBA(!motorPuertas() && !calibrando);
        corre(10); COMPRUEBA(!motorPuertas());     // mantenerlo pulsado no reanuda
        entrada[PIN_PULSADOR_INTERIOR]=HIGH; corre(1);
        entrada[PIN_PULSADOR_INTERIOR]=LOW; corre(5.2); entrada[PIN_PULSADOR_INTERIOR]=HIGH;
        ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0); // otra pulsación larga sí recupera
    } else if(caso=="01_calibracion_completa"){
        arrancarCerradas(); calibrarWeb();
        COMPRUEBA(hasta([]{return !calibrando;},40));
        COMPRUEBA(estadoPuertas==PT_CERRADAS && pos==0);
        COMPRUEBA(std::abs(recorridoAbrirMs-3900)<200 && std::abs(recorridoCerrarMs-3900)<200);

    // ---------- 02 atasco ----------
    } else if(caso=="02_atasco_en_arranque"){
        arrancarCerradas(); obsAbrir=0; web("abrirPuertas");
        COMPRUEBA(hasta([]{return pwm[BTS_RPWM]>0;},1)); uint32_t t=ms;
        COMPRUEBA(hasta([]{return !motorPuertas();},2));
        COMPRUEBA(ms-t<=750);                      // v2.14: 1400 ms
        corre(30); COMPRUEBA(pos==0 && estadoPuertas==PT_ERROR);
    } else if(caso=="02_rampa_larga"){
        arrancarCerradas();
        COMPRUEBA(config({{"rampP","5000"},{"tRec","1"},{"mSeg","0"},{"tAtas","5000"}})==400 && rampaMs==400);
        COMPRUEBA(config({{"rampP","1500"},{"tRec","3"},{"mSeg","0"},{"tAtas","1300"}})==200);
        obsAbrir=0.05; web("abrirPuertas"); ESPERA(PT_ABRIENDO,1); uint32_t t=ms;
        COMPRUEBA(hasta([]{return fallosAbrir==1;},3)); COMPRUEBA(ms-t<3000);
    } else if(caso=="02_bloqueo_tras_reintentos"){
        arrancarCerradas(); obsAbrir=0.6; puertasPorHorario=true; rtc.fecha.hora=12; arranquesAbrir=0;
        ESPERA(PT_ERROR,120);
        COMPRUEBA(arranquesAbrir==3 && causaPuertas==CAUSA_ATASCO); // 1 + 2 reintentos
        corre(3600); COMPRUEBA(arranquesAbrir==3 && estadoPuertas==PT_ERROR);
        obsAbrir=9; web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
        ESPERA(PT_ABIERTAS,200); COMPRUEBA(fallosAbrir==0);          // rearme de una persona
    } else if(caso=="02_atasco_cerrando"){
        arrancarCerradas(); web("abrirPuertas"); ESPERA(PT_ABIERTAS,10);
        obsCerrar=0.5; web("cerrarPuertas"); corre(1); ESPERA(PT_ABIERTAS,20);
        COMPRUEBA(fallosCerrar==1 && pos==1);
        ESPERA(PT_ERROR,1000); COMPRUEBA(fallosCerrar==3);
        corre(600); COMPRUEBA(estadoPuertas==PT_ERROR);
    } else if(caso=="02_atasco_pasajero"){
        arrancarCerradas(); obsAbrir=0.6; puertasPorHorario=true; rtc.fecha.hora=12;
        COMPRUEBA(hasta([]{return fallosAbrir==1;},30)); obsAbrir=9;
        ESPERA(PT_ABIERTAS,30); COMPRUEBA(fallosAbrir==0 && pos==1);
    } else if(caso=="02_atasco_calibrando"){
        arrancarCerradas(); obsAbrir=0.6; calibrarWeb(); ESPERA(PT_ERROR,20);
        COMPRUEBA(causaPuertas==CAUSA_ATASCO && !calibrando && recorridoAbrirMs==0);
        corre(200); COMPRUEBA(estadoPuertas==PT_ERROR);
    } else if(caso=="02_viento_y_atasco_cerrando"){
        arrancarCerradas(); calibrar(); web("abrirPuertas"); ESPERA(PT_ABIERTAS,10);
        obsCerrar=0.5; simViento=true; COMPRUEBA(hasta([]{return fallosCerrar==1;},10));
        obsCerrar=-9; ESPERA(PT_CERRADAS,20); COMPRUEBA(pos==0);

    // ---------- 03 referencia ----------
    } else if(caso=="03_arranque_en_cualquier_posicion"){
        pos=atoi(argv[3])/50.0; if(pos>1) return 77;
        puertasPorHorario=true; rtc.fecha.hora=12; // la demanda no interrumpe la referencia
        arrancar(); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_ya_cerradas_apertura_breve"){
        arrancarCerradas(); COMPRUEBA(arranquesAbrir==1 && maxPos>0.2 && maxPos<0.6);
    } else if(caso=="03_motores_desconectados"){
        actuadores=0; pos=0.5; arrancar(); ESPERA(PT_ERROR,10);
        COMPRUEBA(causaPuertas==CAUSA_SIN_CONSUMO); corre(300); COMPRUEBA(estadoPuertas==PT_ERROR);
    } else if(caso=="03_perdida_de_senal"){
        // Se pierde la medida en cualquier instante de la búsqueda: nunca CERRADAS sin estarlo
        pos=1; arrancar(); corre(atoi(argv[3])/10.0);
        if(estadoPuertas==PT_CERRADAS) return 77;
        sinMedida=true; hasta([]{return estadoPuertas==PT_ERROR||estadoPuertas==PT_CERRADAS;},30);
        COMPRUEBA(estadoPuertas==PT_ERROR || pos<0.05);
    } else if(caso=="03_perdida_confirmando"){
        arrancar(); COMPRUEBA(hasta([]{return refFase==REF_CONFIRMANDO&&pwm[BTS_LPWM]>0;},20));
        corre(0.5); sinMedida=true; ESPERA(PT_ERROR,3); COMPRUEBA(causaPuertas==CAUSA_AMBIGUA);
    } else if(caso=="03_tiempos_minimos"){
        // Configuración extrema admitida: 3 s en total y la rampa más larga posible
        Preferences::valores={{"tRec",1},{"mSeg",0},{"rampP",5000},{"tAtas",5000}};
        arrancar(); COMPRUEBA(rampaMs==1500); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_perdida_momentanea"){
        pos=1; arrancar(); corre(2); sinMedida=true; corre(0.5); sinMedida=false;
        hasta([]{return estadoPuertas==PT_ERROR||estadoPuertas==PT_CERRADAS;},30);
        COMPRUEBA(estadoPuertas==PT_ERROR || pos==0);
    } else if(caso=="03_perdida_en_marcha_normal"){
        arrancarCerradas(); calibrar();
        web("abrirPuertas"); corre(1.5); sinMedida=true; ESPERA(PT_ERROR,5);
        COMPRUEBA(causaPuertas==CAUSA_AMBIGUA && pos<1);
    } else if(caso=="03_perdida_cerrando" || caso=="03_perdida_cerrando_sin_calibrar"){
        arrancarCerradas(); if(caso=="03_perdida_cerrando") calibrar();
        web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); web("cerrarPuertas"); corre(atoi(argv[3])/10.0);
        if(estadoPuertas==PT_CERRADAS) return 77;
        sinMedida=true; hasta([]{return estadoPuertas==PT_ERROR||estadoPuertas==PT_CERRADAS;},30);
        COMPRUEBA(estadoPuertas==PT_ERROR || pos<0.05);
    } else if(caso=="03_cierre_calibrado_directo"){
        arrancarCerradas(); calibrar(); web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); arranquesAbrir=0;
        web("cerrarPuertas"); ESPERA(PT_CERRADAS,6); COMPRUEBA(pos==0 && arranquesAbrir==0);
    } else if(caso=="03_cambio_de_velocidad"){
        arrancarCerradas(); calibrar(); COMPRUEBA(config({{"velP","120"}})==200);
        COMPRUEBA(recorridoAbrirMs==0 && recorridoCerrarMs==0);
        web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_viento_al_arrancar"){
        // Con viento se comprueba igual: abre un poco, cierra y no queda nada pendiente
        simViento=true; pos=atoi(argv[3])/4.0; arrancar(); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0 && arranquesAbrir==1);
        corre(60); simViento=false; corre(120); COMPRUEBA(arranquesAbrir==1 && estadoPuertas==PT_CERRADAS);
    } else if(caso=="03_viento_en_sondeo"){
        arrancar(); vientoSuavizado=0; ultimaMedicionVientoMs=ms; COMPRUEBA(hasta([]{return refFase==REF_SONDEO&&pwm[BTS_RPWM]>50;},10));
        simViento=true; ESPERA(PT_CERRADAS,10); COMPRUEBA(pos==0 && vientoAlto && arranquesAbrir==1);
    } else if(caso=="03_inversion_a_medias"){
        arrancarCerradas(); web("abrirPuertas"); corre(atoi(argv[3])/10.0);
        if(estadoPuertas==PT_ABIERTAS) return 77;
        web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_viento_calibrando"){
        arrancarCerradas(); calibrarWeb(); corre(3); COMPRUEBA(pwm[BTS_RPWM]>0);
        simViento=true; corre(20); COMPRUEBA(pos==0 && !calibrando); // el paso exige 300 ms

    // ---------- 04 agua ----------
    } else if(caso=="04_sin_reloj"){
        arrancarCerradas(); corre(25); rtcOK=false;
        web("abrirValvula"); corre(30); COMPRUEBA(agua==1);
        corre(28*60); COMPRUEBA(agua==1); corre(120);  // 30 min de fábrica
        COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
    } else if(caso=="04_reloj_perdido_regando"){
        rtc.fecha.hora=10; arrancar(); COMPRUEBA(hasta([]{return estadoValvula==VALV_DETENIDA_ABIERTA;},60)==false);
        suelo=4095; COMPRUEBA(hasta([]{return estadoValvula==VALV_DETENIDA_ABIERTA;},60)); corre(16); COMPRUEBA(agua==1);
        rtc.fecha.hora=165; corre(30); COMPRUEBA(agua==0);
        corre(300); COMPRUEBA(agua==0);
    } else if(caso=="04_limite_de_tiempo"){
        // El sensor no nota el agua: pulsos de prueba, bloqueo y nunca más del límite diario
        suelo=4000; rtc.fecha.hora=10; arrancar(); double antes=0; tierra=false; int pulsos=0; bool abierta=false;
        for(int i=0;i<5*360000;i++){ paso(); if(gpio[MOSFET_ABRIR]){ antes+=1/6000.0; if(!abierta) pulsos++; } abierta=gpio[MOSFET_ABRIR]; }
        COMPRUEBA(pulsos==3 && antes>13.5 && antes<14.5 && riegoBloqueado && agua==0);
        rtc.fecha.hora=15; corre(10); rtc.fecha.hora=10; corre(40); COMPRUEBA(agua==1);  // franja siguiente: un intento
        corre(70*60); COMPRUEBA(riegoBloqueado && agua==0);
        rtc.fecha.hora=15; corre(10); rtc.fecha.hora=10; corre(3*3600); COMPRUEBA(regadoHoySeg<=30*60);
        riegoBloqueado=false; faseRiego=RIEGO_REPOSO; corre(3*3600); COMPRUEBA(restoHoySeg()==0 && agua==0 && !gpio[MOSFET_ABRIR]);
    } else if(caso=="04_abierta_a_mano"){
        rtc.fecha.hora=10; suelo=1200; arrancarCerradas(); corre(25); COMPRUEBA(config({{"tMan","10"}})==200); // horario, tierra mojada
        web("abrirValvula"); corre(9*60); COMPRUEBA(agua==1); corre(90); COMPRUEBA(agua==0 && !riegoManual);
        web("abrirValvula"); corre(5*60); web("abrirValvula"); corre(9*60); COMPRUEBA(agua==1); // pulsar renueva
        suelo=4000; web("cerrarValvula"); corre(118); COMPRUEBA(agua==0 && overrideActivo(ovRiego));  // 120 s de espera
        corre(17*60); COMPRUEBA(agua==0 && !overrideActivo(ovRiego));       // y a que se asiente el agua dada a mano
        corre(150); COMPRUEBA(agua==1 && !riegoManual && faseRiego==RIEGO_PULSO); // vuelve al automático
        web("abrirValvula"); corre(5*60); COMPRUEBA(agua==1 && gananciaRiego==0); // tomar el mando de un pulso en marcha
        COMPRUEBA(regadoHoySeg<110); // solo cuenta lo que regó el automático
        web("cerrarValvula"); corre(30); COMPRUEBA(agua==0);
        tiempoManualMin=90; web("abrirValvula"); corre(89*60); COMPRUEBA(agua==1); corre(90); COMPRUEBA(agua==0);
    } else if(caso=="12_migra_versiones_1_y_2"){
        arrancarCerradas(); COMPRUEBA(config({{"uHum","55"},{"tMan","7"},{"cAtas","7.5"}})==200);
        string bueno=Preferences::cfg; size_t pos=offsetof(ConfigGuardada,decimales)-4;
        for(int v=1;v<=2;v++){ string viejo=bueno; viejo.erase(pos,4); memcpy(&viejo[0],&v,4); Preferences::cfg=viejo;
            for(int i=0;i<2;i++){ umbralHumedad=tiempoManualMin=1; corrienteAtasco=1; cargarConfig();
                COMPRUEBA(umbralHumedad==55 && tiempoManualMin==30 && corrienteAtasco==7.5f);
                COMPRUEBA(Preferences::cfg.size()==bueno.size()); } }
    } else if(caso=="04_parar_y_recuperar"){
        arrancarCerradas(); corre(25); web("abrirValvula"); corre(6); web("detenerValvula");
        double q=agua; COMPRUEBA(q>0.2 && q<1); corre(25); COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
    } else if(caso=="04_cierre_manual_siempre_actua"){
        arrancarCerradas(); corre(25); COMPRUEBA(estadoValvula==VALV_DETENIDA_CERRADA);
        agua=0.5; web("cerrarValvula"); corre(25); COMPRUEBA(agua==0); // movida a mano
    } else if(caso=="04_nvs_averiada"){
        arrancarCerradas(); corre(25); Preferences::averiada=true;
        COMPRUEBA(web("abrirValvula")==500); corre(30); COMPRUEBA(agua==0);
        rtc.fecha.hora=10; suelo=4095; corre(30); COMPRUEBA(agua==0);
    } else if(caso=="04_corte_a"){
        // Primera vida: abre y se va la luz en un instante cualquiera del ciclo
        arrancarCerradas(); corre(25); COMPRUEBA(Preferences::valores["estV3"]==0);
        web("abrirValvula"); corre(atoi(argv[3])*0.7);
        if(atoi(argv[3])>35){ web("cerrarValvula"); corre((atoi(argv[3])-35)*0.7); }
        apagon();
    } else if(caso=="04_corte_b"){
        // Segunda vida: sin RTC ni órdenes, tiene que acabar cerrada
        rtc.detenido=true; arrancar(); corre(25);
        COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
    } else if(caso=="04_actualizacion_desde_v214"){
        Preferences::valores["estV"]=0; agua=0.6; arrancar(); ultimoCheckRiego=ms; corre(1);
        COMPRUEBA(gpio[MOSFET_CERRAR]); corre(24); COMPRUEBA(agua==0);

    // ---------- 05 suelo ----------
    } else if(caso=="05_no_abre_sin_muestra"){
        rtc.fecha.hora=10; suelo=1200; intervaloCheckRiego=1000; // suelo mojado
        arrancar(); COMPRUEBA(!sueloFiable()); intervaloSensores=30000; ultimaLecturaSens=ms;
        for(int i=0;i<6000;i++){ paso(); COMPRUEBA(!gpio[MOSFET_ABRIR]); }
    } else if(caso=="05_sonda_averiada"){
        rtc.fecha.hora=10; suelo=3000; arrancar(); COMPRUEBA(config({{"sDry","3000"},{"sWet","1200"}})==409); // buscando referencia
        ESPERA(PT_CERRADAS,30); COMPRUEBA(config({{"sDry","3000"},{"sWet","1200"}})==200);
        COMPRUEBA(hasta([]{return agua==1;},60));
        suelo=4095; corre(2.5); COMPRUEBA(sueloFiable());        // una lectura suelta no cierra
        corre(40); COMPRUEBA(agua==0); corre(300); COMPRUEBA(agua==0);
        suelo=0; corre(60); COMPRUEBA(agua==0 && !sueloFiable());
        suelo=2900; corre(25*60); COMPRUEBA(regadoHoySeg>60);      // vuelve a regar tras la espera
    } else if(caso=="05_cierra_en_el_limite"){
        rtc.fecha.hora=10; suelo=4095; arrancar(); ESPERA(PT_CERRADAS,30);
        COMPRUEBA(config({{"uHum","99"}})==400 && config({{"uHum","98"}})==200);
        COMPRUEBA(hasta([]{return agua==1;},60)); suelo=1200; corre(110); COMPRUEBA(agua==0);
    } else if(caso=="05_calibracion_invalida"){
        arrancarCerradas();
        COMPRUEBA(config({{"sDry","2000"},{"sWet","2000"}})==400 && config({{"sDry","1000"},{"sWet","3000"}})==400);
        COMPRUEBA(sueloDry==4095 && sueloWet==1200);

    // ---------- 06 reloj ----------
    } else if(caso=="06_dos_arranques_sin_ajustar"){
        rtc.fecha.hora=10; suelo=4095; rtc.detenido=true; arrancar(); COMPRUEBA(!rtcHoraFiable && rtc.detenido);
        ms=0; ultimaLecturaSens=ultimaMedicionVientoMs=0; arrancar(); COMPRUEBA(!rtcHoraFiable);
        corre(120); COMPRUEBA(agua==0);
        server.parametros={{"t","1798626600"}}; COMPRUEBA(pide("/ponerHora")==200); corre(60); COMPRUEBA(agua==1);
    } else if(caso=="06_ajuste_no_aceptado"){
        rtc.detenido=true; arrancar(); server.parametros={{"t","1798626600"}};
        rtc.sordo=true; COMPRUEBA(pide("/ponerHora")==500 && !rtcHoraFiable);
        rtc.sordo=false; Wire.caido=true; COMPRUEBA(pide("/ponerHora")==500 && !rtcHoraFiable);
        Wire.caido=false; for(const char* t:{"","abc","1798626600x","-5","99999999999"}){
            server.parametros={{"t",t}}; COMPRUEBA(pide("/ponerHora")==400); }
    } else if(caso=="06_reloj_parado"){
        rtc.fecha.hora=10; suelo=4095; arrancar(); COMPRUEBA(hasta([]{return agua==1;},60));
        rtc.parado=true; rtc.fecha=rtc.now(); corre(180); COMPRUEBA(agua==0 && !rtcAvanza);
        rtc.base=rtc.segundos; rtc.parado=false; corre(180); COMPRUEBA(rtcAvanza); corre(70*60); COMPRUEBA(riegosSinRespuesta==1 && regadoHoySeg>120);
    } else if(caso=="06_bus_i2c_caido"){
        rtc.fecha.hora=10; suelo=4095; arrancar(); COMPRUEBA(hasta([]{return agua==1;},60));
        Wire.caido=true; corre(40); COMPRUEBA(agua==0); COMPRUEBA(pide("/datos")==200);
    } else if(caso=="06_fecha_invalida"){
        rtc.fecha.hora=10; rtc.fecha.anio=2000; suelo=4095; arrancar(); corre(60); COMPRUEBA(agua==0);

    // ---------- 08 viento ----------
    } else if(caso=="08_plazo_con_cualquier_filtro"){
        int f=atoi(argv[3])*10; if(f>100) return 77;
        arrancarCerradas(); COMPRUEBA(config({{"vWind",String(f)},{"iSens","30000"}})==200);
        web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); corre(10);
        viento=16; uint32_t t=ms; COMPRUEBA(hasta([]{return pwm[BTS_LPWM]>0;},10));
        COMPRUEBA(ms-t<=4500);
    } else if(caso=="08_rafaga_corta"){
        arrancarCerradas(); web("abrirPuertas"); ESPERA(PT_ABIERTAS,10);
        viento=18; corre(1); viento=0; corre(10); COMPRUEBA(estadoPuertas==PT_ABIERTAS);
    } else if(caso=="08_filtro_monotono"){
        double antes=1e9;
        for(int f=0;f<=100;f+=10){ vientoSuavizado=f; vientoFiltrado=0; vientoInicializado=true;
            ultimaMedicionVientoMs=ms; ms+=1000; anemSuma=500; anemLecturas=1; muestrearViento();
            COMPRUEBA(vientoFiltrado<antes); antes=vientoFiltrado; }
    } else if(caso=="08_no_abre_sin_medida"){
        arrancarCerradas(); vientoInicializado=false; ultimaMedicionVientoMs=ms;
        COMPRUEBA(web("abrirPuertas")==409); puertasAbrir("prueba"); COMPRUEBA(estadoPuertas==PT_CERRADAS);
    } else if(caso=="08_no_reabre_con_viento"){
        arrancarCerradas(); puertasPorHorario=true; rtc.fecha.hora=12; ESPERA(PT_ABIERTAS,30);
        viento=20; corre(40); COMPRUEBA(pos==0); viento=14; arranquesAbrir=0; corre(60); COMPRUEBA(pos==0);
        viento=5; corre(60); COMPRUEBA(pos==1);

    // ---------- 09 aislamiento ----------
    } else if(caso=="09_config_en_marcha"){
        arrancarCerradas(); web("abrirPuertas"); corre(1);
        COMPRUEBA(config({{"tRec","20"}})==409 && tiempoRecorrido==6);
        ESPERA(PT_ABIERTAS,10); COMPRUEBA(config({{"tRec","20"}})==200 && tiempoRecorrido==20);
        COMPRUEBA(cicloMaxMs>0 && cicloMaxMs<50);

    // ---------- 10 acceso ----------
    } else if(caso=="10_sin_autorizacion"){
        arrancarCerradas(); corre(25); auto cfg=Preferences::cfg; int e=estadoValvula;
        server.cabecera="";  // orden enviada desde otra página
        for(const char* o:{"abrirPuertas","abrirValvula","detenerPuertas"}) COMPRUEBA(web(o)==403);
        COMPRUEBA(config({{"tRec","20"}})==403); COMPRUEBA(calibrarWeb()==403);
        server.parametros={{"t","1798626600"}}; COMPRUEBA(pide("/ponerHora")==403);
        corre(5); COMPRUEBA(estadoPuertas==PT_CERRADAS && !motorValvula() && !calibrando);
        COMPRUEBA(estadoValvula==e && tiempoRecorrido==6 && Preferences::cfg==cfg);
        COMPRUEBA(server.rutas.size()==6);
        entrada[PIN_PULSADOR_EXTERIOR]=LOW; corre(5.2); COMPRUEBA(estadoPuertas==PT_ABRIENDO); // mando físico disponible

    // ---------- 11 reapertura ----------
    } else if(caso=="11_sigue_caliente" || caso=="11_se_enfrio" || caso=="11_orden_manual"){
        sht31.t=30; arrancarCerradas(); calibrar(); minTempMovSeg=30; ESPERA(PT_ABIERTAS,90);
        simViento=true; ESPERA(PT_CERRADAS,30); COMPRUEBA(cerradaPorViento);
        if(caso=="11_orden_manual"){ COMPRUEBA(web("cerrarPuertas")==200 && !cerradaPorViento); }
        sht31.t=caso=="11_se_enfrio"?20:27; corre(90);
        sht31.t=27; simViento=false; corre(300);
        COMPRUEBA(estadoPuertas==(caso=="11_sigue_caliente"?PT_ABIERTAS:PT_CERRADAS));
        sht31.t=30; corre(120); COMPRUEBA(estadoPuertas==PT_ABIERTAS);

    // ---------- 12 configuración ----------
    } else if(caso=="12_respeta_20_mas_5"){
        arrancarCerradas(); COMPRUEBA(config({{"tRec","20"},{"mSeg","5"}})==200);
        for(int i=0;i<2;i++){ tiempoRecorrido=margenSeguridad=1; cargarConfig(); COMPRUEBA(tiempoRecorrido==20 && margenSeguridad==5); }
    } else if(caso=="12_migra_claves_antiguas"){
        Preferences::valores={{"tRec",20},{"mSeg",5},{"uHum",55},{"pPHor",1},{"velP",9999},{"estV3",0}};
        Preferences::reales={{"cAtas",7.5f},{"vAmp",NAN}};
        for(int i=0;i<2;i++){ cargarConfig();
            COMPRUEBA(tiempoRecorrido==6 && margenSeguridad==3 && umbralHumedad==55 && puertasPorHorario);
            COMPRUEBA(velocidadPuertas==255 && corrienteAtasco==7.5f && voltsPorAmp==0.085f);
            COMPRUEBA(estadoValvula==VALV_DETENIDA_CERRADA); Preferences::valores={{"estV3",0}}; }
    } else if(caso=="12_rechaza_invalidos"){
        arrancarCerradas(); auto cfg=Preferences::cfg;
        for(const char* v:{"","abc","12x","nan","inf","-1","121","2.5"}) COMPRUEBA(config({{"uHum","50"},{"tRec",v}})==400);
        for(const char* v:{"","nan","inf","0","31"}) COMPRUEBA(config({{"uHum","50"},{"cAtas",v}})==400);
        COMPRUEBA(config({{"cMin","5"},{"cAtas","2"}})==400);
        COMPRUEBA(umbralHumedad==40 && corrienteAtasco==6.0f && Preferences::cfg==cfg);
    } else if(caso=="12_fallo_al_guardar"){
        arrancarCerradas(); Preferences::averiada=true;
        COMPRUEBA(config({{"uHum","50"}})==500 && umbralHumedad==40);
    } else if(caso=="12_nvs_aleatoria"){
        // Cualquier contenido acaba en una configuración que la web aceptaría
        srand(atoi(argv[3])); ConfigGuardada c;
        for(int n=0;n<200;n++){ for(int& e:c.enteros) e=rand()%6000-500; for(float& f:c.decimales) f=rand()%7==0?NAN:rand()%400/10.0f-5;
            c.version=CONFIG_VERSION; c.porHorario=rand()%2; Preferences::cfg.assign((char*)&c,sizeof c);
            cargarConfig(); if(errorConfig()) std::cout<<errorConfig(); COMPRUEBA(!errorConfig()); }
    } else if(caso=="12_pwm_averiado"){
        int modo=atoi(argv[3]); if(modo>1) return 77; (modo?canalFalla:pwmFalla)=true; pos=0.5; arrancar(); corre(60);
        COMPRUEBA(estadoPuertas==PT_ERROR && causaPuertas==CAUSA_PWM && pos==0.5);

    // ---------- 13 panel ----------
    } else if(caso=="13_causa_y_validez"){
        arrancarCerradas(); web("abrirPuertas"); corre(1); web("detenerPuertas");
        server.parametros={}; COMPRUEBA(pide("/datos")==200);
        auto tiene=[](const char* t){return server.cuerpo.find(t)!=string::npos;};
        COMPRUEBA(tiene("PARADAS por orden") && tiene("Cerrar puertas para recuperar") && !tiene("atasco"));
        COMPRUEBA(tiene("detenidas (PARADAS por orden)") && tiene("\"humOK\":true"));
        sht31.t=sht31.h=NAN; corre(40); pide("/datos"); COMPRUEBA(tiene("\"humOK\":false") && tiene("\"tempOK\":false"));
        web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); pide("/datos"); COMPRUEBA(tiene("cerradas (orden web)"));
    } else if(caso=="14_mensajes"){
        // Los avisos viajan en un JSON sin escapar: el número de comillas lo delata
        auto datos=[]{ server.parametros={}; COMPRUEBA(pide("/datos")==200); return server.cuerpo; };
        auto comillas=[](const string& t){ return std::count(t.begin(),t.end(),'"'); };
        auto tiene=[&](const char* t){ return datos().find(t)!=string::npos; };
        arrancar(); corre(0.2); auto base=comillas(datos());
        ESPERA(PT_ABRIENDO,30); COMPRUEBA(tiene("Comprobando la posición"));
        ESPERA(PT_CERRADAS,30); COMPRUEBA(tiene("\"avisoT\":\"\""));
        for(int c=CAUSA_NINGUNA;c<=CAUSA_PWM;c++){
            puertasFallo((CausaPuertas)c);
            COMPRUEBA(!avisoPuertasTitulo().empty() && tiene("ni siquiera para cerrar por viento"));
            COMPRUEBA(comillas(server.cuerpo)==base && server.cuerpo.find('\\')==string::npos);
        }
        web("cerrarPuertas"); ESPERA(PT_CERRADAS,30);
        obsAbrir=0.5; web("abrirPuertas"); COMPRUEBA(server.cuerpo=="Abriendo puertas...");
        COMPRUEBA(hasta([]{return fallosAbrir>0;},10)); COMPRUEBA(tiene("Posible atasco al abrir"));
        obsAbrir=9; web("detenerPuertas"); web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(!tiene("Posible atasco"));
        calibrarWeb(); COMPRUEBA(calibrarWeb()==409); COMPRUEBA(hasta([]{return !calibrando;},40)); COMPRUEBA(tiene("Calibración completada"));
        calibrarWeb(); web("detenerPuertas"); COMPRUEBA(tiene("Calibración cancelada"));
    } else if(caso=="14_valvula_con_muelle"){
        // Tras un corte consta cerrada, pero está abierta
        muelle=true; agua=1; Preferences::valores["estV3"]=0;
        arrancar(); COMPRUEBA(gpio[MOSFET_CERRAR] && !gpio[MOSFET_ABRIR]); ESPERA(PT_CERRADAS,30); corre(25); COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
        for(int i=0;i<60000;i++){ paso(); COMPRUEBA(agua==0); }
        web("detenerValvula"); corre(30); COMPRUEBA(agua==0);
        web("cerrarValvula"); corre(30); COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
        web("abrirValvula"); corre(30); COMPRUEBA(agua==1 && estadoValvula==VALV_DETENIDA_ABIERTA && gpio[MOSFET_ABRIR] && !gpio[MOSFET_CERRAR]);
        corre(200); COMPRUEBA(agua==1); web("cerrarValvula"); corre(30);
        COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA); corre(300); COMPRUEBA(agua==0);
    // ---------- 16 riego PID ----------
    } else if(caso=="16_pid_mantiene_la_humedad"){
        // Respuestas muy distintas, varios días de 8:00 a 12:00. Aprende desde cero.
        int v=atoi(argv[3]); double g[]={0.5,2,6}, d[]={1,8,25}; subeMin=g[v%3]; retrasoMin=d[v/3]; secaHora=0.4; srand(v);
        tierra=true; humTierra=30; suelo=3000; arrancarCerradas(); COMPRUEBA(config({{"onH","8"},{"offH","12"},{"maxD","240"}})==200);
        for(int dia=1;dia<=5;dia++){
            DateTime::dia=dia; rtc.fecha.hora=8; double mx=0, antes=regadoReal;
            for(int i=0;i<4*360000;i++){ paso(); mx=max(mx,humTierra); }
            std::cout<<"dia "<<dia<<" fin="<<humTierra<<" max="<<mx<<" min="<<regadoReal-antes<<" g="<<gananciaRiego<<" esp="<<esperaRiegoMs/60000<<" I="<<pidIntegral<<"\n";
            COMPRUEBA(mx<46); if(dia>=2) COMPRUEBA(humTierra>36.5 && mx<43.5);
            rtc.fecha.hora=15; corre(3600); humTierra-=secaHora*19; corre(600);  // resto del día
        }
        COMPRUEBA(gananciaRiego>subeMin*0.5 && gananciaRiego<subeMin*2);
    } else if(caso=="16_pid_cambia_la_tierra"){
        // Se cambia el sensor de sitio: la misma agua se nota 4 veces más o menos
        tierra=true; humTierra=30; suelo=3000; subeMin=2; arrancarCerradas(); COMPRUEBA(config({{"onH","8"},{"offH","12"},{"maxD","240"}})==200);
        rtc.fecha.hora=8; corre(4*3600); double mx=0; subeMin=atoi(argv[3])?8:0.5;
        for(int dia=1;dia<=6;dia++){ DateTime::dia=dia; rtc.fecha.hora=15; corre(3600); humTierra-=10; corre(600); rtc.fecha.hora=8; mx=0; for(int i=0;i<4*360000;i++){ paso(); mx=max(mx,humTierra); }
            std::cout<<"dia "<<dia<<" fin="<<humTierra<<" max="<<mx<<" g="<<gananciaRiego<<"\n"; COMPRUEBA(mx<60 && !riegoBloqueado); }
        COMPRUEBA(humTierra>36.5 && mx<44);
    } else if(caso=="16_limite_y_corte"){
        // Varios cortes de luz el mismo día no dan más agua; al día siguiente hay cupo nuevo
        tierra=true; humTierra=5; subeMin=0.3; suelo=3900; arrancarCerradas(); COMPRUEBA(limiteDiarioMin==30);
        COMPRUEBA(config({{"onH","8"},{"offH","12"}})==200); rtc.fecha.hora=8;
        for(int n=0;n<14;n++){ corre(1500); diaRiegoVisto=false; faseRiego=RIEGO_REPOSO; gananciaRiego=0; regadoHoySeg=0; arrancar(); }
        corre(3*3600); COMPRUEBA(regadoReal>20 && regadoReal<31.5);
        corre(3600); double tope=regadoReal; COMPRUEBA(pide("/datos")==200);
        DateTime::dia=1; corre(3600); COMPRUEBA(regadoReal>tope);
    } else if(caso=="16_conserva_configuracion"){
        // Viene de la v2.20: el hueco sin uso vale 120 y pasa a ser el límite, una sola vez
        arrancarCerradas(); COMPRUEBA(config({{"uHum","55"},{"maxD","120"},{"vKmhV","80"},{"vCeroV","0.1"},{"uVienK","45"}})==200); Preferences::valores.erase("pidV"); kmhPorVoltio=anemCeroV=0; vientoMaxKmh=54;
        cargarConfig(); COMPRUEBA(limiteDiarioMin==30 && umbralHumedad==55 && histeresisHumedad==5);
        for(int i=0;i<2;i++){ COMPRUEBA(std::abs(kmhPorVoltio-80)<0.01 && std::abs(anemCeroV-0.1f)<0.001 && vientoMaxKmh==45); cargarConfig(); } // lo de la v2.27 se conserva
        COMPRUEBA(config({{"maxD","45"}})==200); cargarConfig(); COMPRUEBA(limiteDiarioMin==45 && CONFIG_VERSION==3);
        for(int g:{-5,999999999}) for(int t:{-1,0,999999999}){ Preferences::valores["pidG"]=g; Preferences::valores["pidT"]=t; Preferences::valores["pidSeg"]=t;
            cargarConfig(); COMPRUEBA(gananciaRiego>=0 && gananciaRiego<=20 && esperaRiegoMs>=ESPERA_MIN_MS && esperaRiegoMs<=ESPERA_MAX_MS && regadoHoySeg>=0); }
    } else if(caso=="15_apertura_al_arrancar"){
        pos=atoi(argv[3])%2; setup(); ESPERA(PT_ABIERTAS,60); COMPRUEBA(pos==1); // parte abierta o cerrada
        corre(aperturaTemporalSeg-2); COMPRUEBA(estadoPuertas==PT_ABIERTAS);
        ESPERA(PT_CERRADAS,20); COMPRUEBA(pos==0 && overrideActivo(ovPuertas));
        arranquesAbrir=0; corre(manualOverrideSeg+120); COMPRUEBA(!arranquesAbrir && !overrideActivo(ovPuertas)); // una vez
        sht31.t=35; puertasPorHorario=false; corre(200); COMPRUEBA(pos==1);   // el automático vuelve a mandar
    } else if(caso=="15_arranque_con_viento"){
        // Con viento se cierran y la apertura inicial se anula
        pos=0.5; simViento=true; setup(); corre(90); COMPRUEBA(pos==0 && arranquesAbrir==1 && !aperturaArranque && estadoPuertas==PT_CERRADAS);
        simViento=false; corre(200); COMPRUEBA(arranquesAbrir==1);
    } else if(caso=="15_arranque_anulado"){
        setup(); corre(1); int n=atoi(argv[3]);
        if(n==0) web("cerrarPuertas"); else if(n==1) web("detenerPuertas"); else return 77;
        corre(20); if(n==1){ COMPRUEBA(estadoPuertas==PT_ERROR); web("cerrarPuertas"); }
        corre(60); COMPRUEBA(estadoPuertas==PT_CERRADAS && pos==0 && !aperturaArranque && cierreTemporalEn==0);
    } else if(caso=="15_arranque_averiado"){
        obsAbrir=0.0; obsCerrar=0.5; pos=0.5; setup(); corre(200); COMPRUEBA(pos==0.5 && estadoPuertas==PT_ERROR);
    } else if(caso=="17_anemometro_por_voltaje"){
        // Continua o alterna, con reposo distinto de cero, y cruzando el desbordamiento de millis()
        alterna=atoi(argv[3])==1; kmhV=atoi(argv[3])==2?100:57; ceroV=atoi(argv[3])==2?0.4:0;
        arrancar(); viento=7; corre(3); uint32_t s0=anemMvTotal, n0=anemVentanas; COMPRUEBA(ultimaMedicionVientoMs>0xFF000000u);
        ESPERA(PT_CERRADAS,40); corre(30); double media=(uint32_t)(anemMvTotal-s0)/(double)(uint32_t)(anemVentanas-n0)/1000;
        COMPRUEBA(ultimaMedicionVientoMs<0xFF000000u && std::abs(media-(ceroV+25.2/kmhV))<0.01);
        puertasPorHorario=true; guardarConfig(); int u=vientoMaxKmh;
        COMPRUEBA(config({{"vKmhV",String((float)kmhV,2)},{"vCeroV",String((float)ceroV,3)}})==200); kmhPorVoltio=anemCeroV=9; cargarConfig();
        COMPRUEBA(std::abs(kmhPorVoltio-kmhV)<0.01 && std::abs(anemCeroV-ceroV)<0.001 && puertasPorHorario && vientoMaxKmh==u);
        corre(40); COMPRUEBA(std::abs(vientoActual*3.6-25.2)<1);
        viento=0; corre(60); COMPRUEBA(vientoActual<0.1);
        puertasPorHorario=false; web("abrirPuertas"); ESPERA(PT_ABIERTAS,20); viento=16; corre(12); COMPRUEBA(vientoAlto && estadoPuertas!=PT_ABIERTAS); ESPERA(PT_CERRADAS,30);
        for(const char* v:{"","abc","-1","1001"}) COMPRUEBA(config({{"vKmhV",v}})==400 && std::abs(kmhPorVoltio-kmhV)<0.01);
        COMPRUEBA(pide("/datos")==200 && server.cuerpo.find("\"anemCal\":true")!=string::npos);
    } else if(caso=="17_voltaje_fuera_de_rango"){
        // Calibrado de modo que el límite no cabe en lo que mide la placa: el tope cuenta como viento fuerte
        arrancarCerradas(); COMPRUEBA(config({{"vKmhV","10"}})==200); kmhV=10;
        web("abrirPuertas"); ESPERA(PT_ABIERTAS,20); viento=20/3.6; corre(60); COMPRUEBA(!vientoAlto);
        viento=60/3.6; corre(10); COMPRUEBA(vientoAlto); ESPERA(PT_CERRADAS,20); COMPRUEBA(pos==0);
    } else if(caso=="18_viento_en_kmh"){
        arrancarCerradas(); COMPRUEBA(vientoMaxKmh==54 && vientoHistKmh==11);
        for(int k=2;k<=180;k++){ String t(k); COMPRUEBA(config({{"uVienK",t},{"hVienK","1"}})==200); // ningún valor cambia al guardar
            vientoMaxKmh=0; cargarConfig(); COMPRUEBA(vientoMaxKmh==k && vientoHistKmh==1); }
        COMPRUEBA(config({{"uVienK","45"},{"hVienK","10"}})==200 && umbralVientoPuertas==13 && histeresisViento==3);
        for(const char* v:{"","abc","-1","181","4.5"}) COMPRUEBA(config({{"uVienK",v}})==400 && vientoMaxKmh==45 && vientoHistKmh==10);
        COMPRUEBA(config({{"hVienK","45"}})==400 && vientoHistKmh==10);
        COMPRUEBA(config({{"uViento","15"},{"vMps","0.5"},{"vKmh","0.5"}})==200 && vientoMaxKmh==45 && kmhPorVoltio==0 && std::abs(mpsPorHz-0.0875f)<1e-6); // página antigua: m/s, se ignora
        Preferences::averiada=true; COMPRUEBA(config({{"uVienK","90"}})==500 && vientoMaxKmh==45); Preferences::averiada=false;
        // Una versión anterior cambia los m/s del bloque: mandan ellos
        umbralVientoPuertas=20; { ConfigGuardada c; memcpy(&c,Preferences::cfg.data(),sizeof c); for(int i=0;i<N_INT;i++) if(CAMPOS_INT[i].valor==&umbralVientoPuertas) c.enteros[i]=20;
            Preferences::cfg.assign((char*)&c,sizeof c); } cargarConfig(); COMPRUEBA(vientoMaxKmh==72 && vientoHistKmh==11);
        for(const char* k:{"uVienK","hVienK"}) Preferences::valores.erase(k); cargarConfig(); COMPRUEBA(vientoMaxKmh==72); // viene de la v2.23
        // Cierra a partir de 45 km/h reales, no antes
        COMPRUEBA(config({{"uVienK","45"},{"hVienK","10"}})==200);
        viento=44/3.6; web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); corre(60); COMPRUEBA(!vientoAlto && estadoPuertas==PT_ABIERTAS);
        viento=46.5/3.6; corre(10); COMPRUEBA(vientoAlto); ESPERA(PT_CERRADAS,15); COMPRUEBA(pos==0);
        viento=37/3.6; corre(60); COMPRUEBA(vientoAlto); viento=33/3.6; corre(60); COMPRUEBA(!vientoAlto);
    } else if(caso=="14_valvula_de_rele"){
        // Un tiempo de recorrido guardado de antes no retrasa el estado
        arrancarCerradas(); corre(25); duracionValvula=120; COMPRUEBA(guardarConfig());
        web("abrirValvula"); corre(2); COMPRUEBA(estadoValvula==VALV_DETENIDA_ABIERTA && gpio[MOSFET_ABRIR]);
        web("cerrarValvula"); corre(2); COMPRUEBA(estadoValvula==VALV_DETENIDA_CERRADA && gpio[MOSFET_CERRAR]);
        COMPRUEBA(overrideRestaSeg(ovRiego)>=118 && overrideRestaSeg(ovRiego)<=121);
    } else return 2;
    std::cout<<std::flush;
}
"""

SIMPLES = set(re.findall(r'caso=="([01]\d_\w+)"', PRUEBAS))
# Casos que se repiten variando un instante o una posición; 77 = fuera de rango
BARRIDOS = {"17_anemometro_por_voltaje": range(0, 3), "03_viento_al_arrancar": range(0, 5), "01_parada_en_cada_fase": range(0, 200), "01_parada_en_referencia": range(0, 120),
            "03_arranque_en_cualquier_posicion": range(0, 51), "03_perdida_de_senal": range(0, 130),
            "03_inversion_a_medias": range(0, 45),
            "03_perdida_cerrando": range(0, 60), "03_perdida_cerrando_sin_calibrar": range(0, 130), "04_corte": range(0, 70),
            "08_plazo_con_cualquier_filtro": range(0, 11), "12_nvs_aleatoria": range(0, 20),
            "12_pwm_averiado": range(0, 2), "16_pid_mantiene_la_humedad": range(0, 9), "16_pid_cambia_la_tierra": range(0, 2),
            "15_apertura_al_arrancar": range(0, 2), "15_arranque_anulado": range(0, 2)}

if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit(__doc__)
    ruta = Path(sys.argv[1]) if len(sys.argv) == 2 else Path(__file__).resolve().parents[2] / "invernadero/invernadero.ino"
    sketch = "\n".join("" if l.startswith("#include") else l for l in ruta.read_text(encoding="utf8").splitlines())
    # Contadores de 32 bits, como en el ESP32
    sketch = re.sub(r"\b(\d+)UL\b", r"\1U", sketch.replace("unsigned long", "uint32_t").replace("(long)", "(int32_t)"))
    fallos = 0
    with tempfile.TemporaryDirectory() as temporal:
        fuente, binario = (Path(temporal) / n for n in ("ensayo.cpp", "ensayo"))
        fuente.write_text(P + '\n#line 1 "invernadero.ino"\n' + sketch + '\n#line 1 "pruebas"\n' + PRUEBAS)
        subprocess.run(["g++", "-std=c++17", "-O1", str(fuente), "-o", str(binario)], check=True)

        def probar(tarea):
            caso, valor = tarea
            nvs = Path(temporal) / f"nvs_{caso}_{valor}"
            for parte in (["04_corte_a", "04_corte_b"] if caso == "04_corte" else [caso]):
                r = subprocess.run([str(binario), parte, str(nvs), str(valor)], capture_output=True, text=True)
                if r.returncode:
                    return caso, r.returncode, f"[{valor}] {r.stdout}{r.stderr}".strip()
            return caso, 0, ""

        nombres = sorted([c for c in SIMPLES if not c.startswith("04_corte_")] + ["04_corte"])
        with ThreadPoolExecutor(min(8, os.cpu_count() or 1)) as hilos:
            resultados = list(hilos.map(probar, [(c, v) for c in nombres for v in BARRIDOS.get(c, [0])]))
        for caso in nombres:
            propios = [r for r in resultados if r[0] == caso and r[1] != 77]
            errores = [r[2] for r in propios if r[1]] + ([] if propios else ["ninguna variante aplicable"])
            fallos += bool(errores)
            print(f"{'FALLO' if errores else 'ok':6}{caso:38}{len(propios):4} variantes" + "".join("\n       " + e for e in errores[:9]))
    sys.exit(f"{fallos} casos con fallos" if fallos else 0)

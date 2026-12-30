"""Reproduce comportamientos observados en la v2.14. Solo para código de confianza.
Uso: python3 reproducir_invernadero.py ruta/a/invernadero.ino
Requiere g++ con C++17. No se conecta a dispositivos ni utiliza la red.
Los assert documentan el comportamiento actual, incluidos los defectos.
"""
from pathlib import Path
import hashlib
import subprocess
import sys
import tempfile

PREAMBULO = r"""
#include <bits/stdc++.h>
#include <cassert>
using std::min;
using std::max;
using std::isnan;
using std::string;

// Sustitutos para PC. Tiempo explícito en ms, sin coste de E/S ni interrupciones.
unsigned long ms=0;
unsigned long millis(){ return ms; }
unsigned long micros(){return ms*1000;}
void delay(int n){ ms+=n; }
void delayMicroseconds(int){}
#define IRAM_ATTR
#define F(x) x
enum { LOW, HIGH, OUTPUT, INPUT_PULLUP, FALLING, ADC_11db, HTTP_GET, HTTP_POST };
int gpio[32]={}, pwm[32]={}, milivoltios=0, suelo=1200;
int analogRead(int){return suelo;}
int analogReadMilliVolts(int){return milivoltios;}
void digitalWrite(int p,int v){gpio[p]=v;}
int digitalRead(int){return HIGH;}
void ledcWrite(int p,int v){pwm[p]=v;}
void pinMode(int,int){}
void ledcAttach(int,int,int){}
void analogReadResolution(int){}
void analogSetAttenuation(int){}
int digitalPinToInterrupt(int p){return p;}
void attachInterrupt(int,void(*)(),int){}
long map(long v,long a,long b,long x,long y){return (v-a)*(y-x)/(b-a)+x;}
int constrain(int n,int a,int b){return std::clamp(n,a,b);}
using portMUX_TYPE=int;
const int portMUX_INITIALIZER_UNLOCKED=0;
void portENTER_CRITICAL(int*){}
void portEXIT_CRITICAL(int*){}
using esp_err_t=int;
enum {ESP_OK,ESP_ERR_INVALID_STATE,ESP_ERR_INVALID_ARG};
struct esp_task_wdt_config_t {int timeout_ms,idle_core_mask; bool trigger_panic;};
int esp_task_wdt_reconfigure(void*){return ESP_OK;}
int esp_task_wdt_init(void*){return ESP_OK;}
int esp_task_wdt_add(void*){return ESP_OK;}
void esp_task_wdt_reset(){}

struct String : string {
    using string::string;
    using string::operator=;
    String(const string& s):string(s){}
    String(int n):string(std::to_string(n)){}
    String(float n,int):string(std::to_string(n)){}
    void replace(const char*,const String&){}
    int toInt(){return std::atoi(c_str());}
    float toFloat(){return std::atof(c_str());}
};
struct {
    void begin(int){}
    void print(const char*){}
    void println(const char*){}
    void printf(const char*,...){}
} Serial;
struct { void begin(int,int){} } Wire;
struct { void softAP(const char*,const char*){} const char* softAPIP(){return "";} } WiFi;
struct WebServer {
    WebServer(int){}
    std::unordered_map<string,String> parametros;
    int codigo=0;
    bool hasArg(string k){return parametros.count(k);}
    String arg(string k){return parametros[k];}
    void send(int c,const char* = "",const String& = ""){codigo=c;}
    void sendHeader(const char*,const char*){}
    void on(const char*,int,void(*)()){}
    void begin(){}
    void handleClient(){}
};
struct Preferences {
    std::unordered_map<string,int> valores;
    void begin(const char*,bool){}
    void end(){}
    int getInt(string k,int v){return valores.count(k)?valores.at(k):v;}
    bool getBool(string,bool v){return v;}
    float getFloat(string,float v){return v;}
    void putInt(string k,int v){valores[k]=v;}
    void putBool(string,bool){}
    void putFloat(string,float){}
};
struct Adafruit_SHT31 {
    bool begin(int){return true;}
    float readTemperature(){return 20;}
    float readHumidity(){return 50;}
};
// Por defecto, RTC fijo a las 10:30, dentro del horario de riego.
struct DateTime {
    int hora=10;
    DateTime(){}
    DateTime(uint32_t){}
    DateTime(const char*,const char*){}
    int year(){return 2026;}
    int hour(){return hora;}
    int minute(){return 30;}
    int second(){return 0;}
};
struct RTC_DS3231 {
    bool detenido=false;
    DateTime fecha;
    bool begin(){return true;}
    bool lostPower(){return detenido;}
    void adjust(DateTime d){fecha=d; detenido=false;} // RTClib 2.1.4, escritura correcta
    DateTime now(){return fecha;}
};
"""

CASOS = r"""
void manual(const char* orden){
    server.parametros["accion"]=orden;
    handleManual();
}
void paso(unsigned long instante, int mv=0){
    ms=instante;
    milivoltios=mv;
    loop();
}
int main(int argc,char** argv){
    assert(argc==2);
    string caso=argv[1];
    if(caso=="parada"){
        estadoPuertas=PT_CERRADAS;
        ms=100;
        handleCalibrar();
        actualizarCalibracion(); // la espera de un segundo adelanta el reloj
        paso(1150);
        paso(1550,85);
        assert(pwm[BTS_RPWM]>0);
        manual("detenerPuertas");
        assert(server.codigo==409 && pwm[BTS_RPWM]>0 && calibrando);
        manual("detenerValvula");
        assert(server.codigo==409);
        std::cout<<"Ambas paradas dan 409. PWM de apertura "<<pwm[BTS_RPWM];
    } else if(caso=="sin_corriente"){
        setup();
        paso(550);
        for(int t=560;t<=9550;t+=10) paso(t);
        assert(estadoPuertas==PT_ERROR && gpio[BTS_REN]==LOW);
        std::cout<<"Cierre inicial sin consumo, PT_ERROR al cumplir 9 s";
    } else if(caso=="interrupcion"){
        setup();
        puertasPorHorario=true;
        paso(550);
        for(int t=560;t<=5000;t+=10) paso(t,85);
        assert(estadoPuertas==PT_PAUSA_ANTES_MOVER && movPendiente==PT_ABRIENDO);
        std::cout<<"A los 5 s el horario invierte el cierre inicial sin fin confirmado";
    } else if(caso=="caida"){
        setup();
        paso(550);
        for(int t=560;t<1500;t+=10) paso(t,85);
        for(int t=1500;t<=1800;t+=10) paso(t,0);
        assert(estadoPuertas==PT_CERRADAS);
        std::cout<<"Una caída a cero de 300 ms basta para marcar CERRADAS";
    } else if(caso=="reintentos"){
        estadoPuertas=PT_CERRADAS;
        puertasPorHorario=rtcOK=rtcHoraFiable=true;
        reintentosRestantes=reintentosAtasco;
        for(int base=5000;base<=20000;base+=5000){
            paso(base);
            assert(movPendiente==PT_ABRIENDO && estadoPuertas==PT_PAUSA_ANTES_MOVER);
            if(base==20000) break;
            paso(base+50);
            for(int t=60;t<=1450;t+=10) paso(base+t,680);
            assert(movPendiente==PT_CERRANDO && reintentosRestantes==1);
            paso(base+1750);
            for(int t=1760;t<2700;t+=10) paso(base+t,85);
            for(int t=2700;t<=3000;t+=10) paso(base+t,0);
            assert(estadoPuertas==PT_CERRADAS && reintentosRestantes==2);
        }
        std::cout<<"Con 2 reintentos, tras 3 atascos y retrocesos vuelve a pedir apertura";
    } else if(caso=="reapertura"){
        estadoPuertas=PT_CERRADAS;
        tempValida=cerradaPorViento=true;
        temperaturaFiltrada=20;
        checkPuertas();
        assert(cerradaPorViento);
        temperaturaFiltrada=27;
        checkPuertas();
        assert(estadoPuertas==PT_PAUSA_ANTES_MOVER && movPendiente==PT_ABRIENDO);
        std::cout<<"Tras viento y enfriamiento a 20 °C, abre al volver a 27 °C";
    } else if(caso=="viento_calibrando"){
        ms=100;
        estadoPuertas=PT_CERRADAS;
        handleCalibrar();
        actualizarCalibracion();
        paso(1150);
        paso(1550,85);
        vientoAlto=true;
        paso(1560,85);
        assert(movPendiente==PT_CERRANDO && pausaPuertasMs==50);
        paso(1610);
        paso(1620);
        assert(estadoPuertas==PT_CERRANDO && pwm[BTS_LPWM]>0);
        std::cout<<"Inversión con viento en calibración, pausa programada de 50 ms";
    } else if(caso=="sin_hora"){
        ms=100;
        manual("abrirValvula");
        paso(600);
        paso(20600);
        paso(125000);
        assert(!ovRiego.flag && estadoValvula==VALV_DETENIDA_ABIERTA && gpio[MOSFET_CERRAR]==LOW);
        std::cout<<"Sin RTC, la válvula sigue en ABIERTA tras vencer el modo manual";
    } else if(caso=="reinicio_valvula"){
        ms=100;
        solicitarAbrirValvula();
        paso(600);
        assert(gpio[MOSFET_ABRIR]==HIGH);
        ms=0;
        setup(); // vuelve a cargar estV, que nunca llegó a escribirse
        rtc.fecha.hora=15;
        checkRiego();
        manual("cerrarValvula");
        paso(1050);
        assert(estadoValvula==VALV_DETENIDA_CERRADA && gpio[MOSFET_CERRAR]==LOW);
        std::cout<<"Tras recargar estV se omite incluso el cierre manual";
    } else if(caso=="sin_muestra"){
        rtcOK=rtcHoraFiable=true;
        intervaloCheckRiego=1000;
        paso(1000);
        paso(1500);
        assert(ultimaLecturaSens==0 && gpio[MOSFET_ABRIR]==HIGH);
        std::cout<<"Con suelo simulado húmedo, abre antes de la primera muestra";
    } else if(caso=="rtc"){
        rtc.detenido=true;
        setup();
        assert(!rtcHoraFiable && !rtc.detenido);
        ms=0;
        setup();
        assert(rtcHoraFiable);
        std::cout<<"Segundo setup sin ajuste web, RTC marcado fiable";
    } else if(caso=="filtro"){
        vientoSuavizado=100;
        paso(2000);
        pulsosAnemometro=400;
        paso(4000);
        assert(vientoAlto && vientoFiltrado==vientoActual);
        std::cout<<"Suavizado 100, salto inmediato a "<<vientoFiltrado<<" m/s";
    } else if(caso=="rampa"){
        server.parametros={{"rampP","5000"},{"tRec","1"},{"mSeg","0"},{"tAtas","100"}};
        handleConfig();
        assert(server.codigo==303);
        ms=100;
        manual("abrirPuertas");
        paso(150);
        for(int t=160;t<1150;t+=10) paso(t,680);
        assert(inicioCorrienteAlta==0 && estadoPuertas==PT_ABRIENDO);
        paso(1150,680);
        assert(estadoPuertas==PT_ERROR && reintentosRestantes==0);
        std::cout<<"8 A simulados, vence el recorrido sin evaluar sobrecorriente";
    } else if(caso=="config_activa"){
        ms=100;
        manual("abrirValvula");
        paso(600);
        paso(5000);
        server.parametros={{"durV","1"}};
        handleConfig();
        paso(5010);
        assert(estadoValvula==VALV_DETENIDA_ABIERTA);
        std::cout<<"Cambiar durV a 1 s da por terminada una apertura de 20 s en curso";
    } else if(caso=="histéresis"){
        rtcOK=rtcHoraFiable=true;
        umbralHumedad=95;
        histeresisHumedad=5;
        sanearConfig();
        estadoValvula=VALV_DETENIDA_ABIERTA;
        humedadActual=100;
        checkRiego();
        assert(estadoValvula==VALV_DETENIDA_ABIERTA);
        std::cout<<"95 + 5, al 100 % no solicita cierre dentro de la franja";
    } else if(caso=="control"){
        assert(enFranja(23,0,1,0,30) && !enFranja(23,0,1,0,60));
        assert(!enFranja(10,0,10,0,600));
        std::cout<<"Control correcto de medianoche, fin excluido y horario desactivado";
    } else return 1;
    std::cout<<"\n";
}
"""

if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    datos = Path(sys.argv[1]).read_bytes()
    if hashlib.sha256(datos).hexdigest() != "652fde2aa0e03f4155a14bed974a593109919ea941368d5621a907e00a7b95de":
        sys.exit("La revisión del sketch es distinta. Revisa los casos antes de ejecutarlos.")
    sketch = "\n".join("" if l.startswith("#include") else l for l in datos.decode().splitlines())
    with tempfile.TemporaryDirectory() as temporal:
        fuente = Path(temporal) / "ensayo.cpp"
        binario = Path(temporal) / "ensayo"
        fuente.write_text(PREAMBULO + '\n#line 1 "invernadero.ino"\n' + sketch + '\n#line 1 "casos"\n' + CASOS)
        subprocess.run(["g++", "-std=c++17", str(fuente), "-o", str(binario)], check=True)
        for caso in ("parada", "sin_corriente", "interrupcion", "caida", "reintentos",
                     "viento_calibrando", "sin_hora", "reinicio_valvula", "sin_muestra", "rtc",
                     "reapertura", "filtro", "rampa", "config_activa", "histéresis", "control"):
            print(f"{caso:20}", end="", flush=True)
            subprocess.run([str(binario), caso], check=True)

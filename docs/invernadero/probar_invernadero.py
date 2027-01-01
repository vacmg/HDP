"""Pruebas de regresión de los hallazgos 01-04 (firmware v2.15).
Uso: python3 docs/invernadero/probar_invernadero.py [ruta/a/invernadero.ino]
Requiere g++ con C++17. No se conecta a dispositivos ni utiliza la red.

Ejecuta el sketch contra un modelo de puertas (posición, finales internos,
obstáculos, fallos de medida) y de válvula (posición y NVS que sobrevive a un
corte). millis() es de 32 bits y desborda a los pocos segundos de cada caso.
En cada paso se comprueba además que no se energizan dos sentidos a la vez, que
la inversión respeta 300 ms y que en ERROR el motor está cortado.
"""
from pathlib import Path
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
P = cambiar(P, "void begin(const char*,bool){}\n    void end(){}", "bool begin(const char*,bool){return true;}\n    void end(){}")
P = cambiar(P, "    std::unordered_map<string,int> valores;", "    static inline std::map<string,int> valores; static inline bool averiada=false;")
P = cambiar(P, "void putInt(string k,int v){valores[k]=v;}", "size_t putInt(string k,int v){if(averiada)return 0; valores[k]=v; return 4;}")

PRUEBAS = r"""
// ---------- Modelo ----------
double pos=0;                    // puertas: 0 cerradas, 1 abiertas
double obsAbrir=9, obsCerrar=-9; // posición que bloquea cada sentido
int actuadores=2;                // consumo de marcha, 1 A cada uno
bool sinMedida=false;
double agua=0;                   // válvula: 0 cerrada, 1 abierta, 15 s de carrera
bool simViento=false;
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
    if(sinMedida) return 0;
    bool activo = pin==PIN_R_IS ? pwm[BTS_RPWM]>0 : pwm[BTS_LPWM]>0;
    return activo ? (int)(amperios()*85) : 0;
}
#define COMPRUEBA(x) do{ if(!(x)){ std::cout<<"FALLO línea "<<__LINE__<<": " #x \
    <<" | puertas="<<estadoPuertasTxt()<<" pos="<<pos<<" valvula="<<estadoValvulaTxt() \
    <<" agua="<<agua<<"\n"; exit(1);} }while(0)

int ultimoSentido=0; uint32_t apagado=0; int arranquesAbrir=0; bool girando=false;
double maxPos=0;
void paso(){
    ms+=10;
    if(simViento){ vientoActual=vientoFiltrado=20; vientoInicializado=true; vientoAlto=true; ultimaLecturaSens=ms; }
    loop();
    int a=pwm[BTS_RPWM], c=pwm[BTS_LPWM], s=a?1:c?-1:0;
    COMPRUEBA(!(a&&c));
    COMPRUEBA(!(gpio[MOSFET_ABRIR]&&gpio[MOSFET_CERRAR]));
    if(estadoPuertas==PT_ERROR||estadoPuertas==PT_ESPERA_REFERENCIA) COMPRUEBA(!s && !gpio[BTS_REN]);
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
}
void corre(double seg){ for(int i=0;i<seg*100;i++) paso(); }
template<class F> bool hasta(F f,double seg){ for(int i=0;i<seg*100;i++){ if(f()) return true; paso(); } return f(); }
int web(const char* orden){ server.parametros["accion"]=orden; handleManual(); return server.codigo; }
bool motorPuertas(){ return pwm[BTS_RPWM]||pwm[BTS_LPWM]||gpio[BTS_REN]||gpio[BTS_LEN]; }
bool motorValvula(){ return gpio[MOSFET_ABRIR]||gpio[MOSFET_CERRAR]; }
void arrancar(){ setup(); }
void arrancarCerradas(){ arrancar(); COMPRUEBA(hasta([]{return estadoPuertas==PT_CERRADAS;},30)); COMPRUEBA(pos==0); }
void calibrar(){ handleCalibrar(); COMPRUEBA(hasta([]{return !calibrando;},40)); COMPRUEBA(estadoPuertas==PT_CERRADAS&&pos==0&&recorridoCerrarMs>0); }
#define ESPERA(estado,seg) COMPRUEBA(hasta([&]{return estadoPuertas==estado;},seg))

int main(int argc,char** argv){
    string caso=argv[1], nvs=argv[2];
    { std::ifstream f(nvs); string k; int v; f>>agua; while(f>>k>>v) Preferences::valores[k]=v; }
    rtc.fecha.hora=15; // fuera de la franja de riego
    sueloDry=4095;
    auto apagon=[&]{ std::ofstream f(nvs); f<<agua<<"\n"; for(auto&[k,v]:Preferences::valores) f<<k<<" "<<v<<"\n"; };

    // ---------- 01 parada ----------
    if(caso=="01_parada_en_cada_fase"){
        // Detiene la calibración cada 100 ms de toda la secuencia, incluidas las esperas
        int instante=atoi(argv[3]);
        arrancarCerradas(); handleCalibrar();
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
        arrancarCerradas(); corre(25); handleCalibrar(); corre(2);
        COMPRUEBA(web("abrirPuertas")==409 && calibrando);
        COMPRUEBA(web("abrirValvula")==200); corre(5); COMPRUEBA(agua>0);
        COMPRUEBA(web("detenerValvula")==200 && !motorValvula());
        double q=agua; corre(3); COMPRUEBA(agua==q);
        COMPRUEBA(web("cerrarValvula")==200); corre(21);
        COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
        COMPRUEBA(!calibrando && estadoPuertas==PT_CERRADAS); // terminó por su cuenta
    } else if(caso=="01_pulsador_para_calibracion"){
        arrancarCerradas(); handleCalibrar(); corre(3); COMPRUEBA(motorPuertas());
        entrada[PIN_PULSADOR_INTERIOR]=LOW; corre(0.1);
        COMPRUEBA(!motorPuertas() && !calibrando);
        corre(10); COMPRUEBA(!motorPuertas());     // mantenerlo pulsado no reanuda
        entrada[PIN_PULSADOR_INTERIOR]=HIGH; corre(1);
        entrada[PIN_PULSADOR_INTERIOR]=LOW; corre(5.2); entrada[PIN_PULSADOR_INTERIOR]=HIGH;
        ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0); // otra pulsación larga sí recupera
    } else if(caso=="01_calibracion_completa"){
        arrancarCerradas(); handleCalibrar();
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
        server.parametros={{"rampP","5000"},{"tRec","1"},{"mSeg","0"},{"tAtas","5000"}}; handleConfig();
        COMPRUEBA(rampaMs==1500 && tiempoAtascoMs==1300 && tiempoRecorrido==3);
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
        obsCerrar=0.5; tempValida=true; web("cerrarPuertas"); ESPERA(PT_ABIERTAS,20);
        COMPRUEBA(fallosCerrar==1 && pos==1);
        ESPERA(PT_ERROR,1000); COMPRUEBA(fallosCerrar==3);
        corre(600); COMPRUEBA(estadoPuertas==PT_ERROR);
    } else if(caso=="02_atasco_pasajero"){
        arrancarCerradas(); obsAbrir=0.6; puertasPorHorario=true; rtc.fecha.hora=12;
        COMPRUEBA(hasta([]{return fallosAbrir==1;},30)); obsAbrir=9;
        ESPERA(PT_ABIERTAS,30); COMPRUEBA(fallosAbrir==0 && pos==1);
    } else if(caso=="02_atasco_calibrando"){
        arrancarCerradas(); obsAbrir=0.6; handleCalibrar(); ESPERA(PT_ERROR,20);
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
        arrancarCerradas(); calibrar(); server.parametros={{"velP","120"}}; handleConfig();
        COMPRUEBA(recorridoAbrirMs==0 && recorridoCerrarMs==0);
        web("abrirPuertas"); ESPERA(PT_ABIERTAS,10); web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_viento_al_arrancar"){
        simViento=true; arrancar(); corre(60);
        COMPRUEBA(estadoPuertas==PT_ESPERA_REFERENCIA && maxPos==0);
        simViento=false; ultimaLecturaSens=ms-60000; ESPERA(PT_CERRADAS,60); COMPRUEBA(pos==0);
    } else if(caso=="03_viento_en_sondeo"){
        arrancar(); COMPRUEBA(hasta([]{return refFase==REF_SONDEO&&pwm[BTS_RPWM]>50;},10));
        simViento=true; paso(); paso(); COMPRUEBA(!pwm[BTS_RPWM]); corre(20);
        COMPRUEBA(pos==0 && estadoPuertas==PT_ESPERA_REFERENCIA);
    } else if(caso=="03_inversion_a_medias"){
        arrancarCerradas(); web("abrirPuertas"); corre(atoi(argv[3])/10.0);
        if(estadoPuertas==PT_ABIERTAS) return 77;
        web("cerrarPuertas"); ESPERA(PT_CERRADAS,30); COMPRUEBA(pos==0);
    } else if(caso=="03_viento_calibrando"){
        arrancarCerradas(); handleCalibrar(); corre(3); COMPRUEBA(pwm[BTS_RPWM]>0);
        simViento=true; corre(20); COMPRUEBA(pos==0 && !calibrando); // el paso exige 300 ms

    // ---------- 04 agua ----------
    } else if(caso=="04_sin_reloj"){
        arrancarCerradas(); corre(25); rtcOK=false;
        web("abrirValvula"); corre(30); COMPRUEBA(agua==1);
        corre(120); COMPRUEBA(agua==0 && estadoValvula==VALV_DETENIDA_CERRADA);
    } else if(caso=="04_reloj_perdido_regando"){
        rtc.fecha.hora=10; arrancar(); COMPRUEBA(hasta([]{return estadoValvula==VALV_DETENIDA_ABIERTA;},60)==false);
        suelo=4095; COMPRUEBA(hasta([]{return estadoValvula==VALV_DETENIDA_ABIERTA;},60)); COMPRUEBA(agua==1);
        rtc.fecha.hora=165; corre(30); COMPRUEBA(agua==0);
        corre(300); COMPRUEBA(agua==0);
    } else if(caso=="04_limite_de_tiempo"){
        suelo=4095; rtc.fecha.hora=10; maxRiegoMin=120; arrancar();
        COMPRUEBA(hasta([]{return agua==1;},60)); corre(120*60-60); COMPRUEBA(agua==1);
        corre(120); COMPRUEBA(agua==0 && riegoBloqueado); corre(1500); COMPRUEBA(agua==0);
        rtc.fecha.hora=15; corre(10); rtc.fecha.hora=10; corre(40); COMPRUEBA(agua==1); // franja siguiente
    } else if(caso=="04_limite_en_manual"){
        arrancarCerradas(); corre(25); manualOverrideSeg=3600; maxRiegoMin=5;
        web("abrirValvula"); corre(330); COMPRUEBA(agua==0);
    } else if(caso=="04_parar_y_recuperar"){
        arrancarCerradas(); corre(25); web("abrirValvula"); corre(6); web("detenerValvula");
        double q=agua; COMPRUEBA(q>0.2 && q<1); corre(100); COMPRUEBA(agua==q && estadoValvula==VALV_DETENIDA_INDEFINIDA);
        corre(60); COMPRUEBA(agua==0);
    } else if(caso=="04_duracion_editada_cerrando"){
        arrancarCerradas(); corre(25); web("abrirValvula"); corre(25); web("cerrarValvula"); corre(3);
        server.parametros={{"durV","1"}}; handleConfig(); corre(1);
        COMPRUEBA(estadoValvula==VALV_CERRANDO); corre(18); COMPRUEBA(agua==0);
    } else if(caso=="04_cierre_manual_siempre_actua"){
        arrancarCerradas(); corre(25); COMPRUEBA(estadoValvula==VALV_DETENIDA_CERRADA);
        agua=0.5; web("cerrarValvula"); corre(25); COMPRUEBA(agua==0); // movida a mano
    } else if(caso=="04_nvs_averiada"){
        arrancarCerradas(); corre(25); Preferences::averiada=true;
        COMPRUEBA(web("abrirValvula")==500); corre(30); COMPRUEBA(agua==0);
        rtc.fecha.hora=10; suelo=4095; corre(30); COMPRUEBA(agua==0);
    } else if(caso=="04_corte_a"){
        // Primera vida: abre y se va la luz en un instante cualquiera del ciclo
        arrancarCerradas(); corre(25); COMPRUEBA(Preferences::valores["estV2"]==0);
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
    } else return 2;
    std::cout<<std::flush;
}
"""

SIMPLES = set(re.findall(r'caso==\"(0\d_\w+)\"', PRUEBAS))
# Casos que se repiten variando un instante o una posición; 77 = fuera de rango
BARRIDOS = {"01_parada_en_cada_fase": range(0, 200), "01_parada_en_referencia": range(0, 120),
            "03_arranque_en_cualquier_posicion": range(0, 51), "03_perdida_de_senal": range(0, 130),
            "03_inversion_a_medias": range(0, 45),
            "03_perdida_cerrando": range(0, 60), "03_perdida_cerrando_sin_calibrar": range(0, 130), "04_corte": range(0, 70)}

if __name__ == "__main__":
    if len(sys.argv) > 2:
        sys.exit(__doc__)
    ruta = Path(sys.argv[1]) if len(sys.argv) == 2 else Path(__file__).resolve().parents[2] / "invernadero/invernadero.ino"
    sketch = "\n".join("" if l.startswith("#include") else l for l in ruta.read_text().splitlines())
    # Contadores de 32 bits, como en el ESP32
    sketch = re.sub(r"\b(\d+)UL\b", r"\1U", sketch.replace("unsigned long", "uint32_t").replace("(long)", "(int32_t)"))
    fallos = 0
    with tempfile.TemporaryDirectory() as temporal:
        fuente, binario, nvs = (Path(temporal) / n for n in ("ensayo.cpp", "ensayo", "nvs"))
        fuente.write_text(P + '\n#line 1 "invernadero.ino"\n' + sketch + '\n#line 1 "pruebas"\n' + PRUEBAS)
        subprocess.run(["g++", "-std=c++17", "-O1", str(fuente), "-o", str(binario)], check=True)

        def lanzar(caso, valor=0):
            return subprocess.run([str(binario), caso, str(nvs), str(valor)], capture_output=True, text=True)

        nombres = [c for c in SIMPLES if not c.startswith("04_corte_")] + ["04_corte"]
        for caso in sorted(nombres):
            hechas, errores = 0, []
            for valor in BARRIDOS.get(caso, [0]):
                nvs.unlink(missing_ok=True)
                for parte in (["04_corte_a", "04_corte_b"] if caso == "04_corte" else [caso]):
                    r = lanzar(parte, valor)
                    if r.returncode not in (0, 77):
                        errores.append(f"[{valor}] {r.stdout}{r.stderr}".strip())
                        break
                hechas += r.returncode != 77
            fallos += bool(errores)
            print(f"{'FALLO' if errores else 'ok':6}{caso:38}{hechas:4} variantes" + "".join("\n       " + e for e in errores[:4]))
    sys.exit(f"{fallos} casos con fallos" if fallos else 0)

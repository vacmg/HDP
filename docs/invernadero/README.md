# Revisión del controlador de invernadero v2.14

**ESP32-S3 · 30 de diciembre de 2026 · Revisión de código y simulación en PC**

**Recomendación** · Posponer el funcionamiento sin supervisión hasta resolver los cuatro puntos P0 y validar las protecciones físicas. La web puede rechazar una parada mientras el motor sigue activo. El control de riego también puede dejar una válvula abierta o asumir que ya está cerrada tras un corte de alimentación.

| Prioridad | Decisión que afecta al diseño | Hallazgos |
|---|---|---|
| P0 · Antes del uso autónomo | Cómo detener el movimiento, confirmar la posición y cortar el agua ante fallos | 01–04 |
| P1 · Antes de confiar en los automatismos | Cómo aislar el control, validar los datos y autorizar las órdenes | 05–10 |
| P2 · Fiabilidad y mantenimiento | Cómo evitar decisiones obsoletas, conservar ajustes y diagnosticar fallos | 11–13 |

Estas prioridades reflejan el posible impacto y la facilidad con que se alcanza cada estado. No se estimó la probabilidad de accidentes. El impacto físico depende de la instalación.

## Estado de las correcciones · v2.16

Los hallazgos **01–04 se corrigieron en la v2.15 y 05–13 en la v2.16**. Están probados en simulación y **pendientes de validar en el montaje real**. La v2.17 añade mensajes web que explican cada fallo y qué hacer, sin cambiar el control. El resto del informe describe la v2.14 (commit `39c0890`) y sus números de línea corresponden a esa versión.

| Hallazgo | Comportamiento actual |
|---|---|
| 01 | Parar puertas o válvula funciona siempre. La válvula es independiente de la calibración. Un toque de pulsador detiene la calibración. Tras parar, solo «Cerrar puertas», una pulsación larga o una nueva calibración reanudan el movimiento. |
| 02 | La sobrecorriente se vigila desde los 200 ms, también en la rampa: 700 ms con los valores iniciales, frente a 1400 ms. Los atascos se cuentan por objetivo y, agotados los reintentos, el bloqueo dura hasta la orden de una persona o un reinicio. |
| 03 | Con posición desconocida se cierra, se abre unos 2 s para comprobar que hay consumo y se vuelve a cerrar. Un cierre que no dura lo previsto se comprueba igual. Se hace igual con viento fuerte (v2.26). |
| 04 | Al arrancar la válvula se cierra siempre. Sin hora fiable no hay riego automático, que además se corta al acabar cada pulso aunque falle el reloj. Desde la v2.19, abierta a mano se cierra al ordenarlo o al pasar un tiempo configurable (30 min de fábrica). |
| 05 | El riego automático exige una lectura de suelo reciente y dentro de lo calibrado. Si deja de haberla, cierra. Se rechazan umbrales inalcanzables y calibraciones sin margen. |
| 06 | Ya no se graba la hora de compilación. El ajuste web se relee antes de darlo por bueno y cada minuto se comprueba que el reloj avanza. |
| 07 | Corregido en la v2.15: toda inversión respeta 300 ms desde que se cortó el motor. |
| 08 | El viento se mide cada segundo. Tres segundos seguidos sobre el máximo cierran con cualquier suavizado, y 100 es ahora realmente el más lento. Sin medida no se abre. |
| 09 | La web corre en otra tarea y envía las respuestas sin retener el control. No se admite configuración con las puertas en movimiento. El panel muestra el mayor hueco entre controles con el motor en marcha. |
| 10 | Las órdenes llevan una cabecera propia para rechazar las de otras páginas. La web no pide usuario ni clave, como en la v2.14: quien entre en la WiFi puede manejar el invernadero. |
| 11 | La reapertura tras viento se olvida al enfriar o con una orden manual. |
| 12 | Configuración validada completa y guardada en un solo bloque, con la anterior intacta si algo falla. 20 + 5 s se respeta. Sin PWM no hay movimiento. |
| 13 | El panel marca los datos caducados y la falta de conexión, y muestra los valores filtrados y la última maniobra con su hora y causa. |

**Límites que el software no resuelve.** Con una sola medida de corriente no se detecta que falte uno de los dos actuadores, y ninguna señal confirma que el agua esté cortada. Hacen falta finales de carrera por hoja y un sensor de caudal o posición. Por eso la web indica «estimada». Un anemómetro desconectado se ve igual que la calma: el panel solo avisa tras 12 h sin girar. Con el suelo seco calibrado cerca de 4095 no se detecta un cable cortado. La web solo está protegida por la clave WiFi, que es visible en el repositorio. No hay un corte de motor independiente del ESP32. El límite de 200 ms y los umbrales de corriente deben contrastarse con medidas reales. Un reinicio del ESP32 borra el recuento de atascos y el bloqueo por tiempo máximo de riego.

**Pruebas.** Requieren Python 3 y g++, sin placa ni red.

```bash
python3 docs/invernadero/probar_invernadero.py
```

**Primera puesta en marcha, con el recorrido despejado y el agua vigilada:**

1. Al arrancar, comprobar que la válvula cierra y que las puertas cierran, abren un poco y vuelven a cerrar. Después se abren una vez durante la apertura temporal y se cierran (v2.21).
2. Pulsar «Calibrar puertas». Hasta entonces, cada cierre termina con una apertura breve de comprobación. Hay que repetirlo al cambiar la velocidad o la rampa.
3. Probar «Parar puertas» en cada sentido y durante la calibración.
4. Simular un atasco con un obstáculo blando, nunca con personas, y medir el tiempo hasta el corte.
5. Cortar la alimentación con la válvula a medio abrir y comprobar que cierra al volver.
6. Ajustar «Tiempo máximo abierta a mano» y «Límite de riego automático al día».
7. Comprobar la hora y ajustarla. Una hora provisional grabada por la v2.14 puede seguir pareciendo válida.
8. El anemómetro da de 0 a 3,8 V y se lee por voltaje (v2.27). Ponerle un divisor de 10 kΩ y 22 kΩ: el ESP32 admite 3,3 V. Después, «Calibrar anemómetro», mejor comparando con otro. Desconectar la sonda de suelo y ver si el panel lo detecta.
9. Con las puertas en marcha y varios móviles conectados, anotar el «ciclo máx.» del panel: debe quedar muy por debajo del tiempo de atasco (500 ms de fábrica).

### Riego con PID · v2.28

La válvula solo abre o cierra y el agua tarda en llegar al sensor, así que el PID trabaja por pulsos: calcula los minutos, riega, espera a que la humedad se asiente y vuelve a calcular. Solo dentro del horario y con la tierra por debajo del objetivo.

- **Aprendizaje.** Los primeros pulsos son de 2, 4 y 8 min. Con cada riego ajusta cuánto sube la humedad por minuto y cuánto hay que esperar (de 5 a 60 min, 20 al principio). Se conserva al apagar.
- **Topes.** 10 min y un 5 % de subida prevista por pulso, y un límite diario configurable, 30 min de fábrica, que los cortes de luz no reinician. El riego a mano no cuenta.
- **Bloqueo.** Si tres riegos, 5 min en total, no se notan en el sensor, para hasta el horario siguiente o hasta abrir a mano.
- **Volver a la v2.20.** La configuración guardada es compatible en los dos sentidos.

En simulación, con tierras que suben de 0,5 a 6 % por minuto y retrasos de 1 a 25 min, se mantiene cerca del objetivo. **Falta validarlo con la tierra real**: el modelo no incluye raíces, drenaje ni zonas secas.

## Alcance y evidencia

Revisé las 1681 líneas de `invernadero/invernadero.ino` en la copia principal de HDP. Al comenzar la revisión el archivo estaba sin seguimiento de Git y ausente de la rama de trabajo. Todas las líneas se refieren a esta copia, identificada por su SHA-256.

```text
652fde2aa0e03f4155a14bed974a593109919ea941368d5621a907e00a7b95de
```

Ejecuté **16 casos en PC** con el [programa de reproducción](reproducir_invernadero.py). Los nombres en cada hallazgo identifican los casos ejecutados. Los demás resultados se deducen del código o se indican como riesgos por verificar. La simulación ejecuta las funciones del sketch con reloj, entradas, periféricos y servidor simulados. Una salida activada en el modelo demuestra la orden del programa. La posición, el caudal, las fuerzas y los tiempos eléctricos reales siguen sin medirse.

No compilé el firmware para la placa ni accioné hardware. Faltan en el proyecto el esquema eléctrico, las versiones exactas de las dependencias y las mediciones de corriente. Las protecciones externas podrían reducir algunos riesgos.

## P0 · Parada, movimiento y agua

### 01. La calibración impide detener las puertas y la válvula

**Líneas 874–875, 949–975, 1016–1039, 1071–1083 y 1477–1515.** `handleManual()` devuelve HTTP 409 antes de leer la acción si `calibrando` está activo. También se ignoran los dos pulsadores. La calibración puede iniciarse mientras la válvula se mueve. El usuario pierde incluso la posibilidad de ordenar su cierre desde la web.

En `parada`, «Parar puertas» devolvió 409 mientras la salida de apertura permanecía a 200 sobre 255. «Parar válvula» también devolvió 409. Además, durante los dos `delay(1000)` entre fases el bucle deja de atender órdenes.

**Corrección y aceptación.** Procesar la parada con prioridad sobre cualquier modo. Cancelar secuencias, temporizadores y reintentos del elemento afectado, desactivar sus salidas y exigir rearme explícito antes de reanudar el movimiento. Mantener el control de riego independiente de la calibración. Distinguir «detener motor de válvula» de «cortar agua». Probar la parada en cada fase, incluida la espera, y comprobar que el siguiente ciclo no vuelve a energizar el motor.

Si hay acceso de personas a las puertas, evaluar atrapamientos, limitación de fuerza, liberación y parada física independiente del ESP32 y de la red. El sketch no permite verificar esas protecciones. Véase la [guía técnica de HSE sobre puertas motorizadas](https://www.hse.gov.uk/work-equipment-machinery/powered-gates/safety.htm).

### 02. La detección de atasco puede quedar inactiva y los reintentos pueden repetirse

**Líneas 638–732, 759–796, 949–960, 1369–1386 y 1496–1507.** Hay tres fallos que se refuerzan mutuamente.

- La sobrecorriente se ignora durante `rampaMs + 500` ms. Con los valores iniciales se necesitan como mínimo 400 + 500 + 500 = **1400 ms** para reaccionar a una sobrecorriente sostenida desde el arranque. La web acepta una rampa de 5000 ms y un recorrido total de 1000 ms. En `rampa`, con 8 A simulados, venció el recorrido sin iniciar la detección de atasco.
- Al detectar un atasco se ordena un recorrido en sentido contrario. Un final en esa dirección repone **todos** los reintentos, aunque no se haya alcanzado el objetivo original. En `reintentos`, con límite 2 y franja activa, el sistema solicitó una cuarta apertura tras tres atascos seguidos de cierres correctos.
- La calibración pone el contador a cero, pero el primer final válido vuelve a cargarlo en la línea 711. También el cierre web desde error repone los intentos, a diferencia de la recuperación por pulsador. Una recuperación puede acabar ordenando una apertura inesperada.

**Corrección y aceptación.** Separar la protección rápida de sobrecorriente de la detección de final de carrera. Validar los límites con mediciones del conjunto real. Contar fallos por objetivo original y mantener el bloqueo al agotarlos, incluso si un retroceso culmina. Definir si procede un retroceso limitado según el riesgo mecánico. Probar con una obstrucción simulada persistente y una franja activa durante varios ciclos. Verificar que la demanda automática no rearma el sistema.

### 03. El cierre de referencia puede fallar, interrumpirse o confirmar una posición falsa

**Líneas 588–603, 663–671, 699–732, 759–825 y 1592–1612.** El arranque solicita cerrar sin conocer la posición. En cuanto empieza el movimiento, el estado deja de ser `PT_ERROR` y la lógica normal puede intervenir. Se usa una única medida de consumo para dos actuadores en paralelo.

| Caso ejecutado | Resultado en v2.14 | Consecuencia posible |
|---|---|---|
| `sin_corriente` | Al arrancar con consumo cero durante 9 s entra en `PT_ERROR`. | Si ambos finales internos ya estaban abiertos por estar las puertas cerradas, una recuperación idéntica puede fallar siempre. También puede ocurrir si la carrera termina durante la rampa y su espera. |
| `interrupcion` | Con consumo de marcha y franja activa, a los 5 s se ordena abrir sin haber confirmado el cierre inicial. | Se pierde el propósito de recuperar la referencia al arrancar. |
| `caida` | Tras detectar marcha, 300 ms de lectura baja bastan para declarar `PT_CERRADAS`. | Un fallo de medida sobrevenido o el fin de un único actuador con el otro desconectado pueden producir la misma señal. |

**Corrección y aceptación.** Introducir un estado de búsqueda de referencia que bloquee órdenes incompatibles, mantenga la parada disponible y termine en posición verificada o fallo explícito. Para confirmar ambas hojas, obtener información independiente de cada una, por ejemplo mediante finales de carrera accesibles al controlador. Mientras solo exista la corriente total, indicar «posición estimada» y tratar la ambigüedad como fallo. **Aceptar cero amperios como prueba de cierre al arrancar ocultaría una desconexión.** Ensayar inicio ya cerrado, recorrido parcial, un actuador ausente y pérdida de señal durante la marcha.

### 04. El programa puede dejar paso de agua sin una orden de cierre efectiva

**Líneas 371–373, 440–444, 489–568 y 1482–1486.** `duracionValvula` limita el tiempo de alimentación del motor. El programa carece de un límite independiente para el tiempo de paso de agua.

- En `sin_hora`, tras abrir manualmente sin RTC utilizable y dejar vencer los 120 s de intervención manual, la válvula seguía marcada como abierta. `checkRiego()` retorna antes de decidir el cierre. La misma omisión afecta a una apertura previa si después deja de haber hora utilizable.
- En `reinicio_valvula`, al interrumpir una apertura antes de guardar su resultado, `estV` se recuperó como cerrada. La orden manual de cierre devolvió el control sin activar el MOSFET porque `solicitarCerrarValvula()` cree que ya está cerrada. Si la válvula conserva una posición intermedia, puede seguir circulando agua.
- Tras «Parar válvula», la posición indefinida se trata como no abierta. Dentro de la franja, incluso con suelo muy húmedo, la rama de cierre por humedad exige que `abierta` sea cierta.

**Corrección y aceptación.** Al iniciar un movimiento registrar primero «posición desconocida» y tratar el estado guardado como último dato conocido. Permitir recuperar el cierre desde esa condición si el actuador lo admite. Limitar la apertura manual y automática con tiempo transcurrido independiente del RTC y definir la actuación tras reinicio. Si hace falta garantizar el corte, verificar posición o caudal y disponer de un mecanismo de corte compatible con la válvula. Simular pérdida de reloj y cortes de alimentación en cada fase. Exigir cierre verificado o alarma de cierre sin confirmar, sin reapertura automática mientras dure el fallo.

## P1 · Automatismos, tiempos y acceso

### 05. El riego puede abrir antes de medir el suelo

**Líneas 217–218, 308–315, 449–457, 548–568, 1391–1400 y 1631–1675.** `humedadActual` se inicia a 0 y carece de indicador de validez. En `sin_muestra`, con chequeo cada 1 s y lectura cada 2 s, el programa activó la apertura a los 1,5 s aunque la entrada simulada correspondía a suelo mojado. Los intervalos de fábrica evitan ese orden en condiciones normales. Una entrada fija en 4095 también se interpreta como suelo seco con la calibración inicial, aunque la causa sea un fallo eléctrico.

En `histéresis`, con umbral 95 e histéresis 5, el cierre requiere más del 100 % de humedad. El valor se recorta al 100 %. Esto impide cerrar por humedad dentro de la franja, aunque aún puede cerrar al salir de ella.

**Corrección y aceptación.** Antes de abrir, exigir una muestra válida y reciente, con diagnóstico de saturación ajustado a la sonda. Definir el comportamiento ante una lectura caducada durante el riego. Rechazar calibraciones con extremos iguales o demasiado cercanos y combinaciones con umbrales inalcanzables. Probar todos los límites, incluido el 100 %, e invertir el orden de los intervalos.

### 06. Un segundo arranque puede rehabilitar una hora que nadie ha ajustado

**Líneas 289–293, 1051–1069, 1434–1447 y 1575–1587.** Tras detectar pérdida de hora, el programa graba la de compilación y marca `rtcHoraFiable=false` en RAM. En [RTClib 2.1.4, implementación del DS3231](https://github.com/adafruit/RTClib/blob/2.1.4/src/RTC_DS3231.cpp#L33-L69), `adjust()` borra el indicador de parada del oscilador que consulta `lostPower()`. Si esa escritura funciona y solo se reinicia el ESP32, el segundo arranque puede tomar la hora provisional como válida. El caso `rtc` reproduce la decisión con ese comportamiento modelado. Una fecha de 2024 o posterior supera además el filtro del año.

Hay dos riesgos adicionales. El ajuste web declara éxito sin verificar la lectura posterior. Y `sprintf` escribe en nueve bytes con campos de anchura mínima dos. Un campo anómalo de tres dígitos excedería el búfer. Esto último es condicional a recibir datos inválidos. En la versión consultada, `now()` no comprueba el resultado de la transferencia antes de interpretar el búfer.

**Corrección y aceptación.** Evitar grabar una hora provisional o persistir la necesidad de ajuste hasta verificar la escritura y la lectura. Validar la fecha completa, el rango de cada campo y la progresión del reloj. Usar `snprintf` con el tamaño real y controlar su resultado. Ensayar dos reinicios consecutivos sin ajuste, fecha inválida y fallo de comunicación. Ninguno debe habilitar horarios ni impedir el cierre protector del riego.

### 07. El viento puede provocar una inversión con menos pausa de la prevista

**Líneas 188–189, 588–603, 683–689, 749–756, 963–992 y 1623–1626.** La pausa prevista al invertir son 300 ms. Si aparece viento durante una apertura de calibración, `calibTerminar(false, ...)` detiene el motor y cambia el estado a error. La orden inmediata de cierre ya no reconoce que estaba abriendo. En `viento_calibrando` se programaron **50 ms** y la salida contraria ya estaba activa 60 ms después, con los pasos del reloj simulado. Los tiempos eléctricos admisibles del montaje requieren medición.

**Corrección y aceptación.** Conservar el último sentido energizado y el instante real de desconexión fuera del estado funcional. Hacer que cualquier orden, incluida otra recibida durante una pausa, respete el intervalo restante. Comprobar las salidas en cambios de sentido por viento, calibración, parada, atasco y mandos consecutivos.

### 08. La protección por viento puede reaccionar tarde o partir de un dato inexistente

**Líneas 235–243, 459–474, 744–756, 1232–1243 y 1631–1644.** En `filtro`, el valor 100 anunciado como «muy lento» siguió inmediatamente el salto de 0 a 17,5 m/s. La fórmula da peso 1 a la última lectura con 100 y peso 0,01 con 1. El caso especial 0 también responde de inmediato a la última muestra disponible.

Con viento filtrado inicial cero, muestras constantes de 20 m/s y ajuste 30, el filtro entrega 6, 10,2, 13,14 y 15,198 m/s. Para el umbral inicial de 15 necesita cuatro ventanas completas, unos 8 s a 2 s por lectura o 120 s a 30 s. Es un ejemplo calculado para ese escalón. Una ráfaga corta puede quedar por debajo del umbral. Antes de la primera medición `vientoAlto` es falso y el programa permite aperturas. La ausencia de pulsos con los ajustes iniciales tampoco distingue calma de cable cortado.

**Corrección y aceptación.** Separar la señal de protección rápida del filtrado para visualización y reapertura. Fijar y medir un plazo máximo de respuesta independiente de la frecuencia de lectura del suelo. Bloquear aperturas sin dato inicial válido. Si el montaje exige detectar la desconexión del anemómetro, incorporar diagnóstico independiente. Probar escalones, ráfagas, pérdida de pulsos y todos los extremos del ajuste.

### 09. La web y la configuración comparten el tiempo y los parámetros del control

**Líneas 392–438, 513–545, 638–666, 1021–1038, 1355–1406, 1531–1542 y 1618–1669.** `server.handleClient()` precede a la supervisión de motores. Una petición lenta, escrituras persistentes o las esperas de calibración pueden retrasar la comprobación de plazos. El watchdog configurado a 5 s no garantiza el cumplimiento de los plazos de milisegundos. La latencia máxima real queda por medir.

Además, la web modifica directamente las variables de una maniobra en curso. En `config_activa`, cambiar la duración de válvula de 20 a 1 s hizo que el programa declarara la apertura terminada tras solo 4,41 s. El mismo patrón afecta a los tiempos, rampa y umbrales de puertas.

**Corrección y aceptación.** Sustituir las esperas por estados temporizados, aplicar al inicio de cada maniobra una copia validada de los parámetros y aplazar sus cambios hasta reposo. Mantener la parada prioritaria. Medir el máximo intervalo entre comprobaciones con tráfico web, guardados y fallos de sensores. Si no se garantiza el plazo necesario, aislar el control periódico de la atención web y añadir un corte independiente.

### 10. Cualquier cliente con acceso al servidor puede ordenar maniobras

**Líneas 28–30, 99–101, 1051–1083, 1355–1406, 1477–1521 y 1597–1607.** El punto de acceso usa una clave fija en el sketch. El servidor HTTP no autentica al operador ni autoriza individualmente cambios de configuración, hora, movimientos o calibración. El alcance demostrado se limita a clientes que alcancen el servidor. No se verificó exposición a Internet.

**Corrección y aceptación.** Sustituir la clave compartida de fábrica por una por instalación y mantenerla fuera del repositorio. Proteger el canal y exigir autorización en el servidor. Verificar el origen y emplear protección contra solicitudes entre sitios si se usan sesiones del navegador. Cambiar a POST por sí solo resulta insuficiente, como explica la [guía de prevención de CSRF de OWASP](https://cheatsheetseries.owasp.org/cheatsheets/Cross-Site_Request_Forgery_Prevention_Cheat_Sheet.html). Comprobar en pruebas locales que una solicitud sin autorización no afecta a las salidas ni a la configuración. Mantener disponible la parada física.

## P2 · Diagnóstico y mantenimiento

### 11. La reapertura tras viento puede conservar una demanda antigua

**Líneas 6–13, 778–819, 840–871 y 1487–1515.** Al cesar el viento, si ya hace frío, `cerradaPorViento` puede seguir activa. En `reapertura`, con umbral de 28 °C e histéresis de 2 °C, la temperatura filtrada bajó a 20 °C y después subió a 27 °C. El programa ordenó abrir pese a haber perdido la condición de «sigue caliente». Tampoco se borra siempre al recibir la orden manual, depende de que `checkPuertas()` llegue a la rama del modo manual.

**Corrección y aceptación.** Aclarar si se desea conservar esa memoria tras enfriar. Para cumplir la descripción de v2.14, borrarla cuando la temperatura válida alcance o baje del límite inferior y al aceptar una orden manual. Probar dos secuencias tras viento. Si se mantiene a 27 °C debe poder reabrir, si pasa por 20 °C debe esperar a 28 °C.

### 12. Los ajustes persistidos pueden cambiar al reiniciar

**Líneas 308–438, 1382–1406 y 1556–1559.** Cada arranque interpreta 20 + 5 s como valores antiguos y los convierte en 6 + 3 s, incluso si se eligieron expresamente en la versión actual. La carga aplica menos validaciones que la web y se ignoran los resultados de persistencia. El formulario puede aparentar éxito con un guardado incompleto. Tampoco se comprueba la inicialización de PWM. En [Arduino-ESP32 3.3.0](https://github.com/espressif/arduino-esp32/blob/3.3.0/cores/esp32/esp32-hal-ledc.h#L82-L102), tanto `ledcAttach` como `ledcWrite` devuelven un resultado comprobable.

**Corrección y aceptación.** Versionar la configuración, migrar por versión, validar una copia completa al recibirla y al cargarla, y mantener la última configuración válida ante fallos. Rechazar números inválidos, no finitos y combinaciones incompatibles. Inhibir el movimiento si el PWM no se inicializa correctamente. Verificar dos reinicios tras guardar 20 + 5 s y simular fallo de escritura.

### 13. El panel puede mostrar datos antiguos y confundir la causa de la parada

**Líneas 1273–1295, 1422–1431, 1455–1474, 1509–1515 y 1646–1669.** Si falla la actualización, `.catch(e=>{})` deja la última pantalla intacta. El panel muestra viento y temperatura sin filtrar aunque las decisiones usen valores filtrados. La humedad ambiental conserva el último dato válido. Una parada manual y un tiempo excedido aparecen como «ERROR (atasco)».

**Corrección y aceptación.** Mostrar la antigüedad de cada dato, la pérdida de conexión, la magnitud usada para decidir y la causa concreta de parada. Conservar hora, sentido y causa de la última transición. Al desconectar la telemetría, el panel debe advertir de datos caducados. Al detener manualmente, debe informar de la parada y de si queda pendiente recuperar la posición.

## Orden de trabajo propuesto

1. **Definir qué significa estar a salvo.** Identificar el tipo de válvula, si conserva la posición sin alimentación, la disponibilidad de señales de posición por hoja, las protecciones físicas y el plazo máximo admisible para cada parada. Estos datos condicionan las soluciones 01–04.
2. **Centralizar las órdenes y la recuperación.** Hacer que un único componente por actuador decida si puede energizar las salidas. Separar posición, movimiento, causa de fallo y autorización para reanudar. Probar primero parada, arranque, inversión, agotamiento de intentos y corte de agua.
3. **Separar adquisición, decisiones y web.** Marcar cada lectura con validez y antigüedad. Mantener temporizadores de seguridad independientes de la hora civil. Validar la configuración de forma conjunta y proteger el acceso antes de habilitar los mandos remotos.
4. **Validar en banco.** Empezar con salidas simuladas y después medir sobre el montaje protegido. Registrar tiempos entre órdenes y desactivación, pausa real al invertir, consumo de cada actuador y del conjunto, posición final y caudal tras cierre. Evitar ensayos de atrapamiento con personas. Conservar las trazas y los límites aceptados junto a la versión probada.

## Cómo repetir la simulación

Desde la raíz de la rama que contiene el informe, con Python 3 y GNU g++ compatible con C++17, indicar la ruta de la copia revisada.

```bash
python3 docs/invernadero/reproducir_invernadero.py /ruta/a/HDP/invernadero/invernadero.ino
```

El programa verifica el SHA-256, sustituye las cabeceras de hardware por implementaciones de prueba y compila en un directorio temporal. Cada caso se ejecuta en un proceso independiente. No usa red ni placa. El tiempo avanza de forma explícita, sin coste de E/S, y los escenarios de reinicio repiten la carga o el arranque en el modelo. No se simulan las características eléctricas, las interrupciones reales, el desbordamiento de contadores de 32 bits ni la pila HTTP.

**Interpretación.** Las 16 comprobaciones reprodujeron el comportamiento documentado. Quince describen los casos anteriores y `control` comprueba tres comportamientos correctos que interesa conservar en `enFranja()` (líneas 295–303) — cruce de medianoche, final excluido e inicio igual a fin como horario desactivado. Los casos de fallo afirman el comportamiento observado en esta versión. Al corregir el firmware, sustituir esas expectativas por los criterios de aceptación antes de usarlos como pruebas de regresión.

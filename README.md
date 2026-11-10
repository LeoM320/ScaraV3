# Firmware Robot SCARA v3 — STM32F411 Black Pill (bare-metal)

Proyecto Final Integrador — Sistemas Embebidos — Ing. Mecatrónica UNER.
Integrantes: Aquino Diego · Leandro Meolans.

Firmware bare-metal (CMSIS + registros, sin HAL ni RTOS). Todo el código propio vive en `Src/main.c`, con
comentarios Doxygen. Se arma de a poco: cada periférico se agrega y se valida en la placa antes de seguir.

## Estado

| Paso | Contenido | Estado |
|---|---|---|
| 0 | Reloj a 100 MHz (máximo del F411): HSE 25 MHz → PLL, APB1 50 MHz, APB2 100 MHz | compila; falta probar en la placa |
| 1 | Consola microrl por USART1 a 115200 8N1 con el ESP32-S3: comandos `help` y `led` | compila; falta probar con el ESP32-S3 |
| 2 | PWM de 50 Hz para los tres servos (TIM3, TIM4), apagados al arrancar; comando `servo` | compila; falta probar con los servos |
| 3 | I2C1 e I2C2 a 100 kHz con los encoders AS5600; comando `pote` | compila; falta probar con los sensores |
| 4 | Finales de carrera NC en PB12 (hombro) y PB13 (codo) con pull-up e interrupción EXTI; al pulsarse ponen el cero del encoder; comando `fin` | compila; falta probar |
| 5 | Ángulos positivos desde el final de carrera; lazo angular por eje con rampa; comando `lazo` | probado en el brazo |
| 6 | Homing automático (`homing`) y movimiento conjunto de los dos ejes (`mover`) | probado en el brazo |
| 7 | Relación absoluta servo–eje medida, ceros guardados en el código, encendido de los servos sin saltos; p y k ajustados | probado en el brazo |

## Consola (microrl)

Misma librería microrl que el firmware ScadaRobot del ESP32-S3. Cada línea terminada en Enter (`\r`)
se ejecuta como comando; la placa hace eco de lo que recibe y muestra el prompt `STM32> `.

| Comando | Respuesta |
|---|---|
| `help` | lista de comandos |
| `led on` / `led off` | prende o apaga el LED de PC13 y responde `led=on` / `led=off` |
| `led` | estado del LED: `led=on` / `led=off` |
| `servo` | una línea por servo: `hombro=90 (pulso 500-2500 us)` o `hombro=off (...)` |
| `servo <nombre> <0..180>` | activa el PWM y lleva el servo a ese ángulo: `hombro=90 (1500 us)` |
| `servo <nombre> off` | apaga el PWM (el servo queda suelto): `hombro=off` |
| `servo hz <50..330>` | frecuencia del PWM de los tres servos (de fábrica 50 Hz); el ancho del pulso no cambia |
| `servo <nombre> pulso <min> <max>` | pulso en µs para 0° y 180° (400 a 2600): `hombro: pulso 500-2500 us` |
| `pote` | una línea por encoder: `hombro: raw=1234 angulo=-12.3 iman=OK` |
| `pote live` | cada 100 ms una línea con los dos ángulos (`hombro=-12.3 OK   codo=45.2 OK`); cualquier tecla corta |
| `pote cero <hombro\|codo>` | la posición actual de ese encoder pasa a ser 0°: `hombro: cero en raw=1234` |
| `i2c` | diagnóstico por bus: `I2C2: SCL=1 SDA=1 BUSY=0 responde: 0x36` |
| `fin` | estado de los finales de carrera: `hombro=libre codo=pulsado` |
| `lazo` | estado de los lazos: `hombro: on objetivo=45.0 ref=30.1 medido=29.8 servo=97.3 vel=10` |
| `lazo <hombro\|codo> <3..max>` | lleva la articulación a ese ángulo en rampa, con el encoder (0 es el final; máximo: hombro 145, codo 170). Si el servo está apagado, lo enciende donde está el brazo |
| `lazo <hombro\|codo> off` | apaga el lazo; el servo queda quieto donde está |
| `lazo <hombro\|codo> vel <1..60>` | velocidad máxima en grados/s (de fábrica 10) |
| `lazo <hombro\|codo> acel <1..200>` | aceleración y frenado de la rampa en grados/s² (de fábrica 20) |
| `lazo <hombro\|codo> k <0..20>` | corrección lenta, % del error por ciclo (de fábrica 10) |
| `lazo <hombro\|codo> p <0..30>` | proporcional en décimas de grado por grado de error (de fábrica 10) |
| `lazo <hombro\|codo> juego <0..50>` | juego a compensar en décimas de grado de servo (hombro 10 = 1°, codo 12 = 1,2°) |
| `lazo <hombro\|codo> dither <0..20>` | vibración contra el rozamiento, en décimas (de fábrica 0) |
| `lazo log on\|off` | cada 20 ms, por cada lazo activo: `L,eje,ms,objetivo,ref,medido,servo,comp,integ` (centésimas de grado; eje 0 = hombro, 1 = codo) |
| `mover <hombro> <codo>` | los dos ejes a la vez (3..145 y 3..170), llegando juntos: `mover: hombro 5.9 -> 60, codo 4.9 -> 30, llegan en 5.9 s` |
| `homing` / `homing <hombro\|codo>` | busca el final, pone el cero y deja el eje en 5° con el lazo activo (no hace falta al arrancar: los ceros están guardados) |
| `homing off` | corta el homing; los servos quedan donde están |

Los errores se responden con una línea que empieza con `ERROR:`.

### Servos

| Nombre | Pin | Canal |
|---|---|---|
| `hombro` | PA6 | TIM3_CH1 |
| `codo` | PA7 | TIM3_CH2 |
| `gripper` | PB6 | TIM4_CH1 |

- PWM de 50 Hz (período de 20 ms) con resolución de 1 µs.
- Al arrancar los tres PWM están apagados: cada servo empieza a recibir pulsos cuando se le da un ángulo.
- El ángulo de hombro y codo crece al **alejarse de su final de carrera**, igual que el encoder (el final del
  hombro está del lado horario; el del codo, del lado antihorario). De fábrica el codo está invertido
  (0° = `max`, 180° = `min`); hombro y gripper van directos.
- `servo <nombre> invertir` da vuelta el sentido sin recompilar (con el servo apagado); `servo` muestra
  `directo` o `invertido`. Se pierde al reiniciar: cuando quede bien, se fija en el código.
- Pulso = `min + (max − min) × ángulo / 180` (si está invertido, con `180 − ángulo`). De fábrica: hombro 400–2500 µs, codo 500–2560 µs y gripper
  500–2500 µs. Los pulsos de hombro y codo están ampliados para que el homing llegue al final con margen (con
  440 µs el hombro llegaba a servo 0 sin tocarlo; con 2500 µs el codo necesitaba servo −1,4). Lo que se cambie
  con `servo <nombre> pulso` se pierde al reiniciar, y cambia la relación servo–eje medida.

### Encoders AS5600

| Nombre | Bus | Pines |
|---|---|---|
| `hombro` | I2C1 | PB8 SCL, PB9 SDA |
| `codo` | I2C2 | PB10 SCL, PB3 SDA |

- I2C a 100 kHz, dirección `0x36`. Se leen de una vez STATUS (`0x0B`) y RAW ANGLE (`0x0C`–`0x0D`).
- `raw` va de 0 a 4095 (una vuelta) y es la lectura absoluta del sensor.
- `angulo` es relativo al cero de cada encoder, de −180,0° a +179,9°, con una décima. Los ceros están
  guardados en el código (`pote_cero`: hombro 1900, codo 2144, medidos con homing). `homing` o
  `pote cero <nombre>` los cambian hasta el próximo reinicio.
- `iman`: `OK`, `DEBIL` (imán lejos), `FUERTE` (imán muy cerca) o `NO` (no detecta imán). La distancia
  recomendada entre imán y sensor es de 0,5 a 3 mm.
- Si un sensor no contesta, su línea dice `ERROR: no responde` y la consola sigue funcionando.
- `ERROR` es siempre un problema de comunicación (cables, alimentación), no del imán: con el imán mal
  puesto la lectura llega igual y lo indica `iman=`.
- Si un falso contacto deja el bus trabado (el sensor sosteniendo SDA en bajo, error de bus o arbitraje
  perdido), la próxima lectura lo recupera sola: da hasta 9 pulsos de reloj por GPIO, genera un STOP y
  reinicia el I2C. Si después de reconectar sigue en `ERROR`, el problema es físico.

### Finales de carrera

| Nombre | Pin |
|---|---|
| `hombro` | PB12 |
| `codo` | PB13 |

- Interruptor normal cerrado entre el pin y GND, con el pull-up interno activado.
- Libre: el contacto cierra a GND y el pin lee 0. Pulsado (o cable cortado): el contacto abre y el pull-up
  lleva el pin a 1. Un cable cortado se ve como pulsado, que es lo seguro.
- Por interrupción: EXTI12 (PB12) y EXTI13 (PB13) en los dos flancos. La interrupción solo anota el flanco
  y el instante; el loop espera 20 ms sin flancos (antirrebote), lee el pin y actúa.
- La lectura del AS5600 se hace en el loop, nunca en la interrupción: así el I2C se usa desde un solo lugar
  y una lectura no puede cortar a otra a la mitad.
- Durante el homing, al pulsarse, la posición actual del encoder pasa a ser el cero y la consola avisa
  `fin hombro: cero en raw=1234`. Fuera del homing solo avisa `fin hombro: pulsado`: los ceros están
  guardados y un falso contacto los corría (pasó dos veces, con el hombro a 138° y a 152°).
- **Parada de emergencia:** si un final que estaba libre aparece pulsado 3 ms seguidos con algún PWM andando, el
  SysTick corta en el acto los PWM de los tres servos; después el loop apaga los lazos y avisa
  `PARADA DE EMERGENCIA: final del hombro; PWM apagados`. `lazo`, `mover` u `homing` vuelven a encender los
  servos donde quedó el brazo. Los rebotes al soltar el final no la disparan, y con los PWM apagados pulsar un
  final a mano solo avisa. Un cable cortado también la dispara. Los 3 ms filtran pulsos de ruido: a 15°/s la corriente del servo
  generó un pulso en el final del hombro que paraba todo sin que el final se tocara.

### Convención de ángulos

Eslabones de 20 cm. Hombro y codo valen 0 en su final de carrera y crecen positivos al alejarse:

| Eje | Sale del final girando | Lectura del AS5600 | Servo (crece en sentido) |
|---|---|---|---|
| hombro | antihorario | ya positiva (signo +1) | alejándose del final (pulso directo) |
| codo | horario | invertida en el código (signo −1) | alejándose del final (invertido en el código) |

**Montaje:** los servos quedan fijos a los ejes. Si se desarma uno, hay que volver a medir su relación y su
cero (ver *Relación absoluta*).

### Relación absoluta

Con los servos fijos a los ejes y los encoders absolutos, el servo que corresponde a cada ángulo es siempre el
mismo. Se midió con un barrido sin corrección (`k 0`, `p 0`, `juego 0`, 10°/s, de 10° a 140–150° y vuelta),
ajustando `servo = g × ángulo + b ± juego` por cuadrados mínimos:

| Eje | g | b | Juego del barrido | Residuo rms | Servo en el final (bajando / subiendo) | Servo para 180° | Cero (raw) |
|---|---|---|---|---|---|---|---|
| hombro | 0,9396 | 5,06° | 3,40° | 0,99° | 1,7 / 8,5 | 177,6 | 1900 |
| codo | 0,9483 | 7,44° | 2,79° | 0,71° | 4,6 / 10,2 | 180,9 | 2144 |

- Al arrancar no hace falta homing: los ceros están en el código y el ángulo sale del encoder.
- Si el servo está apagado, `lazo`, `mover` y `homing` lo encienden en `b + g × ángulo` (en el medio del
  juego): el servo recorre como mucho el juego sin arrastrar el eje. Probado: hombro en 9,0° → servo 13,5;
  codo en 125° → servo 125,9; ninguno de los dos se movió.
- Al arrancar el lazo, la compensación de juego y la corrección lenta se calculan desde el servo actual
  (cuánto se aparta del modelo), así el primer comando es el mismo servo. Reemplaza al "retomar" anterior.
- Máximos: hombro 145° (a ~152° el brazo pisa su final de carrera; revisar el cable), codo 170° (servo
  ~171°, con lugar para la corrección antes de 180).
- Si se cambia el pulso de un servo o se desarma un eje, hay que repetir el barrido y el homing y copiar
  `b`, `g` y `pote_cero` en el código.

### Lazo angular

- El lazo arranca desde donde está el brazo, sin saltos, y enciende el servo si hace falta (ver *Relación
  absoluta*).
- Cada 20 ms: la referencia `ref` va hacia el objetivo con perfil trapezoidal: acelera a `acel` grados/s² hasta
  `vel` grados/s y frena a `acel` para llegar justo (de fábrica 20°/s² y 10°/s: medio segundo para arrancar y
  2,5° de frenado). Así el brazo pesado no arranca ni frena de golpe. El servo se manda a `b + g × (ref + integ + prop + dither) + comp`:
  - `b + g × ángulo`: relación absoluta servo–eje (ver arriba).
  - `comp`: compensación del juego, en grados de servo, `+juego` al subir y `−juego` al bajar. Al cambiar de sentido avanza lo mismo
    que la referencia en cada ciclo, así la toma del juego también acelera y frena con la rampa.
  - `integ`: corrección lenta, `k` % del error por ciclo, con zona muerta de 0,3° y limitada a ±3°.
  - `prop`: `p`/10 × error, limitado a ±3°: si el brazo se queda atrás, el servo se adelanta y empuja más fuerte.
  - `dither`: vibración opcional en ciclos alternados contra el rozamiento estático.
- Medido en el hombro (prueba 30° → 60° → 30° a 5°/s, versión anterior): el brazo se movía a saltos (55 % de los
  ciclos quieto, atascos de hasta 0,8 s), el servo iba ~2° por delante al subir y ~2° por detrás al bajar
  (juego), y la corrección del 10 % se acumulaba durante los atascos y lo soltaba de golpe (sobrepaso de 1,7°;
  a 15°/s disparó la alarma por un salto de 1,1° en 20 ms). Por eso la versión actual sigue la rampa directo,
  compensa el juego y corrige lento y limitado.
- Pruebas por software en el hombro (30° → 60° → 30° a 5°/s, juego 3°): con PWM a 100 o 200 Hz el brazo siguió
  quieto ~41 % de la rampa, igual que a 50 Hz; con dither de 1°, 39 %. Con `p` 10 el error rms bajó de 1,03° a
  0,78° (con `p` 20 no mejoró). Con `p` 10: 42 % quieto a 5°/s, 31 % a 10°/s y 26 % a 15°/s. Los tirones que
  quedan (0,3–0,6° de golpe) los hace el servo contra el rozamiento del brazo, adentro de su propio control.
- Rampa con aceleración (hombro, 15°/s, 20°/s²): el pico de velocidad al arrancar bajó de 47 a 17°/s y el mayor
  salto de 1,0° a 0,5°. Con 10°/s², a 10°/s, el arranque se trabó 0,6 s (va tan lento que el rozamiento lo
  frena): 20°/s² anda mejor.
- Con la toma del juego al ritmo de la rampa (15°/s, 20°/s²), el arranque con cambio de sentido bajó de 35 a
  13°/s, las llegadas quedaron en 15–19°/s y el mayor salto en 20 ms en 0,5°.
- Codo (30° → 60° → 30°): sin compensar, servo − encoder da +5,3° subiendo y −0,1° bajando, o sea 5,4° de
  histéresis: juego 2,7°. Sin juego, k ni p el error rms fue 2,82° y se quedó 2° corto; con juego 2,7°, k 2 y
  p 10 a 10°/s bajó a 0,83°, sobrepaso ≤ 1,1° y mayor salto 0,8°. A 15°/s quedó parecido (rms 0,95°,
  atasco más largo 680 ms contra 480 ms), así que queda 10°/s de fábrica.
- Sin alarma en el lazo: la vigila el operador con la fuente. Si el encoder no contesta en un ciclo, el servo se
  queda donde está hasta la lectura siguiente. La parada por final de carrera sigue activa.
- En cada cambio de sentido la corrección lenta (`integ`) vuelve a 0.
- Ajuste con la relación absoluta (los dos ejes a la vez, `mover` 30 ↔ 60 dos veces a 10°/s). Sin
  corrección, con el juego del barrido, los dos se pasan al llegar (hombro 63,1 en vez de 60 y 28,3 en vez de
  30): ese juego incluye el atraso del brazo en movimiento. Con menos juego mejora:

  | Juego (hombro / codo) | p, k | Hombro: rms / sobrepaso / error final | Codo: rms / sobrepaso / error final |
  |---|---|---|---|
  | 3,4 / 2,8 | 0, 0 | 2,22° / 3,3° / 3,2° | 1,33° / 2,5° / 2,5° |
  | 3,4 / 2,8 | 10, 2 / 10, 5 (anterior) | 1,29° / 2,4° / 1,7° | 0,80° / 0,9° / 0,9° |
  | 1,0 / 1,2 | 0, 0 | 1,60° / 1,1° / 1,1° | 1,23° / 0,3° / 0,3° |
  | 1,0 / 1,2 | 5, 5 | 0,76° / 2,0° / 0,7° | 0,58° / 1,3° / 0,7° |
  | **1,0 / 1,2** | **10, 10 (de fábrica)** | **0,79–0,83° / 0,8–2,1° / 0,3–0,5°** | **0,44–0,49° / 0,6–1,2° / 0,3°** |
  | 1,0 / 1,2 | 10, 15 | 3,01° / 6,6° / 3,8° | 1,63° / 3,1° / 2,5° |
  | 1,0 / 1,2 | 15, 10 | 2,23° / 5,1° / 5,0° | 1,08° / 2,2° / 3,0° |
  | 1,8 / 1,6 | 10, 10 | 2,01° / 5,9° / 4,4° | 0,98° / 1,8° / 1,3° |

  Con más ganancia el brazo oscila. Recorrido largo con el ajuste de fábrica (20/20 → 130/150 → 20/20):
  hombro rms 0,64°, error máx. 2,2°, llegada a 0,7°; codo rms 0,41°, error máx. 1,8°, llegada a 0,4°.
- Barrido de todo el recorrido con 20° de margen (20° → 150° → 20° a 10°/s, de a un eje), sin paradas:

  | Eje | Error rms | Error en franjas de 10° | Llegada a 150 / 20 | Servo − brazo subiendo / bajando |
  |---|---|---|---|---|
  | hombro | 1,20° | prom. −0,9 a +0,7° | 151,7 / 19,2 | +5 a +8,6° / 0 a −4,7° |
  | codo | 0,84° | prom. −1,1 a +1,1° | 150,2 / 18,8 | +5,2 a +6,6° / +2 a −4° |

  El servo queda en ~155° con el brazo en 150°, lejos de su tope de 180°. Lo peor es el arranque al volver
  de 150: el brazo tarda en salir mientras el servo recorre el juego (hasta 6,6° de error en el hombro y 0,6 s
  quieto en el codo). Con la alimentación del hombro sin Dupont los números quedaron parecidos a los de
  antes (codo rms 0,91° contra 0,83°; hombro 29–38 % de ciclos quieto contra 29 %): los tirones son del
  servo y el rozamiento, no de la alimentación.
- Codo después de ajustar la holgura del motor (30° ↔ 60°, 10°/s): la histéresis bajó de 5,4° a 4,4°, juego
  2,2°. Comparado con la misma secuencia:

  | Ajuste | Quieto | rms | Error máx. | Sobrepaso | Error final |
  |---|---|---|---|---|---|
  | juego 2,7, p 10, k 2 (anterior) | 39 % | 0,88° | 2,8° | 1,9° | 1,4° |
  | **juego 2,2, p 10, k 5 (de fábrica)** | 46 % | **0,75°** | **2,3°** | **0,6°** | **0,6°** |
  | juego 2,2, p 20, k 2 | 33 % | 1,57° | 4,4° | 0,5° | 0,5° |
  | juego 2,2, p 15, k 5 | 44 % | 0,90° | 4,2° | 0,3° | 0,3° |
  | juego 2,2, p 10, k 8 | 48 % | 0,76° | 2,2° | 1,4° | 0,9° |
  | 15°/s | 39 % | 1,14° | 7,4° | 0,8° | 0,7° |
  | acel 40°/s² | 38 % | 0,80° | 2,5° | 0,8° | 0,8° |

  PWM a 100, 200 o 300 Hz: igual que a 50 Hz (41–44 % quieto, rms 0,72–0,75°). Alimentación a 6,8 V: el codo
  oscila solo (el control interno del servo rebota hasta 13° con la inercia del brazo); a 5 y 6 V no.
- Comparado con el firmware del ESP32 (MCPWM): el pulso es el mismo (50 Hz, 1 µs, se cambia al empezar el
  período). Aquel andaba en lazo abierto (espejo de potenciómetros o línea recta con cinemática inversa) y el
  servo recibía una rampa limpia. Este lazo corrige con el encoder en cada ciclo: en el 19 % de los ciclos de
  rampa del codo el pulso va al revés de la rampa, porque responde a cada traba del servo.
- Los "saltos" de 5–6° en 20 ms que aparecen a veces en el log son líneas perdidas en el puente TCP (hay
  500–600 ms entre esas dos filas), no movimiento del brazo.

### Homing

- `homing` hace los dos ejes a la vez (o uno con `homing hombro` / `homing codo`) y corre en segundo plano:
  la consola sigue andando y avisa al terminar.
  1. El servo baja hacia el final a 5°/s, sin encoder (todavía no hay cero).
  2. Cuando el final aparece pulsado 3 ms seguidos, el servo se queda quieto; tras el antirrebote se pone el
     cero (`fin hombro: cero en raw=1942`). En ese eje no se dispara la parada de emergencia mientras dura
     el homing.
  3. El lazo lo saca en rampa hasta 5° y avisa `homing hombro: listo, en 5 grados con el lazo activo`.
- Errores: el servo llegó a 0 sin tocar el final, o el final sigue pulsado 1 s después de llegar a 5°.
- Si el servo está apagado, lo enciende según la relación absoluta con el cero que había. Sin cero da error:
  primero `servo <nombre> <angulo>` cerca de donde está el brazo.
- Probado: con 440 µs el hombro llegó a servo 0 sin tocar el final; con 400 µs y el codo a 2560 µs los dos lo
  tocaron. Ceros medidos: hombro 1886–1901, codo 2140–2149 (1 cuenta = 0,09°).

### Movimiento conjunto

- `mover <hombro> <codo>` arranca los dos lazos (si estaban apagados) y les da el objetivo a la vez.
- Para que lleguen juntos, el eje que tardaría menos se escala: multiplicar `vel` y `acel` por s hace recorrer
  s veces la distancia en el mismo tiempo. Con el tiempo T del eje lento se calcula la distancia D que el rápido
  haría con su rampa completa (`v (T − v/a)` si llega a `vel`, `a T²/4` si no) y s = d / D.
- `lazo <nombre> <angulo>` vuelve la escala a 1.
- Probado (5,9/4,9 → 60/30 → 30/90 → 90/60 → 30/30): en los cuatro movimientos las dos rampas terminaron
  con 20–60 ms de diferencia, el brazo quedó a ≤ 1,5° del objetivo y el error máximo en la rampa fue de 2–5°
  (6,8° en el codo al salir del homing a velocidad escalada, por el juego y el rozamiento a baja velocidad).
  Con el arreglo de retomar el lazo, la misma secuencia dio error máximo de 1,7–3,7° y el brazo quedó a
  ≤ 1,3° del objetivo.
- Mientras el lazo maneja un servo, `servo <nombre> <angulo>` da error; `servo <nombre> off` apaga los dos.

Conexión con el ESP32-S3 (lógica de 3,3 V en ambos): TX del ESP → PA10, RX del ESP ← PA9, GND común.

## Pinout

| Función | Pines |
|---|---|
| Consola (USART1) | PA9 TX, PA10 RX |
| Servo hombro MG996R | PA6 (TIM3_CH1) |
| Servo codo MG996R | PA7 (TIM3_CH2) |
| Servo gripper MG90S | PB6 (TIM4_CH1) |
| AS5600 #1 hombro (I2C1) | PB8 SCL, PB9 SDA |
| AS5600 #2 codo (I2C2) | PB10 SCL, PB3 SDA (AF9) |
| L298N motor A | PA0 ENA (TIM2_CH1), PA2 IN1, PA3 IN2 |
| L298N motor B | PA1 ENB (TIM2_CH2), PA4 IN3, PA5 IN4 |
| Encoder óptico motor A | PB4 (EXTI4) |
| Encoder óptico motor B | PB5 (EXTI9_5) |
| Final de carrera hombro / codo (NC a GND) | PB12 / PB13 (pull-up interno) |
| VL53L0X (fuera de alcance por ahora) | PB8/PB9 (compartido con I2C1), PA8 XSHUT |
| LED de estado | PC13 (activo en bajo) |

Alimentación: 3V3 para AS5600, VL53L0X y encoders ópticos; GND común a todo.

## Carpetas

- `Src/` — `main.c` (aplicación), microrl (`microrl.c`, `microrl.h`, `microrl_config.h`, copiada de ScadaRobot) y los stubs de newlib de CubeIDE (`syscalls.c`, `sysmem.c`).
- `Startup/` — startup y tabla de vectores.
- `cmsis/` — headers CMSIS y `system_stm32f4xx.c` del paquete ST (STM32Cube_FW_F4 V1.28.3), sin modificar.

## Compilar

STM32CubeIDE: *File → Open Projects from File System* → esta carpeta → *Build*.

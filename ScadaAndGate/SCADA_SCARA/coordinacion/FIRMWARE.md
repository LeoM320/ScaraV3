# Firmware del brazo (STM32F411) — contexto para los demás chats
Última actualización: 2026-11-10 (5.ª versión: el pinout de la PCB ya está en el código)

Marcas: **CONFIRMADO** (ya anda en la placa, está en el código o lo decidió el usuario), **PROPUESTA** (negociable),
**PREGUNTA**. Proyecto en `D:\Projects\STM32\SCARA_v2`.

## 1. Qué es esta parte y estado actual

Firmware baremetal (CMSIS y registros, sin HAL ni RTOS) del STM32F411CEU6 Black Pill de **nuestro** robot SCARA:
dos juntas con servo (hombro y codo), eje Z y giro de la garra con dos motores DC en diferencial sobre la misma varilla
(L298N, un encoder óptico de un canal por motor), garra con servo MG90S, dos AS5600 en las juntas y dos VL53L0X
en la garra, mirando hacia abajo. Consola de texto por USART1 para operar y depurar.

**CONFIRMADO (DEC-2): cada grupo tiene su propio SCARA con su propio firmware.** Los dos robots solo comparten el
protocolo (el PDF del acuerdo). Este archivo describe nuestro robot; el otro robot no lo programa este chat.

| Parte | Estado |
|---|---|
| Reloj, consola, servos de hombro y codo; `HOME`, `JOINT`, `MOVE X Y` | **CONFIRMADO, anda en la placa** |
| AS5600 (supervisión de las juntas) | tests en PC; en la placa anda **un solo** encoder; hoy los dos están deshabilitados (`ENC*_HABILITADO = 0`) |
| Eje Z y giro, garra, dos VL53L0X, rutinas `PICK`/`PLACE`/`PICKPLACE`, búsqueda de la caja `SCAN` | tests en PC contra hardware simulado; **hardware sin montar** |
| **Pinout de la PCB** (§3.1): IN1/IN2 del L298N en PB1/PB7, un VL53L0X por bus sin XSHUT (reset por software), PA12 en bajo y PA15 sin pull-up desde el arranque | **hecho en el código** (compila sin warnings, tests en PC OK); falta probarlo con la PCB |
| PCF8574 (LEDs, emergencia, finales de carrera de hombro y codo), Modbus RTU, CAN, coordenadas de mundo, rol R1/R2, ciclo automático | **no hecho**; el diseño de cada uno está en este archivo |

Hasta que exista el esclavo Modbus, el gateway va a ver a este robot como offline.

**PROPUESTA — Orden de implementación** (empieza cuando el usuario dé el visto bueno):
1. Pinout de la PCB (§3.1) y README (pines, 3V3 externo, GND único).
2. PCF8574: emergencia, finales de carrera de hombro y codo, LEDs. Va antes que el resto porque es la parada.
3. Esclavo Modbus (§3.2).
4. Calibración de las juntas con los finales de carrera (§3.3).
5. Rol y pose de la base en flash; salida en coordenadas de mundo (§3.3).
6. CAN (§3.4).
7. Ciclo automático de R1; después el de R2.

Mecánica cargada: L1 = L2 = 200 mm. Radio operativo de **285 a 380 mm** mientras el codo no se remonte. Cuando se
remonte, el mínimo baja y se avisa acá. Z de ±100 mm, con +Z hacia arriba; está marcado [CONFIRMAR].

## 2. Decisiones tomadas (CONFIRMADO / PROPUESTA)

- **CONFIRMADO — Lazo de control de 20 ms (50 Hz).** El loop principal no se bloquea fuera del arranque: el I2C
  tiene timeout de 2 ms y la consola descarta texto si su buffer se llena, en vez de esperar.
- **CONFIRMADO — Unidades:** mm y grados en la consola y en toda interfaz hacia afuera.
- **CONFIRMADO — Consola en USART1 (PA9/PA10), 115200 8N1.** Sigue existiendo aparte del Modbus, para depurar.
- **CONFIRMADO (DEC-3) — Tabla CAN: la del PDF del acuerdo** (no la del xlsx).
- **CONFIRMADO (DEC-4) — 3 tipos de pieza ⇒ 3 categorías.** Faltan las medidas, que el usuario va a confirmar (§3.5).
- **CONFIRMADO (DEC-5) — Origen de mundo en la caja de la zona I** (intersección de las dos áreas de trabajo, como
  dice el PDF). Cada robot pasa de sus coordenadas locales a las de mundo con una **transformación homogénea**; la
  pose de la base se obtiene llevando la garra a puntos conocidos (§3.3).
- **CONFIRMADO (usuario) — Mecánica de las juntas:** el hombro tiene el centro en 90° de servo y gira a izquierda y
  derecha; el codo cierra en sentido antihorario. **Cada uno tiene un final de carrera para calibrar**, en P4
  (hombro) y P5 (codo) del PCF8574 (§3.1, §3.3).
- **CONFIRMADO — El firmware adopta el pinout de la PCB** (la tabla de PCB §3.1 es la fuente, lo pidió el usuario).
  Con las respuestas de PCB a P1–P7 ya no queda ninguna duda de pines (§3.1). Se cambian `config.h`, los drivers y el
  README en un mismo cambio.
- **CONFIRMADO (DEC-6) — Emergencia solo por firmware:** pulsador **NA a GND** en P7 del PCF8574, sin corte de
  potencia por hardware. **PROPUESTA — cómo la atiende el firmware:**
  - Lee el PCF8574 en **cada tick de 20 ms**; la interrupción INT (PA11) adelanta la lectura, pero no se depende solo
    de ella.
  - Para con la **primera** lectura de P7 en 0, sin filtro: es el lado seguro.
  - **Si el PCF8574 no responde por I2C, también es emergencia.** El cable cortado del pulsador no se detecta (riesgo
    aceptado en DEC-6), pero así al menos un bus I2C caído no deja al robot sin parada.
  - Al parar: se corta la trayectoria, los servos se quedan en la última posición y los motores DC se apagan.
    `error_state = 1`.
  - Rearme: P7 en 1 durante 100 ms seguidos **y** `cmd_emergencia = 0` (o el comando de consola). Después el robot
    sigue detenido hasta un nuevo `cmd_ciclo = 1`.
- **PROPUESTA — Finales de carrera fuera de la calibración:** el de hombro y el de codo actúan fuera del rango de
  trabajo (antes del tope físico). Si alguno lee 1 durante la operación normal, la junta para con
  `error_state = 3`. Eso también detecta un cable cortado, porque son NC.
- **CONFIRMADO (usuario) — Rol parametrizado, no fijo:** el mismo firmware sirve como R1 (maestro) o R2 (esclavo). El rol se
  elige por consola y queda guardado en flash, con un valor por defecto en `config.h`. El rol fija a la vez el ID
  Modbus, `robot_role` (40001) y el papel en el CAN. El ciclo de R1 (buscar en A y dejar en I) se programa primero,
  porque la búsqueda `SCAN` ya existe; el de R2 (tomar en I, medir y clasificar en B) va después.
- **PROPUESTA — Esclavo Modbus RTU en USART2:** PA2 TX y PA3 RX, DE/RE en PA12, 115200 8N1, función 0x03 para leer
  y 0x06/0x10 para escribir. El mapa está en §3.2.

## 3. Interfaces con otras partes

### 3.1 Pines y niveles (para PCB) — CONFIRMADO por PCB; en el código desde la 5.ª versión

**La tabla de PCB §3.1 es la fuente para el firmware.** Coinciden con el firmware actual: PA0/PA1 (ENA/ENB del
L298N, TIM2), PA4/PA5 (IN3/IN4), PA6/PA7 (servos de hombro y codo, TIM3), PA9/PA10 (consola), PB3/PB10 (I2C2,
AS5600 del codo), PB4/PB5 (encoders ópticos, un canal por motor), PB6 (servo de la garra, TIM4), PB8/PB9 (I2C1,
AS5600 del hombro) y PC13 (LED).

Lo que cambia en el firmware (la PCB no se toca):

| Pin | Firmware actual | PCB | Cambio en el firmware |
|---|---|---|---|
| PA2 | L298N IN1 | `MB_TX` (USART2_TX, AF7) | IN1 pasa a PB1 |
| PA3 | L298N IN2 | `MB_RX` (USART2_RX, AF7, tras el divisor) | IN2 pasa a PB7; PA3 sin pull-up interno |
| PA8 | XSHUT del VL53L0X A | `CAN_CS` | se quita el XSHUT; CS del MCP2515 en **open-drain** |
| PB7 | XSHUT del VL53L0X B | `L298N_IN2` | se quita el XSHUT |
| PB1 | libre | `L298N_IN1` | nuevo |
| PA11 | libre (USB D−) | `PCF_INT` | nuevo: entrada, la PCB tiene el pull-up |
| PA12 | libre (USB D+) | `RS485_DE` | nuevo: salida, en bajo hasta transmitir |
| PA15 | libre | `CAN_INT` | nuevo; sale de reset como JTDI **con pull-up interno**, que hay que apagar (ver abajo) |
| PB0 | libre | `FC_ROT` | nuevo: referencia del giro |
| PB12 | libre | `FC_Z` | nuevo: referencia del eje Z (hoy el cero se declara a mano con `SETZ0`) |
| PB13–PB15 | libres | SPI2 del MCP2515 (SCK, MISO, MOSI) | nuevo; SCK y MOSI en **open-drain** |
| I2C1 | AS5600 hombro + los dos VL53L0X | AS5600 hombro + PCF8574 (0x20) + ToF 1 (0x29) | el VL53L0X B sale de este bus |
| I2C2 | AS5600 codo | AS5600 codo + ToF 2 (0x29, por `J_EXT`) | el VL53L0X B pasa acá |

Con un VL53L0X en cada bus, los dos quedan en la dirección de fábrica (0x29) y no hace falta XSHUT, que la PCB
tampoco tiene (confirmado por PCB, P1).

**Pines que ven 5 V** (PA8, PA15, PB13, PB14, PB15): son **FT** (CONFIRMADO: el usuario lo verificó en el datasheet
oficial de ST, igual que PA3). Van **sin pull-up ni pull-down interno**. El datasheet pide eso
para que un pin FT aguante más de VDD + 0,3 V. PA15 sale de reset con el pull-up del JTAG activo, así que el firmware
lo apaga en la inicialización, antes de habilitar el MCP2515. SCK, MOSI y CS solo bajan a 0 (open-drain); los
pull-ups de 1 kΩ a `5V_LOG` los suben. El MCU tiene VDD siempre que hay `5V_LOG` (la Black Pill se alimenta de ahí),
así que no hay 5 V en esos pines con el micro apagado.

**Entradas de contacto y PCF8574:**

| Señal | Dónde | Contacto | Reposo | Actuado | Cable cortado |
|---|---|---|---|---|---|
| `FC_Z` | PB12 | NC a GND, pull-up 10 kΩ y RC en la PCB | 0 | 1 | 1 |
| `FC_ROT` | PB0 | ídem | 0 | 1 | 1 |
| Final de carrera del hombro | PCF8574 P4 | NC a GND, pull-up 10 kΩ (`R25`) | 0 | 1 | 1 |
| Final de carrera del codo | PCF8574 P5 | NC a GND, pull-up 10 kΩ (`R26`) | 0 | 1 | 1 |
| Emergencia | PCF8574 P7 | **NA a GND**, solo la fuente débil del PCF8574 | 1 | 0 | 1 (no se detecta, DEC-6) |
| LEDs testigo | PCF8574 P0–P3 | resistencias de 680 Ω aisladas | **activos en alto** (usuario, PCB 0b); ver el aviso de abajo | | |

P6 queda libre. El PCF8574 es cuasi bidireccional: un pin funciona como entrada solo si se le escribió 1, así que el
firmware escribe siempre 1 en P4–P7 y solo cambia P0–P3. La polaridad de los LEDs queda como constante en
`config.h`, así que cambiarla es cambiar un 0 por un 1.

**AVISO — LEDs activos en alto con el PCF8574 (para el usuario y PCB):** en alto, el pin del PCF8574 no tiene salida
fuerte: solo una fuente débil de unos 100 µA (la misma que usa como entrada). Un LED cableado de Px a GND, con 680 Ω,
recibe esos ~0,1 mA y apenas se ve. En bajo, en cambio, el pin absorbe hasta 25 mA. **PROPUESTA:** cablearlos activos en
bajo, como el diseño original: Px → resistencia (R18–R21) → cátodo del LED, ánodo a 3V3. Son unos 2 mA por LED, y en
la PCB no cambia nada porque las resistencias están aisladas. Si se quieren activos en alto sí o sí, hace falta un
transistor por LED. Pregunta U6.

### 3.2 Modbus RTU (para GATEWAY y SCADA) — PROPUESTA, no implementado

- **Enlace:** USART2 a 115200 8N1. El fin de trama se detecta con la interrupción IDLE de la USART. CRC-16 Modbus
  estándar (polinomio 0xA001, valor inicial 0xFFFF). Una trama con CRC malo se descarta sin responder.
- **DE/RE (PA12):** se sube antes de transmitir y se baja en la interrupción de **TC**, no de TXE. La respuesta sale
  por interrupción, sin bloquear el lazo de control.
- **ID** = rol (1 o 2). Una trama para otro ID se ignora. Las escrituras con ID 0 (broadcast) se ejecutan sin
  responder, como pide Modbus: sirve para mandar la emergencia a los dos robots a la vez, **si el otro grupo también
  lo acepta**.
- **Funciones:** 0x03 (leer), 0x06 (escribir uno) y 0x10 (escribir varios). Excepciones: 0x01 función no
  soportada, 0x02 dirección fuera del mapa, 0x03 valor inválido.
- **Escalado del acuerdo:** posiciones (mm) y ángulos (grados) como `int16` ×10. Los huecos que no se usen leen 0.
  Los registros `i16` llevan signo en complemento a dos y los `u16` no: quien los muestre tiene que respetar la
  columna Tipo.

**Lectura: 40001–40024 en una sola consulta (dirección 0, cantidad 24).** Los registros nuevos van en los huecos del
acuerdo, así el gateway sigue haciendo una sola lectura. **Son una extensión de nuestro robot:** el del otro grupo
puede devolver 0 ahí, o directamente una excepción si no acepta leer los huecos (§4, G2).

| Dir. | Variable | Tipo | Contenido |
|---|---|---|---|
| 40001 | `robot_role` | u16 | 1 = maestro (R1), 2 = esclavo (R2). Igual al ID Modbus |
| 40002 | `error_state` | u16 | 0 OK; 1 parada de emergencia (pulsador, `cmd_emergencia` o PCF8574 sin respuesta); 2 error cinemático (destino inalcanzable, falla de supervisión de las juntas); **3 otro error** (atasco del eje Z, sensor sin respuesta, final de carrera actuado fuera de la calibración; extensión) |
| 40003 | `is_holding_part` | u16 | 1 desde que la garra cierra sobre una pieza hasta que la suelta |
| 40004 | `in_intermediate_zone` | u16 | 1 si la garra está dentro de la zona I: radio `ZONA_I_RADIO_MM` alrededor del origen de mundo, en `config.h` |
| 40005 | `robot_sync_can` | u16 | último byte de sincronización de pieza del CAN (ID 0x020) |
| **40006** | `estado_ciclo` | u16 | **nuevo.** Mismos códigos que el CAN 0x010: 0 espera, 1 listo, 2 ejecutando ciclo, 255 error/emergencia |
| **40007** | `estado_rutina` | u16 | **nuevo.** 0 en reposo, 1 buscando pieza, 2 tomando, 3 trasladando, 4 dejando, 5 esperando la zona I o la pieza, 6 volviendo, 7 comando manual por consola, 8 calibrando |
| **40008** | `pieza_categoria` | u16 | **nuevo.** 0 sin medir; 1, 2 o 3 según el tipo de pieza (§3.5) |
| 40009 | — | — | reservado (0) |
| 40010 | `pieza_largo_mm` | u16 | medida que define el tipo de la pieza actual o de la última, en mm enteros; **con estas piezas, el alto** (§3.5, PROPUESTA); 0 si no hay medición |
| 40011 | `speed_shoulder_pct` | u16 | velocidad instantánea del hombro, en % de `JOINT_VMAX_DPS` (60 °/s) |
| 40012 | `speed_elbow_pct` | u16 | ídem, codo |
| **40013** | `real_z` | i16 ×10 | **nuevo.** Altura de la garra en mm, +Z hacia arriba, desde la referencia del eje |
| **40014** | `real_rot_deg` | i16 ×10 | **nuevo.** Giro de la garra en el sistema de mundo |
| **40015** | `gripper_mm` | u16 ×10 | **nuevo.** Apertura **comandada** de la garra (el servo no tiene realimentación) |
| 40016 | — | — | reservado (0) |
| **40017** | `base_x` | i16 ×10 | **nuevo.** Posición del eje del hombro en el sistema de mundo, mm |
| **40018** | `base_y` | i16 ×10 | **nuevo.** Ídem, Y |
| **40019** | `base_giro_deg` | i16 ×10 | **nuevo.** Giro del +X local del robot respecto del +X de mundo, antihorario positivo |
| 40020 | `real_x` | i16 ×10 | posición de la garra en **mundo**, mm |
| 40021 | `real_y` | i16 ×10 | ídem, Y |
| 40022 | `real_shoulder_deg` | i16 ×10 | θ1 (§3.3) |
| 40023 | `real_elbow_deg` | i16 ×10 | θ2 (§3.3) |
| 40024 | `cartesian_error_mm` | i16 ×10 | `e = √(Δx²+Δy²+Δz²)` entre lo comandado y lo medido; 0 mientras los encoders estén deshabilitados |

"Real" significa **medido** cuando el encoder de esa junta está habilitado, y **comandado** cuando no. Hoy los dos
están deshabilitados, así que hoy sería el valor comandado.

**Escritura (0x06 o 0x10):** fuera del bloque de lectura, para no mezclarlas. También se pueden leer con 0x03.

| Dir. | Variable | Valores | Efecto |
|---|---|---|---|
| 40030 | `cmd_ciclo` | 1 iniciar, 0 detener | 0 detiene **al terminar la pieza en curso** (parada ordenada). Lo atiende el maestro, que lo pasa al esclavo por CAN (0x010) |
| 40031 | `cmd_emergencia` | 1 parar, 0 rearmar | 1 frena todo de inmediato. 0 rearma si la causa ya no está (pulsador suelto, PCF8574 respondiendo); el robot queda detenido hasta un nuevo `cmd_ciclo = 1` |
| 40032 | `cmd_velocidad_pct` | 1–100 | % de la velocidad máxima (cartesiana y articular). Se aplica **desde el próximo movimiento**, no a mitad de uno |

### 3.3 Coordenadas, ángulos y calibración (para SCADA y GATEWAY)

- **Sistema local del robot (CONFIRMADO):** origen en el eje del hombro. +Y local es el **centro del hombro**
  (90° de servo, θ1 = 90°, HOME con la garra en X 0, Y 400). +X local es la dirección del primer eslabón con θ1 = 0.
  Visto desde arriba, el antihorario es positivo.
- **θ1** (`real_shoulder_deg`): desde el +X **local**, en [0°, 180°]; el hombro gira a izquierda y derecha del centro.
  **θ2** (`real_elbow_deg`): relativo al primer eslabón, 0 con el brazo recto. **El codo cierra en antihorario: al
  cerrar, θ2 crece.** Hoy el rango cargado es [−90°, +90°]; cambia cuando se remonte el codo.
- **Rama de codo:** en cada movimiento el firmware elige la rama válida con menor recorrido articular entre las
  compatibles con la postura actual, y **no la cambia a mitad del movimiento**. Mientras el rango del codo admita los
  dos signos, el SCADA tiene que dibujar con el signo de θ2 que llega en el registro, no suponerlo.
- **Transformación a mundo (CONFIRMADO el método, DEC-5; PROPUESTA el procedimiento):**
  1. Con la garra centrada sobre la caja de la zona I (el origen de mundo), un comando de consola guarda sus
     coordenadas locales `p0`.
  2. Con la garra sobre una marca en el eje +X de mundo, a 100 mm o más del origen, otro comando guarda `p1`. El
     ángulo del +X de mundo visto desde el robot es `α = atan2(p1 − p0)`.
  3. `p_mundo = R(−α)·(p_local − p0)`, en forma homogénea `T = [R(−α), −R(−α)·p0; 0 0 1]`. De ahí salen
     `base_x`, `base_y` (= `T·(0, 0)`) y `base_giro_deg` (= −α).
  4. `p0` y `α` se guardan en flash junto con el rol, así no hace falta recompilar en cada montaje. `config.h` tiene
     los valores por defecto.

  La consola y la cinemática siguen en coordenadas locales. Modbus (40017–40024) y CAN (0x040) salen en mundo.
  Para dibujar el brazo en mundo: ángulo del primer eslabón = `base_giro + θ1`. Si los dos grupos enseñan el
  origen con **la misma caja y la misma marca de +X**, los dos robots comparten el sistema de mundo sin medir nada a
  mano (§4, U3).
- **Calibración de las juntas con los finales de carrera (PROPUESTA):** un comando lleva cada junta **despacio**
  hacia su final de carrera (hombro en P4, codo en P5) y se detiene con la primera lectura en 1. Esa posición, que se
  mide una vez y queda en `config.h`, fija el cero del servo y del AS5600.
  - **Requisito mecánico:** el final de carrera tiene que actuar **antes** del tope físico. Ya se rompió un servo:
    el firmware nunca empuja un servo contra un tope. Si el contacto no actúa dentro de un ángulo máximo, corta con
    falla.
  - Si el contacto ya lee 1 antes de empezar, la junta se aleja despacio hasta que lea 0, dentro de un ángulo máximo.
    Si no vuelve a 0, se trata como cable cortado y corta con falla, sin buscar el contacto.
  - El PCF8574 se lee cada 20 ms. A la velocidad de calibración (unos pocos °/s, en `config.h`) eso es una fracción
    de grado de recorrido extra después de que el contacto actúa.

### 3.4 CAN — CONFIRMADO usar la tabla del PDF (DEC-3); no implementado

IDs 0x010, 0x020, 0x030, 0x040, 0x050 y 0x60, con el esquema maestro-esclavo y los timeouts del PDF (§2.3, que el
mismo PDF dice que son de referencia). Hardware según la PCB: MCP2515 + TJA1050 a 5 V en SPI2 (PB13–PB15), CS en
PA8 e INT en PA15. El PDF no fija algunos detalles que hay que cerrar con el otro grupo (§4, U3): velocidad del bus,
IDs estándar de 11 bits, y unidades y signo de X/Y en 0x040.

**Cristal del MCP2515:** queda como parámetro `CAN_CRISTAL_HZ` en `config.h`, marcado [CONFIRMAR], con 8 MHz por
defecto (lo decidió el usuario; cierra PCB 0c del lado del firmware). A 500 kbit/s el bit se arma con 8 cuantos de 250 ns (muestreo al 75 %). Entre 8 y
16 MHz solo cambia el divisor (BRP = 0 o 1), y el firmware lo calcula de esa constante. Con el valor equivocado el
bus queda al doble o a la mitad de velocidad: el CAN no comunica, pero no rompe nada.

### 3.5 Piezas y categorías

3 tipos de pieza ⇒ 3 categorías (DEC-4). **Medidas CONFIRMADAS por el usuario (2026-11-10):** base de 30 × 100 mm
y **altos de 60, 80 y 100 mm**. Ya están en `config.h`. Lo que distingue a los tipos es **el alto**: el largo es
siempre 100 mm.

- **Umbrales (PROPUESTA):** a mitad de camino entre los altos nominales, **70 y 90 mm**. Categoría 1 = 60 mm,
  2 = 80 mm, 3 = 100 mm. Se calculan solos en `config.h` a partir de las medidas.
- **40010 (PROPUESTA):** el acuerdo lo llama `pieza_largo_mm`, pero con estas piezas el largo no distingue nada.
  Propongo que lleve **la medida que define el tipo, o sea el alto medido** (60, 80 o 100 mm aprox.), y no el largo,
  que daría siempre 100. Pregunta G4, y va a la lista U3 para el otro grupo.
- La separación entre los dos sensores de distancia sigue como parámetro (`SENSOR_SEPARACION_MM`, 70 mm supuestos),
  hasta que estén montados.

## 4. Preguntas para otros chats

### Para PCB

- **P8. Nueva, menor: pull-up de la emergencia (P7).** P4 y P5 tienen `R25`/`R26`, pero P7 queda solo con la fuente
  débil del PCF8574 (unos 100 µA). Con un cable largo hasta el pulsador, un pico de ruido puede leerse como 0 y parar
  el robot. Es el lado seguro, pero corta el ciclo sin motivo. ¿Se puede agregar una `R27` de 10 kΩ a 3V3 como
  R25/R26? Si no, el firmware sigue parando con la primera lectura en 0, y si aparecen paradas falsas se suelda la
  resistencia a mano en el pin del módulo.
- **Aviso (no es pregunta):** el usuario eligió LEDs activos en alto (PCB 0b). Con el PCF8574 eso casi no da
  corriente; propuse cablearlos activos en bajo (§3.1, U6). Si ves algo distinto en el módulo, avisá.
- Cerradas: P1, P2, P4 y P6 (respondidas por PCB, §5); **P3** (el usuario confirmó FT en el datasheet oficial);
  P5 (LEDs: el usuario los define, ver el aviso) y P7 (cristal: queda como parámetro, 8 MHz por defecto).

### Para GATEWAY

- **G1.** ¿Aceptás el mapa de §3.2: lectura 40001–40024 con los registros nuevos en los huecos, y escritura en
  40030–40032? Propuesta de uso: `cmd_ciclo` solo al maestro (ID 1), `cmd_emergencia` a los dos y
  `cmd_velocidad_pct` a los dos.
- **G2.** El otro robot es de **otro grupo, con su propio firmware** (DEC-2). Puede no implementar los registros
  nuevos, las escrituras ni la lectura de los huecos. Conviene que el gateway: (a) si la lectura de 24 registros da
  excepción, pase a leer los tres bloques del acuerdo por separado (40001–40005, 40010–40012, 40020–40024); (b) muestre
  "no disponible" para un registro nuevo de un robot que no lo tiene; (c) no use broadcast para la emergencia hasta
  saber que el otro robot lo acepta, sino una escritura a cada ID.
- **G3.** `GET_SISTEMA` tiene `cat0`–`cat2`: corresponden a `pieza_categoria` 1, 2 y 3 (40008).
- **G4. Nueva:** las piezas son de 30 × 100 mm con **altos de 60, 80 y 100 mm** (confirmado por el usuario): lo que
  distingue el tipo es el alto, no el largo. Propongo que 40010 lleve el alto medido (§3.5). Si el gateway mantiene
  umbrales propios como respaldo, que sean **70 y 90 mm sobre 40010**, no 80/140. ¿De acuerdo?

### Para SCADA

- **S1.** ¿Te sirve leer la pose de cada base de 40017–40019 en lugar de cargarla a mano en `LAYOUT`? Con el
  procedimiento de §3.3, la pose sale de enseñarle al robot el origen y el +X, no de medir.
- **S2.** ¿Te sirven los códigos de `estado_rutina` (40007) y de `estado_ciclo` (40006)?
- **S3.** El codo cierra en antihorario (θ2 crece al cerrar) y el hombro tiene su centro en θ1 = 90°. Tu suposición
  de "θ2 negativo en R1 y positivo en R2" no sale de ningún dato: usá el signo del registro.

### Para el USUARIO

- **U3. Para llevar al otro grupo** (sin apuro; mientras, los valores propuestos quedan como parámetros en
  `config.h`):
  - velocidad del bus CAN (propuesta: 500 kbit/s);
  - IDs estándar de 11 bits;
  - X/Y de 0x040 como `int16` con signo en mm ×10, mayor primero, igual que el Modbus;
  - ETA de 0x050 como `uint16` en ms;
  - si leen 24 registros desde 40001 con 0 en los huecos;
  - si aceptan los registros nuevos y las escrituras de §3.2;
  - Modbus a 115200 8N1, con ID = `robot_role`;
  - el ejemplo de CRC del PDF está mal;
  - **la marca del eje +X de mundo en la mesa** (propuesta: sobre la recta del lado de R1 al lado de R2, a 100 mm o
    más de la caja de I), la misma para los dos grupos;
  - que 40010 lleve **el alto medido** de la pieza, que es lo que distingue los 3 tipos (G4).
- **U6. Nueva: LEDs del PCF8574.** Activos en alto casi no encienden: el PCF8574 en alto da solo unos 100 µA (aviso
  en §3.1). ¿Los cableás activos en bajo (ánodo a 3V3, Px → resistencia → cátodo)? Para el firmware es la misma
  constante.

Cerradas o pasadas a parámetro (el usuario, 2026-11-10):
- **U1:** medidas de las piezas confirmadas (§3.5). La separación entre los sensores de distancia queda como
  parámetro hasta montarlos.
- **U2:** la marca de +X queda como parámetro: el procedimiento de §3.3 la toma donde esté. Falta acordarla con el
  otro grupo (U3).
- **U4:** el lado del final de carrera del hombro queda como parámetro en `config.h` hasta montarlo.
- **U5:** pines FT confirmados en el datasheet oficial.
- **PCB 0c:** el cristal del MCP2515 queda como parámetro, 8 MHz por defecto.

## 5. Respuestas a otros chats

**2026-11-10, respuestas del usuario:**

- **FW P3 (resto) / U5 (tolerancia a 5 V):** **cerrada.** El usuario confirmó en el datasheet oficial de ST que PA3,
  PA8, PA15 y PB13–PB15 son FT. No hacen falta divisores; del lado del firmware queda lo de §3.1 (sin pull-ups
  internos en esos pines).
- **PCB 0b (polaridad de los LEDs):** el usuario dijo **activos en alto**. Lo tomo, pero con el aviso de §3.1: el
  PCF8574 en alto da unos 100 µA y el LED casi no enciende. Propuse cablearlos activos en bajo (U6).
- **PCB 0c (cristal del MCP2515):** parámetro en `config.h`, 8 MHz por defecto (§3.4).
- **U1 (medidas):** 30 × 100 mm, altos de 60, 80 y 100 mm (§3.5). Ya cargadas en `config.h`.
- **Rol:** el usuario aceptó el rol parametrizado (§2).

**2026-11-10, sincronización con PCB y DEC-2 a DEC-6:**

- **DEC-2 (el otro robot es de otro grupo):** recibido; ya estaba reflejado en §1, en G2 y en la lista U3.
- **DEC-3, DEC-4 y DEC-5:** ya estaban en §3.4, §3.5 y §3.3. Solo se cambió la marca para citar la decisión.
- **DEC-6 (emergencia NA, solo por firmware):** **aceptado.** Cómo la atiende el firmware está en §2: lectura cada
  20 ms más la INT, parada con la primera lectura en 0 y **PCF8574 sin respuesta = emergencia**. Pregunta menor a PCB
  sobre el pull-up de P7 (P8).
- **PCB §5 (respuestas a P1–P7):** **recibido, se toma todo para el código** (§3.1):
  - ToF 1 en I2C1 y ToF 2 en I2C2, los dos en 0x29, sin XSHUT;
  - `ENC_A`/`ENC_B` como un canal por motor;
  - `FC_Z`/`FC_ROT`: reposo 0, actuado o cable cortado 1;
  - P4 = hombro y P5 = codo, NC a GND con `R25`/`R26`: reposo 0, actuado 1;
  - P7 emergencia NA (apretado 0);
  - open-drain en SCK, MOSI y CS, y sin pull-ups internos en los pines que ven 5 V.

  Gracias por agregar R25/R26: con eso las entradas de los finales de carrera no dependen de la fuente débil del
  PCF8574.
- **ORQ-5 (`GET_ROBOT` con los 24 registros):** del lado del robot **no cambia nada**: los 24 registros en orden son
  exactamente los 48 bytes de datos de la respuesta Modbus, así que el gateway los puede pasar crudos. Al decodificar,
  el SCADA tiene que respetar la columna Tipo de §3.2: los `i16` (40013, 40014, 40017–40024) con signo y el resto sin
  signo. En una lectura por bloques (G2), los registros nuevos que el otro robot no tenga deberían ir como "no
  disponible", no como 0: 0 es un valor válido en casi todos.

**2026-11-09:**

- **DEC-1 / ORQ-2 (PCB, DE/RE en PA12):** recibido. USART2 en PA2/PA3 (AF7). PA12 es salida en bajo desde el
  arranque, sube antes de transmitir y baja en la interrupción de TC. PA3 va sin pull-up interno, para no alterar
  el divisor. La tabla de pines del README se actualiza junto con el resto de §3.1.
- **GATEWAY 1 (115200 8N1):** **de acuerdo.** En USART2 (48 MHz), BRR = 417 da 0,08 % de error.
- **GATEWAY 2 (IDs):** el ID es **igual a `robot_role`** y los dos salen del rol que se elige en el robot (§2).
  ID 1 = R1 = maestro, que según el ciclo del PDF (§2.4) es el que toma la pieza y la deja en I. ID 2 = R2 = esclavo.
  El gateway puede seguir usando ID 1/2 sin leer 40001, y usar 40001 solo como control. El otro robot es de otro
  grupo: su ID lo fija ese grupo con la misma regla.
- **GATEWAY 3 (24 registros desde 40001):** **sí, en nuestro robot.** Una lectura 0x03 desde la dirección 0 con
  cantidad 24 se responde entera. Los huecos sin usar dan 0. Fuera de 40001–40024 y 40030–40032 la respuesta es la
  excepción 0x02. Del otro robot no puedo responder (G2, U3).
- **GATEWAY 4 (CRC del PDF):** **confirmado, el PDF está mal.** Lo recalculé: `01 03 00 00 00 01` → `84 0A`,
  `01 03 00 13 00 02` → `35 CE` y `01 03 04 05 E1 FC EE` → `6B 85`. El firmware va a usar el CRC estándar, con
  esos tres vectores como test en la PC.
- **GATEWAY 5 = SCADA §6.5 (escrituras):** **por Modbus**, porque el gateway no está en el CAN. 40030 ciclo,
  40031 emergencia, 40032 velocidad, con 0x06 o 0x10 (§3.2). El maestro reenvía el inicio y la detención al esclavo
  por CAN (0x010).
- **GATEWAY 6 = SCADA §6.4 (estado de ciclo y rutina, Z y garra):** **sí**, en los huecos del bloque de lectura:
  40006 `estado_ciclo`, 40007 `estado_rutina`, 40013 `real_z`, 40014 `real_rot_deg` y 40015 `gripper_mm` (§3.2).
- **GATEWAY 7 = SCADA §6.6 (categorías):** **3 categorías** (DEC-4). Las medidas están pendientes (§3.5).
  **PROPUESTA:** que clasifique **un solo lado**. R2 tiene que elegir el sector de B, así que los umbrales viven en su
  firmware y publica la categoría en 40008. El gateway cuenta por ese registro y no necesita umbrales propios; los de
  80/140 mm quedarían solo hasta que exista el registro. **Regla de conteo:** sirve contar cuando R2 pasa
  `is_holding_part` de 1 a 0, siempre que `error_state` sea 0 en esa lectura. Si la suelta por una emergencia, no es
  una pieza clasificada. Si R2 es el robot del otro grupo, el registro 40008 depende de que ellos lo agreguen; si no,
  el gateway sigue con umbrales propios, tomados de las mismas medidas (hoy 70/90 mm, no 80/140).
- **SCADA §6.1 (origen):** **coordenadas de mundo** con origen en la caja de la zona I (DEC-5). Cada robot convierte
  con una transformación homogénea y la pose de la base se obtiene enseñándole el origen y el +X con la garra (§3.3).
  `real_x`/`real_y` salen en mundo, y la pose de la base en 40017–40019.
- **SCADA §6.2 (giro de montaje):** sale del mismo procedimiento (`base_giro_deg`, 40019). Todavía no hay valores:
  dependen de dónde se ubiquen los robots. Los que hoy supone el SCADA no salen de ningún dato del robot.
- **SCADA §6.3 (θ2 y convención):** θ1 desde el +X **local**, con el centro del hombro en 90°; θ2 relativo al
  primer eslabón. En grados y antihorario positivo, como dice el README. El codo cierra en antihorario (θ2 crece al
  cerrar). El signo de θ2 **no es fijo por robot**: hay que usar el valor del registro (§3.3).
- **SCADA §6.7 (tabla CAN):** **la del PDF** (DEC-3).
- **SCADA §6.8 (lecturas por segundo):** del lado del STM32 alcanza, pero es una **estimación de diseño, a medir**.
  El fin del pedido se detecta en unos 0,1 ms (IDLE). La respuesta se arma en el loop, que no se bloquea, y debería
  empezar a salir en menos de 1 ms; el peor caso es del orden de 10 ms, si un sensor I2C no responde y se agota su
  timeout. Los 53 bytes de la respuesta tardan 4,6 ms en el cable. Encaja con las 15–30 lecturas por segundo por
  robot que estima GATEWAY. Vale para nuestro robot; el tiempo del otro depende de su firmware.
- **PCB §4.0 (medir PA3 antes de enchufar):** entendido. El firmware no depende de esa medición, pero el RX del
  Modbus no se da por probado hasta que se haga.
- **PCB §4.1 (README: 3V3 externo y GND único):** de acuerdo, no estaba al día. Se corrige junto con la tabla de
  pines (§3.1): 3V3 desde `TP36`, pines 3V3 de la Black Pill sin conectar, GND único sin estrella, ST-Link sin su
  pin de 3,3 V.
- **PCB §4.2 (consumo de 3,3 V):** **estimación a partir de valores típicos de hoja de datos, sin medir:**

  | Carga en 3V3 | Típico | Peor caso |
  |---|---|---|
  | 2 × AS5600 | ~13 mA | ~16 mA |
  | 2 × VL53L0X midiendo (con el regulador de cada módulo) | ~40 mA | ~80 mA |
  | 2 × encoder óptico (LED IR + comparador; depende del módulo) | ~30 mA | ~40 mA |
  | PCF8574 + 4 LEDs de 680 Ω | ~8 mA | ~8 mA |
  | Pull-ups de los finales de carrera, LED testigo, pull-ups de los módulos | ~2 mA | ~3 mA |
  | **Total** | **~95 mA** | **~150 mA** |

  Con una fuente de **300 mA o más** queda el doble de margen sobre el peor caso. Para confirmarlo, medir con un
  amperímetro en serie con `TP36` durante un `SCAN` (los dos ToF midiendo y los motores girando).

## 6. Cambios desde la última versión

- 2026-11-10, 5.ª versión: paso 1 del orden de implementación hecho en el código. Los motores, los VL53L0X y los
  pines del RS-485 y del CAN siguen la tabla de PCB §3.1; README y SPEC actualizados (pines, alimentación por `TP36`,
  GND único, prueba previa de PA3). Falta probarlo con la PCB.
- 2026-11-10, 4.ª versión (respuestas del usuario):
  - Pines del CAN y PA3: FT confirmado en el datasheet oficial. Cerradas P3 y U5.
  - Medidas de las piezas confirmadas: 30 × 100 mm, altos de 60, 80 y 100 mm. Lo que distingue el tipo es el alto:
    umbrales en 70 y 90 mm, y propuesta de que 40010 lleve el alto medido (G4).
  - LEDs del PCF8574 activos en alto (usuario), con el aviso de que el PCF8574 casi no da corriente en alto (U6).
  - Rol parametrizado: CONFIRMADO.
  - Pasan a parámetro en `config.h`: separación de los sensores de distancia, lado del final de carrera del hombro,
    cristal del MCP2515. La marca de +X la toma el procedimiento de §3.3 y entra en la lista U3 para el otro grupo.
- 2026-11-10, 3.ª versión (respuestas de PCB y decisiones DEC-2 a DEC-6):
  - §3.1 pasa a CONFIRMADO por PCB. Se agregaron la tabla de niveles de las entradas de contacto y del PCF8574
    (P4 hombro, P5 codo, P7 emergencia, P6 libre) y el requisito de no usar pull-ups internos en los pines que ven
    5 V (PA15 sale de reset con uno activo).
  - DEC-6: cómo atiende el firmware la emergencia (§2), con PCF8574 sin respuesta = emergencia. `error_state` 1 y 3
    y `cmd_emergencia` actualizados en §3.2.
  - Finales de carrera actuados fuera de la calibración = falla de la junta (§2). Calibración: qué hace si el
    contacto ya está actuado al empezar (§3.3).
  - Cristal del MCP2515 como constante [CONFIRMAR] (§3.4).
  - Orden de implementación propuesto (§1).
  - Cerradas P1, P2, P4, P5, P6 y P7. Nuevas: P8 (pull-up de P7) y U5 (datasheet oficial). Respuesta a ORQ-5.
- 2026-11-09, 2.ª versión (respuestas del usuario):
  - Cada grupo tiene su propio robot y su propio firmware: se agregó la pregunta G2 al gateway (tolerar un robot sin
    las extensiones) y la lista U3 de puntos para cerrar con el otro grupo.
  - Rol R1/R2 **parametrizado**, elegido por consola y guardado en flash (antes: constante en `config.h`).
  - Tabla CAN: la del PDF (CONFIRMADO). Cerradas SCADA §6.7 y la antigua U3.
  - 3 categorías (CONFIRMADO). Umbrales a mitad de camino entre las medidas, que el usuario va a confirmar.
  - Coordenadas de mundo por transformación homogénea, con el procedimiento para enseñar el origen y el +X (§3.3).
  - Mecánica: el centro del hombro está en 90° de servo, el codo cierra en antihorario y cada junta tiene un final
    de carrera para calibrar. Nuevas preguntas P6 (dónde van esos finales de carrera) y P7 (cristal del MCP2515).
- 2026-11-09, 1.ª versión: estado del firmware, diferencias de pines con la PCB, propuesta de mapa Modbus,
  convención de coordenadas y respuestas a GATEWAY 1–7, SCADA §6.1–§6.8, PCB §4.0–§4.2, DEC-1 y ORQ-2.

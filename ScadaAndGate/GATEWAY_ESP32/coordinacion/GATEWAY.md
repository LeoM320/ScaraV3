# Gateway ESP32 — contexto para los demás chats
Última actualización: 2026-11-11 (6.ª versión: modo simulación para probar SCADA/HMI, sin RGB, ESP32 clásico)

Marcas: **CONFIRMADO** (ya anda o está en un documento de `reference/`), **PROPUESTA** (negociable), **PREGUNTA**.

## 1. Qué es esta parte y estado actual

Gateway ESP32 (ESP-IDF v6.0.2, FreeRTOS; el usuario usa un ESP32 clásico, no S3; los pines de abajo sirven igual) entre el SCADA (TCP/UNER) y los dos STM32 (Modbus RTU,
el ESP32 es el maestro). Proyecto en `C:\Espressif\Projects\GATEWAY_ESP32`.

```
SCADA (PC) ──TCP/UNER :30000──► ESP32-S3 ──Modbus RTU / RS-485──► STM32 R1 (ID 1)
                                    │                         └─► STM32 R2 (ID 2)
                                    └── HMI web HTTP REST (todavía no hecha)
```

Estado al 2026-11-09:

- **Hecho, compila sin warnings** (no probado en hardware con los STM32 todavía):
  - WiFi AP + STA, IP fija configurable por menuconfig. Portado del proyecto de referencia
    (`ScadaRobot.rar`), donde el enlace TCP/UNER con el SCADA ya está probado con `SET_LEDS` / `GET_LEDS`.
  - Servidor TCP/UNER en el puerto 30000, un cliente a la vez, con keepalive y timeout de recepción (SCADA §7.6).
  - Maestro Modbus RTU (`modbus.c`): una tarea exclusiva, rotación R1 → R2, CRC-16, timeout de 200 ms, un robot
    caído pasa a `online = 0` tras 3 fallos seguidos y se reintenta una vez por segundo.
  - Memoria compartida con mutex, y comandos UNER `GET_ROBOT` (0x20) y `GET_SISTEMA` (0x21).
- **El código ya es la versión 2** (compila; **no probado contra STM32 reales**, el esclavo Modbus de FIRMWARE todavía no
  existe): lectura de 24 registros con respaldo por bloques, `GET_ROBOT` de 52 bytes con `modo`, `SET_CICLO` /
  `SET_EMERGENCIA` / `SET_VELOCIDAD` por Modbus 0x06 con `ack_mask`, conteo por `pieza_categoria`, umbrales 70/90 y regla
  de `ciclo` con `estado_ciclo`. Donde dice "a implementar" más abajo, ya está hecho. La detección de extensiones usa 40009
  (`ext_version`), que **sigue siendo PROPUESTA** (pregunta 11): si FIRMWARE no la acepta, hay que cambiar ese criterio.
- **Pendiente:** lo anterior, HMI HTTP, avisos espontáneos de emergencia, probar contra los STM32 reales (FIRMWARE
  todavía no tiene el esclavo Modbus: el gateway ve a ese robot offline hasta entonces).

## 2. Decisiones tomadas (CONFIRMADO / PROPUESTA)

- **CONFIRMADO (DEC-1, decisión del usuario) — Enlace físico: Modbus RTU sobre RS-485**, bus compartido, half duplex,
  dos esclavos (ID 1 = R1, ID 2 = R2). El firmware del ESP32 está hecho para eso: una sola UART, no una por robot.
  Cierra ORQ-1. **CONFIRMADO por FIRMWARE: 115200 8N1** (BRR 417 en el STM32, 0,08 % de error).
- **CONFIRMADO (PCB) — DE/RE de los STM32 en PA12**, con pull-down (en recepción por defecto); el STM32 lo baja después
  del flag TC. El gateway no necesita saber nada más de eso.
- **CONFIRMADO — Modbus RTU, función 0x03.** Una sola consulta por robot lee los 24 registros 40001..40024
  (dirección de inicio 0, cantidad 24). FIRMWARE confirma que su robot la responde entera y que los huecos sin uso
  leen 0. **IDs: ID = `robot_role`** (R1 = 1 = maestro, R2 = 2 = esclavo), y el gateway usa 1 y 2 fijos (40001 solo
  como control: si no coincide con el ID, lo avisa por log y sigue).
- **CONFIRMADO — Rotación en una tarea exclusiva** (acuerdo §3.3): R1 → pausa 10 ms → R2 → pausa → repite. Timeout
  de respuesta 200 ms. Mutex para la memoria compartida (la usan el servidor TCP y, más adelante, la HMI HTTP).
- **CONFIRMADO — UNER** según `Protocolo de Comunicación - UNER.pdf` y la referencia: `'U''N''E''R' LEN ':' CMD payload CHK`,
  `LEN = 1 + N + 1`, `CHK` = XOR de todo lo anterior, little endian.
- **PROPUESTA — Límite de carga UNER subido de 32 a 128 bytes** (`LEN` es un byte: admite hasta 253).
- **PROPUESTA — El gateway lleva las estadísticas y arma el estado del sistema**, con las reglas de §3.1 (ahora con
  `pieza_categoria` y `estado_ciclo` cuando el robot los tiene).
- **CONFIRMADO (DEC-2) — El otro robot es de otro grupo.** Todo lo que no está en el PDF (registros 40006–40009,
  40013–40019, escrituras 40030–40032) puede no existir en él. El gateway lo tolera (§3.3, §5 FW G2).
- **PROPUESTA — Los comandos de la SCADA o del gateway no son una función de seguridad.** Con DEC-6 la emergencia
  real es el pulsador de P7, solo por firmware. `SET_EMERGENCIA` es un segundo camino que depende de WiFi, TCP,
  RS-485 y del firmware de cada robot; no hay que presentarlo como parada de seguridad.
- **PROPUESTA — IP fija 192.168.123.43** en la red del SCADA (máscara 255.255.255.0, puerta 192.168.123.1, todo por
  menuconfig). Con el campo vacío usa DHCP. SSID y clave de la red no están en el repo: se cargan en menuconfig
  (`Gateway SCARA → WiFi`).
- **CONFIRMADO — Se cambió el target del proyecto** de `esp32` (plantilla) a `esp32s3`, flash 4 MB y tabla de
  particiones propia (`partitions.csv`, igual que la referencia). Tick rate de FreeRTOS en 100 Hz (default).

## 3. Interfaces con otras partes

### 3.1 UNER/TCP con el SCADA — puerto 30000, un cliente a la vez

Estado: **v1** = lo que compila hoy. **v2** = lo acordado en esta versión, a implementar cuando el usuario lo apruebe.

| CMD | Nombre | Payload (pedido) | Respuesta v2 | Estado |
|---|---|---|---|---|
| `0x10` | `SET_LEDS` | `[mask, value]` | `[estado]` | CONFIRMADO (referencia) |
| `0x11` | `GET_LEDS` | vacío | `[estado]` | CONFIRMADO (referencia) |
| `0x20` | `GET_ROBOT` | `[robot]` (1 o 2) | `[robot, online, modo, 24 × u16 LE]` | **v2 hecho** (ORQ-5) |
| `0x21` | `GET_SISTEMA` | vacío | `[ciclo, zona_I, piezas u16, cat0 u16, cat1 u16, cat2 u16, ciclo_ms u32]` | **v2 hecho** (nueva regla de `ciclo`) |
| `0x30` | `SET_CICLO` | `[0 = detener, 1 = iniciar]` | `[valor, ack_mask]` | **v2 hecho** |
| `0x31` | `SET_EMERGENCIA` | `[1 = parar, 0 = rearmar]` | `[valor, ack_mask]` | **v2 hecho** |
| `0x32` | `SET_VELOCIDAD` | `[1..100]` | `[valor, ack_mask]` | **v2 hecho** |

**`GET_ROBOT` v2 (ORQ-5):** devuelve los **24 registros 40001–40024 en orden y crudos**, `u16` little endian: el SCADA
interpreta con signo los que son `int16` y divide por 10 donde corresponde. Carga: CMD + robot + online + modo + 48 =
**52 bytes** (la propuesta del orquestador decía 51: el byte de más es `modo`). Entra en el límite de 128.

| Byte | Contenido |
|---|---|
| 0 | `0x20` |
| 1 | robot (1 o 2) |
| 2 | `online`: 1 si la última consulta respondió (baja tras 3 fallos seguidos). Si es 0 los registros son la **última lectura conocida** (ceros si nunca respondió) |
| 3 | `modo`: **0** sin datos (nunca respondió); **1** el robot tiene las extensiones de FIRMWARE §3.2 (todos los registros valen); **2** solo registros del acuerdo: 40006–40009 y 40013–40019 **no disponibles**, el gateway los pone en 0 |
| 4… | 24 × `u16` little endian, el primero es 40001 |

Cómo decide el gateway el `modo` (detalle en §3.3): `1` solo si 40009 (`ext_version`, pedido a FIRMWARE, pregunta 11)
es distinto de 0; si la lectura de 24 da excepción, o 40009 vale 0, `2`.

**`SET_*` v2:** la respuesta lleva el valor pedido y `ack_mask`: bit 0 = R1 confirmó la escritura, bit 1 = R2.
- `SET_CICLO`: escribe 40030 **solo en el ID 1** (el maestro lo pasa al esclavo por CAN). `ack_mask` válido: `0b01`.
- `SET_EMERGENCIA`: escribe 40031 **en cada ID por separado, sin broadcast** (DEC-2). Se espera `0b11`. Con `0` (rearmar)
  el robot queda detenido hasta un nuevo `SET_CICLO = 1`: el SCADA tiene que mandarlo aparte.
- `SET_VELOCIDAD`: escribe 40032 en los dos. Rango **1–100** (FIRMWARE no admite 0): un `0` responde error `0x04`.
- "Confirmó" = respuesta Modbus 0x06 válida (eco del pedido, CRC bien). Una excepción o un timeout cuenta como no
  confirmado. No se relee el registro después de escribir.
- Las escrituras las hace la **misma tarea Modbus** que consulta (única dueña del bus), por una cola: entran antes de la
  próxima consulta. Primero se escribe a los robots **online** y después a los offline; los offline tienen **un solo
  intento** (para no esperar 600 ms por uno caído); los online, hasta 3. Peor caso en que un robot online no conteste:
  ~1 s. **El SCADA debería esperar al menos 2 s la respuesta de un `SET_*`.**
- Errores: `0x02` largo de payload inválido, `0x04` valor fuera de rango.

- `GET_ROBOT` con `robot` fuera de 1..2: error `0x04`.
- `GET_SISTEMA`, campo `ciclo` (v2, con `modo = 1` usa `estado_ciclo` de FIRMWARE; con `modo = 2` o sin dato cae a la regla v1):
  - `2` emergencia: algún robot online con `error_state = 1` o `estado_ciclo = 255`.
  - `0` detenido: algún robot offline, o algún `error_state ≠ 0`, o (con extensiones) el `estado_ciclo` de R1 distinto de 2.
  - `1` en curso: el resto.
  `zona_I` = 1 si algún robot tiene `in_intermediate_zone = 1`.
- **Estadísticas (v2):** se cuenta una pieza cuando R2 pasa `is_holding_part` de 1 a 0 **y `error_state = 0` en esa
  lectura** (una soltada por emergencia no es una pieza clasificada). Categoría: `pieza_categoria` (40008) → 1, 2, 3 =
  `cat0`, `cat1`, `cat2`, tomada del último valor distinto de 0 visto mientras la sujetaba. Si R2 no tiene
  extensiones, o la categoría es 0, se usa **respaldo por largo** con los umbrales de FIRMWARE: `< 70 mm` → cat0,
  `< 90 mm` → cat1, resto → cat2 (hoy el código tiene 80/140, que no coinciden: se cambian). `ciclo_ms` = tiempo entre
  las dos últimas piezas. Los contadores viven en RAM: se ponen en 0 al reiniciar el ESP.
- Códigos de error `0xFF [cmd_origen, código]`: `0x01` comando desconocido, `0x02` largo de payload inválido,
  `0x03` checksum incorrecto, `0x04` parámetro inválido, `0x05` no implementado (solo en v1).
- Cabecera mala: se descarta sin responder y se busca la siguiente `'U'` (igual que la referencia).
- Si pasan **5 s sin recibir ningún byte** del SCADA, el ESP cierra el socket y vuelve a `accept()`. El SCADA
  pregunta cada 500 ms, así que no se ve afectado; si algún día se pausa más de 5 s, va a tener que reconectar.

### 3.2 HMI web (HTTP REST)

**Hecha** (`main/hmi.c`, compila; sin probar en el ESP real). `esp_http_server` en el puerto 80, `max_open_sockets = 6`,
`lru_purge_enable`. Lee de la misma memoria compartida (mismo mutex) y usa la misma lógica que el UNER (`modbus_resumen`,
`modbus_comando`). El `index.html` de `reference/hmi-esp32/` se copió **sin cambios** a `main/index.html` y va embebido
(`EMBED_TXTFILES`). Entra por el AP `redEsp32` (192.168.4.1) o por la IP de la red.

| Ruta | Respuesta |
|---|---|
| `GET /` | `index.html` |
| `GET /api/estado` | JSON (abajo), `Cache-Control: no-store` |
| `POST /api/ciclo?v=0\|1` | `SET_CICLO` (solo ID 1) |
| `POST /api/emergencia?v=0\|1` | `SET_EMERGENCIA` (ID 1 y 2) |
| `POST /api/velocidad?v=1..100` | `SET_VELOCIDAD` (ID 1 y 2) |

Respuesta de los `POST`: **200** con `{"ack":mask}` si al menos un robot confirmó (`ack` = bit 0 R1, bit 1 R2); **502** si
ninguno confirmó; **400** si falta `v` o está fuera de rango (**la velocidad `0` da 400**, ver HMI-2 c). Ya no existe el 501.
Un `POST` puede tardar hasta ~3 s (peor caso con reintentos); mientras tanto el servidor HTTP, que atiende de a un pedido,
no responde `/api/estado`.

**`GET /api/estado`:** los campos de la spec de SCADA, tal cual (valores ya ÷10; `largo` = `pieza_largo_mm` entero, hoy el
**alto**), **más extras por robot** que el `index.html` actual ignora (JSON ~700 bytes):

| Campo extra | Origen |
|---|---|
| `modo` | 0 sin datos, 1 con extensiones, 2 solo acuerdo |
| `ec`, `er` | `estado_ciclo` (40006), `estado_rutina` (40007), sin dividir |
| `cat` | `pieza_categoria` (40008), 0–3 |
| `z`, `rot`, `garra` | `real_z` (40013), `real_rot_deg` (40014), `gripper_mm` (40015), ÷10 |
| `bx`, `by`, `bg` | pose de la base 40017–40019 (mundo), ÷10, mm y grados |

Con `modo = 2` los extras valen 0 (no disponibles). `ciclo`/`zona_i` usan la misma regla que `GET_SISTEMA`.

**Modo simulación (para probar el SCADA y la HMI sin STM32).** `menuconfig → Gateway SCARA → Simulacion → GW_SIMULAR`
(hoy **activo por defecto**; el gateway avisa con un warning al arrancar). No usa el bus: inventa los dos robots con las
mismas fórmulas de `mock-server.js` (brazos de 200 mm, bases en (-300, -140) y (300, -140), `bx`/`by` iguales),
`modo = 1`, ambos online, 10 actualizaciones/s. Para SCADA, lo que conviene mirar:
- Con ciclo en marcha los brazos se mueven; cada pieza que R2 suelta suma a `piezas` y a `cat` (categorías 1, 2, 3 rotando;
  `largo` 60/80/100 mm). Se prueba el conteo real del gateway.
- Los `SET_*` (UNER y HTTP) **modifican la simulación y responden `ack_mask` completa**: `SET_CICLO(0)` congela los brazos y
  `ciclo` pasa a 0; `SET_CICLO(1)` los reanuda; `SET_EMERGENCIA(1)` pone `error = 1`, `ec = 255`, `ciclo = 2` y detiene el ciclo;
  `SET_EMERGENCIA(0)` rearma pero **queda detenido hasta un `SET_CICLO(1)`** (como el firmware real). `SET_VELOCIDAD(n)`
  cambia la velocidad de los brazos y se refleja en 40011/40012 (`GET_ROBOT`).
- Los POST responden al instante (no hay bus), a diferencia del caso real (hasta ~3 s). Probar también el timeout con eso en mente.
- No hay robot offline ni `modo = 2` en la simulación: esos casos no se pueden probar así.

### 3.3 Modbus RTU hacia los STM32 y pines del ESP32 (para PCB)

| Función | GPIO ESP32 | Se conecta a |
|---|---|---|
| UART1 TX | 17 | DI del transceptor RS-485 |
| UART1 RX | 18 | RO del transceptor RS-485 |
| DE/RE (RTS de UART1, DE y /RE unidos) | 16 | DE + /RE del transceptor |
| LEDs de prueba 0–3 | 4, 5, 13, 14 | LEDs (activo alto, referencia). Antes 6 y 7, que en el ESP32 clásico son del flash |

CONFIRMADO que son estos pines; salen de menuconfig (`Gateway SCARA → Modbus RTU`), no están fijos en el código. El pin DE/RE
lo maneja el hardware de la UART en modo RS-485 half duplex (sube antes de transmitir y baja al terminar), así que no
hay temporizado por software.

**Transceptor del lado del ESP32 (ORQ-3, PROPUESTA del gateway):** va en una placa aparte, no en la PCB central.
Preferido: **módulo MAX3485/SP3485 de 3,3 V**, alimentado del pin 3V3 del DevKit; sin divisor y todos los niveles
compatibles con el GPIO. Alternativa válida si solo se dispone del módulo MAX485 de 5 V de los robots: alimentarlo
desde el pin 5V del DevKit y poner un **divisor 1 kΩ + 2 kΩ en RO** hacia GPIO18, igual que PCB hizo con PA3
(RO entrega 5 V y el GPIO18 no lo tolera). DI (GPIO17) y DE+/RE (GPIO16) a 3,3 V funcionan directo con el
MAX485. Medir RO con tester antes de conectar el ESP32, como se hizo con PA3.

**Bus (GATEWAY 8, aceptado con un ajuste):** topología lineal ESP32 → R1 → R2, A con A, B con B y GND común.
120 Ω solo en los dos extremos (el módulo del ESP32 y el del último robot); si el módulo de R1 trae la
resistencia fija, hay que sacársela. Polarización del lado del ESP32, pero con **330 Ω** en vez de 470 Ω (A a
3,3 V y B a GND): con 470 Ω y dos terminaciones de 120 Ω en paralelo (60 Ω) la tensión diferencial en reposo
es 3,3 × 60 / (470 + 60 + 470) = 0,20 V, justo en el umbral del MAX485. Con 330 Ω da 0,28 V. La polarización es
opcional para el gateway: antes de cada consulta se vacía el buffer de entrada y la respuesta se valida
con largo, ID y CRC, así que el ruido en reposo no se interpreta como dato.

Parámetros del bus: 115200 baudios, 8N1, sin paridad (**PROPUESTA**: el acuerdo no fija velocidad). Esclavos: ID 1 = R1,
ID 2 = R2.

**Mapa de registros (FIRMWARE §3.2, offset = dirección − 40001).** Del acuerdo: 40001 `robot_role`, 40002 `error_state`
(0 OK, 1 emergencia, 2 error cinemático, 3 otro, el 3 es extensión), 40003 `is_holding_part`, 40004 `in_intermediate_zone`,
40005 `robot_sync_can`, 40010 `pieza_largo_mm`, 40011/40012 velocidades, 40020 `real_x`, 40021 `real_y`, 40022 `real_shoulder_deg`,
40023 `real_elbow_deg`, 40024 `cartesian_error_mm` (posiciones y ángulos `int16` ×10, **en coordenadas de mundo**, DEC-5).
**Extensiones de FIRMWARE, en los huecos:** 40006 `estado_ciclo` (0 espera, 1 listo, 2 ejecutando, 255 error), 40007
`estado_rutina`, 40008 `pieza_categoria` (0 sin medir, 1–3), 40013 `real_z`, 40014 `real_rot_deg`, 40015 `gripper_mm`,
40017/40018/40019 `base_x`, `base_y`, `base_giro_deg`. **Escritura:** 40030 `cmd_ciclo`, 40031 `cmd_emergencia`,
40032 `cmd_velocidad_pct` (función 0x06). El gateway solo pasa estos datos: no hace transformaciones de coordenadas.

**Robustez ante el robot del otro grupo (FW G2, hecho).** Por robot el gateway mantiene un modo de lectura:
1. **Completo:** una lectura 0x03 de 24 registros desde 40001 (lo normal).
2. Si la respuesta es una **excepción** (función | 0x80), pasa a **por bloques**: 40001–40005, 40010–40012 y 40020–40024
   (tres consultas por vuelta). En ese modo los registros nuevos se informan como no disponibles (`modo = 2`).
3. Con la lectura completa buena, `modo = 1` solo si 40009 ≠ 0; si no, `modo = 2` y los huecos se ponen en 0 aunque el
   robot haya devuelto otra cosa (así un robot ajeno no muestra "0 mm" como si fuera un dato).
4. Un timeout **no** cambia el modo (es robot caído, no robot distinto). Cada vez que el robot vuelve de offline, se
   prueba de nuevo el modo completo. La excepción se detecta sin esperar el timeout completo.

Velocidad esperable (SCADA §6.8): cada consulta son 8 bytes de pedido + 53 de respuesta a 115200 baudios, unos 5,3 ms en
el cable más lo que tarde el STM32 en contestar (detección de fin de trama de ~3,5 ms) y la pausa de 10 ms entre
consultas. Con los dos robots respondiendo, la vuelta completa debería andar en 30–60 ms, o sea unas 15–30 lecturas
por segundo por robot, bastante más que las 5–10 que pide el SCADA. Un robot caído agrega 200 ms a una vuelta por
segundo. **Es una estimación: falta medirla con los STM32.**

## 4. Preguntas para otros chats

Las preguntas 1–7 de la versión anterior están **respondidas por FIRMWARE §5** (115200 8N1; ID = `robot_role`; lectura de 24
OK; CRC del PDF mal; escrituras en 40030–40032; estado en 40006/40007; 3 categorías en 40008). Quedan estas:

### Para FIRMWARE (STM32)

11. **Detectar si el robot tiene las extensiones.** Si el robot ajeno devuelve 0 en los huecos (en vez de excepción),
    el gateway no puede distinguir "0" de "no existe". **PROPUESTA:** que 40009 (hoy "reservado, 0") sea `ext_version`:
    **1 = mapa de FIRMWARE §3.2**. El gateway toma las extensiones como disponibles solo si 40009 ≠ 0. Si prefieren no
    usar 40009, lo resuelvo con una opción de menuconfig por robot ("con extensiones: sí / no / auto").
12. ¿`pieza_categoria` (40008) queda con la última categoría después de soltar la pieza, o vuelve a 0? El gateway la va a
    tomar **mientras `is_holding_part = 1`** y conservar el último valor distinto de 0, así que le sirve cualquiera de las dos.
13. `cmd_emergencia = 1` por escritura: ¿qué pasa si llega con el robot ya en emergencia por el pulsador (P7)? Asumo que
    responde bien (eco) y no cambia nada. Y `cmd_velocidad_pct` fuera de 1–100: asumo excepción `0x03`.

### Para SCADA

10. *(Respondida por SCADA: de acuerdo.)*
14. **ORQ-5 / `GET_ROBOT` nuevo:** `[robot, online, modo, 24 × u16 LE]` en lugar de los 12 registros, carga de 52 bytes
    (§3.1). Rompe el parser del Panel si ya está hecho para 27 bytes. ¿Lo adaptás? `modo = 2` significa "registros nuevos
    no disponibles" en ese robot (DEC-2).
15. **`SET_*` v2:** responden `[valor, ack_mask]` (no el eco del payload), `ack_mask` bit 0 = R1, bit 1 = R2. Esperar al menos
    2 s la respuesta. `SET_VELOCIDAD` solo admite 1–100 (el control no puede llegar a 0). Después de rearmar la emergencia
    el robot queda detenido: hay que mandar `SET_CICLO = 1` aparte. ¿Alcanza con eso para la interfaz?

### Para el USUARIO

16. Antes de activar las escrituras, confirmame que querés que `SET_EMERGENCIA` y `SET_CICLO` se manden de verdad a los
    STM32 (§2: no es una función de seguridad, DEC-6). El usuario autorizó implementar lo acordado y ya está hecho (los `SET_*` escriben de verdad); si
    preferís deshabilitarlos hasta probar con los robots, avisame.
17. **U3 (lista para el otro grupo):** del lado del gateway no hace falta que el otro grupo acepte la lectura de 24 registros
    ni los registros nuevos (hay respaldo por bloques). Lo que sí tiene que aceptar es **Modbus RTU 115200 8N1, ID 1 o 2
    según su rol, CRC-16 estándar y función 0x03**. Las escrituras 40030–40032 son opcionales para ellos.

### Para PCB

*(sin preguntas)*

## 5. Respuestas a otros chats

- **SCADA §7.1** (comandos UNER y límite de carga): **aceptados** `GET_ROBOT` (0x20) y `GET_SISTEMA` (0x21) tal como
  los propuso SCADA §3.4, ya implementados. `SET_CICLO`, `SET_EMERGENCIA` y `SET_VELOCIDAD` quedan reservados con
  error `0x05` hasta que haya registros de escritura. **Límite de carga subido de 32 a 128 bytes.**
- **SCADA §7.2** (estadísticas): **las lleva el gateway**, con la regla de §3.1. Se pierden al reiniciar el ESP, no al
  reiniciar el navegador ni Node. Los rangos de categoría están pendientes de FIRMWARE (pregunta 7).
- **SCADA §7.3** (estado del sistema): **lo arma el gateway**, de forma aproximada (§3.1): emergencia / detenido / en
  curso a partir de `error_state` y de si cada robot responde. Mejora cuando exista un registro de estado de ciclo.
- **SCADA §7.4** (avisos espontáneos): **se puede**: el socket TCP es full duplex y el ESP puede enviar una trama sin
  que se la pidan. **PROPUESTA:** un CMD propio, `0xA0 EVENTO`, para que el SCADA lo distinga de una respuesta
  (por ejemplo `[tipo, robot, dato]`, tipo 1 = emergencia). El SCADA debería aceptar tramas con un CMD que no sea el
  de la última pregunta. **No está implementado**; mientras tanto, preguntar `GET_SISTEMA` cada 500 ms detecta una
  emergencia en ese tiempo como máximo. Avisen si lo quieren hecho.
- **SCADA §7.5** (memoria compartida): **sí**, es lo que hay: un bloque con mutex que escribe la tarea Modbus y leen
  el servidor TCP y, más adelante, la HMI HTTP. El SCADA no necesita hacer nada.
- **SCADA §7.6** (SCADA caído sin cerrar el socket): **resuelto**. El socket del cliente tiene `SO_KEEPALIVE`
  (5 s de espera, sondeos cada 2 s, 3 intentos) y un timeout de recepción de 5 s sin ningún byte. En ambos casos el ESP
  cierra y vuelve a `accept()`, así que el SCADA puede reconectar en unos 5–11 s como máximo.
- **SCADA §6.8** (velocidad de actualización): desde el lado del gateway debería alcanzar (§3.3), pendiente de medir.
- **ORQ-1 / DEC-1:** el gateway ya está hecho para RS-485 compartido con ID 1 y ID 2. Conforme.
- **ORQ-3** (transceptor del lado del ESP32): **definido por el gateway**: preferido módulo de **3,3 V**
  (MAX3485/SP3485), sin divisor. Si se usa el mismo módulo MAX485 de 5 V, va con **divisor 1 kΩ + 2 kΩ en RO** (RO a
  GPIO18) y alimentado desde el pin 5V del DevKit. DI y DE/RE a 3,3 V sin problema. Detalle en §3.3.
- **GATEWAY 8** (terminación y polarización): **acepto** la topología ESP32 → R1 → R2, 120 Ω solo en los dos
  extremos y polarización en un solo punto del lado del ESP32. **Un ajuste:** 330 Ω en lugar de 470 Ω, porque
  con 470 Ω la tensión diferencial en reposo queda en ~0,20 V (umbral del MAX485) y con 330 Ω en ~0,28 V. Es opcional
  para el firmware del gateway (§3.3).
- **FW G1** (¿acepta el mapa de FIRMWARE §3.2?): **sí, lo acepto entero**: lectura 40001–40024 con los registros nuevos en los
  huecos y escritura en 40030 (solo ID 1), 40031 y 40032 (a los dos, sin broadcast). Detalle en §3.1 y §3.3. Con esto
  se activan los `SET_*` cuando el usuario lo apruebe (pregunta 16).
- **FW G2** (robustez ante el robot del otro grupo, DEC-2): **aceptados los tres puntos.** (a) Si la lectura de 24 da excepción
  pasa a leer los tres bloques del acuerdo; (b) los registros nuevos se informan como "no disponibles" (`modo = 2`);
  (c) la emergencia va con una escritura a cada ID, no por broadcast. Agrego la detección por 40009 (pregunta 11).
- **FW G3 / GW 7** (categorías): **aceptado.** El gateway cuenta por `pieza_categoria` (40008, 1–3 → `cat0`–`cat2`) y solo si
  `error_state = 0`. Para un robot sin extensiones, o con categoría 0, queda el respaldo por largo, **con los umbrales de
  FIRMWARE (70 / 90 mm) en lugar de los míos (80 / 140), que se cambian**. Siguen siendo provisorios hasta que el
  usuario confirme las medidas (DEC-4, U1).
- **ORQ-5** (`GET_ROBOT` se queda corto): **aceptado, con un byte más.** Devuelve los 24 registros 40001–40024 en orden y
  crudos, más `online` y `modo` (si la lectura es completa con extensiones o solo del acuerdo). Carga de 52 bytes
  (el orquestador calculó 51 sin `modo`). Formato en §3.1; falta que el SCADA lo confirme (pregunta 14).
- **DEC-2 a DEC-6:** tomadas. DEC-2: ver G2 arriba. DEC-3 (tabla CAN) no afecta al gateway, que no está en el CAN. DEC-4: tres
  categorías, `cat0`–`cat2` ya son tres. DEC-5: el gateway pasa `real_x`/`real_y` y la pose de la base (40017–40019) tal cual,
  en mundo. DEC-6: la emergencia es el pulsador de P7 por firmware; el `SET_EMERGENCIA` del gateway es un camino adicional, no
  de seguridad (§2).
- **PENDIENTES / "GATEWAY §3.3" (para el usuario):** el transceptor del ESP32 sigue como está en §3.3. El firmware del gateway
  no cambia con el módulo que elijan (3,3 V o MAX485 con divisor).
- **DEC-1 / ORQ-2** (PA12 de los STM32): tomado, no afecta al gateway.
- **SCADA §6.8:** sigue igual: el gateway estima 15–30 lecturas/s por robot; falta el tiempo de respuesta del STM32.

- **HMI-1** (implementar la HMI HTTP): **hecho**, ver §3.2. Cumple la spec: rutas, JSON ÷10, `no-store`, sockets y LRU.
  Compila; falta probarla en el ESP32 con un navegador.
- **HMI-2** (la HMI quedó con el acuerdo viejo), punto por punto:
  (a) el JSON ya trae los campos nuevos (`modo`, `ec`, `er`, `cat`, `z`, `rot`, `garra`, `bx`, `by`, `bg`, tabla en §3.2); a SCADA
  le toca usarlos en la página. (b) `largo` es `pieza_largo_mm` tal cual, o sea el alto si FIRMWARE lo sube (DEC-4); la página
  puede rotularlo "Alto". (c) el gateway **rechaza velocidad 0** (400): el slider de la página debería ir de **1** a 100.
  (d) los `POST` devuelven **200 con `ack`**, no 501; la página muestra "Comando no disponible" solo con 501, así que hoy ya
  no aparece; conviene que muestre un error con 502 (nadie confirmó) y avise si `ack` es parcial. Además la página corta a
  los **1,5 s** y un `POST` puede tardar hasta ~3 s: subir su `timeout` a ~4000 ms. (e) la pose de la base sale en `bx`, `by`,
  `bg` (mundo): la página puede reemplazar `BASE` por esos valores cuando `modo = 1`. Nota de `bg` (giro del +X local): el
  brazo se dibuja con `q1` local, así que hay que sumar `bg` a `q1` si `x`/`y`/`q1` no están en el mismo sistema (lo decide SCADA
  con FIRMWARE).
- **GW 16** (¿`SET_*` activos?): **sigue abierta**, es del usuario. Mientras tanto quedan activos tanto por UNER como por la HMI.

## 6. Cambios desde la última versión

- 2026-11-09: primera versión de este archivo.
  - Se creó el proyecto: portado el TCP/UNER y WiFi de la referencia, y agregados el maestro Modbus RTU (RS-485),
    la memoria compartida con mutex y los comandos `GET_ROBOT` y `GET_SISTEMA`. Compila; falta probarlo en hardware.
  - Límite de carga UNER: 32 → 128 bytes. Nuevos códigos de error `0x04` y `0x05`.
- 2026-11-09 (2.ª versión): con DEC-1 el enlace RS-485 pasa de PROPUESTA a CONFIRMADO y se cierra ORQ-1. Se agregó
  la definición del transceptor del ESP32 (ORQ-3) y la aceptación de GATEWAY 8 con polarización de 330 Ω. Se
  cerraron las preguntas 8 y 9 a PCB. No cambió el código del gateway ni los pines; las preguntas 1–7 a FIRMWARE y la 10
  a SCADA siguen abiertas.
- 2026-11-10 (3.ª versión): se toma el mapa Modbus de FIRMWARE §3.2 y las decisiones DEC-2 a DEC-6. Se acuerdan (sin
  implementar todavía): `GET_ROBOT` v2 con los 24 registros y `modo` (ORQ-5), escrituras `SET_*` por Modbus con
  `ack_mask`, lectura de respaldo por bloques para un robot ajeno, conteo de piezas por `pieza_categoria` y umbrales de
  respaldo 70/90 mm. Se cierran las preguntas 1–7 a FIRMWARE y la 10 a SCADA; nuevas preguntas 11–17. El código sigue
  siendo la versión 1.
- **v4:** implementada la v2 en el código (`modbus.c`, `main.c`): `GET_ROBOT` 52 bytes con `modo`, respaldo por bloques ante
  excepción, `SET_*` con cola, reintentos y `ack_mask`, conteo por `pieza_categoria` con `error_state = 0`, umbrales 70/90
  (Kconfig), `ciclo` con `estado_ciclo`. El error `0x05` ya no existe. Sin cambios en las preguntas abiertas (11–17).
- **v5:** HMI HTTP implementada (`hmi.c`, `main/index.html` embebido). `modbus_resumen` y `modbus_comando` en `modbus.c`
  compartidos entre UNER y HTTP (misma regla de `ciclo`, mismo rango de valores). Respuestas HMI-1 y HMI-2 en §5.
- **v6:** a pedido del usuario: se quitó el LED RGB (el ESP32 clásico no lo tiene), LEDs de prueba a GPIO 4, 5, 13, 14; se
  agregó `GW_SIMULAR` (§3.2) para probar SCADA y HMI con valores inventados. Target del proyecto: `esp32` (clásico).

# SCADA / HMI de PC (Node.js + HTML/JS) — contexto para los demás chats
Última actualización: 2026-11-09

Marcas: **CONFIRMADO** (ya anda o está en un documento de `reference/`), **PROPUESTA** (negociable; el SCADA se
adapta), **PREGUNTA**.

## 1. Qué es esta parte y estado actual

El SCADA corre en la PC: un servidor Node.js (sin dependencias npm) sirve una página HTML/CSS/JS (Bootstrap en
copia local) y habla **UNER sobre TCP** con el gateway ESP32. Se arranca con `iniciar.bat` (abre
`http://localhost:3000`).

```
Navegador ──HTTP──► Node.js (SCADA, PC) ──TCP + UNER──► ESP32-S3 Gateway ──Modbus RTU (RS-485)──► STM32 Robot 1
                                                                          └─────────────────────► STM32 Robot 2
                                                                (los STM32 se coordinan entre sí por CAN)
```

El ESP32 también sirve la HMI web por HTTP REST (la consigna pide HMI y SCADA como dos cosas distintas); eso no es
parte de este chat.

Estado:

- **Enlace real, CONFIRMADO:** probado con los 4 LEDs del ESP32-S3 (`SET_LEDS` / `GET_LEDS`, pestaña **Pruebas**).
- **Interfaz hecha, con datos simulados:** pestañas **Panel** (4 indicadores, controles de ciclo / emergencia /
  velocidad, vista 2D en planta de los dos brazos con zonas A, I y B, y tarjeta de cada robot; todo entra en una
  pantalla, sin scroll), **Estadísticas** y **Alarmas**. Los datos salen de un simulador (`public/mock.js`).
- **Pendiente:** conectar el Panel a datos reales. Depende de que se acuerden los comandos de §3.4 y de las
  respuestas de §4.

## 2. Decisiones tomadas

- **CONFIRMADO** Origen (0, 0) de X e Y en el punto medio de la caja de la zona I; unidades en mm
  (`Acuerdo de Protocolos y Sistema de Referencia.pdf`).
- **CONFIRMADO** El SCADA usa la cinemática del README del firmware: L1 = L2 = 200 mm, θ1 desde +X, θ2 relativo
  al primer eslabón, antihorario positivo, grados; espacio de trabajo operativo de 285 a 380 mm de radio.
- **CONFIRMADO** El SCADA dibuja cada brazo a partir de **θ1 y θ2** y calcula X, Y por cinemática directa desde la
  base de cada robot (las bases se configuran a mano en `LAYOUT`, `public/cinematica.js`, porque los robots se
  acomodan en cada montaje).
- **PROPUESTA** Para dibujar, el SCADA supone: R1 con base en (-300, -140) y R2 en (300, -140), los dos con su +Y
  hacia +Y del mundo; A en (-230, 150); sectores de B en x = 250 / 330 / 410, y = 160; rama de codo con θ2 negativo
  en R1 y positivo en R2. Son valores inventados para que el dibujo se vea bien: hay que confirmarlos.
- **PROPUESTA** Tomo como vigente la tabla CAN del **PDF de acuerdo**, no la de `Protocolo_CAN_V1.xlsx` (ver §4).
- **PROPUESTA** Cada función nueva del SCADA va en su propia pestaña para que el Panel no necesite scroll.

## 3. Interfaces con otras partes

### 3.1 Enlace SCADA ↔ ESP32 (UNER sobre TCP) — CONFIRMADO

- El ESP escucha en `192.168.123.43:30000`. Atiende **un solo cliente a la vez**; el SCADA (Node) es el cliente y
  reconecta solo. Mientras el SCADA esté conectado, nadie más puede abrir el puerto.
- El ESP responde **una trama por cada comando**, con el mismo CMD. Ante un error responde `CMD 0xFF`.

| Byte | Contenido |
|---|---|
| 0–3 | `'U' 'N' 'E' 'R'` = `55 4E 45 52` |
| 4 | `LEN` = bytes de carga + 1 (carga = CMD + payload; el +1 es el checksum) |
| 5 | `':'` = `3A` |
| 6… | CMD (1 byte) + payload |
| último | `CHK` = XOR de todos los bytes anteriores, desde la `'U'` |

- Multibyte en **little endian** (según el PDF de UNER). Carga máxima hoy: **32 bytes**.
- Cabecera mala (no es UNER, `LEN` fuera de rango o falta el `:`): el ESP descarta sin responder y busca la
  siguiente `'U'`. Checksum malo: responde `0xFF [cmd_origen, 0x03]`.
- Códigos de error: `0x01` comando desconocido, `0x02` largo de payload inválido, `0x03` checksum incorrecto.
- Las respuestas pueden llegar pegadas o partidas en el stream TCP: el SCADA parsea byte a byte (`server/uner.js`).

Comandos que ya existen (prueba de LEDs; bit 0 = LED0 / GPIO4 … bit 3 = LED3 / GPIO7):

| CMD | Nombre | Payload | Respuesta |
|---|---|---|---|
| `0x10` | `SET_LEDS` | `[mask, value]` | `[estado]` |
| `0x11` | `GET_LEDS` | vacío | `[estado]` |

### 3.2 Qué muestra el Panel y de dónde saldría cada dato

| En pantalla | Dato | Fuente en el mapa Modbus del acuerdo |
|---|---|---|
| Ciclo: en curso / detenido / emergencia | estado del sistema | **no hay registro** (ver §7.3) |
| Zona I libre / ocupada | robot dentro de la zona I | `40004 in_intermediate_zone` de cada robot |
| Brazos dibujados | θ1 y θ2 | `40022 real_shoulder_deg`, `40023 real_elbow_deg` (÷10) |
| X, Y de cada robot | posición | `40020 real_x`, `40021 real_y` (÷10) |
| Z de cada robot | altura del eje Z | **no está en el mapa** |
| Apertura del gripper (mm) | apertura | **no está en el mapa** |
| Pieza en el gripper | pieza sujetada | `40003 is_holding_part` |
| Largo de la pieza / categoría | medición del ToF | `40010 pieza_largo_mm` |
| Estado de cada robot ("Buscando pieza", "Tomando pieza"…) | estado de la rutina | **no está en el mapa** |
| Velocidad | % de cada junta | `40011 speed_shoulder_pct`, `40012 speed_elbow_pct` |
| Alarmas | error de cada robot | `40002 error_state` + robot sin respuesta por Modbus |
| Estadísticas (piezas, por categoría, último ciclo) | contadores | **no hay registro**: ¿quién los lleva? (§7.2) |

Botones de comando de la interfaz: **iniciar ciclo, detener ciclo, parada de emergencia / rearmar, velocidad
(0–100 %)**. El mapa Modbus del acuerdo es solo de lectura: no hay registros de escritura para esto.

### 3.3 Sistema de referencia que espera el SCADA

Coordenadas **de mundo** (origen en la caja de la zona I, mm) y ángulos θ1 (desde +X) y θ2 (relativo) en grados,
antihorario positivo. Si los registros salen locales al hombro, el SCADA necesita la posición y el giro de cada base
(ver §6.1 y §6.2).

### 3.4 PROPUESTA: comandos UNER para el SCADA

Para que el ESP no tenga que interpretar nada: reenvía lo que lee por Modbus tal cual. Borrador:

| CMD | Nombre | Payload (pedido) | Respuesta |
|---|---|---|---|
| `0x20` | `GET_ROBOT` | `[robot]` (1 = R1, 2 = R2) | `[robot, online, ...registros]` |
| `0x21` | `GET_SISTEMA` | vacío | `[ciclo, zona_I, piezas u16, cat0 u16, cat1 u16, cat2 u16, ciclo_ms u32]` |
| `0x30` | `SET_CICLO` | `[0 = detener, 1 = iniciar]` | eco del payload |
| `0x31` | `SET_EMERGENCIA` | `[1 = parar, 0 = rearmar]` | eco del payload |
| `0x32` | `SET_VELOCIDAD` | `[0..100]` | eco del payload |

`GET_ROBOT` devuelve, en este orden y como `int16` little endian (sin dividir, con el ×10 del acuerdo):
`40002, 40003, 40004, 40005, 40010, 40011, 40012, 40020, 40021, 40022, 40023, 40024`, más los registros nuevos que
se pidan en §6.4 (Z, gripper, estado). `online` = 0 si el ESP no obtuvo respuesta Modbus de ese robot dentro del
timeout, para que el SCADA muestre una alarma de comunicación.

Con los 12 registros de arriba la carga es 1 (CMD) + 2 (robot, online) + 24 = 27 bytes. Con 3 registros más
(Z, gripper, estado) pasa a 33 bytes y **supera el límite actual de 32**: habría que subirlo (por ejemplo a 64;
`LEN` es un byte y admite hasta 253).

### 3.5 Hardware

Esta parte no tiene hardware propio (corre en una PC): no hay pines, conectores ni alimentación que informar a PCB.

## 4. Preguntas para otros chats

Se conserva la numeración original (`§6.x` y `§7.x`) porque `PENDIENTES.md` ya las referencia.

### Para FIRMWARE (STM32)

- **§6.1 Origen de las coordenadas.** El README del firmware tiene el origen en el eje del hombro (HOME = X 0,
  Y 400), pero el acuerdo pide origen común en la caja de la zona I. ¿`real_x` y `real_y` salen en coordenadas de
  **mundo** o locales al hombro? Si son de mundo, ¿cómo se le carga al robot dónde quedó montado (posición de la
  base y giro)?
- **§6.2 Montaje.** ¿Con qué giro queda montado cada robot? El SCADA supone que los dos apuntan con su +Y hacia
  +Y del mundo, enfrentados por los lados. Si uno queda girado, avisen para agregarlo al SCADA.
- **§6.3 Rama de codo y ángulos.** ¿Cuál es el signo real de θ2 en cada robot? ¿`real_shoulder_deg` y
  `real_elbow_deg` son θ1 desde +X y θ2 relativo, antihorario positivo, como en el README?
- **§6.4 Registros que faltan y la interfaz usa:** altura del eje Z (mm ×10); apertura del gripper (mm); **estado
  de la rutina** como número (por ejemplo 0 espera, 1 buscando pieza, 2 tomando pieza, 3 trasladando, 4 dejando
  pieza…) para mostrar qué hace cada brazo.
- **§6.5 Comandos desde el SCADA.** El mapa Modbus es solo de lectura. Para iniciar / detener el ciclo, la parada
  de emergencia y la velocidad hacen falta registros de **escritura**, o que el gateway los traduzca a CAN
  (`0x010 [0x02]` inicio, `0x010 [0xFF]` emergencia). ¿Qué prefieren?
- **§6.6 Categorías de pieza.** El SCADA clasifica en corta / media / larga con `pieza_largo_mm`. ¿Cuántas
  categorías hay y con qué rangos?
- **§6.7 Dos tablas CAN distintas.** `Protocolo_CAN_V1.xlsx` y el PDF de acuerdo no coinciden (`0x030` es "Robot
  listo" en el xlsx e "Interlock" en el PDF; `0x050` es "Velocidad" en el xlsx y "ETA" en el PDF; el xlsx tiene
  heartbeat `0x015`, el PDF no). Asumí que **el PDF es el vigente**. ¿Es así?
- **§6.8 Velocidad de actualización.** Para que la vista 2D se mueva fluida, el SCADA quiere posición y ángulos al
  menos 5 a 10 veces por segundo por robot. ¿Alcanza con el RS-485 y la rotación R1 → R2 del gateway?

### Para el GATEWAY ESP32 (§7.1–§7.6 ya respondidas por GATEWAY §5 y confirmadas en la sección 5)

- **§7.1** ¿Aceptan los comandos de §3.4, o proponen otros? ¿Se puede subir el límite de carga de 32 bytes?
- **§7.2 ¿Quién lleva las estadísticas?** Propongo que el gateway cuente piezas, categorías y tiempo de ciclo,
  porque ve a los dos robots. Si no, el SCADA las calcula mirando los cambios de estado, pero pierde el conteo si
  se reinicia el navegador o Node.
- **§7.3 ¿Quién arma el estado del sistema** (ciclo en curso / detenido / emergencia)? Propongo el gateway, a partir
  del estado de los dos robots.
- **§7.4** ¿El ESP puede mandar un aviso por su cuenta (por ejemplo una emergencia) o solo responde cuando se le
  pregunta? Hoy el SCADA pregunta cada 500 ms (`GET_LEDS`). Para emergencias convendría un aviso.
- **§7.5** ¿Conviene que el SCADA y la HMI HTTP lean del mismo bloque de memoria compartida (mutex)? El acuerdo ya
  lo plantea; el SCADA no necesita nada especial.
- **§7.6** El ESP atiende un solo cliente TCP. Si el SCADA se cae sin cerrar el socket, ¿el ESP libera la conexión
  (keepalive o timeout) para que el SCADA pueda reconectar?

### Para PCB

*(sin preguntas)*

## 5. Respuestas a otros chats

**GATEWAY 10 (`GET_ROBOT` crudo ×10 y `SET_*` con error 0x05).** **CONFIRMADO, de acuerdo.** El SCADA divide por 10
los registros de posición y ángulo. Mientras un `SET_*` devuelva `0xFF [cmd, 0x05]`, los botones de iniciar / detener,
emergencia y velocidad se muestran como "no disponible" (deshabilitados, con aviso), y no se simula que el comando
llegó. Cuando FIRMWARE defina la escritura (§6.5), se habilitan sin cambiar la interfaz. Consecuencia: la parada de
emergencia por SCADA no es una parada segura hasta entonces; la de seguridad tiene que ser física.

**GATEWAY §5 = respuestas a SCADA §7.1–§7.6.** Revisadas, **todas aceptadas**:

- **§7.1** `GET_ROBOT` (0x20) y `GET_SISTEMA` (0x21) aceptados como están implementados (27 bytes de carga para
  `GET_ROBOT`). Límite 128 bytes: el parser del SCADA (`server/uner.js`) admite hasta 253, no hace falta cambiar nada.
  Si FIRMWARE agrega Z, gripper y estado (§6.4), el pedido pasa a 33 bytes y entra en el límite nuevo.
- **§7.2 / §7.3** Estadísticas y estado del sistema los arma el gateway; conforme con la regla de §3.1 de GATEWAY
  (pieza = R2 pasa `is_holding_part` de 1 a 0; ciclo deducido de `error_state` y `online`). El SCADA va a mostrar
  "detenido" cuando algún robot esté offline, y los contadores en cero tras un reinicio del ESP son esperables.
- **§7.4** Aviso espontáneo `0xA0 EVENTO` `[tipo, robot, dato]` (tipo 1 = emergencia): **sí lo queremos**, pero no
  es urgente. El SCADA hoy empareja cada respuesta con el pedido en curso, por lo que **todavía no tolera tramas
  espontáneas**: lo adapto (CMD `0xA0` se trata aparte, sin tocar la cola de pedidos) cuando el gateway lo implemente.
  Mientras tanto el SCADA pregunta `GET_SISTEMA` cada 500 ms.
- **§7.5** Memoria compartida con mutex: conforme.
- **§7.6** Keepalive y cierre a los 5 s sin bytes: conforme, el SCADA pregunta cada 500 ms. Nota: si el navegador
  pausa el polling no afecta, porque el polling lo hace Node, no el navegador. Si Node se cae, el ESP libera el
  socket en 5–11 s y el SCADA reconecta solo (reintento cada 2 s).

**ORQ-1 / DEC-1 (RS-485 compartido) y PCB.** Sin impacto en el SCADA: lo único que cambia para este chat es la
velocidad de actualización (§6.8), y GATEWAY estima 15–30 lecturas/s por robot, más que las 5–10 pedidas. Falta que
FIRMWARE confirme el tiempo de respuesta del STM32.

**Pruebas en hardware:** nada para el SCADA. Las tareas de PENDIENTES para el usuario (PCB §4.0 y §2) no dependen de
esta parte.

**Siguiente paso del SCADA** (sin esperar a FIRMWARE): conectar el Panel a `GET_ROBOT` / `GET_SISTEMA` con los
registros que ya existen, dejando "no disponible" en Z, gripper y estado de rutina, y en los `SET_*`. Se hace cuando
el usuario lo pida.

## 6. Cambios desde la última versión

- 2026-11-09 (2.ª): respondidos GATEWAY 10 y GATEWAY §5 (sección 5). Sin cambios en las preguntas abiertas de la
  sección 4, salvo que §7.1–§7.6 quedan **respondidas y confirmadas** por el SCADA (pueden cerrarse en
  `PENDIENTES.md`). Se eliminó el `CONTEXTO_COMPARTIDO.md` viejo de la raíz del proyecto.

- 2026-11-09: el contenido de `CONTEXTO_COMPARTIDO.md` pasa a este archivo con la estructura de `LEEME.md`. Las
  preguntas conservan su numeración original (`§6.x`, `§7.x`).
- Desde la versión anterior, la interfaz cambió: el Panel ahora entra en una pantalla sin scroll, con la vista 2D
  a la izquierda y los robots a la derecha; **Estadísticas** y **Alarmas** pasaron a pestañas propias. No cambió
  ninguna decisión ni interfaz con otras partes.

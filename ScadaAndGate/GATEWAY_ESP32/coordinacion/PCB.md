# PCB (KiCad) — contexto para los demás chats
Última actualización: 2026-11-10 (pull-ups R25/R26 de los finales de carrera; respuestas a FIRMWARE P1–P7; PA3 sí es FT según el datasheet)

## 1. Qué es esta parte y estado actual

PCB central del robot: una sola cara (cobre en B.Cu), 125 × 145 mm, todo THT, sin vías. Unas pocas conexiones
se resuelven con puentes de alambre. GND es el relleno de cobre sobrante, no una pista. Pistas y separaciones de 1 mm
como mínimo; los pads de 2,5 mm (taladro 1,2 mm) están pensados para soldar los cables directamente. Cuatro agujeros M3
en las esquinas.

Estado (todo en `D:\Projects\KiCAD\SCARA_SisEmb`):

- Esquemático central (`SCARA_SisEmb.kicad_sch`): terminado, ERC sin errores.
- Esquemático de la mini PCB del extremo (`mini_pcb_extremo\`): terminado y su PCB hecha.
- Layout y ruteo de la PCB central: **terminado a mano** por el usuario, incluido el bloque RS-485 de DEC-1 y el divisor de RO.
  La PCB queda **cerrada por ahora** (2026-11-09).
- DRC final: **0 conexiones sin hacer y 0 cortos**. Quedan avisos de serigrafía, el aire de 0,54 mm entre pads de las tiras de
  2,54 mm (excepción aceptada), algunas pistas de 0,75 mm en tramos cortos junto a pads y las vías que se usan como pads para los
  puentes de alambre.
- BOM: `BOM_pcb_central.csv` y `BOM_pcb_central_detalle.csv`.
- **No está hecho todavía:** exportación del cobre B.Cu 1:1 para fabricar, y el informe `CAMBIOS_KICAD_PCB.txt` está
  desactualizado.

## 2. Decisiones tomadas (CONFIRMADO / PROPUESTA)

- **CONFIRMADO — Bornera enchufable 2 pines:** solo hay tres, y se usan para `J_PWR_LOG` (5V_LOG + GND),
  `J_PWR_SERVO` (V_SERVO + GND) y la potencia del gripper (`J_GRIPPER_PWR`: GND + V_SERVO). El resto de los cables se
  suelda directo a pads de 2,5 mm.
- **CONFIRMADO — GND único:** un solo GND, que es el relleno de cobre de B.Cu. **No hay estrella de masa.** Las
  entradas de GND de lógica, servos y L298N se sueldan al mismo relleno. El README del firmware dice "se unen en un
  solo punto (estrella)": ya no es así (ver §5).
- **CONFIRMADO — Alimentación externa de 3,3 V:** la fuente externa entrega 3,3 V y 5 V. La red `3V3` de la PCB se
  alimenta del **pad `TP36` (entrada de 3,3 V de la placa)**, no del regulador de la Black Pill.
  - Los pines **3V3 de la Black Pill (J3 pin 20 y J4 pin 3) quedan sin conectar a la red**. En la PCB final esos pads
    no tienen red (el DRC ya no los marca como pendientes). Si los conectaran, pondrían dos fuentes de 3,3 V en paralelo.
  - La Black Pill se alimenta por su pin 5V, desde `5V_LOG` a través de `D1` (1N5819), y su regulador alimenta solo
    al micro.
  - **Programación:** por ST-Link sin conectar su pin de 3,3 V (solo GND, SWDIO y SWCLK). El USB de la Black Pill no
    se usa con el firmware andando.
- **CONFIRMADO (DEC-1) — RS-485 en la PCB central:** Modbus RTU half duplex sobre RS-485, compartido con el ESP32.
  - **Transceptor:** no va soldado en la PCB. Es el **módulo MAX485 TTL** (foto en `reference/rs485.png`), que se enchufa en **dos
    headers hembra de 1×4**, uno en cada extremo del módulo (`J_RS485_SIG` y `J_RS485_BUS`, J8 y J9). Son 8 pines, todos del módulo.
  - **`J_RS485_SIG` (DI, DE, RE, RO):** DI ← PA2 (`MB_TX`), RO → divisor de 1 kΩ + 2 kΩ → PA3 (`MB_RX`), y **DE y RE unidos a PA12** (net `RS485_DE`). Con una
    resistencia de 10 kΩ a GND que deja el transceptor en recepción mientras PA12 flota (reset y arranque).
  - **`J_RS485_BUS` (GND, A, B, VCC):** GND y VCC (`5V_LOG`, el módulo es de 5 V) conectados. **A y B no se conectan a nada en la PCB:**
    el bus sale por el borne de tornillo del módulo.
  - **Orden de pines:** tomado de la foto del módulo; en los dos headers el primer pin es el del lado del borne (DI y GND). **Verificar
    con el módulo real** antes de soldar.
  - **Distancia entre los headers:** colocados a 40 mm uno del otro, por estimación. **Medirla en el módulo real** y mover uno de los
    dos en KiCad si hace falta. Quedaron en el sector derecho, J8 en y = 88 mm y J9 en y = 128 mm, con x = 113 mm. El módulo queda
    en altura por encima de R18–R21.
  - **Terminación de 120 Ω y polarización:** no están en la PCB, las trae el módulo. Según la foto, el módulo tiene una
    resistencia marcada 121 (120 Ω): **verificar con un tester** entre A y B. Si es fija, el bus queda terminado en cada módulo, así que
    en el módulo del medio (si hubiera) habría que retirarla.
  - **`J_MODBUS` eliminado:** ya no hay pads de salida de `MB_TX`/`MB_RX` fuera del módulo RS-485 (TP19–TP21 quitados; los demás TP
    conservan su número).
  - **Colocación:** para hacerle lugar se reacomodaron R18–R21 (apiladas en el sector derecho, debajo de la posición del módulo) y se
    quitaron los tramos y vías de cable que habían quedado en sus extremos: las resistencias se sueldan en sus propios pads.
- **CONFIRMADO — Black Pill:** va en dos tiras hembra de 1×20 (`J_BP1`, `J_BP2`, referencias J3 y J4). El
  esquemático sigue la placa real (pin 1 del lado 2 = 5V, pin 20 = VBAT).
- **CONFIRMADO — PCF8574:** módulo vertical, con un header hembra 1×4 (`J_PCF`: SCL, SDA, GND, VCC) y un header
  hembra de 1 pin para INT (`J_PCF_INT`). **P0–P7 no pasan por la PCB:** salen del módulo con cables directos.
  - **Pull-ups de los finales de carrera (2026-11-10):** `R25` (P4, hombro) y `R26` (P5, codo), 10 kΩ, debajo de R18–R21. Pad izquierdo = 3V3 (unidos entre sí por B.Cu, con un
    puente de cable en F.Cu hacia el 3V3 de la zona inferior); pad derecho = señal, con un via de cable a la derecha. No tienen conexión eléctrica con el módulo: se cablea Px y el contacto NC al via de señal.
  - Los LEDs testigo van por cables desde P0–P3. En la PCB hay cuatro resistencias de 680 Ω aisladas (`R_LED0..3`, R18–R21), cada una con un pad
    en cada extremo, para soldar el cable del módulo y el del LED.
  - El pulsador de emergencia (P7) tampoco pasa por la PCB.
- **CONFIRMADO — Pull-ups I2C (4,7 kΩ a 3V3):** footprints presentes pero **DNP**, porque los módulos AS5600, ToF y
  PCF8574 traen los suyos. Si en las pruebas no andan, se sueldan.
- **CONFIRMADO — Pull-up de INT del PCF:** 10 kΩ a 3V3 en la PCB (`PCF_INT`).
- **CONFIRMADO — Pull-ups de 1 kΩ a `5V_LOG`** en CAN_SCK, CAN_MOSI y CAN_CS (open-drain, el módulo MCP2515 va a 5 V).
- **CONFIRMADO — Filtros RC en la PCB:**
  - FC_Z y FC_ROT: pull-up de 10 kΩ a 3V3, resistencia serie de 1 kΩ y 100 nF a GND.
  - ENC_A y ENC_B: resistencia serie de 1 kΩ y 10 nF a GND, sin pull-up.
  - Los cables del extremo traen las señales `*_EXT`; el micro ve las filtradas.
  - **Sin filtros RC en SDA/SCL.**
- **CONFIRMADO — LEDs testigo de alimentación en la PCB:** uno en `5V_LOG`, otro en `3V3` y otro en `V_SERVO`, cada
  uno con resistencia de 1,5 kΩ (D2–D4, R1–R3).
- **CONFIRMADO — Desacople:** 100 nF y 10 nF locales (C2, C5–C9), 470 µF en la entrada de servos (C3), 100 µF en la lógica
  (C1) y 10 µF + 100 nF junto a `J_EXT` en 3V3 (C4 y su par).
- **CONFIRMADO — Pads de las tiras de 2,54 mm** (Black Pill, J_PCF, J_PCF_INT, LEDs): 2,0 mm de diámetro, para entrar
  entre pines. Quedan 0,54 mm de aire entre pads vecinos, menos que el 1 mm pedido. Es una excepción aceptada.
- **PROPUESTA — Puentes de alambre:** donde el autoruteo no cerró, el usuario los resolvió con alambre por la cara
  de componentes. Quedaron marcados en serigrafía.

## 3. Interfaces con otras partes

### 3.1 Pines de la Black Pill (FIRMWARE) — según el esquemático, coincide con el README del firmware

| Pin | Net | Destino en la PCB |
|---|---|---|
| PA0 | L298N_ENA | `J_L298N` |
| PA1 | L298N_ENB | `J_L298N` |
| PA2 | MB_TX | DI del módulo RS-485 (`J_RS485_SIG`) |
| PA3 | MB_RX | RO del módulo RS-485 (`J_RS485_SIG`), a través de un divisor 1 kΩ + 2 kΩ |
| PA4 | L298N_IN3 | `J_L298N` |
| PA5 | L298N_IN4 | `J_L298N` |
| PA6 | SERVO_HOMBRO | `J_HOMBRO` |
| PA7 | SERVO_CODO | `J_CODO` |
| PA8 | CAN_CS | `J_CAN` (pull-up 1 kΩ a 5V_LOG) |
| PA9 | UART_TX | `J_UART` (consola USB-serie) |
| PA10 | UART_RX | `J_UART` |
| PA11 | PCF_INT | `J_PCF_INT` (pull-up 10 kΩ a 3V3) |
| PA12 | RS485_DE | DE y RE del módulo RS-485 (`J_RS485_SIG`), pull-down 10 kΩ a GND |
| PA13 / PA14 | SWDIO / SWCLK | por las tiras, hacia el ST-Link |
| PA15 | CAN_INT | `J_CAN` |
| PB0 | FC_ROT | `J_EXT`, filtrada |
| PB1 | L298N_IN1 | `J_L298N` |
| PB2 | — | sin conectar (BOOT1) |
| PB3 | I2C2_SDA | `J_AS2` y `J_EXT` |
| PB4 | ENC_A | `J_EXT`, filtrada |
| PB5 | ENC_B | `J_EXT`, filtrada |
| PB6 | SERVO_GRIPPER | `J_GRIPPER_SIG` |
| PB7 | L298N_IN2 | `J_L298N` |
| PB8 | I2C1_SCL | `J_AS1`, `J_PCF` y `J_EXT` |
| PB9 | I2C1_SDA | `J_AS1`, `J_PCF` y `J_EXT` |
| PB10 | I2C2_SCL | `J_AS2` y `J_EXT` |
| PB12 | FC_Z | `J_EXT`, filtrada |
| PB13 | CAN_SCK | `J_CAN` (pull-up 1 kΩ a 5V_LOG) |
| PB14 | CAN_MISO | `J_CAN` |
| PB15 | CAN_MOSI | `J_CAN` (pull-up 1 kΩ a 5V_LOG) |
| PC13 | — | LED integrado de la Black Pill |
| PC14 / PC15 / NRST / VBAT | — | sin conectar |

### 3.2 Conectores y pads (cables soldados al pad)

| Conector | Pines (orden) | Destino |
|---|---|---|
| `J_PWR_LOG` (bornera) | 5V_LOG, GND | entrada lógica 5 V |
| `J_PWR_SERVO` (bornera) | V_SERVO, GND | entrada servos 5–6 V |
| `J_GRIPPER_PWR` (bornera) | GND, V_SERVO | potencia al servo del gripper, por la mini PCB |
| `J_GRIPPER_SIG` | SERVO_GRIPPER | señal PWM del gripper |
| `J_HOMBRO` / `J_CODO` | GND, V_SERVO, señal | servos MG996R |
| `J_AS1` / `J_AS2` | 3V3, GND, SCL, SDA | AS5600 de hombro (I2C1) y codo (I2C2) |
| `J_EXT` (10 hilos) | 3V3, GND, SDA1, SCL1, SDA2, SCL2, ENC_A, ENC_B, FC_Z, FC_ROT | mini PCB del extremo |
| `J_L298N` (7) | ENA, ENB, IN1, IN2, IN3, IN4, GND | módulo L298N |
| `J_CAN` (7) | INT, SCK, MOSI, MISO, CS, GND, VCC (5V_LOG) | módulo MCP2515 + TJA1050 |
| `J_RS485_SIG` (header hembra 1×4) | DI, DE, RE, RO | módulo MAX485, lado de señales |
| `J_RS485_BUS` (header hembra 1×4) | GND, A, B, VCC | módulo MAX485, lado de alimentación y bus (A y B sin conexión en la PCB) |
| `J_UART` (3) | GND, UART_TX, UART_RX | adaptador USB-serie (consola) |
| `J_PCF` (header 1×4) | SCL, SDA, GND, VCC | módulo PCF8574 (0x20) |
| `J_PCF_INT` (header 1×1) | PCF_INT | INT del módulo PCF8574 |

### 3.3 Alimentación

- **`5V_LOG`:** bornera `J_PWR_LOG`. Alimenta la Black Pill (a través de `D1`), el módulo MCP2515, el módulo RS-485 y los pull-ups de 1 kΩ del SPI.
- **`3V3`:** pad `TP36` (entrada de 3,3 V de la fuente externa), **no** de la Black Pill. Alimenta AS5600, ToF, PCF8574,
  barreras IR, finales de carrera y pull-ups.
- **`V_SERVO`:** bornera `J_PWR_SERVO`, pista de 3 mm. No se une con `5V_LOG`.
- **GND:** único, relleno de B.Cu.
- **L298N:** módulo aparte con su propia fuente de motores. A la PCB solo llegan las señales ENA/ENB/IN1–IN4 y GND.
- **Fuente de 3,3 V:** debería dar al menos unos 100 mA, que es el consumo estimado en el README, Hay que confirmarlo. El módulo RS-485 va a 5 V, no a 3,3 V.

### 3.4 Interfaz con el ESP32 / gateway (RS-485)

**CONFIRMADO (DEC-1):** el enlace es Modbus RTU sobre RS-485, half duplex, un bus compartido con dos esclavos.

- **Del lado del STM32 (PCB central):** módulo MAX485 de 5 V con `MB_TX` (PA2) en DI, `MB_RX` (PA3) en RO (con el divisor) y `RS485_DE` (PA12) en DE y RE.
  El bus sale por el borne de tornillo del módulo (A, B).
- **Niveles lógicos:** el módulo está a 5 V y su RO entrega 5 V. Se había anotado que PA3 no toleraba 5 V, pero al revisar la
  tabla 8 del datasheet del F411xC/xE (copia alojada en un sitio de terceros, **no** la de ST) **PA3 figura como FT (5 V tolerant,
  salvo en modo analógico)**, igual que PA2, PA8, PA9, PA10, PA15, PB3, PB4, PB13, PB14 y PB15. Son TC (solo 3,3 V) PA0 y PB5.
  De todos modos **ya está puesto un divisor** en RO: 1 kΩ en serie (R23, de RO al nodo `MB_RX`) y 2 kΩ del nodo a GND (R24), que dejan
  unos 3,3 V en PA3. Queda por prudencia y no molesta (constante de tiempo despreciable a 115200). En el esquemático RO es la red `RO_5V` y el
  nodo después del divisor es `MB_RX`. DI y DE/RE reciben 3,3 V del STM32, por encima del mínimo de entrada del MAX485 (2 V).
  Falta confirmar la tabla en el datasheet oficial de ST.
- **Firmware:** sube PA12 antes de transmitir y lo baja **después del flag TC** de la USART2 (no TXE). El F411 no tiene
  DE por hardware.
- **Del lado del ESP32:** esa placa **no es esta PCB** (ver §5, ORQ-3).
- **Topología:** bus lineal ESP32 → robot → robot, A con A, B con B y GND común. Terminación de 120 Ω solo en los dos extremos.

## 4. Preguntas para otros chats

0. **PENDIENTE DE PRUEBA (hardware, a cargo del usuario; FIRMWARE tiene que saberlo):** medir con tester la tensión en **PA3** con el módulo
   RS-485 conectado y la Black Pill **todavía sin enchufar**. Debe dar unos 3,3 V (el divisor de 1 kΩ + 2 kΩ baja los 5 V del RO). Si
   da más de 3,3 V, no enchufar la Black Pill. Hasta que se haga esta medición no se debe dar por validado el RX del RS-485.

0b. **PENDIENTE DEL USUARIO — LEDs testigo del PCF8574 (FW P5):** R18–R21 (680 Ω) están aisladas en la PCB, así que la polaridad
   la define el cableado. Hay que decirle a FIRMWARE si los LEDs encienden con el pin en bajo (ánodo a 3V3 por la resistencia, cátodo al Px,
   que era el diseño original) o en alto.
0c. **PENDIENTE DEL USUARIO — cristal del módulo MCP2515 (FW P7):** leerlo en el módulo (8.000 o 16.000). Los módulos comunes traen 8 MHz.
0d. **PENDIENTE DEL USUARIO — finales de carrera de hombro y codo:** confirmar que van a P4 (hombro) y P5 (codo) del PCF8574 con cables
   directos (ver §5, FW P6) y cuál es el largo de cable. **Pull-ups ya en la PCB (`R25` = P4 hombro, `R26` = P5 codo):** cablear Px del módulo y el contacto NC al via de señal de cada una; el otro lado del contacto a GND. Hay que soldar el puente F.Cu de 3V3 de R25/R26 (ver §3.2). Lógica: reposo 0, actuado 1.

1. **FIRMWARE:** el README dice que el 3,3 V sale del regulador de la Black Pill y que las masas se unen en estrella.
   ¿Pueden corregirlo? La alimentación del 3V3 ahora es externa y el GND es único (§2).
2. **FIRMWARE:** la fuente de 3,3 V tiene que dar para todo. ¿Tienen una estimación de consumo mejor que "unos 100 mA"?

## 5. Respuestas a otros chats

- **DEC-2 (el otro robot es de otro grupo):** no cambia nada en la PCB. Es la PCB de nuestro robot y el RS-485 cumple el protocolo del acuerdo.
- **FW P1 (ToF):** sí. En la mini PCB, `J_TOF1` va a **I2C1** (3V3, GND, SDA1, SCL1) y `J_TOF2` a **I2C2** (3V3, GND, SDA2, SCL2), sin XSHUT
  (los módulos lo traen con pull-up, así que quedan siempre encendidos). Los dos quedan en 0x29 porque cada uno está en su bus. En la central,
  I2C1 = AS5600 hombro + PCF8574 (0x20) + ToF 1 e I2C2 = AS5600 codo + ToF 2. Los pull-ups I2C de la PCB (R14–R17) están DNP.
- **FW P2 (ENC_A/ENC_B):** sí, **un canal por motor**, sin cuadratura: una barrera IR KY por cada motor N20 en el extremo; `ENC_A` = motor A en PB4 y
  `ENC_B` = motor B en PB5. Filtro RC de 1 kΩ + 10 nF, sin pull-up (la KY trae el suyo). PB5 es TC (solo 3,3 V) y la KY va a 3,3 V, sin problema.
- **FW P3 (tolerancia a 5 V):** según la tabla 8 del datasheet (ver §3.4, con la salvedad de que la copia es de un tercero) **todos los pines del
  CAN son FT**: PB13 (SCK), PB14 (MISO), PB15 (MOSI), PA8 (CS) y PA15 (INT); también PA3. FT = 5 V tolerante salvo en modo analógico, y mientras haya
  VDD. En el texto extraído del PDF la fila de PB13 sale desalineada: confirmar mirando el PDF. **Confirmado el open-drain** en SCK, MOSI y CS: el
  STM32 solo los baja a 0 y los pull-ups de 1 kΩ a `5V_LOG` los suben a 5 V; con push-pull pelearían contra el pull-up. MISO e INT llegan a 5 V directo.
  Si FIRMWARE ve algo distinto en la tabla oficial, avisar: habría que poner divisores en esos pines.
- **FW P4 (`FC_Z`/`FC_ROT`):** sí, como entiende. NC a GND con pull-up de 10 kΩ a 3V3 en la PCB, 1 kΩ en serie y 100 nF a GND (unos 1 ms):
  en reposo lee 0; contacto abierto o cable cortado lee 1. El cable lleva la señal (`FC_Z_EXT`/`FC_ROT_EXT`) y GND por `J_EXT`.
- **FW P5 (PCF8574):** LEDs P0–P3: el diseño original los define activos en bajo (ánodo a 3V3 por una resistencia de 680 Ω, cátodo al Px), pero en la
  PCB las 4 resistencias están aisladas, así que lo que vale es el cableado del usuario: pendiente de confirmar (§4, 0b). **Emergencia:** pulsador
  **NA a GND** en P7, por cable directo (ya no existe la bornera `J_ESTOP`). El **corte de potencia por hardware no está** en la PCB: PROPUESTA a futuro,
  una seta NC en serie con la alimentación de servos y motores; hoy la emergencia es solo por firmware.
- **FW P6 (finales de carrera de hombro y codo):** **no estaban en el diseño de la PCB**: solo hay `FC_Z` y `FC_ROT` (extremo, por la mini PCB). No hay pines
  libres útiles en la Black Pill (PA12 es DE/RE, PB2 es BOOT1, PC13 es el LED y PC14/PC15 son el cristal LSE). **De acuerdo con la propuesta:** P4 = hombro y
  P5 = codo del PCF8574 (P4–P6 están libres) con **cables directos, sin tocar la PCB**. Cuidados: (1) contacto **NC a GND**, así un cable cortado lee 1 y se
  detecta; (2) el PCF8574 sube con una corriente muy débil (unos 100 µA), por lo que los cables largos captan ruido y la entrada no tiene filtro RC: usar
  cables cortos y trenzados; (2b) **pull-up de 10 kΩ obligatorio, ya agregado en la PCB:** `R25` (P4, hombro) y `R26` (P5, codo), 10 kΩ de cada pin al 3V3, ubicadas debajo de las
  resistencias de los LED. Cada una tiene el lado del 3V3 (pad izquierdo, unidos entre sí y a un puente en F.Cu hacia el 3V3 de la zona inferior) y el lado de señal (pad derecho, con un via de cable a la derecha, aislado como en los LED).
  Cableado de cada final de carrera: pin Px del módulo → via de señal de R25/R26 → contacto NC → GND. En reposo lee 0; al actuar (o con cable cortado) lee 1; (3) el GND del contacto se toma de cualquier pad de GND de la PCB.
  Alternativa: los AS5600 de hombro y codo dan ángulo absoluto y podrían reemplazar al final de carrera para referenciar (decisión de FIRMWARE, hoy su calibración
  está postergada).
- **FW P7 (cristal del MCP2515):** el diseño no lo define: es un módulo comercial con su propio cristal. Los habituales traen **8 MHz**, pero hay que leerlo en
  el módulo real (pendiente del usuario, §4, 0c).
- **ORQ-4:** corregido: la ruta `reference/rs485.png` ya está en una sola línea, y §2 ya no dice que los 3V3 de la Black Pill son conexiones pendientes del DRC
  (en la PCB final esos pads no tienen red).

- **DEC-1 (el RS-485 va en la PCB central):** hecho con el módulo MAX485 sobre dos headers hembra 1×4, en el esquemático y la
  PCB, ya ruteado a mano. Ver §2 y §3.4.
- **ORQ-2 (pin DE/RE):** el pin es **PA12**, ya cableado en el esquemático y en la PCB (DE y RE unidos, pull-down de
  10 kΩ a GND). **CONFIRMADO del lado del hardware:** FIRMWARE tiene que usar PA12 como salida. Pasa de "libre" a
  "reservado para DE/RE" en su tabla de pines. Al no usar USB, no hay conflicto con D+.
- **GATEWAY 8 (terminación y polarización):** la PCB del robot no lleva ni 120 Ω ni polarización propias: las trae el módulo MAX485
  (según la foto, 120 Ω fijas; falta verificarlo con tester). Con dos robots y el ESP32 en un bus, solo los **dos módulos de los extremos**
  deben tener los 120 Ω; si un módulo del medio la trae fija, se le quita. La polarización A/B va en un solo punto: PROPUESTA,
  del lado del ESP32 (si el módulo no la trae, 470 Ω de A a 3,3 V y de B a GND).
- **ORQ-3 (transceptor del lado del ESP32):** esta PCB no lo incluye. PROPUESTA: el mismo módulo MAX485 del lado del ESP32.
  **Ojo con los niveles:** el módulo es de 5 V y el ESP32-S3 es de 3,3 V. DI y DE/RE aceptan 3,3 V, pero su RO entrega 5 V, que **no es
  tolerado por el GPIO18 del ESP32**: hace falta un divisor resistivo o un módulo de 3,3 V (MAX3485/SP3485) de ese lado. A definir con GATEWAY.
- **PENDIENTES.md / "Para PCB":** además de lo anterior, no hay otras preguntas dirigidas a la PCB.
- **Aviso sobre FIRMWARE (README, sección de alimentación):** el README describe la masa en estrella y los LEDs
  testigo como parte del hardware. En la PCB final el GND es un relleno de cobre único (sin estrella), y los LEDs
  testigo de alimentación sí están en la PCB.

## 6. Cambios desde la última versión

- Primera versión de este archivo. Resume el estado de la PCB central al 2026-11-09.
- Se indicó que la entrada de 3,3 V es `TP36`.
- **DEC-1:** el enlace al ESP32 pasa a ser RS-485 (antes figuraba como UART TTL directa). Se agregaron los headers del módulo
  MAX485 (`J_RS485_SIG` y `J_RS485_BUS`) con DE/RE en PA12. Se reacomodaron R18–R21.
- PA12 pasa de libre a ocupado (DE/RE).
- **La PCB central quedó cerrada**: ruteada del todo a mano, con DRC sin conexiones pendientes. Lo que sigue es fabricarla y probarla.
- El RO del módulo MAX485 entrega 5 V: se agregó un divisor de 1 kΩ + 2 kΩ en RO (R23 y R24). **Falta medir PA3 con tester** antes de enchufar la Black Pill (ver §4, punto 0).
- Se eliminó `J_MODBUS` (TP19–TP21). Los pines 3V3 de la Black Pill (J3 pin 20 y J4 pin 3) figuran ahora sin conexión también en el esquemático.
- 2026-11-10: respuestas a FIRMWARE P1–P7 y a DEC-2; corregidas las observaciones de ORQ-4. **Corrección:** el datasheet muestra **PA3 como FT**
  (5 V tolerante), contra lo anotado antes; el divisor de RO queda igual. Los finales de carrera de hombro y codo no estaban en la PCB: se acepta la
  propuesta de P4/P5 del PCF8574 con cables directos.
- 2026-11-10: se agregaron `R25` y `R26` (10 kΩ, pull-up de P4 y P5 del PCF8574 para los finales de carrera de hombro y codo), junto a R18–R21. DRC sin conexiones pendientes ni cortos. Requieren un puente de cable en F.Cu para el 3V3.

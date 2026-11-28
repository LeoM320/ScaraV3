# Sistema SCARA v3: dos robots coordinados por CAN, supervisados por Modbus RTU

> Documento fuente para armar la presentación. Cada sección `##` es un bloque de la
> presentación y cada `###` una diapositiva (o un grupo de diapositivas). Los valores
> numéricos salen del código del repositorio (fecha de corte: 26/11/2026). Lo que todavía no
> se probó en el hardware está marcado como **[sin probar]**.

---

## 0. Índice

1. Objetivo y alcance
2. Arquitectura del sistema
3. Hardware: la PCB nueva y el mapa de pines
4. Firmware del STM32: organización
5. Firmware del STM32: inicialización de periféricos
6. Firmware del STM32: interrupciones y tareas de fondo
7. Brazo: servos, encoders, lazo de control y cinemática
8. Extremo: barra del gripper con dos motores
9. Seguridad: finales, emergencia y watchdog
10. Máquina de estados general y ciclo automático
11. Rutina de toma de la pieza con el sensor TOF
12. Comunicación entre robots: CAN
13. Comunicación con la supervisión: Modbus RTU
14. Consola de depuración y protocolo UNER
15. Gateway ESP32-S3
16. Página web única: HMI y SCADA
17. Servidor SCADA (Node.js) y simulador
18. Buenas prácticas aplicadas
19. Estado de las pruebas y pendientes
20. Glosario

---

## 1. Objetivo y alcance

### 1.1 Qué hace el sistema
- Dos robots SCARA de dos eslabones (200 mm + 200 mm) trabajan en una misma celda.
- Cada robot **toma** una pieza en su punto **A** y la **deja** en su punto **B**, una y otra vez.
- La **zona intermedia (I)** es donde se pasan la pieza: es el punto B del robot maestro y
  el punto A del robot esclavo.
- Los robots se coordinan entre sí por **bus CAN** (interlock de la zona intermedia y aviso de
  pieza disponible/tomada).
- Un **gateway ESP32-S3** es maestro **Modbus RTU** sobre **RS-485**: lee el estado de los dos
  robots y les escribe comandos.
- El gateway ofrece:
  - una **HMI web** por su propio WiFi (punto de acceso), para visualización **y control**;
  - un servidor **TCP** para el **SCADA** (PC con Node.js), solo **visualización**.
- La HMI y el SCADA son **la misma página web**, con un botón para cambiar de modo, y se
  adapta a celulares.

### 1.2 Requisitos de diseño que se pidieron
- STM32 programado **solo con CMSIS y registros** (sin HAL, sin libm).
- Código **modular por funcionalidad**, cada archivo agrupado por bloques (datos,
  funcionalidad, comprobación de errores, watchdog, API).
- Comentarios **Doxygen**.
- **Inicialización de periféricos detallada**.
- **Máquina de estados general** pensada para el comportamiento de CAN y Modbus.
- Procedimientos sencillos, sin funciones ni variables innecesarias.
- Mantener la **consola de texto (microrl)** por la UART del conector P2, ahora con protocolo
  **UNER**, para depurar el hardware de la PCB nueva.

### 1.3 Decisiones de comunicación acordadas
| Enlace | Medio | Parámetros |
|---|---|---|
| Robot ↔ robot | CAN (MCP2515) | 500 kbit/s, ids estándar de 11 bits, cristal de 8 MHz, 120 Ω en cada extremo del bus |
| Gateway ↔ robots | Modbus RTU sobre RS-485 | 115200 baudios, 8E1 (8 datos, paridad par, 1 stop) |
| Gateway ↔ nuestro STM32 (depuración) | UART directa, tramas UNER | 115200 8N1, GPIO17/18 del ESP ↔ PB7/PB6 del STM32 |
| Gateway ↔ SCADA | TCP, tramas UNER | puerto 30000 |
| Navegador ↔ gateway / SCADA | HTTP REST | puerto 80 (ESP) / 3000 (Node) |

Las guías de la cátedra (Modbus y CAN) se tomaron como base, no como verdad absoluta: el
protocolo se implementó siguiéndolas pero adaptado a lo que convenía al proyecto.

---

## 2. Arquitectura del sistema

### 2.1 Diagrama general

```mermaid
flowchart LR
  subgraph Celda
    R1["Robot 1<br/>STM32F411<br/>(nuestro)"]
    R2["Robot 2<br/>(otro grupo)"]
    R1 <-- "CAN 500 kbit/s<br/>interlock + sync" --> R2
  end
  GW["Gateway ESP32-S3"]
  GW -- "Modbus RTU / RS-485<br/>115200 8E1" --> R1
  GW -- "Modbus RTU / RS-485" --> R2
  GW -- "UART UNER 115200<br/>(consola, depuración)" --> R1
  CEL["Celular / notebook<br/>HMI (control)"] -- "WiFi AP Red1<br/>HTTP :80" --> GW
  PC["PC SCADA<br/>Node.js :3000"] -- "WiFi STA<br/>TCP UNER :30000" --> GW
  NAV["Navegador<br/>modo SCADA"] -- "HTTP :3000" --> PC
```

### 2.2 Responsabilidades
| Componente | Responsabilidad |
|---|---|
| STM32 (cada robot) | Control del brazo y del extremo, seguridad, ciclo automático, esclavo Modbus, nodo CAN, consola |
| CAN | Coordinación en tiempo real entre robots: quién ocupa la zona intermedia y en qué estado está la pieza |
| ESP32 | Maestro Modbus (único dueño del bus RS-485), servidor web, servidor TCP del SCADA, puente a la consola |
| Página web | Decodifica los registros, dibuja la celda, muestra alarmas y, en modo HMI, manda comandos |
| Servidor SCADA | Traduce la API REST a tramas UNER por TCP; sirve la misma página |

### 2.3 Por qué dos buses distintos
- **CAN** entre robots: multimaestro, con arbitraje y detección de errores por hardware; el
  interlock tiene que funcionar aunque la supervisión (ESP32) se caiga.
- **Modbus RTU** hacia la supervisión: maestro/esclavo, estándar industrial, simple de
  depurar; el robot sigue funcionando si el gateway no está.

---

## 3. Hardware: la PCB nueva y el mapa de pines

### 3.1 Componentes de cada robot
- **Microcontrolador:** STM32F411CEU6 (Black Pill), Cortex-M4F a **100 MHz**, cristal de 25 MHz.
- **Servos** de hombro, codo y gripper (PWM de 50 Hz).
- **Encoders magnéticos AS5600** (12 bits, 0..4095) en hombro y codo, por I2C.
- **Finales de carrera** de hombro y codo (entradas directas) y del extremo (axial y de giro,
  por el expansor PCF8574).
- **Expansor de E/S PCF8574** (I2C): botón de emergencia (P7), finales del extremo (P4 axial,
  P5 giro), LEDs (P0..P3). Su salida INT va a PA15.
- **Dos motores N20** con **puente L298N** que mueven la barra del gripper (subir/bajar y girar),
  cada uno con un **sensor óptico KY** de ranuras (disco de 30 ranuras).
- **Dos sensores de distancia TOF200C (VL53L0X)**, uno por bus I2C.
- **Transceptor RS-485 MAX485** (Modbus).
- **Módulo CAN MCP2515** (5 V, cristal de 8 MHz) por SPI.

### 3.2 Mapa de pines del STM32
| Pin | Función | Configuración |
|---|---|---|
| PC13 | LED de la placa | salida, activo en bajo |
| PB6 / PB7 | USART1 TX / RX (conector P2, al ESP32) | AF7; RX con pull-up |
| PA11 / PA12 | USART6 TX / RX (MAX485) | AF8; RX llega por un divisor 1k/2k desde 5 V |
| PA10 | DE y /RE del MAX485 | salida, en bajo = escucha; 10k a GND en la placa |
| PA6 / PA7 | servo hombro / codo | AF2, TIM3_CH1 / TIM3_CH2 |
| PB0 | servo gripper | AF2, TIM3_CH3 |
| PA0 / PA1 | ENA / ENB del L298N | AF1, TIM2_CH1 / TIM2_CH2 (PWM ~1 kHz) |
| PA2..PA5 | IN1..IN4 del L298N | salidas, en bajo (motores sueltos) |
| PB4 / PB5 | sensores KY motor A / B | entradas con pull-up, muestreadas cada 1 ms |
| PB8 / PB9 | I2C1 SCL / SDA (AS5600 hombro, tof1, PCF8574) | AF4, open-drain con pull-up |
| PB10 / PB3 | I2C2 SCL / SDA (AS5600 codo, tof2) | AF4 / AF9, open-drain con pull-up |
| PB2 / PB1 | final hombro / codo | entradas con pull-up (1 = pulsado) |
| PA15 | INT del PCF8574 | entrada con pull-up, EXTI15 por flanco de bajada |
| PA8 | CS del MCP2515 | salida open-drain (1k a 5 V en la placa) |
| PB13 / PB15 | SCK / MOSI del MCP2515 | AF5 open-drain (1k a 5 V en la placa) |
| PB14 | MISO del MCP2515 | AF5 (pin tolerante a 5 V) |
| PB12 | INT del MCP2515 | entrada, se mira desde el loop |
| PA13 / PA14 | SWD (ST-Link) | sin tocar |

### 3.3 Detalles de hardware que se resolvieron
- **PB2 es BOOT1** y la Black Pill le pone 10 kΩ a GND. Con el pull-up de 10k del final de
  hombro, pulsado quedaba en ~1,6 V (no se leía como 1). Se cambió **R27 a 2k2**: pulsado
  queda en ~2,5 V (verificado en simulación con Falstad).
- **MCP2515 a 5 V con un micro de 3,3 V:** CS, SCK y MOSI se manejan **open-drain** con
  pull-up de 1k a 5 V en la placa (los pines del F411 son tolerantes a 5 V), así el MCP2515
  ve un alto válido.
- **RX del MAX485** (salida de 5 V) entra al micro por un divisor 1k/2k.
- **DE/RE del MAX485** con 10k a GND: si el micro no lo maneja (reset), el transceptor escucha
  y no ocupa el bus.
- **PA15** arranca como JTDI (JTAG): el firmware lo pasa a entrada para la INT del PCF8574.

### 3.4 Pines del ESP32-S3 (gateway)
| GPIO | Función |
|---|---|
| 4 | TX hacia el transceptor RS-485 (DI) |
| 5 | RX desde el transceptor RS-485 (RO) |
| 6 | DE/RE del transceptor (lo maneja la UART en modo RS-485) |
| 17 | TX hacia PB7 del STM32 (consola UNER) |
| 18 | RX desde PB6 del STM32 |

Los GPIO 4 y 5 antes eran LEDs de prueba; se quitaron porque ahora son del RS-485.

---

## 4. Firmware del STM32: organización

### 4.1 Módulos (un archivo por funcionalidad)
| Archivo | Qué hace |
|---|---|
| `perifericos.c` | reloj a 100 MHz e inicialización de todos los periféricos |
| `consola.c` | consola de texto (microrl) por USART1 y tabla de comandos |
| `uner.c` | tramas UNER del ESP32 por la misma USART1 (consola remota) |
| `modbus.c` | esclavo Modbus RTU por RS-485 (USART6 + MAX485) |
| `registros.c` | mapa de registros 40001..40064 que lee y escribe Modbus |
| `can.c` | enlace CAN con el otro robot (MCP2515 por SPI2) |
| `ciclo.c` | máquina de estados general y ciclo automático de toma y dejado |
| `brazo.c` | servos, encoders AS5600, lazos de hombro y codo, recorridos, homing |
| `cinematica.c` | cinemática directa e inversa (seno, coseno y atan2 propios, sin libm) |
| `extremo.c` | motores de la barra del gripper (subir, bajar, girar) |
| `tof.c` | sensores de distancia VL53L0X |
| `seguridad.c` | finales, botón de emergencia (PCF8574), paradas y watchdog |
| `config.c` | configuración guardada en flash |
| `i2c.c` | driver de I2C1 e I2C2 (maestro, 100 kHz) |
| `sistema.c` | ayudas para leer y escribir números |
| `main.c` | interrupciones, tareas de fondo y `main()` |

### 4.2 Organización interna de cada archivo
Cada `.c` está agrupado en bloques marcados con comentarios separadores:
- **Datos** (variables del módulo, `static` si no se exportan).
- **Funcionalidad** (lo que hace el módulo).
- **Comprobaciones / errores** (validaciones, paradas, timeouts).
- **API** (funciones que usan otros módulos).
- **Comandos de consola** del módulo.

Ejemplo `seguridad.c`: lectura de finales y PCF8574 → atención de paradas → emergencia →
watchdog.

### 4.3 Tamaño
- Código: **59 468 bytes** de flash (text), 356 de datos, 4 688 de RAM (bss).
- La flash se limita a 384 KB en el linker: el sector 7 queda para la configuración.

---

## 5. Firmware del STM32: inicialización de periféricos

### 5.1 Reloj (`reloj_100mhz`)
1. Regulador en **escala 1** (obligatorio para pasar de 84 MHz).
2. Enciende el **HSE** (cristal de 25 MHz) y espera que se estabilice.
3. **PLL:** 25 MHz / M(25) = 1 MHz → × N(200) = 200 MHz → / P(2) = **100 MHz**.
   Q = 5 deja la salida de 48 MHz (USB, sin uso) en 40 MHz, por debajo de su máximo.
4. Flash con **3 wait states**, prefetch y cachés, **antes** de subir el reloj.
5. Buses: AHB = 100 MHz, **APB1 = 50 MHz** (su máximo), APB2 = 100 MHz.
   Los timers de APB1 reciben el doble: 100 MHz.
6. `SystemCoreClockUpdate()`.

### 5.2 Orden de inicialización (`perifericos_iniciar`)
El orden está pensado para que **nada se mueva al encender**:
1. **Relojes** de GPIOA/B/C, TIM2, TIM3, I2C1, I2C2, SPI2, USART1, USART6, SYSCFG.
2. **Salidas en estado seguro:** LED apagado, motores sueltos (IN en bajo, PWM 0 %), servos
   sin pulso, DE del RS-485 en bajo.
3. **Buses:** USART1, USART6, I2C1/I2C2, SPI2.
4. **Entradas e interrupciones:** finales, INT del PCF8574 (EXTI15).
5. Después, en `main()`: configuración de flash, TOF, CAN, consola y **watchdog al final**.

### 5.3 Detalle de cada periférico
| Periférico | Configuración | Cálculo |
|---|---|---|
| USART1 (consola/UNER) | 115200 8N1, interrupción RXNE | BRR = 100 MHz / 115200 = 868 → 115 207 baudios (+0,006 %) |
| USART6 (Modbus) | 115200 **8E1**: M = 1 (9 bits en la línea) y PCE = 1 (paridad par); interrupciones RXNE e **IDLE** | BRR = 868 |
| TIM3 (servos) | PWM 50 Hz, modo PWM1 con precarga; canales **desconectados** del pin al arrancar | PSC 99 → 1 µs por cuenta; ARR 19999 → 20 ms |
| TIM2 (motores) | PWM ~1 kHz en ENA/ENB | PSC 98, ARR 999 → 1010 Hz (no 1000 justos, así el muestreo de 1 ms de los KY no cae siempre en la misma fase del PWM) |
| I2C1 / I2C2 | maestro 100 kHz, open-drain con pull-up; reset del periférico antes de configurarlo (evita que quede "ocupado") | — |
| SPI2 (MCP2515) | maestro, modo 0, 8 bits, MSB primero, NSS por software | 50 MHz / 32 = **1,56 MHz** (el MCP2515 acepta hasta 10 MHz) |
| EXTI15 | flanco de bajada en PA15 (INT del PCF8574) | — |
| SysTick | 1 ms | `SystemCoreClock / 1000` |
| IWDG | watchdog de **4 s** | LSI ~32 kHz / 128 = 250 Hz; recarga 1000 |

### 5.4 Por qué los servos arrancan sin pulso
Si un servo recibe un pulso apenas se enciende, salta a ese ángulo (golpe mecánico). Por eso
TIM3 arranca con los canales desconectados (CCER = 0): un servo recibe pulsos recién cuando
un comando le da un ángulo, y **siempre se enciende en la posición que lee su encoder**.

---

## 6. Firmware del STM32: interrupciones y tareas de fondo

### 6.1 Principio
- Las **interrupciones solo atienden el hardware** (lo que no puede esperar).
- **Todo lo demás corre en el loop** como **tareas no bloqueantes**: cada una mira si le toca
  hacer algo y vuelve enseguida.
- Ventaja: no hay datos compartidos complicados entre interrupción y loop, y el I2C/SPI nunca
  se usa desde dos lugares a la vez.

### 6.2 Interrupciones y prioridades (0 = más urgente)
| Interrupción | Prioridad | Qué hace | Por qué esa prioridad |
|---|---|---|---|
| USART6 (Modbus) | 1 | guarda cada byte; IDLE marca fin de trama; transmite con TXE y baja DE con TC | sin FIFO: llega un byte cada ~95 µs |
| USART1 (consola/UNER) | 2 | guarda cada byte y separa tramas UNER del texto | sin FIFO, un byte cada 87 µs |
| SysTick | 3 | `ms++` y control del extremo (`ext_vigilar`: muestreo de los KY, finales filtrados, rampa de motores) | base de tiempo de 1 ms |
| EXTI15 | 4 | solo marca `pcf_int = 1` | el I2C no se usa desde interrupciones: lo lee el loop |

### 6.3 El loop principal
```c
while (1) {
    consola_procesar();          // teclas recibidas por USART1 (microrl)
    int aviso = uner_procesar(); // línea pedida por el ESP32
    aviso |= tareas_fondo();
    if (aviso) consola_redibujar();
}
```

### 6.4 `tareas_fondo()`: orden de las tareas
1. `parada_revisar()` – **seguridad primero**: paradas de emergencia pendientes.
2. `finales_revisar()` – finales y PCF8574.
3. `homing_actualizar()` – homing de hombro y codo.
4. `lazo_actualizar()` – lazos de control (cada 20 ms).
5. `mot_actualizar()` – avisos y fin de movimientos del extremo.
6. `tof_actualizar()` – lectura de los TOF.
7. `can_actualizar()` – enlace CAN.
8. `ciclo_actualizar()` – máquina de estados general.
9. `regs_actualizar()` – refresca el mapa de registros.
10. `modbus_procesar()` – atiende la trama Modbus recibida.
11. `watchdog_refrescar()` – **al final**: si cualquier tarea se cuelga, el micro se reinicia.

Los comandos "en vivo" de la consola (los que muestran datos hasta que se toca una tecla)
también llaman a `tareas_fondo()` en su bucle, así nada se detiene mientras corren.

---

## 7. Brazo: servos, encoders, lazo de control y cinemática

### 7.1 Servos
- TIM3, 50 Hz, 1 µs por cuenta: hombro PA6 (CH1), codo PA7 (CH2), gripper PB0 (CH3).
- Pulsos de fábrica 500–2500 µs (codo hasta 2650 µs), ajustables por consola.

### 7.2 Encoders AS5600
- Hombro en I2C1 y codo en I2C2; lectura cruda 0..4095 (1 cuenta = 0,09°).
- Cada eje tiene un **cero** (lectura en su final de carrera) y un **signo** para que el ángulo
  crezca positivo al alejarse del final.
- Además se lee el estado del imán (NO / DÉBIL / OK / FUERTE).

### 7.3 Lazo de control de cada eje (cada 20 ms, un periodo del PWM)
1. Lee el encoder; si no responde, ese ciclo no hace nada (el servo queda quieto).
2. Avanza la **referencia** hacia el objetivo con una **rampa** (velocidad y aceleración
   limitadas, suavizado en S).
3. Arma el comando del servo con un **modelo medido** (tabla ángulo de servo → ángulo de la
   articulación, barrida de 0 a 160°) más:
   - **corrección proporcional** (p) y **lenta/integral** (k, km) con tope;
   - **compensación del juego** mecánico según el sentido de giro (hombro 1,8°, codo 1,1°).
- Parámetros ajustados con pruebas reales: hombro p = 3, k = 5, km = 1, aceleración 60;
  codo p = 15, k = 10, km = 1, aceleración 100; velocidad 30.
- Resultado medido yendo en línea recta a 15 mm/s por un cuadrilátero: error de la punta
  **5,0–5,2 mm rms**, máximo 15–16 mm (con km = 0: 7,3–7,7 mm rms).
- Lección aprendida: con km = 5 o 10 oscilaba 30–40°; el codo además se corre mecánicamente
  y hay que volver a barrer la tabla antes de sintonizar.

### 7.4 Homing de hombro y codo
- El servo baja hacia el final de carrera a 5°/s hasta tocarlo, pone el cero y sale con el
  lazo hasta 5° (o más, hasta que el final se suelte).
- Si arrancó con el final ya pulsado, primero se abre y después busca.
- Se verifica que el cero nuevo no difiera del guardado en más de 10°.

### 7.5 Cinemática (sin libm)
- Eslabones L1 = L2 = 200 mm.
- **Directa:** x = L1·cos θ1 + L2·cos(θ1 + θ2); y = L1·sin θ1 + L2·sin(θ1 + θ2).
- **Inversa:** cos θ2 = (x² + y² − L1² − L2²) / (2·L1·L2); θ2 = ± acos(…) según de qué lado
  queda el codo; θ1 sale con atan2.
- Seno por **serie de Taylor hasta x¹¹** (error < 1e-7 en todo el círculo), coseno como
  sin(x + π/2) y **atan2 propio** en los cuatro cuadrantes (error < 2e-5 rad).
- Cada ángulo de la cinemática se convierte desde y hacia el ángulo del lazo con una lectura
  de referencia medida (hombro horizontal, codo a 90°).

### 7.6 Recorridos
- **"ir" (línea recta):** antes de arrancar se revisa la recta en 100 puntos (que todo sea
  alcanzable); durante el recorrido la referencia de los dos ejes sale de la cinemática
  inversa de cada punto de la recta.
- **"ir libre":** cinemática inversa del destino y los dos ejes se mueven a la vez para llegar
  juntos; si del lado actual del codo no llega, prueba con el codo invertido.
- **Velocidad global** (registro 40014, 1..100 %): escala la velocidad de los recorridos.

---

## 8. Extremo: barra del gripper con dos motores

### 8.1 Mecánica diferencial
- Dos motores N20 (A y B) mueven la barra.
- **Los dos en el mismo sentido** → la barra **sube o baja**; altura = (A + B) / 2.
- **En sentido opuesto** → la barra **gira**; giro = (A − B) / 2.
- Cada motor tiene un **sensor KY** con un disco de 30 ranuras: se cuentan los dos flancos →
  60 flancos por vuelta.
  - 1 flanco de altura = **0,117 mm** (7 mm por vuelta).
  - 1 flanco de giro = **6°**.
- Recorrido total de la barra: 722 flancos = **84,2 mm**.

### 8.2 Control (en el SysTick, cada 1 ms)
- Muestrea los KY con **antirrebote** (el nivel tiene que durar 3 ms).
- Control de movimiento cada 10 ms con **rampa**; cada motor puede apartarse como mucho
  20 flancos de la referencia.
- **Paradas automáticas** (motivo guardado en `ext_parada`):
  1 final axial (subiendo), 2 final de giro (girando antihorario), 3/4 motor A/B sin pulsos
  (400 ms con potencia y sin flancos: motor trabado o sensor que no cuenta), 6 fondo (bajada
  máxima), 7 botón de emergencia, 8 emergencia remota.

### 8.3 Homing del extremo ("mot homing")
1. Si arrancó en el final axial, baja 5 mm.
2. Sube hasta el **final axial** → referencia de altura (`mot_tope`).
3. Baja 2 mm y gira antihorario hasta el **final de giro**.
4. Gira a 0° (gripper derecho) y baja 3 mm más.
Sin este homing **el ciclo automático no arranca** (no se sabe la altura).

### 8.4 Decisión de diseño
Los límites de software del giro del extremo (±90°) se **quitaron a pedido**: el homing
necesita girar hasta el tope.

---

## 9. Seguridad: finales, emergencia y watchdog

### 9.1 Finales de carrera
- **Hombro y codo** (PB2, PB1): normal cerrados a GND con pull-up; 1 = pulsado (o cable
  cortado, que también se toma como tope).
  - Parada: un final en 1 en dos lecturas seguidas, fuera del homing y con algún PWM andando
    → corta los PWM de los tres servos.
  - Antirrebote del estado: 20 ms.
- **Extremo** (P4 axial, P5 giro del PCF8574): los filtra `ext_vigilar` en el SysTick.

### 9.2 Emergencia
Dos fuentes, una sola función `seguridad_emergencia()`, que con las interrupciones
deshabilitadas desconecta los PWM de los tres servos y frena los motores del extremo:
- **Botón** (P7 del PCF8574, normal abierto a GND).
- **Remota por Modbus** (registro 40013 = 1).
Mientras el botón siga apretado o 40013 siga en 1, la máquina de estados no sale de
EMERGENCIA. Además, si **el otro robot** informa por CAN que está en falla o emergencia, el
ciclo propio pasa a FALLA (no a emergencia).
- Sin el PCF8574 respondiendo **no hay botón de emergencia** y los finales del extremo se
  toman como pulsados (no deja subir ni girar antihorario). Se avisa por consola.

### 9.3 Watchdog independiente (IWDG)
- **4 s**. Es largo a propósito: borrar el sector de flash de la configuración frena el micro
  hasta ~2 s.
- Se refresca al final de cada pasada de `tareas_fondo()`.
- Con el depurador detenido en un breakpoint, el IWDG también se detiene (DBGMCU).
- Al arrancar se informa si el reinicio anterior lo provocó el watchdog.

### 9.4 Configuración persistente en flash
- Sector 7 (0x08060000, 128 KB), fuera del programa.
- Guarda: id Modbus, rol CAN, ángulo de la garra abierta (0 o 180°), puntos A y B, offset de
  orientación; con **marca "SCA3" y suma de control**. Si no coincide → valores de fábrica.
- **Solo graba con el robot quieto**: durante el borrado la CPU no puede leer la flash y las
  interrupciones tampoco corren.

---

## 10. Máquina de estados general y ciclo automático

### 10.1 Estados generales (registro 40015)
| Valor | Estado | Significado |
|---|---|---|
| 1 | MANUAL | comandos de consola, Modbus y HMI; ciclo detenido |
| 2 | CICLO | ciclo automático (o una prueba de toma/dejado) en marcha |
| 3 | FALLA | el ciclo se cortó por un error; se rearma con inicio_ciclo = 0 |
| 4 | EMERGENCIA | botón o emergencia remota; vuelve a MANUAL al liberarse |

```mermaid
stateDiagram-v2
  [*] --> MANUAL
  MANUAL --> CICLO: inicio_ciclo = 1 (40006)
  CICLO --> MANUAL: inicio_ciclo = 0
  CICLO --> FALLA: error (CAN caído, otro robot en falla,<br/>lazos apagados, paso > 30 s)
  FALLA --> MANUAL: inicio_ciclo = 0 (rearme)
  MANUAL --> EMERGENCIA: botón / 40013 = 1
  CICLO --> EMERGENCIA: botón / 40013 = 1
  FALLA --> EMERGENCIA: botón / 40013 = 1
  EMERGENCIA --> MANUAL: se libera
```

### 10.2 Condiciones para arrancar el ciclo
- Sin emergencia y sin otro ciclo andando.
- **Homing del extremo hecho** (referencia de altura).
- Sin homing en curso.
- Con rol maestro o esclavo: **enlace CAN activo**.
- Si ya tiene una pieza, se tiene que saber a qué altura se tomó (empieza dejándola).
- Si no se puede, Modbus responde la **excepción 04** ("no se puede ahora").

### 10.3 Fallas que valen en cualquier paso
- Se perdió el enlace CAN (con rol maestro/esclavo).
- El otro robot está en FALLA o EMERGENCIA.
- Se apagaron los lazos del brazo (final de carrera o emergencia).
- Un movimiento tardó más de **30 s**.
En falla: se para todo, **el interlock queda como estaba** (si el brazo quedó en la zona
intermedia, el otro robot no entra).

### 10.4 Pasos del ciclo (registro 40016)
| Valor | Paso | Qué hace |
|---|---|---|
| 0 | NADA | sin ciclo |
| 1 | SUBIR | extremo a la altura de viaje (5 mm bajo el final axial) |
| 2 | ESPERA | esperando al otro robot (zona libre / pieza disponible) |
| 3 | CONFIRMA | interlock tomado: espera 150 ms (más de dos vueltas de la tabla CAN) |
| 4 | IR | brazo yendo a A o B |
| 5 | T_CERRAR | toma: cierra la garra para el barrido |
| 6 | T_BAJAR | toma: baja a la altura del barrido (30 mm) |
| 7 | T_GIRO_INI | toma: gira al inicio del barrido (−162°) |
| 8 | T_BARRIDO | toma: una vuelta horaria midiendo con tof1 |
| 9 | T_ABRIR | toma: abre la garra |
| 10 | T_ORIENTAR | toma: gira a la orientación de la pieza |
| 11 | T_BAJAR_PIEZA | toma: baja hasta la pieza |
| 12 | T_TOMAR | toma: cierra la garra sobre la pieza |
| 13 | D_BAJAR | dejado: baja a la altura de toma |
| 14 | D_SOLTAR | dejado: abre la garra |

### 10.5 Roles y coordinación
- **Solo (rol 0, sin CAN):** toma en A y deja en B, sin esperas. Sirve para probar.
- **Maestro (rol 1):** toma en A → espera que la zona esté libre **y** que la pieza anterior ya
  se haya tomado → interlock → deja en B (= I) → sync "pieza disponible" (2) → vuelve a A (al
  salir de la zona suelta el interlock).
- **Esclavo (rol 2):** espera "pieza disponible" y zona libre → interlock → toma en A (= I) →
  sync "tomada" (3) → deja en B (al salir de la zona suelta el interlock).
- **Empate:** si los dos piden el interlock a la vez, **gana el maestro** (el esclavo lo suelta
  y vuelve a esperar).
- Cada uno baja su aviso de sync cuando ve que el otro ya respondió.

```mermaid
sequenceDiagram
  participant M as Maestro (rol 1)
  participant Z as Zona intermedia
  participant E as Esclavo (rol 2)
  M->>M: toma pieza en A
  M->>M: espera interlock del otro = 0 y su sync = 0
  M->>Z: interlock = 1, confirma 150 ms, entra
  M->>Z: deja pieza (B = I)
  M-->>E: sync = 2 (pieza disponible)
  M->>M: sale hacia A, interlock = 0
  E->>E: ve sync del maestro = 2 y su interlock = 0
  E->>Z: interlock = 1, confirma, entra
  E->>Z: toma la pieza (A = I)
  E-->>M: sync = 3 (tomada)
  M->>M: ve 3 y baja su sync a 0
  E->>E: va a B, interlock = 0, deja la pieza
```

---

## 11. Rutina de toma de la pieza con el sensor TOF

### 11.1 Idea
La pieza puede estar en cualquier orientación. El robot la "mira" girando el gripper con un
sensor de distancia y calcula hacia dónde apunta su eje largo.

### 11.2 Pasos
1. Cierra la garra (PWM 1,5 s y se apaga, para que el servo no caliente) y baja la barra a
   **30 mm**.
2. Gira a **−162°** (el final de giro está en −168°) y da **una vuelta entera horaria**
   midiendo con **tof1**, que está a **20 mm a la izquierda** del centro de la garra (hasta 128
   muestras).
3. El **piso** es la lectura más lejana; la **pieza**, las lecturas al menos **15 mm** más
   cerca.
4. **Orientación** = ½ · atan2(Σ sin 2θ, Σ cos 2θ) de los giros θ que vieron la pieza, más un
   offset configurable.
   - Se duplica el ángulo porque el eje de una pieza es el mismo cada 180°: así 10° y 190° no
     se cancelan.
5. **Bajada** = distancia a la cara de arriba de la pieza + 10 mm (máximo 80 mm).
6. Abre la garra, gira a la orientación, baja, cierra la garra sobre la pieza y vuelve a la
   altura de viaje.

### 11.3 Dejado
Baja a la misma altura a la que tomó, abre la garra y sube.

### 11.4 Garra
Va directo a los extremos del servo (sin rampa); `cfg.garra_abre` dice si abre en 0° o en
180°. El PWM se mantiene 1,5 s y se apaga.

---

## 12. Comunicación entre robots: CAN

### 12.1 Capa física y controlador
- Controlador **MCP2515** por SPI2 (1,56 MHz, modo 0), cristal de **8 MHz**.
- **500 kbit/s**, ids estándar de **11 bits**, terminación de **120 Ω en cada extremo**.
- **Tiempo de bit:** TQ = 2 × (BRP + 1) / 8 MHz = 250 ns (BRP = 0);
  2 µs = **8 TQ** = sync 1 + propagación 1 + fase1 3 + fase2 3 → **muestreo al 62,5 %**,
  SJW = 1 TQ. Registros: CNF1 = 0x00, CNF2 = 0x90, CNF3 = 0x02.
- Los dos buffers reciben cualquier trama (sin filtros); el 0 pasa al 1 si está lleno.
- La recepción se mira por el pin **INT en el loop**, sin interrupción, así el SPI nunca se usa
  desde dos lugares a la vez.

### 12.2 Protocolo "espejo"
- El **maestro** manda cada **10 ms** un id de la tabla con su valor, rotando: cada dato se
  refresca cada 6 × 10 = **60 ms**.
- El **esclavo**, al recibir un id, **contesta en el acto** con el mismo id y su propio valor.
- Cada uno guarda lo del otro. Si pasan **200 ms** sin recibir nada, el enlace se da por
  caído (en ciclo es una falla; en manual solo se avisa).
- El MCP2515 no recibe sus propias tramas: el eco del mismo id no se confunde.

### 12.3 Tabla de ids
| Id | Dato | Bytes |
|---|---|---|
| 0x010 | estado general (EST_*) | 1 |
| 0x020 | sync de pieza (0 nada, 2 disponible, 3 tomada) | 1 |
| 0x030 | interlock de la zona intermedia | 1 |
| 0x040 | x, y de la punta [mm × 10] | 4 (int16, byte alto primero) |
| 0x050 | ETA [ms] | 2 (byte alto primero) |
| 0x060 | velocidad de hombro y codo [%] | 2 |

### 12.4 Por qué CAN para el interlock
Arbitraje y CRC por hardware, confirmación de recepción (ACK) en cada trama, y funciona sin
depender del gateway: si el ESP32 se cae, los robots siguen coordinados.

---

## 13. Comunicación con la supervisión: Modbus RTU

### 13.1 Esclavo en el STM32
- USART6 + MAX485, **115200 8E1**. Dirección configurable (`cfg.modbus_id`, de fábrica 1).
- **Recepción (interrupción):** cada byte al buffer; el evento **IDLE** de la USART marca el fin
  de la trama (el maestro manda cada trama de corrido).
- **Atención (loop, `modbus_procesar`):** verifica dirección y **CRC-16** (polinomio 0xA001,
  inicio 0xFFFF), ejecuta la función y arma la respuesta.
- **Transmisión (interrupción):** DE en alto, bytes con TXE y, al terminar el último (TC), DE
  en bajo para volver a escuchar.
- **Funciones:** 03 leer registros, 06 escribir uno, 16 escribir varios.
- **Excepciones:** 01 función no soportada, 02 dirección inválida, 03 valor inválido, 04 no se
  puede ahora.
- **Broadcast** (dirección 0): se ejecuta sin responder.
- Contadores: tramas atendidas y tramas con CRC mal (se ven en los registros 40060/40061).

### 13.2 Mapa de registros (holding registers)
"× 10" = décimas. Los valores con signo van en int16.

| Reg | Acceso | Contenido |
|---|---|---|
| 40001 | L/E | rol CAN: 0 solo, 1 maestro, 2 esclavo (se guarda en flash) |
| 40002 | L | error: 0 OK, 1 emergencia, 2 falla en el ciclo |
| 40003 | L | 1 si tiene una pieza en la garra |
| 40004 | L | 1 si ocupa la zona intermedia (interlock tomado) |
| 40005 | L | 1 si el enlace CAN anda |
| 40006 | L/E | inicio_ciclo: 1 arranca, 0 detiene / rearma |
| 40007 / 40008 | L/E | x / y del comando [mm × 10] |
| 40009 | L/E | acción: 1 ir a (x, y); 2 guardar como A; 3 como B; 4 homing del brazo; 5 homing del extremo |
| 40010 | L | largo de la pieza (no se usa, 0) |
| 40011 / 40012 | L | velocidad de hombro / codo [%] |
| 40013 | L/E | emergencia remota: 1 para todo, 0 la libera |
| 40014 | L/E | velocidad de los recorridos [1..100 %] |
| 40015 | L | estado general (EST_*) |
| 40016 | L | paso del ciclo (P_*) |
| 40017 | L | altura de la barra [mm × 10, + abajo del final axial] |
| 40018 | L | giro del gripper [grados × 10, + horario] |
| 40019 | L | piezas movidas desde el arranque |
| 40020 / 40021 | L | x / y de la punta [mm × 10] |
| 40022 / 40023 | L | ángulo de hombro / codo [grados × 10] |
| 40024 | L | distancia objetivo – punta [mm × 10] |
| 40025..40028 | L | puntos A (x, y) y B (x, y) [mm × 10] |
| 40029 | L | CAN: bit 0 enlace, bit 1 mi interlock, bit 2 interlock del otro; byte alto: estado del otro |
| 40030 | L | sync: byte bajo el mío, byte alto el del otro |
| 40041..40064 | L | bloque de sensores (diagnóstico) |

**Bloque de sensores (40041 en adelante):**
| Reg | Contenido |
|---|---|
| 40041 | finales: bit 0 hombro, 1 codo, 2 botón, 3 axial, 4 giro, 5 PCF ok, 6 emergencia remota |
| 40042 / 40043 | tof1 / tof2 [mm]; 65535 no responde, 65534 sin medida, ≥ 8190 fuera de rango |
| 40044 / 40045 | AS5600 crudo hombro / codo (0..4095; 65535 no responde) |
| 40046 | imanes: byte bajo hombro, alto codo (0 no responde, 1 NO, 2 DÉBIL, 3 OK, 4 FUERTE) |
| 40047 / 40048 | ángulo del lazo hombro / codo [grados × 10] |
| 40049 / 40050 | objetivo del lazo hombro / codo [grados × 10] |
| 40051..40053 | servos hombro, codo, gripper [grados × 10] |
| 40054 | bits: 0..2 servos, 3..4 lazos, 5..6 homing, 7 ir, 8 homing extremo, 9 motores, 10 tope Z |
| 40055 / 40056 | motor A / B [flancos] |
| 40057 | último motivo de parada del extremo |
| 40058 | homing: nibble 0 hombro, nibble 1 codo, byte alto extremo |
| 40059 | segundos desde el arranque |
| 40060 / 40061 | Modbus: tramas atendidas / tramas con CRC mal |

### 13.3 Validación de escrituras
| Registro | Validación | Excepción si falla |
|---|---|---|
| 40001 rol | 0..2 | 03 |
| 40006 ciclo | 0..1; arrancar pide las condiciones de 10.2 | 03 / 04 |
| 40009 acción | 1..5 y solo en MANUAL | 03 / 04 |
| 40013 emergencia | 0..1 | 03 |
| 40014 velocidad | 1..100 | 03 |
| registros de solo lectura | — | 02 |

### 13.4 Maestro en el ESP32
- UART2, GPIO4/5/6, 8E1, **modo RS-485 half duplex de la UART del ESP32** (maneja sola DE como RTS).
- Una sola tarea es **dueña del bus**:
  1. si hay un pedido de escritura en la cola, lo manda (función 06), verifica el **eco** y
     avisa a quien lo pidió;
  2. lee los **64 registros** del robot (función 03); si responde excepción (un robot que solo
     tiene los 24 registros del acuerdo), lee esos 24 y deja el resto en 0;
  3. pausa de 10 ms y sigue con el otro robot.
- **Timeout** de respuesta: 100 ms. Tras **3 fallos seguidos** el robot pasa a *offline* y se le
  pregunta solo cada **1 s**, para que su timeout no frene al otro.
- **Cálculo de tiempos:** a 115200 8E1 cada carácter son 11 bits ≈ **95 µs**. Leer 64
  registros = pedido de 8 bytes + respuesta de 133 bytes ≈ 141 caracteres ≈ **13,5 ms**. Con
  las pausas, cada robot se refresca aproximadamente cada 30–50 ms.

---

## 14. Consola de depuración y protocolo UNER

### 14.1 Consola microrl (USART1, conector P2)
- Línea de comandos con historial y edición (biblioteca microrl).
- Se usa para depurar el hardware de la PCB nueva.
- Comandos: `help`, `led`, `servo`, `pote`, `i2c`, `fin`, `lazo`, `mover`, `homing`, `pos`,
  `ir`, `mot`, `tof`, `uner`, `modbus`, `can`, `ciclo`, `config`.
- Los comandos que **mueven** el robot están marcados en la tabla: durante el ciclo
  automático solo se aceptan sin argumentos (para consultar), nunca para mover.
- Los errores se responden con una línea que empieza con `ERROR:`.

### 14.2 Protocolo UNER
Trama: `'U' 'N' 'E' 'R'` · LEN · `':'` · CMD · payload · CHK
- LEN = 1 (CMD) + N (payload) + 1 (CHK).
- CHK = XOR de todos los bytes anteriores.
- Números multibyte en little endian.

### 14.3 UNER en el STM32 (misma línea que la consola)
| CMD | Pedido | Respuesta |
|---|---|---|
| 0x42 CONSOLA | texto de 1 a 60 caracteres imprimibles | [1 aceptada / 0 todavía corre la anterior] |
| 0xFF ERROR | — | [cmd, código]: 1 desconocido, 2 largo, 3 checksum, 4 texto inválido |

- **Convivencia texto/tramas:** los bytes que pueden ser el principio de una trama (`UNER`,
  LEN, `:`) se retienen; si la cabecera no se completa, pasan a la consola como texto.
- La línea aceptada la ejecuta el loop como si se escribiera en la consola; lo que imprime
  sale por la misma UART y el ESP lo guarda en un **log** que la web muestra.

---

## 15. Gateway ESP32-S3

### 15.1 Plataforma
ESP32-S3, ESP-IDF v6.0.2, FreeRTOS (tick 100 Hz), flash 4 MB; binario de ~850 KB (59 % libre
en la partición de 2 MB).

### 15.2 Módulos
| Archivo | Responsabilidad |
|---|---|
| `main.c` | `app_main()`: solo inicia cada módulo; documenta la arquitectura |
| `wifi.c` | WiFi APSTA, red guardada en NVS, escaneo |
| `robots.c` | maestro Modbus RTU; datos de los robots con mutex |
| `consola.c` | UART al STM32: manda líneas (UNER) y guarda el log de lo que imprime |
| `hmi.c` | servidor HTTP: página embebida y API REST |
| `tcp.c` | servidor TCP UNER para el SCADA |
| `index.html` | la página (embebida en el firmware) |
| `Kconfig.projbuild` | parámetros configurables por `menuconfig` (pines, baudios, timeouts, puerto) |

### 15.3 Tareas FreeRTOS y sincronización
| Tarea | Pila | Prioridad | Qué hace |
|---|---|---|---|
| `bus` | 4096 | 5 | dueña del RS-485: lee robots y manda escrituras |
| `consola` | 3072 | 5 | lee la UART del STM32, separa tramas y log |
| `tcp` | 6144 | 5 | atiende al SCADA (un cliente a la vez) |
| `httpd` | 8192 | (ESP-IDF) | atiende la web |
| `reconectar` | 3072 | 4 | de un solo uso: aplica una red WiFi nueva |

- **Mutex** para los datos de los robots, el log y la red WiFi.
- **Cola + notificación de tarea** para las escrituras Modbus: quien pide escribir queda
  esperando (máximo 1 s) el resultado que le notifica la tarea del bus.
- **Semáforo binario** para la respuesta de la consola del STM32 (máximo 300 ms).
- Ningún dato se comparte entre tareas sin protección.

### 15.4 WiFi
- **AP** "Red1" (WPA2) en **192.168.4.1**: el celular se conecta ahí y abre la HMI.
- **STA:** se conecta a la red guardada desde la web (NVS) o a la red por defecto, con **IP
  fija 192.168.123.43** (o DHCP). El SCADA busca al gateway en esa IP.
- Reconexión automática cada 500 ms; mientras se escanea o se cambia de red se cortan los
  reintentos (ESP-IDF no deja hacer las dos cosas a la vez).

### 15.5 API REST (puerto 80)
| Método y ruta | Qué hace |
|---|---|
| GET `/` | la página |
| GET `/api/estado` | `{"fuente":"gateway","r":[{"online":0/1,"reg":[64 registros crudos]}, …]}` |
| POST `/api/escribir?r=1&reg=40006&v=1` | escribe un registro de un robot; 200 confirmado, 502 sin confirmar |
| POST `/api/consola` (cuerpo `c=<línea>`) | línea a la consola de nuestro STM32; 200 ok, 409 ocupado, 502 sin respuesta, 400 inválida |
| GET `/api/log?desde=n` | salida de la consola desde la posición n (encabezado `X-Log-Total`) |
| GET / POST `/api/wifi`, GET `/api/wifi/redes` | estado, cambio y escaneo de la red |

**Decisión:** el gateway **no interpreta** los registros: los manda crudos y la página los
decodifica. Así el mapa de registros está en un solo lugar del lado web y el firmware del ESP
no cambia si se agrega un registro.

### 15.6 Protocolo TCP con el SCADA (UNER, puerto 30000)
| CMD | Nombre | Pedido | Respuesta |
|---|---|---|---|
| 0x20 | GET_ROBOT | [robot 1..2] | [robot, online, 64 × u16] |
| 0x23 | GET_LOG | [desde u32] | [total u32, texto] |
| 0x24 | GET_WIFI | — | JSON de la red |
| 0x25 | GET_REDES | — | JSON de las redes visibles (~2 s) |
| 0x30 | ESCRIBIR | [robot, reg u16, valor u16] | [robot, 1 confirmó / 0 no] |
| 0x33 | CONSOLA | [texto] | [1 ok / 2 ocupado / 3 sin respuesta / 4 inválida] |
| 0x34 | SET_WIFI | [ssid 0 clave 0 ip] | [1 guardada / 0 inválida], después reconecta |
| 0xFF | ERROR | — | [cmd, código] 1 desconocido, 2 largo, 3 checksum, 4 parámetro |

- Un cliente a la vez; **SO_KEEPALIVE** (5 s sin tráfico, sondeos cada 2 s, 3 fallidos) y
  **timeout de recepción de 5 s**: si el SCADA desaparece sin cerrar, se libera el socket.

---

## 16. Página web única: HMI y SCADA

### 16.1 Un solo archivo para los dos usos
- **HMI** (entrando por el AP del ESP32): **visualización y control**.
- **SCADA** (servida por el servidor Node): **solo visualización**.
- El modo inicial sale de `"fuente"` en `/api/estado` (`gateway` → HMI, `scada` → SCADA) y el
  botón **"Modo"** lo cambia.
- **Sin librerías externas** ni CDN: el AP no tiene internet.

### 16.2 Qué muestra
- **Indicadores:** estado de cada robot, piezas totales, ocupación de la zona intermedia (en
  rojo si la ocupan los dos), enlace CAN, velocidad.
- **Vista superior de la celda** (SVG): los dos brazos dibujados con sus ángulos reales, sus
  puntos A y B, y la pieza en la garra.
- **Tarjeta por robot:** rol, estado, paso del ciclo, x/y, θ1/θ2, altura y giro, pieza y zona,
  piezas movidas, velocidades, puntos A/B, enlace CAN, interlocks, sync de pieza.
- **Sensores** (desplegable): finales, TOF, encoders e imanes, lazos, servos, motores, última
  parada, homing, contadores Modbus, tiempo encendido.
- **Alarmas:** robot sin respuesta, emergencia, falla del ciclo, los dos en la zona.

### 16.3 Controles (solo en modo HMI)
- **Mando general** (a los dos robots en línea): iniciar ciclo (40006 = 1), detener/rearmar
  (40006 = 0), **EMERGENCIA** / liberar (40013), velocidad (40014).
- **Por robot:** rol CAN (40001), homing del brazo y del extremo (40009 = 4/5), punto X/Y con
  "Ir", "Guardar A", "Guardar B" (40007, 40008 y después 40009 = 1/2/3).
- **Consola de nuestro robot** con su log en vivo.
- **WiFi:** estado, búsqueda de redes y cambio de red.

### 16.4 Responsive
- Indicadores en grilla `auto-fit` (se acomodan solos).
- Por debajo de **900 px**: una sola columna y botones más grandes para el dedo.
- Verificado a **375 px** de ancho (celular): sin desplazamiento horizontal.

### 16.5 Refresco
Estado cada 300 ms, log cada 500 ms, WiFi cada 2 s. Tras 3 pedidos fallidos muestra "Sin
conexión".

---

## 17. Servidor SCADA (Node.js) y simulador

### 17.1 Servidor
- Node.js ≥ 18, sin dependencias externas. `npm start` → http://localhost:3000.
- Se conecta por TCP al gateway (IP y puerto configurables desde la página; quedan en
  `esp.json`).
- Cada **300 ms** lee GET_ROBOT de los dos robots; `/api/estado` responde la última lectura
  con `"fuente":"scada"` (503 si la lectura tiene más de 3 s).
- **Sirve la misma `index.html` del ESP32** (la lee del repositorio en cada pedido) y le
  agrega solo un botón para elegir la IP del gateway.
- Traduce cada ruta REST a su comando UNER.

### 17.2 Simulador
- `npm run sim`: un ESP32 falso por TCP. El robot 1 mueve el brazo; el robot 2 está offline.
- Acepta escrituras (se reflejan en los registros) y comandos de consola.
- Permite probar la página y el SCADA **sin hardware**.

### 17.3 Pruebas automáticas
`npm test` (6 pruebas, todas pasan): codificación de tramas, reensamblado de tramas partidas y
pegadas, descarte de basura y checksum inválido, decodificación de los 64 registros, y una
prueba completa contra el simulador (lectura, escritura, consola y comando desconocido).

---

## 18. Buenas prácticas aplicadas

### 18.1 Microcontroladores
- **Interrupciones cortas:** solo mueven bytes y marcan banderas; el trabajo lo hace el loop.
- **Tareas no bloqueantes** con tiempos medidos con `ms` (resta sin signo, sin problemas al
  desbordar).
- **Un solo dueño por bus** (I2C, SPI, RS-485): nunca se usa desde dos contextos.
- **`volatile`** en todo lo que comparten interrupción y loop.
- **Arranque seguro:** salidas en estado inactivo antes de habilitar nada; servos sin pulso.
- **Watchdog** refrescado en un único lugar, al final de la pasada.
- **Sin HAL ni libm:** todo con registros; matemática propia (Taylor, atan2).
- **Constantes con nombre** y unidades en el comentario (`[ms]`, `[mm × 10]`).
- **Escritura en flash solo con el robot quieto**, con marca y suma de control.

### 18.2 Seguridad del robot
- Los servos nunca saltan: se encienden en la posición del encoder.
- Emergencia con prioridad sobre todo en la máquina de estados.
- Paradas por finales, por motor trabado y por tiempo máximo de cada paso.
- En falla, el interlock se conserva para proteger la zona compartida.
- Comandos de movimiento bloqueados durante el ciclo automático.

### 18.3 Organización del código
- Un módulo por funcionalidad, bloques internos fijos, API pequeña.
- Comentarios Doxygen en cada función, con parámetros, retorno y el porqué de las decisiones.
- En el ESP32: una tarea por responsabilidad, comunicación entre tareas solo con primitivas
  de FreeRTOS.
- La página decodifica los registros: **una sola fuente de verdad** para el mapa del lado web.

---

## 19. Estado de las pruebas y pendientes

### 19.1 Verificado
- El firmware del STM32 compila (59 468 bytes; una sola advertencia vieja de formato) y se
  grabó en la placa (verificado por el programador).
- Después de grabar, por SWD: el micro corre (el contador de milisegundos avanza sin
  reinicios del watchdog) y queda en estado MANUAL.
- El firmware del ESP32 compila sin advertencias.
- La página funciona contra el simulador: lectura, cambio de modo, escritura de registros,
  consola y log; vista de celular sin desplazamiento horizontal.
- Las 6 pruebas automáticas del SCADA pasan.

### 19.2 Encontrado al grabar **[en análisis]**
- Con el firmware nuevo **no responde ningún dispositivo I2C** (encoders, TOF y PCF8574 en los
  dos buses). Falta determinar si es la inicialización nueva del I2C o el hardware
  (alimentación de los módulos).

### 19.3 Sin probar en hardware
- Comunicación Modbus real entre ESP32 y STM32 por RS-485.
- Enlace CAN real entre los dos robots (tiempo de bit con el cristal de 8 MHz).
- Ciclo automático completo, rutina de barrido y ángulo de la garra abierta.
- Offset de orientación, inicio del barrido (−162°), sentido de los motores en la PCB nueva.
- Posición real de las bases de los robots en la vista de la web (hoy: R1 en (−300, −140) y
  R2 en (300, −140) mm).

---

## 20. Glosario
| Término | Significado |
|---|---|
| SCARA | robot de brazo articulado en un plano horizontal (Selective Compliance Assembly Robot Arm) |
| CMSIS | capa estándar de ARM con los registros del micro, sin bibliotecas de alto nivel |
| HAL | biblioteca de abstracción de ST (no se usa) |
| Modbus RTU | protocolo maestro/esclavo binario con CRC, sobre línea serie |
| RS-485 | línea serie diferencial, multipunto, half duplex |
| 8E1 | 8 bits de datos, paridad par, 1 bit de stop |
| CAN | bus multimaestro con arbitraje por identificador |
| MCP2515 | controlador CAN externo por SPI |
| Interlock | bloqueo mutuo: solo un robot puede estar en la zona intermedia |
| Sync | aviso del estado de la pieza entre robots (2 disponible, 3 tomada) |
| UNER | protocolo de tramas de la cátedra: `UNER` LEN `:` CMD datos CHK |
| IWDG | watchdog independiente del STM32 |
| AS5600 | encoder magnético de 12 bits por I2C |
| VL53L0X / TOF | sensor de distancia láser por tiempo de vuelo |
| PCF8574 | expansor de 8 entradas/salidas por I2C |
| Homing | búsqueda del final de carrera para fijar el cero de un eje |
| AP / STA | el ESP32 como punto de acceso / como cliente de otra red |
| HMI | interfaz de operación (con control) |
| SCADA | supervisión (visualización) |

---

## Anexo: cómo usar este documento con Gemini

1. Abrir gemini.google.com, adjuntar este archivo (`presentacion.md`) y, si se quiere, los
   diagramas exportados como imagen (pegar cada bloque `mermaid` en https://mermaid.live y
   descargar PNG).
   Gemini no dibuja los bloques `mermaid` por su cuenta: hay que pasarle las imágenes.
2. Pedido sugerido:

> Armá una presentación a partir de este documento. Respetá el orden de las secciones: una
> diapositiva por cada título `###` (si no entra, dividila). No omitas datos técnicos: valores,
> unidades, registros, ids, pines y cálculos tienen que aparecer. Lo que no entre en la
> diapositiva ponelo en las notas del orador. Usá tablas donde el documento usa tablas. No
> inventes datos que no estén en el documento. Al final, listá todo lo del documento que no
> usaste.

3. Revisar la lista final que devuelve Gemini: si dejó algo afuera, pedirle que lo agregue.

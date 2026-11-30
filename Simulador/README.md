# SCARA v3 simulado (protoboard)

Firmware del robot para una Black Pill (STM32F411) en la protoboard, sin brazo ni extremo.
Es una copia del firmware de la PCB (`../Src`, 28/11/2026). Solo cambia donde se lee el
hardware que no está: lo reemplaza un modelo en `Src/sim.c`.

| Real (PCB)                          | En el simulador                                        |
|-------------------------------------|--------------------------------------------------------|
| AS5600 de hombro y codo             | ángulo del eje simulado (sigue al pulso del servo con `lazo_tabla`) |
| finales de hombro y codo (PB2, PB1) | eje en 0° o menos                                      |
| PCF8574                             | botón suelto (`sim emergencia on` lo aprieta), finales axial y de giro del modelo |
| sensores KY de los N20              | flancos según el PWM y los IN del L298N (sale de los mismos registros) |
| tof1                                | piso y caja, con el cono del sensor; tof2 no está      |

Siguen siendo reales la consola y el UNER con el ESP32 (USART1, PB6/PB7), el Modbus (USART6 y
MAX485, PA11/PA12/PA10), el CAN (MCP2515 en SPI2: CS PA8, SCK PB13, MISO PB14, MOSI PB15,
INT PB12), los PWM, el LED, la flash de configuración y el watchdog. Los pines son los de
la PCB (`Src/perifericos.c`).

## Archivos cambiados respecto de `../Src`

Están marcados con `SIMULADOR`:

- `sim.c`, `sim.h`: nuevos. El modelo y el comando `sim`.
- `tof.c`: reescrito. El tof1 sale de `sim_tof()`.
- `brazo.c`: `as5600_leer()` llama a `sim_as5600()`. `lazo_tabla` dejó de ser `static`.
- `seguridad.c`: el PCF8574 lo da `sim_pcf()` y los finales `sim_fin()`.
- `extremo.c`: los KY los da `sim_ky()`.
- `main.c`: llama a `sim_1ms()` en el SysTick y a `sim_actualizar()` en `tareas_fondo()`.
- `consola.c`: comando `sim` y cartel "SCARA v3 SIMULADO".

Si cambia `../Src`, hay que copiar el cambio acá a mano, salvo en esas líneas.

## Comando `sim`

```
sim                                           estado de ejes, extremo, garra, tof1 y caja
sim caja <x> <y> <largo> <ancho> <alto> <ang> pone una caja en el piso [mm, grados]
sim caja off                                  saca la caja
sim emergencia on|off                         boton de emergencia
sim torsion <n>                               torsion al bajar (de fabrica 25, como el robot)
sim eje hombro|codo <grados>                  mueve un eje a mano (con su servo apagado)
```

De arranque hay una caja de 80x30x30 mm en (0, 300) a 0°. En el ciclo la caja aparece sola
(sin consola, como en el examen): de esclavo, en el punto de intercambio cuando el maestro avisa
por CAN que dejó la pieza; de maestro o solo, en su punto A cada vez que sale a tomar. El simulador avisa en la consola
cuando la garra choca la caja o el piso, cuando agarra la caja (con cuánto quedó dentro de la
lija y a qué ángulo) y dónde la deja.

## Compilar y grabar

En STM32CubeIDE, importá la carpeta `Simulador` como proyecto existente (File > Import >
Existing Projects into Workspace; el proyecto se llama `ScaraV3Sim`) y compilá en Debug.

**No lo grabes en la PCB del robot:** saca PWM a los servos y a los N20 sin leer los encoders
reales.

## Probar el CAN sincronizado

Con un MCP2515 en la protoboard, unido al del robot (CANH, CANL, GND y 120 Ω en cada punta),
el simulador puede hacer de otro robot:

1. Roles por Modbus (registro 40001 desde la HMI): uno maestro (1) y el otro esclavo (2). Los
   dos programas son intercambiables en rol.
2. En cada uno, `can` tiene que mostrar "enlace si", con rx subiendo y TEC/REC en 0.
3. Puntos por Modbus, en los ejes de cada robot (origen en el hombro, mm x10): CMD_X/CMD_Y
   (40007/40008) y CMD_ACCION (40009) 2 = punto A (donde toma) o 3 = punto B (donde deja). El
   maestro toma en su A y deja en su B (el intercambio); el esclavo toma en su A (el
   intercambio) y deja en su B. Lo mas exacto es grabar los dos intercambios con "= punta"
   sobre la misma marca. El robot no sabe donde esta su base: la HMI la tiene en "Vista" y
   pasa del sistema comun a los ejes de cada uno. El interlock es el circulo de 150 mm
   alrededor del punto de intercambio de cada robot.
4. Iniciar: 40006 = 1 en el maestro (botón de la HMI); el maestro se lo pasa al esclavo por
   CAN (0x010 "inicio de ciclo") y "espera" lo detiene. Cada uno hace el homing del brazo si
   falta, el mot homing y arranca.

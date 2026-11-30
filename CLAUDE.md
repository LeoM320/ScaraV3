# SCARA v3 — guía para Claude

Proyecto final de Sistemas Embebidos: dos robots SCARA que se pasan una pieza por una zona
intermedia, coordinados por CAN, supervisados por Modbus desde un gateway ESP32 con HMI web y
un SCADA en Node.js. Uno de los dos robots puede ser del otro grupo, que solo cumple el acuerdo.

## Estructura

| Carpeta | Qué es |
|---|---|
| `Src/`, `Startup/`, `cmsis/` | Firmware del robot real (STM32F411 Black Pill, la PCB). |
| `Simulador/` | Mismo firmware para la placa de protoboard que simula un robot (`Src/sim.c`). Comparte con `Src/` los archivos `ciclo`, `tomar`, `buscar`, `registros`, `config` y `can` (se copian iguales); `brazo.c` y `sim.c` son propios. |
| `ScadaAndGate/GATEWAY_ESP32/` | Gateway ESP32-S3 (ESP-IDF 6): Modbus RTU maestro hacia los robots, HMI web (`main/index.html`) y servidor TCP UNER para el SCADA. |
| `ScadaAndGate/SCADA_SCARA/` | SCADA en Node.js: sirve la misma `index.html` del ESP en modo solo lectura y habla UNER por TCP con el gateway. |
| `versionDefinitivaModbus.pdf`, `versionDefinitivaCanbus.pdf` | Acuerdo con el otro grupo. Se cumple estricto. |
| `reference/` (y las de `ScadaAndGate/*/reference/`) | Material de referencia: microrl original, enunciados, acuerdo viejo, protocolo UNER, ejemplos. Solo lectura. |

Módulos del firmware: `main` (init y bucle), `perifericos`, `sistema`, `consola` + `microrl`
(consola de pruebas), `brazo` + `cinematica` (hombro y codo, lazos), `extremo` (barra vertical y
giro con dos N20, gripper servo), `tof` + `i2c`, `tomar` (rutina de toma), `buscar` (búsqueda
de la caja con tof1), `ciclo` (ciclo de trabajo e interlock), `can` (MCP2515), `modbus` +
`registros` (esclavo Modbus), `config` (flash), `seguridad`, `uner`.

## Reglas de código

- Solo CMSIS y registros. Nunca HAL ni LL de ST. Única librería: microrl.
- Módulos por funcionalidad en `Src/`, sin carpetas de drivers.
- Comentarios Doxygen en español en funciones, variables y estructuras. Código simple de leer:
  pocos defines, sin estructuras gigantes, sin funciones para todo.
- UART con interrupción y buffer circular. Reloj a 100 MHz. IWDG activo (~4 s).
- Al cambiar un archivo compartido, copiarlo de `Src/` a `Simulador/Src/`.

## Acuerdo Modbus / CAN (estricto)

- Modbus RTU 115200 8E1, bloque de 24 holding 40001–40024 como dice el PDF. X/Y y CMD_X/CMD_Y
  van en los ejes de cada robot (origen en el hombro), mm ×10.
- Registros propios solo en los "Libre" 40013–40019:
  - 40013 radio de la zona de interlock (50–2550 mm; no con el ciclo en marcha);
  - 40014 radio de búsqueda de la caja (20–150 mm);
  - 40015 modo de búsqueda (0 puntual: toma en A; 1 rastreo: barre el radio con tof1).
  Nada del ciclo depende de leerlos en el otro robot: un robot estándar los lee en 0 y no pasa nada.
- CAN: MCP2515 cristal 8 MHz, 500 kbit/s, ids de 11 bits, solo los 6 ids del PDF (0x010–0x060)
  con el esquema espejo maestro → esclavo.
- El ciclo lo controla el maestro: HMI escribe 40006 solo en el maestro y este lo pasa al
  esclavo por 0x010. A = donde toma, B = donde deja.
- Interlock de la zona I: lo tiene uno o el otro, no existe empate ni desempate. Si el otro lo
  tiene, se acerca al borde (20 mm afuera) y espera; el que lo toma no lo cede nunca y lo
  suelta solo al salir de la zona.

## Reglas de seguridad del robot (no negociables)

- Los servos arrancan siempre desde la lectura del encoder, nunca desde un ángulo supuesto.
  No afirmar que algo que mueve servos es seguro sin probarlo o revisar cada camino.
- El giro del extremo nunca más de 180° a cada lado desde el frente (cables).
- Sin límites de software en el extremo (los sacó el usuario a pedido).
- Toda retirada vertical del extremo se hace con mot homing.
- Signo del giro de la garra: + = antihorario (visto en el robot). GIRO_BAJADA = +5.
- El codo se corre mecánicamente: re-barrer antes de sintonizar; km solo 0–2.

## HMI y SCADA

- HMI = la página del ESP32 (http://<ip del ESP>), siempre en modo HMI con todos los controles.
- SCADA = `ScadaAndGate/SCADA_SCARA` (`iniciar.bat` o `npm start`, http://localhost:3000),
  solo visualización: la página no muestra controles ni Vista y el servidor responde 403 a toda
  escritura. Solo se puede elegir la IP del ESP (se guarda en `esp.json`, no se sube).
- La vista (bases de cada robot, área, eslabones, codo invertido, puntos A/B) se guarda en el
  ESP (`/api/vista`); el SCADA la lee de ahí.
- El brazo se dibuja desde X/Y con cinemática inversa (los ángulos del otro grupo no están
  definidos en el acuerdo); largo de eslabones y "Invertir codo" por robot en Vista.
- El ESP tiene `CONFIG_LWIP_MAX_SOCKETS=16`: con 10 la HMI dejaba de responder con el SCADA conectado.

## Herramientas (`tools/`, Python 3 sin dependencias)

| Comando | Qué hace |
|---|---|
| `python tools/compilar.py pcb\|sim\|todo` | Compila con el toolchain de STM32CubeIDE en `build_fw/<placa>/` y avisa si los compartidos difieren entre `Src/` y `Simulador/Src/`. |
| `python tools/grabar.py pcb\|sim` | Graba por SWD con `mode=UR`, verifica y resetea. Elige el ST-Link por número de serie (`tools/placas.json`). |
| `python tools/consola.py pcb\|sim "linea"` | Escribe una línea en la consola de la placa por SWD (en el examen no hay UART). |
| `python tools/consola.py pcb\|sim --leer [n]` | Muestra las últimas líneas de la consola. |
| `python tools/consola.py pcb\|sim --seguir seg [archivo] [--hasta patron]` | Sigue la consola en vivo. |
| `python tools/ciclo_mon.py [seg] [--iniciar] [--esp IP]` | Monitorea los registros por el gateway y detiene el ciclo si un robot da error. Solo con `--iniciar` arranca el ciclo. |
| `python tools/proxy_hmi.py [--esp IP]` | Sirve la `index.html` del repo en http://127.0.0.1:8765 contra el gateway real, para probar la HMI sin grabar el ESP. |
| `.\tools\grabar_esp.ps1 [-Puerto COM6] [-SoloCompilar]` | Compila y graba el gateway con ESP-IDF 6. |

- La consola usa las direcciones del `.elf` de `build_fw/`: tiene que ser el mismo que está
  grabado. Si se cambió el código después de grabar, compilar y grabar antes de usarla.
- Las rutas de las herramientas se buscan solas; si no, `SCARA_GCC_BIN` y `SCARA_CUBEPROG`.
- Grabar resetea la placa y la consola, `--iniciar` y los botones de la HMI mueven los robots:
  solo con el robot en un lugar seguro y si el usuario lo pidió.
- Después de grabar el ESP los robots tardan ~1 min en volver a estar en línea.
- SCADA: `npm test` en `ScadaAndGate/SCADA_SCARA`.

## Cómo trabajar

- Responder en español.
- No hacer commit ni push sin que el usuario lo pida.
- No grabar placas sin los robots conectados y sin que el usuario lo pida.
- Validar en la placa de a un paso y decir con honestidad qué se probó y qué no.

## Pendiente (al 30/11/2026)

- Probar en el robot: giro de +5° antes de bajar, gripper a 80° durante el escaneo, ciclo largo
  completo con intercambio, interlock sin desempate (cambio sin grabar).
- La protoboard del simulador pierde CAN y RS485 juntos cuando el maestro consume (sospecha de
  alimentación o masa).
- Confirmar con el otro grupo: que respondan la lectura del bloque de 24 registros, escalas y
  signo de X/Y, y que su robot no ceda ni tome el interlock si el otro lo tiene.

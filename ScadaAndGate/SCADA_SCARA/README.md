# SCADA_SCARA

SCADA web para el sistema de dos robots SCARA (Proyecto Integrador, Sistemas Embebidos — Ing. Mecatrónica UNER).
Página en HTML/CSS/JS servida por Node.js, que habla **protocolo UNER por TCP/IP** con el gateway ESP32.

Hoy es un SCADA de **prueba**: enciende/apaga y lee 4 LEDs de un ESP32-S3. Sirve para validar el enlace
completo (navegador → Node → TCP/UNER → ESP32) antes de pasar a los robots.

Documentación de origen en `reference/` (consigna de las dos instancias, protocolo UNER, diccionario CAN,
README del firmware del SCARA).

## Arquitectura

```
Navegador ──HTTP/SSE──► Node.js (este proyecto) ──TCP + UNER──► ESP32 Gateway ──Modbus RTU──► STM32 Robot 1/2
                                                                                   (CAN entre robots)
```

- El navegador no habla TCP: lo hace el servidor Node, que expone una API REST y un stream SSE.
- Node es **cliente TCP**; el ESP32 es el **servidor** (`192.168.123.43:30000`, atiende un solo cliente a la vez). Node reconecta solo.
- Sin dependencias npm: solo módulos nativos de Node (`http`, `net`, `node:test`).

## Requisitos

- [Node.js](https://nodejs.org) 18 o superior (LTS).

## Uso

```sh
npm start        # SCADA en http://localhost:3000, conectado al ESP32 real
npm test         # tests del protocolo y del enlace contra el simulador
```

Para trabajar sin el ESP32, hay un simulador (las teclas 1-4 invierten un LED):

```powershell
npm run sim                                        # terminal 1
$env:ESP_HOST = "127.0.0.1"; npm start             # terminal 2
```

Variables de entorno: `ESP_HOST` (192.168.123.43), `ESP_PORT` (30000), `HTTP_PORT` (3000), `POLL_MS` (500).

## Protocolo UNER

Definido en `reference/Protocolo de Comunicación - UNER.pdf`.

```
 [0..3]   [4]     [5]    [6]   [7 .. 7+N-1]  [7+N]
 "UNER"  LENGTH   ':'    CMD     PAYLOAD     CHECKSUM
```

- `LENGTH` = 1 (CMD) + N (payload) + 1 (checksum). Trama completa = 6 + LENGTH bytes.
- `CHECKSUM` = XOR de todos los bytes anteriores, header incluido.
- Valores multibyte en **little endian**.
- Convención usada: el ESP32 responde con el **mismo CMD** que recibió; ante un error responde `CMD 0xFF`.

## Comandos

| CMD | Nombre | Payload (petición) | Payload (respuesta) |
|---|---|---|---|
| `0x10` | `SET_LEDS` | `[mask, value]` (2 B) | `[estado]` (1 B) |
| `0x11` | `GET_LEDS` | vacío | `[estado]` (1 B) |
| `0xFF` | `ERROR` | — | `[cmd_origen, codigo]` (2 B) |

- Bit 0 = LED0 (GPIO4), bit 1 = LED1 (GPIO5), bit 2 = LED2 (GPIO6), bit 3 = LED3 (GPIO7). La página los
  muestra como LED 1 a 4. `estado` usa solo los 4 bits bajos; los bits 4 a 7 siempre valen 0.
- La carga (CMD + payload) puede tener como máximo 32 bytes.
- `SET_LEDS` cambia **solo** los LEDs que están en `mask` al valor que tengan en `value`; los demás no se tocan.
  Nuevo estado = `(estado & ~mask) | (value & mask)`.
- La respuesta de `SET_LEDS` trae el estado resultante, no el pedido.
- Códigos de error (solo los envía el ESP): `0x01` CMD desconocido, `0x02` largo de payload inválido,
  `0x03` checksum incorrecto. Si la cabecera está mal (no es `UNER`, `LEN` fuera de rango o falta el `:`),
  el ESP descarta la trama sin responder.

Ejemplos (hex):

```
GET_LEDS                  55 4E 45 52 02 3A 11 25
SET_LEDS mask=0F value=05 55 4E 45 52 04 3A 10 0F 05 28     (LED 1 y 3 ON, 2 y 4 OFF)
```

## API del servidor (navegador ↔ Node)

| Ruta | Descripción |
|---|---|
| `GET /api/events` | SSE. Evento `state` (`{connected, leds[4], esp}`) y evento `frame` (`{dir, hex}`, tramas TX/RX para el log) |
| `GET /api/leds` | Fuerza un `GET_LEDS` y devuelve el estado |
| `POST /api/leds` | Cuerpo `{led: 1..4, on: bool}` o `{mask, value}`; devuelve el estado resultante |

El servidor además sondea `GET_LEDS` cada `POLL_MS` para enterarse de cambios hechos del lado del ESP32.
Esas tramas del sondeo no aparecen en el log.

## Estructura

```
server/uner.js        encode / decode / parser de tramas UNER
server/commands.js    CMD, códigos de error, helpers de LEDs
server/esp-link.js    cliente TCP: cola de peticiones, timeout, reconexión
server/server.js      HTTP estático + API REST + SSE + sondeo
server/simulator.js   ESP32 simulado
public/index.html     página con pestañas: Panel, Estadísticas, Alarmas y Pruebas (el Panel entra en una pantalla, sin scroll)
public/cinematica.js  posición de robots y zonas (LAYOUT), cinemática directa e inversa
public/mock.js        simulador del ciclo (se reemplaza por los datos reales más adelante)
public/vista2d.js     vista en planta de los dos brazos, en SVG
public/panel.js       indicadores, robots, estadísticas y alarmas; mueve la simulación
public/leds.js        pestaña Pruebas: 4 LEDs del ESP32 (enlace real)
public/style.css      estilos propios (lo demás lo pone Bootstrap)
public/vendor/        Bootstrap 5.3.3 (CSS y JS, copia local, sin internet)
test/                 node --test
reference/            consigna, protocolo UNER, diccionario CAN, README del firmware
```

## Próximos pasos

- Agregar comandos para los robots (estado, posición, ciclo, alarmas, estadísticas) usando el mapa de
  `reference/Protocolo_CAN_V1.xlsx` y el README del firmware como base.
- Comandos desde el SCADA: inicio/fin de ciclo, parada de emergencia, velocidad.

## Agregar una pantalla nueva

Cada función que no entre en el Panel va en su propia pestaña, para que el Panel quede sin scroll.
En `public/index.html`: un botón en la barra (`data-bs-target="#page-nombre"`) y un
`<div id="page-nombre" class="tab-pane fade">` con el contenido.

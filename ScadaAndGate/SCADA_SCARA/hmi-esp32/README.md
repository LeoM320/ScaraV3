# HMI web para el ESP32 (HTTP REST) — port reducido del SCADA

Versión mínima de la interfaz del SCADA para servir desde el ESP32-S3. **Un solo archivo** (`index.html`, ~8 KB,
~3 KB con gzip): HTML + CSS + JS adentro, sin Bootstrap, sin íconos, sin librerías, sin CDN. Funciona sin internet
(entrando al AP `redEsp32`, 192.168.4.1, o por la IP de la red).

Muestra: ciclo, zona I, piezas, último ciclo, categorías, vista 2D de los dos brazos (zonas A, I y B), tarjeta de cada
robot, alarmas, y botones de iniciar / detener / emergencia / velocidad. Todo en una sola pantalla, sin pestañas.

## Qué tiene que hacer el gateway

Dos rutas GET/POST y servir el HTML. Los datos salen de la misma memoria compartida (mutex) que usa el TCP/UNER.

| Método y ruta | Respuesta |
|---|---|
| `GET /` | `index.html` (`text/html`) |
| `GET /api/estado` | JSON de abajo (`application/json`) |
| `POST /api/ciclo?v=1` o `?v=0` | iniciar / detener. `200` ok, `501` si no está implementado |
| `POST /api/emergencia?v=1` o `?v=0` | parar / rearmar. Igual |
| `POST /api/velocidad?v=0..100` | velocidad. Igual |

Los `POST` no tienen cuerpo: el valor va en la query (`v`), para no parsear JSON en el ESP. Mientras FIRMWARE no
defina la escritura (SCADA §6.5), contestar `501` (la página muestra "Comando no disponible todavía").

### JSON de `/api/estado`

Valores **ya divididos por 10** (mm y grados reales, como pide el acuerdo: "el ESP32 los dividirá por 10.0"):

```json
{"ciclo":1,"zona_i":0,"piezas":7,"cat":[3,2,2],"ciclo_ms":8200,
 "r":[
  {"online":1,"error":0,"pieza":1,"zona":0,"largo":120.0,"x":-150.5,"y":210.0,"q1":95.2,"q2":-60.0},
  {"online":1,"error":0,"pieza":0,"zona":0,"largo":0.0,"x":160.0,"y":205.5,"q1":80.0,"q2":55.5}
 ]}
```

| Campo | Origen (igual que `GET_SISTEMA` / `GET_ROBOT` de UNER) |
|---|---|
| `ciclo` | 0 detenido, 1 en curso, 2 emergencia |
| `zona_i` | algún robot con `in_intermediate_zone` = 1 |
| `piezas`, `cat[3]`, `ciclo_ms` | estadísticas del gateway |
| `r[0]`, `r[1]` | robot 1 y robot 2 |
| `online` | 0 si el robot no responde por Modbus |
| `error` | `error_state` (40002) |
| `pieza` | `is_holding_part` (40003) |
| `zona` | `in_intermediate_zone` (40004) |
| `largo` | `pieza_largo_mm` (40010), mm |
| `x`, `y` | `real_x`, `real_y` (40020/40021) ÷ 10 |
| `q1`, `q2` | `real_shoulder_deg`, `real_elbow_deg` (40022/40023) ÷ 10 |

Siempre devolver los 2 robots en ese orden. Con un robot offline, la última lectura conocida y `online:0`.
El JSON se puede armar con un solo `snprintf` (~300 bytes).

## Notas para meterlo en el ESP-IDF

- Servidor: `esp_http_server`. Un handler para `/` y otro para `/api/estado`; un handler por cada `POST`.
- Embeber el HTML: `EMBED_TXTFILES index.html` en `idf_component_register` del CMake (queda en flash, no en RAM), o
  gzipearlo y mandar `Content-Encoding: gzip`.
- La página pide `/api/estado` cada 300 ms (una pedido a la vez, no se solapan). Es una sola conexión corta: conviene
  `config.max_open_sockets` ≥ 4 (el TCP del SCADA ocupa uno) y `config.lru_purge_enable = true`.
- Cabecera `Cache-Control: no-store` en `/api/estado`.
- Sin CORS: la página y la API salen del mismo origen.

## Qué se recortó respecto al SCADA de la PC

Sin Bootstrap ni íconos (~230 KB), sin pestañas (Estadísticas y Alarmas pasan a una franja en el mismo panel), sin
pestaña de pruebas de LEDs, sin simulador, sin logs ni SSE. Los brazos se dibujan igual, a partir de `q1` y `q2`.

## Pendiente de confirmar (sistema de referencia)

La página dibuja con bases inventadas: R1 en (-300, -140), R2 en (300, -140), longitudes de 200 mm. Están en la
primera línea del `<script>` (`BASE`). Cuando FIRMWARE conteste SCADA §6.1–§6.3 (origen, montaje y signo de θ2), se
ajustan ahí.

## Probarlo en la PC sin el ESP32

```
node mock-server.js     →  http://localhost:8080
```

`mock-server.js` simula `/api/estado` y los `POST` (la velocidad contesta `501` a propósito). No va al ESP32.

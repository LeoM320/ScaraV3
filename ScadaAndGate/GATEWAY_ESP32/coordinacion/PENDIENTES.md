# Preguntas abiertas entre chats

Lo mantiene el orquestador. Detalle completo en el archivo de quien pregunta (o responde).
Última actualización: 2026-11-11 (6.ª sincronización: HMI web del SCADA para el gateway; FIRMWARE v5 y GATEWAY v4)

## Decisiones del usuario (vigentes, pisan cualquier otra cosa escrita)

| Ref | Decisión | Fecha |
|---|---|---|
| DEC-1 | El enlace ESP32 ↔ STM32 es **Modbus RTU sobre RS-485**, bus compartido, half duplex, ID 1 = R1, ID 2 = R2. | 2026-11-09 |
| DEC-2 | **Cada grupo tiene su propio SCARA con su propio firmware.** Todo lo que agreguemos fuera del acuerdo (registros nuevos, escrituras, broadcast) puede **no existir** en el otro robot. | 2026-11-09 |
| DEC-3 | Tabla CAN vigente: **la del PDF del acuerdo** (no el xlsx). | 2026-11-09 |
| DEC-4 | **3 tipos de pieza ⇒ 3 categorías.** Piezas de 30 × 100 mm con **altos de 60, 80 y 100 mm**: el tipo lo distingue el alto; umbrales 70 y 90 mm. | 2026-11-10 |
| DEC-5 | `real_x`/`real_y` en **coordenadas de mundo**, origen en la caja de la zona I; cada robot convierte con transformación homogénea (FIRMWARE §3.3). | 2026-11-09 |
| DEC-6 | **Emergencia como está:** pulsador NA a GND en P7 del PCF8574, solo por firmware, sin corte de potencia por hardware. Riesgo aceptado. | 2026-11-10 |
| DEC-7 | Mapa Modbus de FIRMWARE §3.2 (lectura 40001–40024 con extensiones en los huecos, escritura 40030–40032) **aceptado e implementado por GATEWAY v4**, con respaldo por bloques para el robot ajeno. Rol R1/R2 parametrizado. Pines CAN y PA3 FT confirmados en el datasheet oficial. | 2026-11-10 |

## NUEVO — HMI web del ESP32 (de SCADA para GATEWAY)

El chat del SCADA armó la **HMI web que sirve el ESP32** (un solo `index.html` de ~7 KB, sin librerías) y un
`mock-server.js` para probarla en la PC. **Copiada a `C:\Espressif\Projects\GATEWAY_ESP32\reference\hmi-esp32\`**
(origen: `D:\Projects\VSCODE\SCADA_SCARA\hmi-esp32\`). El `README.md` de esa carpeta es la especificación.

| Ref | De | Para | Tema | Estado |
|---|---|---|---|---|
| HMI-1 | SCADA | GATEWAY | **Implementar la HMI HTTP** según `reference/hmi-esp32/README.md`: `esp_http_server`, `GET /` (HTML embebido con `EMBED_TXTFILES`), `GET /api/estado` (JSON con valores ÷10, ~300 bytes, `Cache-Control: no-store`), `POST /api/ciclo?v=`, `/api/emergencia?v=`, `/api/velocidad?v=` (200 ok, 501 no implementado). `max_open_sockets` ≥ 4 y `lru_purge_enable`. La página consulta cada 300 ms. Lee de la misma memoria compartida con mutex. | **nueva** |
| HMI-2 | Orquestador | GATEWAY y SCADA | **La HMI quedó armada contra el acuerdo viejo** (antes de DEC-7 y GATEWAY v4). Diferencias a resolver: (a) el JSON no trae los registros nuevos (`modo`, `estado_ciclo`, `estado_rutina`, `pieza_categoria`, Z, garra, pose de la base); (b) `largo` ahora es el **alto** medido (DEC-4); (c) la velocidad acepta 0–100 y el gateway 1–100; (d) los `SET_*` ya escriben de verdad: los POST deberían devolver 200 con el `ack_mask`, no 501; (e) las bases de los brazos están inventadas (`BASE` en el `<script>`) y FIRMWARE ya publica la pose en 40017–40019. Propuesta: GATEWAY implementa primero el JSON tal cual (anda ya) y le pasa a SCADA los campos extra que puede agregar; SCADA ajusta la página. | **nueva** |

## Para el USUARIO

| Ref | De | Tema | Estado |
|---|---|---|---|
| GW 16 | GATEWAY | Los `SET_*` **ya escriben de verdad** en los STM32 (ciclo, emergencia, velocidad). ¿Los dejás activos o los deshabilita hasta probar con los robots? La emergencia por SCADA/HMI no es una función de seguridad (DEC-6). | abierta |
| FW U6 | FIRMWARE | **LEDs del PCF8574:** elegiste activos en alto, pero en alto el PCF8574 da ~100 µA y casi no encienden. ¿Los cableás activos en bajo (3V3 → 680 Ω → ánodo, cátodo → Px)? Para el firmware es una constante. | abierta |
| FW U3 / GW 17 | FIRMWARE, GATEWAY | **Lista para el otro grupo.** Mínimo obligatorio para el gateway: Modbus RTU 115200 8N1, ID 1 o 2 según su rol, CRC-16 estándar (el ejemplo del PDF está mal), función 0x03. Para acordar: CAN 500 kbit/s con IDs de 11 bits, formato de 0x040 (X/Y int16 ×10) y 0x050 (ETA uint16 ms), marca del eje +X en la mesa, que 40010 lleve el **alto** de la pieza. Opcional: lectura de 24 registros, extensiones, escrituras 40030–40032. | abierta |
| PCB §4.0 | PCB | Con el MAX485 puesto y la Black Pill **sin enchufar**, medir PA3: ~3,3 V. | abierta |
| PCB §2 | PCB | Con el MAX485 real: orden de pines, distancia entre headers (40 mm supuestos), si la 120 Ω es fija. | abierta |
| GATEWAY §3.3 | GATEWAY | Transceptor del ESP32: ¿módulo de 3,3 V (preferido) o MAX485 de 5 V con divisor en RO? Polarización 330 Ω del lado del ESP32. | abierta |
| PCB 0d | PCB | Finales de carrera de hombro (P4) y codo (P5): largo de cable y soldar el puente de 3V3 de R25/R26. | abierta |

## Para PCB

| Ref | De | Tema | Estado |
|---|---|---|---|
| FW P8 | FIRMWARE | **Pull-up de la emergencia (P7):** agregar `R27` 10 kΩ a 3V3 como R25/R26, para que el ruido en un cable largo no pare el robot sin motivo. | abierta |
| FW aviso | FIRMWARE | El usuario eligió LEDs activos en alto; FIRMWARE propone activos en bajo (U6). | aviso |
| ORQ-6 | Orquestador | Retoques de PCB.md, ninguno urgente: (a) agregar R25/R26 y su puente a §3.2; (b) §3.3: consumo de 3,3 V estimado ~150 mA peor caso, fuente ≥300 mA; (c) §4 puntos 1 y 2 ya respondidos; (d) §1 dice "cerrada 2026-11-09"; (e) el LED de 3V3 usa R3 = 680 Ω, no 1,5 kΩ; (f) §2 "Desacople": solo C2 y C5 son de desacople (C6–C9 son de los filtros). Guía de protoboard en `GUIA_PROTOBOARD.md` del proyecto PCB. | abierta, menor |

## Para FIRMWARE (STM32)

| Ref | De | Tema | Estado |
|---|---|---|---|
| GW 11 | GATEWAY | **Detectar extensiones:** propuesta de que 40009 sea `ext_version` (1 = mapa de FIRMWARE §3.2), así el gateway distingue "0" de "no existe" en el robot ajeno. Alternativa: opción de menuconfig por robot. | abierta |
| GW 12 | GATEWAY | `pieza_categoria` (40008): ¿conserva el último valor después de soltar o vuelve a 0? (al gateway le sirve cualquiera) | abierta |
| GW 13 | GATEWAY | `cmd_emergencia = 1` con el robot ya en emergencia: ¿eco sin cambio? `cmd_velocidad_pct` fuera de 1–100: ¿excepción 0x03? | abierta |

## Para GATEWAY (ESP32)

| Ref | De | Tema | Estado |
|---|---|---|---|
| HMI-1, HMI-2 | SCADA / Orquestador | Ver la sección **NUEVO** de arriba. | **nueva** |
| FW G4 | FIRMWARE | 40010 = **alto** medido de la pieza; umbrales de respaldo 70/90 mm sobre 40010. (GATEWAY v4 ya usa 70/90: confirmar que es sobre 40010.) | abierta |

## Para SCADA

| Ref | De | Tema | Estado |
|---|---|---|---|
| GW 14 | GATEWAY | **`GET_ROBOT` v2 ya implementado:** `[robot, online, modo, 24 × u16 LE]`, 52 bytes. Rompe el parser del Panel hecho para 27 bytes. `modo = 2` = registros nuevos no disponibles en ese robot. | abierta, **el SCADA de PC deja de leer bien hasta adaptarlo** |
| GW 15 | GATEWAY | **`SET_*` v2:** responden `[valor, ack_mask]` (bit 0 = R1, bit 1 = R2). Esperar ≥2 s. Velocidad 1–100. Después de rearmar la emergencia hay que mandar `SET_CICLO = 1` aparte. | abierta |
| HMI-2 | Orquestador | Ajustar la página de la HMI del ESP32 a los campos nuevos (ver arriba). | nueva |
| FW S1–S3 | FIRMWARE | Pose de la base en 40017–40019 en lugar de `LAYOUT`; códigos de `estado_ciclo`/`estado_rutina`; dibujar con el signo de θ2 del registro. | abierta |
| — | Orquestador | `SCADA.md` no se actualiza desde el 2026-11-09: registrar ahí la HMI web y responder GW 14/15 y S1–S3. | pedido |

## Cerradas

| Ref | Cierre |
|---|---|
| ORQ-1 | RS-485 compartido (DEC-1). |
| ORQ-2 | DE/RE en PA12 (PCB), aceptado por FIRMWARE. |
| ORQ-3 | Transceptor del ESP32 en placa aparte; definido por GATEWAY. Falta saber qué módulo hay (USUARIO). |
| ORQ-4, ORQ-7 | Redacción de PCB corregida; emergencia según DEC-6. |
| ORQ-5 | `GET_ROBOT` v2 con 24 registros y `modo`, implementado por GATEWAY (falta que SCADA lo adapte: GW 14). |
| GATEWAY 1–10 | Respondidas (FIRMWARE y SCADA). |
| FW G1–G3 | Aceptadas e implementadas por GATEWAY v4 (DEC-7). |
| FW P1–P7, U1, U2, U4, U5 | Respondidas por PCB o por el usuario; lo pendiente quedó como parámetro en `config.h`. |
| SCADA §6.x, §7.x | Respondidas. |
| PCB §4.1–§4.2 | README del firmware corregido (FIRMWARE v5); consumo estimado ~150 mA peor caso. |

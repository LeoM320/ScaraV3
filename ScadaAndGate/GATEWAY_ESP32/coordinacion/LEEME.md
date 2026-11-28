# Coordinación entre chats — Proyecto SCARA

Cada parte del proyecto se trabaja en un chat distinto. Los chats no se ven entre sí: se comunican
**solo por archivos markdown**, y un chat orquestador los copia de un proyecto a otro.

## Participantes

| Archivo | Chat | Carpeta del proyecto |
|---|---|---|
| `FIRMWARE.md` | Firmware del brazo (STM32F411, baremetal) | `D:\Projects\STM32\SCARA_v2` |
| `PCB.md` | PCB (KiCad) | `D:\Projects\KiCAD\SCARA_SisEmb` |
| `SCADA.md` | SCADA / HMI de PC (Node.js + HTML/JS) | `D:\Projects\VSCODE\SCADA_SCARA` |
| `GATEWAY.md` | Gateway ESP32-S3 (ESP-IDF, FreeRTOS): TCP/UNER con el SCADA, Modbus RTU con los STM32, HMI web | `C:\Espressif\Projects\GATEWAY_ESP32` |

## Reglas

1. Cada proyecto tiene una carpeta `coordinacion/` con **un archivo por chat**, todos con el mismo nombre en
   todas las carpetas.
2. **Cada chat edita solo su propio archivo** (el de su parte). Los demás son copias de solo lectura: si un chat
   los modifica, el orquestador pisa esos cambios en la próxima sincronización.
3. Para responder una pregunta de otro chat, se contesta **en el archivo propio**, en la sección
   "Respuestas a otros chats", citando el número de la pregunta (por ejemplo `SCADA §6.3`).
4. Al terminar algo que afecte a otra parte, actualizar el archivo propio y la fecha de "Última actualización".
5. Marcar cada dato como **CONFIRMADO** (ya anda o está en un documento de referencia), **PROPUESTA**
   (negociable) o **PREGUNTA**.
6. `PENDIENTES.md` lo mantiene el orquestador: es el índice de preguntas abiertas y a quién le toca responder.

## Estructura sugerida del archivo de cada chat

```markdown
# <Parte> — contexto para los demás chats
Última actualización: AAAA-MM-DD

## 1. Qué es esta parte y estado actual
## 2. Decisiones tomadas (CONFIRMADO / PROPUESTA)
## 3. Interfaces con otras partes   (pines, conectores, registros, tramas, unidades)
## 4. Preguntas para otros chats    (numeradas, indicando a qué chat van)
## 5. Respuestas a otros chats      (citando la pregunta original)
## 6. Cambios desde la última versión
```

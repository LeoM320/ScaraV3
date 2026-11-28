/**
 * @file main.c
 * @brief Gateway ESP32-S3 del sistema SCARA.
 *
 * =========================================================================================
 *                                   ARQUITECTURA
 * =========================================================================================
 *
 *   celular --WiFi AP--> [ hmi.c  HTTP :80 ] --+                 +--> robot 1 (nuestro STM32)
 *                                               |                 |
 *   SCADA  --WiFi STA--> [ tcp.c  UNER :30000]--+--> robots.c ----+   Modbus RTU, RS-485
 *                                               |    (maestro)    |   115200 8E1
 *                                               |                 +--> robot 2 (otro grupo)
 *                                               +--> consola.c -----> UART directa al STM32
 *                                                    (UNER + log)     (microrl, depuracion)
 *
 * Modulos (uno por funcionalidad):
 * - wifi.c:    APSTA, red guardada en NVS, escaneo.
 * - robots.c:  maestro Modbus RTU. Una tarea lee los 64 registros de cada robot y manda las
 *              escrituras que piden la web o el SCADA. Datos compartidos con mutex.
 * - consola.c: lineas de consola hacia nuestro STM32 y log de lo que imprime.
 * - hmi.c:     HTTP (pagina + API REST).
 * - tcp.c:     servidor UNER para el SCADA.
 *
 * Tareas (FreeRTOS): bus (robots.c), consola, tcp, httpd y la de un solo uso que reconecta el
 * WiFi. Ninguna comparte datos sin mutex.
 * =========================================================================================
 */

#include "wifi.h"
#include "robots.h"
#include "consola.h"
#include "hmi.h"
#include "tcp.h"

/**
 * @brief Punto de entrada: inicia cada modulo; despues todo corre en sus tareas.
 */
void app_main(void){
	wifi_iniciar();
	robots_iniciar();
	consola_iniciar();
	hmi_iniciar();
	tcp_iniciar();
}

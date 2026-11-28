/**
 * @file hmi.h
 * @brief Servidor HTTP: entrega la pagina (index.html embebido) y la API REST.
 */

#ifndef HMI_H
#define HMI_H

/**
 * @brief Arranca el servidor HTTP en el puerto 80 y registra las rutas:
 * - GET  /                      pagina HMI/SCADA.
 * - GET  /api/estado            {"fuente":"gateway","r":[{"online":0|1,"reg":[64]},{...}]}
 * - POST /api/escribir?r=&reg=&v=   escribe un registro de un robot.
 * - POST /api/consola           cuerpo c=<linea>: consola de nuestro STM32.
 * - GET  /api/log?desde=        texto de la consola (encabezado X-Log-Total).
 * - GET  /api/wifi, POST /api/wifi (ssid=&pass=&ip=), GET /api/wifi/redes.
 */
void hmi_iniciar(void);

#endif /* HMI_H */

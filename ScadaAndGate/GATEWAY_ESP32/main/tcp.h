/**
 * @file tcp.h
 * @brief Servidor TCP con protocolo UNER para el SCADA (puerto GW_TCP_PUERTO).
 */

#ifndef TCP_H
#define TCP_H

/**
 * @brief Lanza la tarea del servidor (un cliente a la vez).
 */
void tcp_iniciar(void);

#endif /* TCP_H */

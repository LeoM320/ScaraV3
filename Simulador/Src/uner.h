/**
 * @file    uner.h
 * @brief   Enlace UNER con el ESP32 por USART1 (la misma linea que la consola): consola remota.
 */
#ifndef UNER_H
#define UNER_H

#include <stdint.h>

void uner_recibir(uint8_t dato);
int uner_procesar(void);
void cmd_uner(int argc, const char *const *argv);

#endif

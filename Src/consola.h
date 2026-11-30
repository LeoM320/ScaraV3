/**
 * @file    consola.h
 * @brief   Consola de texto (microrl) por USART1, compartida con el enlace UNER del ESP32.
 */
#ifndef CONSOLA_H
#define CONSOLA_H

#include <stdint.h>

void consola_iniciar(void);
void consola_procesar(void);
void consola_redibujar(void);
void enviar(const char *texto);
void consola_guardar(uint8_t dato);
int consola_hay_tecla(void);
void consola_descartar_tecla(void);
void consola_tx_trama(const volatile uint8_t *trama, uint8_t n);
int consola_tx_libre(void);
int consola_ejecutar(int argc, const char *const *argv);
void consola_interno(int argc, const char *const *argv);
void led_latir(void);

#endif

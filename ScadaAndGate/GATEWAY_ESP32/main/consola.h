/**
 * @file consola.h
 * @brief Consola de nuestro STM32 por UART directa (tramas UNER): mandar lineas y leer lo
 *        que imprime (log).
 */

#ifndef CONSOLA_H
#define CONSOLA_H

#include <stdint.h>

#define CONSOLA_LINEA	60		///< Largo maximo de una linea.

/** Resultado de consola_ejecutar. */
enum {
	CONSOLA_OK = 1,				///< El STM32 la acepto.
	CONSOLA_OCUPADO,			///< Todavia corre la anterior.
	CONSOLA_SIN_RESPUESTA,		///< No respondio (desconectado o sin firmware).
	CONSOLA_INVALIDA,			///< Linea vacia, muy larga o con caracteres no imprimibles.
};

/**
 * @brief Configura la UART (115200 8N1) y lanza la tarea que la lee.
 */
void consola_iniciar(void);

/**
 * @brief Manda una linea al STM32 y espera su respuesta (como mucho 300 ms).
 * @param texto linea, 1..CONSOLA_LINEA caracteres imprimibles.
 * @return CONSOLA_OK, CONSOLA_OCUPADO, CONSOLA_SIN_RESPUESTA o CONSOLA_INVALIDA.
 */
int consola_ejecutar(const char *texto);

/**
 * @brief Copia la salida de la consola desde la posicion desde.
 * @param desde posicion (bytes desde el arranque). Si ya no esta, se copia desde lo mas viejo.
 * @param dst destino.
 * @param n tamano.
 * @param total posicion para el proximo pedido.
 * @return bytes copiados.
 */
int consola_log(uint32_t desde, char *dst, int n, uint32_t *total);

#endif /* CONSOLA_H */

/**
 * @file    uner.c
 * @brief   Enlace UNER con el ESP32: el ESP manda lineas de consola y recibe lo que imprimen.
 *
 * USART1 (PB6 TX, PB7 RX, conector P2), 115200 8N1, compartida con la consola de texto. Los
 * datos del robot (registros) ya no viajan por aca: el ESP los lee por Modbus RTU (modbus.c).
 *
 * Trama:   'U' 'N' 'E' 'R' LEN ':' CMD payload CHK
 *          LEN = 1 (CMD) + N (payload) + 1 (CHK);  CHK = XOR de todos los bytes anteriores.
 *
 * | CMD  | Pedido (payload)         | Respuesta (payload)                                  |
 * |------|--------------------------|------------------------------------------------------|
 * | 0x42 | CONSOLA [texto 1..60]    | [1 aceptada / 0 todavia corre la anterior]           |
 * | 0xFF | -                        | ERROR [cmd, codigo]: 1 cmd desconocido, 2 largo, 3 checksum, 4 texto invalido |
 *
 * La linea aceptada la ejecuta el loop (uner_procesar) igual que si se escribiera en la
 * consola; lo que el comando imprime sale por la misma UART y el ESP lo muestra en la web.
 *
 * Convivencia con la consola: los bytes que pueden ser el principio de una trama ('U' 'N' 'E'
 * 'R' LEN ':') se retienen; si la cabecera no se completa, pasan a la consola. Una 'U'
 * escrita a mano aparece recien con la tecla siguiente.
 */
#include <stdio.h>
#include <string.h>

#include "uner.h"
#include "consola.h"
#include "sistema.h"

#define UNER_CONSOLA	0x42	///< Ejecuta una linea de consola.
#define UNER_ERROR		0xFF	///< Respuesta de error.
#define UNER_LINEA		60		///< Largo maximo de la linea.
#define UNER_MAX		(UNER_LINEA + 1)	///< Carga maxima (CMD + payload).

/* ============================================================================ DATOS */

static volatile uint8_t rx[UNER_MAX + 7];		///< Trama que se esta recibiendo.
static volatile uint8_t rx_n;					///< Bytes de la trama ya aceptados.
static volatile uint8_t tx[10];					///< Respuesta (como mucho 3 bytes de carga).
static volatile char linea[UNER_LINEA + 1];		///< Linea pendiente de ejecutar.
static volatile uint8_t linea_n;				///< Largo de linea (0 = no hay).
static volatile uint16_t cuenta_ok;				///< Lineas aceptadas.
static volatile uint16_t cuenta_mal;			///< Tramas descartadas (checksum, largo o texto).

/* ========================================================================== TRAMAS */

/**
 * @brief Arma una respuesta de 1 a 3 bytes de carga y la manda (desde la interrupcion).
 * @param cmd comando.
 * @param a primer byte del payload.
 * @param b segundo byte (solo si n == 3).
 * @param n bytes de carga (CMD + payload).
 */
static void responder(uint8_t cmd, uint8_t a, uint8_t b, uint8_t n)
{
	uint8_t chk = 0;
	tx[0] = 'U';
	tx[1] = 'N';
	tx[2] = 'E';
	tx[3] = 'R';
	tx[4] = n + 1;
	tx[5] = ':';
	tx[6] = cmd;
	tx[7] = a;
	tx[8] = b;
	for (int i = 0; i < 6 + n; i++) {
		chk ^= tx[i];
	}
	tx[6 + n] = chk;
	consola_tx_trama(tx, 7 + n);
}

/**
 * @brief Atiende una trama completa con checksum correcto (desde la interrupcion).
 * @param c carga: c[0] = CMD, despues el texto.
 * @param n bytes de carga.
 */
static void atender(const volatile uint8_t *c, uint8_t n)
{
	uint8_t largo = n - 1;
	uint8_t error = 0;

	if (c[0] != UNER_CONSOLA) {
		error = 1;
	} else if (largo < 1 || largo > UNER_LINEA) {
		error = 2;
	} else {
		for (uint8_t i = 1; i < n && !error; i++) {
			if (c[i] < ' ' || c[i] > '~') {
				error = 4;		/* solo texto imprimible */
			}
		}
	}
	if (error) {
		cuenta_mal++;
		responder(UNER_ERROR, c[0], error, 3);
		return;
	}
	responder(UNER_CONSOLA, linea_n == 0, 0, 2);
	if (linea_n == 0) {
		for (uint8_t i = 0; i < largo; i++) {
			linea[i] = c[1 + i];
		}
		linea[largo] = '\0';
		linea_n = largo;
		cuenta_ok++;
	}
}

/**
 * @brief Maquina de estados de recepcion, un byte por llamada (desde la interrupcion de
 *        USART1).
 *
 * rx_n dice cuantos bytes ya encajaron: 'U' 'N' 'E' 'R', LEN valido, ':'. Si uno no encaja,
 * lo retenido y el byte nuevo van a la consola (salvo una 'U', que puede empezar otra trama).
 * @param dato byte recibido.
 */
void uner_recibir(uint8_t dato)
{
	uint8_t p = rx_n;
	rx[p++] = dato;
	if ((p <= 4 && dato != "UNER"[p - 1]) || (p == 5 && (dato < 2 || dato > UNER_MAX + 1)) || (p == 6 && dato != ':')) {
		for (uint8_t i = 0; i + 1 < p; i++) {
			consola_guardar(rx[i]);		/* no era una trama: es texto de la consola */
		}
		rx_n = 0;
		if (dato == 'U') {
			rx[0] = 'U';
			rx_n = 1;
		} else {
			consola_guardar(dato);
		}
		return;
	}
	rx_n = p;
	if (p > 6 && p == 6 + rx[4]) {
		uint8_t n = rx[4] - 1;
		uint8_t chk = 0;
		rx_n = 0;
		for (int i = 0; i < 6 + n; i++) {
			chk ^= rx[i];
		}
		if (!consola_tx_libre()) {
			return;						/* todavia sale la respuesta anterior: se descarta */
		}
		if (chk != rx[6 + n]) {
			cuenta_mal++;
			responder(UNER_ERROR, rx[6], 3, 3);
			return;
		}
		atender(&rx[6], n);
	}
}

/* ============================================================================== API */

/**
 * @brief Desde el loop: si el ESP32 mando una linea, la separa en palabras y la ejecuta como
 *        la consola. Antes imprime "[esp] linea" para que se vea en el registro.
 *
 * No se llama desde tareas_fondo(): un comando "live" no puede ejecutar otro comando.
 * @return 1 si ejecuto algo (para redibujar el prompt).
 */
int uner_procesar(void)
{
	char texto[UNER_LINEA + 1];
	const char *argv[10];
	int argc = 0;
	char *p = texto;

	if (linea_n == 0) {
		return 0;
	}
	for (uint8_t i = 0; i <= linea_n; i++) {
		texto[i] = linea[i];
	}
	enviar("\r\n[esp] ");
	enviar(texto);
	enviar("\r\n");
	while (*p != '\0' && argc < 10) {
		while (*p == ' ') {
			*p++ = '\0';
		}
		if (*p == '\0') {
			break;
		}
		argv[argc++] = p;
		while (*p != '\0' && *p != ' ') {
			p++;
		}
	}
	if (argc > 0) {
		consola_ejecutar(argc, argv);
	}
	linea_n = 0;						/* recien ahora acepta otra */
	return 1;
}

/**
 * @brief uner: contadores del enlace con el ESP32.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_uner(int argc, const char *const *argv)
{
	char resp[96];
	(void)argv;
	if (argc != 1) {
		enviar("ERROR: uso: uner\r\n");
		return;
	}
	snprintf(resp, sizeof(resp), "uner: USART1 (PB6 TX, PB7 RX) compartida con la consola; lineas ok %u, tramas mal %u\r\n",
			 cuenta_ok, cuenta_mal);
	enviar(resp);
}

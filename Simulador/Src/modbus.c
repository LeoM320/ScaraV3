/**
 * @file    modbus.c
 * @brief   Esclavo Modbus RTU por RS-485: el maestro (ESP32) lee y escribe el mapa de
 *          registros (registros.h).
 *
 * Hardware: USART6 con el MAX485. PA11 = TX (DI), PA12 = RX (RO, por un divisor 1k/2k desde
 * 5 V), PA10 = DE y /RE juntos (10k a GND: sin manejar, el transceptor escucha).
 * Linea: 115200 baudios, 8 bits de datos, paridad par, 1 stop (8E1).
 *
 * Recepcion (interrupcion): cada byte va al buffer; el IDLE de la USART (la linea quedo un
 * caracter sin datos) marca el fin de la trama. Modbus pide 3,5 caracteres de silencio entre
 * tramas; el maestro manda cada trama de corrido, asi que alcanza con el IDLE.
 * Atencion (loop, modbus_procesar): verifica direccion y CRC, ejecuta la funcion y arma la
 * respuesta. Transmision (interrupcion): DE en alto, bytes con TXE y, al terminar el ultimo
 * (TC), DE en bajo para volver a escuchar.
 *
 * Funciones: 03 leer registros, 06 escribir uno, 16 escribir varios. Excepciones: 01 funcion,
 * 02 direccion, 03 valor, 04 no se puede ahora. La direccion 0 (broadcast) se ejecuta sin
 * responder.
 */
#include <stdio.h>
#include <string.h>

#include "modbus.h"
#include "registros.h"
#include "config.h"
#include "sistema.h"
#include "consola.h"

#define MB_TAM		256		///< Tamano maximo de una trama RTU.

/* ============================================================================ DATOS */

static volatile uint8_t rx[MB_TAM];		///< Trama recibida.
static volatile uint16_t rx_n;			///< Bytes recibidos.
static volatile uint8_t rx_lista;		///< 1 = trama completa (IDLE), la atiende el loop.
static volatile uint8_t rx_error;		///< 1 = hubo error de paridad, ruido o trama: se descarta.
static uint8_t tx[MB_TAM];				///< Respuesta.
static volatile uint16_t tx_n;			///< Bytes de la respuesta.
static volatile uint16_t tx_i;			///< Proximo byte a mandar.
uint16_t modbus_ok;						///< Tramas atendidas (para este id o broadcast).
uint16_t modbus_crc_mal;				///< Tramas descartadas por CRC o error de linea.

/* ============================================================================= CRC */

/**
 * @brief CRC-16 de Modbus (polinomio 0xA001 reflejado, inicio 0xFFFF).
 * @param d datos.
 * @param n cantidad de bytes.
 * @return CRC; en la trama va el byte bajo primero.
 */
static uint16_t crc16(const volatile uint8_t *d, uint16_t n)
{
	uint16_t crc = 0xFFFF;
	for (uint16_t i = 0; i < n; i++) {
		crc ^= d[i];
		for (int b = 0; b < 8; b++) {
			crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
		}
	}
	return crc;
}

/* ===================================================================== INTERRUPCION */

/**
 * @brief Interrupcion de USART6: recibe bytes hasta el IDLE y manda la respuesta.
 *
 * Con 8E1 (M = 1, PCE = 1) el bit de paridad ocupa el noveno bit: DR trae 8 bits de datos.
 * Leer SR y despues DR borra RXNE, IDLE, ORE, NE, FE y PE.
 */
void USART6_IRQHandler(void)
{
	uint32_t sr = USART6->SR;

	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		uint8_t d = USART6->DR;
		if (sr & (USART_SR_PE | USART_SR_FE | USART_SR_NE | USART_SR_ORE)) {
			rx_error = 1;
		}
		if (!rx_lista) {
			if (rx_n < MB_TAM) {
				rx[rx_n++] = d;
			} else {
				rx_error = 1;
			}
		}
	} else if (sr & USART_SR_IDLE) {
		(void)USART6->DR;			/* borra IDLE */
		if (rx_n > 0 && !rx_lista) {
			rx_lista = 1;
		}
	}

	if ((USART6->CR1 & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
		if (tx_i < tx_n) {
			USART6->DR = tx[tx_i++];
		} else {
			/* Ultimo byte en el registro de desplazamiento: esperar TC para soltar la linea. */
			USART6->CR1 = (USART6->CR1 & ~USART_CR1_TXEIE) | USART_CR1_TCIE;
		}
	}
	if ((USART6->CR1 & USART_CR1_TCIE) && (sr & USART_SR_TC)) {
		USART6->CR1 &= ~USART_CR1_TCIE;
		GPIOA->BSRR = GPIO_BSRR_BR10;	/* DE en bajo: el MAX485 vuelve a escuchar */
		tx_n = 0;
	}
}

/* ========================================================================= TRAMAS */

/**
 * @brief Agrega el CRC a la respuesta (tx[0..n-1]) y la empieza a mandar.
 * @param n bytes de la respuesta sin CRC.
 */
static void responder(uint16_t n)
{
	uint16_t crc = crc16(tx, n);
	tx[n] = crc & 0xFF;
	tx[n + 1] = crc >> 8;
	tx_i = 0;
	tx_n = n + 2;
	GPIOA->BSRR = GPIO_BSRR_BS10;		/* DE en alto: el MAX485 maneja la linea */
	USART6->CR1 |= USART_CR1_TXEIE;
}

/**
 * @brief Atiende una trama con direccion y CRC correctos y arma la respuesta en tx.
 * @param t trama (sin CRC).
 * @param n bytes de la trama sin CRC.
 * @return bytes de la respuesta sin CRC (con una excepcion: 3).
 */
static uint16_t atender(const volatile uint8_t *t, uint16_t n)
{
	uint8_t fn = t[1];
	uint16_t ini = (t[2] << 8) | t[3];
	uint16_t cant = (t[4] << 8) | t[5];
	uint8_t ex = 0;

	tx[0] = t[0];
	tx[1] = fn;
	if (fn == 3) {								/* leer registros */
		if (n != 6 || cant < 1 || cant > 125) {
			ex = 0x03;
		} else if (ini + cant > REGS_N) {
			ex = 0x02;
		} else {
			tx[2] = cant * 2;
			for (uint16_t i = 0; i < cant; i++) {
				tx[3 + 2 * i] = regs[ini + i] >> 8;		/* Modbus: byte alto primero */
				tx[4 + 2 * i] = regs[ini + i] & 0xFF;
			}
			return 3 + 2 * cant;
		}
	} else if (fn == 6) {						/* escribir un registro: ini = registro, cant = valor */
		if (n != 6) {
			ex = 0x03;
		} else if (ini >= REGS_N) {
			ex = 0x02;
		} else {
			ex = regs_escribir(ini, cant);
			if (!ex) {
				memcpy(tx, (const void *)t, 6);	/* respuesta = eco del pedido */
				return 6;
			}
		}
	} else if (fn == 16) {						/* escribir varios */
		if (n < 7 || cant < 1 || cant > 123 || t[6] != cant * 2 || n != 7 + cant * 2) {
			ex = 0x03;
		} else if (ini + cant > REGS_N) {
			ex = 0x02;
		} else {
			for (uint16_t i = 0; i < cant && !ex; i++) {
				ex = regs_escribir(ini + i, (t[7 + 2 * i] << 8) | t[8 + 2 * i]);
			}
			if (!ex) {
				memcpy(tx, (const void *)t, 6);	/* respuesta: direccion, funcion, inicio y cantidad */
				return 6;
			}
		}
	} else {
		ex = 0x01;
	}
	tx[1] = fn | 0x80;
	tx[2] = ex;
	return 3;
}

/* ============================================================================== API */

/**
 * @brief Desde el loop: si llego una trama completa, la atiende y responde.
 *
 * Se descarta (sin responder, como pide Modbus) si es corta, tuvo error de linea, el CRC no
 * coincide o es para otro esclavo.
 */
void modbus_procesar(void)
{
	if (!rx_lista) {
		return;
	}
	uint16_t n = rx_n;
	if (n >= 4 && !rx_error && tx_n == 0) {
		uint16_t crc = rx[n - 2] | (rx[n - 1] << 8);
		if (crc != crc16(rx, n - 2)) {
			modbus_crc_mal++;
		} else if (rx[0] == cfg.modbus_id || rx[0] == 0) {
			uint16_t m = atender(rx, n - 2);
			modbus_ok++;
			if (rx[0] != 0) {
				responder(m);
			}
		}
	} else if (rx_error) {
		modbus_crc_mal++;
	}
	__disable_irq();
	rx_n = 0;
	rx_error = 0;
	rx_lista = 0;
	__enable_irq();
}

/**
 * @brief modbus [id <1..247>]: estado del esclavo o cambio de su direccion (se guarda en flash).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_modbus(int argc, const char *const *argv)
{
	char resp[128];
	int v;

	if (argc == 3 && strcmp(argv[1], "id") == 0) {
		if (!leer_entero(argv[2], 1, 247, &v)) {
			enviar("ERROR: el id va de 1 a 247\r\n");
			return;
		}
		cfg.modbus_id = v;
		const char *error = config_guardar();
		if (error != NULL) {
			snprintf(resp, sizeof(resp), "modbus: id %d hasta reiniciar (no se grabo: %s)\r\n", v, error);
			enviar(resp);
			return;
		}
	} else if (argc != 1) {
		enviar("ERROR: uso: modbus [id <1..247>]\r\n");
		return;
	}
	snprintf(resp, sizeof(resp), "modbus: id %u, USART6 115200 8E1 (PA11 TX, PA12 RX, PA10 DE); tramas ok %u, mal %u\r\n",
			 cfg.modbus_id, modbus_ok, modbus_crc_mal);
	enviar(resp);
}

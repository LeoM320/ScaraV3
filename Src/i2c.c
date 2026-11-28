/**
 * @file    i2c.c
 * @brief   Driver de I2C1 e I2C2 en modo maestro a 100 kHz, por espera activa.
 *
 * I2C1: PB8 SCL, PB9 SDA (AS5600 del hombro, tof1 y PCF8574).
 * I2C2: PB10 SCL, PB3 SDA (AS5600 del codo y tof2).
 * Todas las funciones devuelven 0 si el esclavo no responde; un bus trabado se
 * recupera solo (i2c_recuperar). Solo se usa desde el loop, nunca desde interrupciones.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "i2c.h"
#include "consola.h"

/* ============================================================================= I2C */

/**
 * @brief Resetea el I2C y lo deja configurado a 100 kHz y encendido.
 *
 * Con APB1 = 50 MHz: FREQ = 50, CCR = 50 MHz / (2 x 100 kHz) = 250,
 * TRISE = 1000 ns x 50 MHz + 1 = 51. El reset borra cualquier estado trabado (BUSY).
 * @param i2c periferico (I2C1 o I2C2).
 */
void i2c_iniciar(I2C_TypeDef *i2c)
{
	i2c->CR1 = I2C_CR1_SWRST;
	i2c->CR1 = 0;
	i2c->CR2 = 50;
	i2c->CCR = 250;
	i2c->TRISE = 51;
	i2c->CR1 = I2C_CR1_PE;
}

/**
 * @brief Destraba el bus I2C cuando un esclavo quedo sosteniendo SDA en bajo (por
 *        ejemplo, si un falso contacto le corto una transferencia a la mitad).
 *
 * Pasa SCL y SDA a GPIO, da hasta 9 pulsos de reloj para que el esclavo termine su byte
 * y suelte SDA, genera un STOP a mano, devuelve los pines al I2C y lo reinicia.
 * @param i2c periferico (I2C1 o I2C2).
 */
static void i2c_recuperar(I2C_TypeDef *i2c)
{
	uint32_t scl = (i2c == I2C1) ? 8 : 10;		/* I2C1: PB8 y PB9; I2C2: PB10 y PB3 */
	uint32_t sda = (i2c == I2C1) ? 9 : 3;
	uint32_t mascara = (3UL << (scl * 2)) | (3UL << (sda * 2));

	i2c->CR1 = 0;

	/* Pines como salidas open-drain, sueltos (en alto por las pull-up). */
	GPIOB->BSRR = (1UL << scl) | (1UL << sda);
	GPIOB->MODER = (GPIOB->MODER & ~mascara) | (1UL << (scl * 2)) | (1UL << (sda * 2));

	/* Pulsos de reloj de ~10 kHz hasta que el esclavo suelte SDA (como mucho 9). */
	for (int i = 0; i < 9 && (GPIOB->IDR & (1UL << sda)) == 0; i++) {
		GPIOB->BSRR = 1UL << (scl + 16);
		for (volatile uint32_t k = 0; k < 500; k++) {
		}
		GPIOB->BSRR = 1UL << scl;
		for (volatile uint32_t k = 0; k < 500; k++) {
		}
	}

	/* STOP: con SCL en alto, SDA pasa de bajo a alto. */
	GPIOB->BSRR = 1UL << (sda + 16);
	for (volatile uint32_t k = 0; k < 500; k++) {
	}
	GPIOB->BSRR = 1UL << sda;
	for (volatile uint32_t k = 0; k < 500; k++) {
	}

	/* Pines de vuelta a funcion alternativa (el numero de AF ya esta en AFR) y reinicio. */
	GPIOB->MODER = (GPIOB->MODER & ~mascara) | (2UL << (scl * 2)) | (2UL << (sda * 2));
	i2c_iniciar(i2c);
}

/**
 * @brief Espera a que se prenda un bit de SR1 del I2C.
 * @param i2c periferico (I2C1 o I2C2).
 * @param bit bit de SR1 a esperar (I2C_SR1_SB, I2C_SR1_ADDR, ...).
 * @return 1 si se prendio; 0 si el esclavo no respondio (NACK), hubo un error de bus
 *         o pasaron unos ms.
 */
static int i2c_esperar(I2C_TypeDef *i2c, uint32_t bit)
{
	for (uint32_t i = 0; i < 100000; i++) {
		if (i2c->SR1 & bit) {
			return 1;
		}
		if (i2c->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) {
			return 0;
		}
	}
	return 0;
}

/**
 * @brief Corta una transferencia que fallo y deja el bus listo para la proxima.
 *
 * - Si el esclavo contesto NACK (no esta o no quiso): alcanza con un STOP.
 * - Si fue otra cosa (error de bus, arbitraje perdido o se agoto el tiempo): el bus
 *   quedo trabado y se recupera con i2c_recuperar().
 * @param i2c periferico (I2C1 o I2C2).
 * @return siempre 0, para usarla como "return i2c_error(i2c);".
 */
static int i2c_error(I2C_TypeDef *i2c)
{
	if ((i2c->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) == I2C_SR1_AF) {
		i2c->CR1 |= I2C_CR1_STOP;
		i2c->CR1 &= ~I2C_CR1_POS;
		i2c->SR1 &= ~I2C_SR1_AF;
		/* El hardware borra STOP cuando lo termino de generar. */
		for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
		}
	} else {
		i2c_recuperar(i2c);
	}
	return 0;
}

/**
 * @brief Pregunta si hay un esclavo en una direccion: manda START y la direccion, y mira
 *        si contesta (ACK).
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits.
 * @return 1 si contesto; 0 si no.
 */
int i2c_probar(I2C_TypeDef *i2c, uint8_t dir)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;
	i2c->CR1 |= I2C_CR1_STOP;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}

/**
 * @brief Lee n registros seguidos de un esclavo I2C, desde el registro reg.
 *
 * Secuencia del manual de referencia (RM0383, "Master receiver"): escribe el numero de
 * registro, repite START y lee. El ultimo byte se recibe con NACK y STOP; como depende
 * de cuantos bytes se leen, hay tres casos (1, 2, o 3 o mas).
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param reg primer registro a leer.
 * @param datos donde se dejan los bytes leidos.
 * @param n cantidad de bytes (al menos 1).
 * @return 1 si leyo bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
int i2c_leer(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, uint8_t *datos, uint8_t n)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}

	/* Escribir el numero de registro. */
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;				/* direccion + escritura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;					/* leer SR1 y SR2 borra ADDR */
	i2c->DR = reg;
	if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);

	/* START repetido y direccion + lectura. */
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = (dir << 1) | 1;
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);

	if (n == 1) {
		/* Un byte: NACK y STOP antes de que llegue. */
		i2c->CR1 &= ~I2C_CR1_ACK;
		__disable_irq();
		(void)i2c->SR2;
		i2c->CR1 |= I2C_CR1_STOP;
		__enable_irq();
		if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
		datos[0] = i2c->DR;
	} else if (n == 2) {
		/* Dos bytes: POS hace que el NACK se aplique al segundo. */
		i2c->CR1 |= I2C_CR1_POS;
		__disable_irq();
		(void)i2c->SR2;
		i2c->CR1 &= ~I2C_CR1_ACK;
		__enable_irq();
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 |= I2C_CR1_STOP;
		datos[0] = i2c->DR;
		datos[1] = i2c->DR;
		i2c->CR1 &= ~I2C_CR1_POS;
	} else {
		/* Tres o mas: ACK en todos menos el ultimo. Los ultimos tres se manejan con BTF
		 * (dos bytes esperando: uno en DR y otro en el registro de desplazamiento). */
		i2c->CR1 |= I2C_CR1_ACK;
		(void)i2c->SR2;
		for (uint8_t i = 0; i < n - 3; i++) {
			if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
			datos[i] = i2c->DR;
		}
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 &= ~I2C_CR1_ACK;
		datos[n - 3] = i2c->DR;
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 |= I2C_CR1_STOP;
		datos[n - 2] = i2c->DR;
		datos[n - 1] = i2c->DR;
	}
	return 1;
}

/**
 * @brief Lee un byte de un esclavo I2C sin registros (como el PCF8574): START, direccion +
 *        lectura y un byte con NACK y STOP.
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param dato donde se deja el byte leido.
 * @return 1 si leyo bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
int i2c_leer_byte(I2C_TypeDef *i2c, uint8_t dir, uint8_t *dato)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = (dir << 1) | 1;		/* direccion + lectura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	i2c->CR1 &= ~I2C_CR1_ACK;		/* un byte: NACK y STOP antes de que llegue */
	__disable_irq();
	(void)i2c->SR2;
	i2c->CR1 |= I2C_CR1_STOP;
	__enable_irq();
	if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
	*dato = i2c->DR;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}

/**
 * @brief Escribe n registros seguidos de un esclavo I2C, desde el registro reg.
 *
 * Con n = 0 manda un solo byte (reg): sirve para esclavos sin registros, como el PCF8574.
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param reg primer registro a escribir.
 * @param datos bytes a escribir.
 * @param n cantidad de bytes (0 = solo reg).
 * @return 1 si escribio bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
int i2c_escribir(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, const uint8_t *datos, uint8_t n)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;				/* direccion + escritura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;					/* leer SR1 y SR2 borra ADDR */
	i2c->DR = reg;
	for (uint8_t i = 0; i < n; i++) {
		if (!i2c_esperar(i2c, I2C_SR1_TXE)) return i2c_error(i2c);
		i2c->DR = datos[i];
	}
	if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
	i2c->CR1 |= I2C_CR1_STOP;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}


/**
 * @brief i2c: diagnostico de los dos buses. Una linea por bus:
 *
 * I2C2: SCL=1 SDA=1 BUSY=0 responde: 0x36
 * - SCL y SDA: nivel real de los pines. En reposo los dos tienen que estar en 1; un 0
 *   indica pull-up faltante, cable a GND o sensor sin alimentar.
 * - BUSY=1 en reposo: el periferico quedo trabado.
 * - responde: direcciones que contestaron (el AS5600 es 0x36); "nada" si ninguna.
 */
void cmd_i2c(void)
{
	I2C_TypeDef *bus[2] = {I2C1, I2C2};
	const char *nombre[2] = {"I2C1", "I2C2"};
	uint32_t pin_scl[2] = {GPIO_IDR_ID8, GPIO_IDR_ID10};	/* I2C1: PB8, I2C2: PB10 */
	uint32_t pin_sda[2] = {GPIO_IDR_ID9, GPIO_IDR_ID3};		/* I2C1: PB9, I2C2: PB3 */
	char resp[64];

	for (int i = 0; i < 2; i++) {
		snprintf(resp, sizeof(resp), "%s: SCL=%d SDA=%d BUSY=%d responde:", nombre[i],
				 (GPIOB->IDR & pin_scl[i]) ? 1 : 0, (GPIOB->IDR & pin_sda[i]) ? 1 : 0,
				 (bus[i]->SR2 & I2C_SR2_BUSY) ? 1 : 0);
		enviar(resp);

		int alguno = 0;
		for (uint8_t dir = 0x08; dir < 0x78; dir++) {	/* direcciones validas de 7 bits */
			if (i2c_probar(bus[i], dir)) {
				snprintf(resp, sizeof(resp), " 0x%02X", dir);
				enviar(resp);
				alguno = 1;
			}
		}
		enviar(alguno ? "\r\n" : " nada\r\n");
	}
}

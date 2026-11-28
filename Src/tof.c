/**
 * @file    tof.c
 * @brief   Sensores de distancia TOF200C (VL53L0X) en I2C1 (tof1) e I2C2 (tof2).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tof.h"
#include "sistema.h"
#include "i2c.h"
#include "consola.h"

/* ============================================================================= TOF */

/*
 * Sensores de distancia TOF200C (VL53L0X, laser de tiempo de vuelo, hasta ~2 m): uno en
 * cada bus I2C, compartido con el AS5600 de ese bus (0x36), los dos en la direccion de
 * fabrica 0x29. Sin XSHUT: no hace falta cambiarles la direccion porque estan en buses
 * distintos.
 *
 * El VL53L0X no tiene un mapa de registros documentado: ST da una API en C. La secuencia de
 * tof_iniciar() es la de la libreria de Pololu (VL53L0X.cpp, basada en esa API): ajustes de
 * fabrica, calibracion de SPAD y calibracion de referencia. Despues mide solo en modo
 * continuo (una medida tras otra, ~33 ms cada una) y tof_actualizar() lee la ultima.
 *
 * Diferencia con Pololu: no recalcula el "timing budget" al desactivar los pasos MSRC y
 * TCC (eso pide las funciones de timeouts, ~200 lineas); la medida final queda con el
 * timeout de los ajustes de fabrica.
 */

#define TOF_DIR 0x29			///< Direccion I2C de fabrica del VL53L0X.
#define TOF_FUERA 8190			///< Lectura del sensor cuando no ve nada (fuera de rango) [mm].
#define TOF_ESPERA 100			///< Tiempo maximo de cada espera de la inicializacion [ms].
#define TOF_PERIODO 10			///< Cada cuanto el loop pregunta si hay medida nueva [ms].

static const char *const tof_nombre[2] = {"tof1", "tof2"};	///< tof1 en I2C1, tof2 en I2C2.
static I2C_TypeDef *const tof_bus[2] = {I2C1, I2C2};	///< Bus de cada sensor.
uint8_t tof_ok[2];			///< 1 = inicializado y midiendo.
static uint8_t tof_stop[2];			///< "stop variable" que lee la inicializacion y pide el arranque.
uint16_t tof_mm[2];			///< Ultima distancia medida [mm] (TOF_FUERA o mas = fuera de rango).
uint32_t tof_ms[2];			///< Instante de la ultima medida [ms].
static uint32_t tof_revisado;		///< Ultima vez que tof_actualizar() pregunto [ms].
static uint8_t tof_falla;			///< Lo pone cualquier escritura o lectura que falle.

/**
 * @brief Escribe un registro de 8 bits del VL53L0X. Si falla, prende tof_falla.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @param reg registro.
 * @param v valor.
 */
static void tof_esc(int i, uint8_t reg, uint8_t v)
{
	if (!i2c_escribir(tof_bus[i], TOF_DIR, reg, &v, 1)) {
		tof_falla = 1;
	}
}

/**
 * @brief Lee un registro de 8 bits del VL53L0X. Si falla, prende tof_falla y devuelve 0.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @param reg registro.
 * @return valor leido.
 */
static uint8_t tof_lee(int i, uint8_t reg)
{
	uint8_t v = 0;
	if (!i2c_leer(tof_bus[i], TOF_DIR, reg, &v, 1)) {
		tof_falla = 1;
	}
	return v;
}

/**
 * @brief Espera a que (registro & mascara) sea distinto de 0, hasta TOF_ESPERA ms.
 * @param i sensor.
 * @param reg registro.
 * @param mascara bits a mirar.
 * @return 1 si se cumplio; 0 si se agoto el tiempo o fallo el bus (prende tof_falla).
 */
static int tof_esperar(int i, uint8_t reg, uint8_t mascara)
{
	uint32_t tl = ms;
	while ((tof_lee(i, reg) & mascara) == 0) {
		if (tof_falla || (uint32_t)(ms - tl) >= TOF_ESPERA) {
			tof_falla = 1;
			return 0;
		}
	}
	return 1;
}

/**
 * @brief Una calibracion de referencia (VHV o fase) del VL53L0X.
 * @param i sensor.
 * @param vhv 0x40 para la de VHV; 0x00 para la de fase.
 */
static void tof_calibrar(int i, uint8_t vhv)
{
	tof_esc(i, 0x00, 0x01 | vhv);		/* SYSRANGE_START */
	tof_esperar(i, 0x13, 0x07);			/* RESULT_INTERRUPT_STATUS */
	tof_esc(i, 0x0B, 0x01);				/* SYSTEM_INTERRUPT_CLEAR */
	tof_esc(i, 0x00, 0x00);
}

/** Ajustes de fabrica del VL53L0X (DefaultTuningSettings de la API de ST): pares registro, valor. */
static const uint8_t tof_ajustes[][2] = {
	{0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
	{0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
	{0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
	{0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
	{0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
	{0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
	{0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21}, {0xFF, 0x01},
	{0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
	{0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
	{0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
	{0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04},
	{0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
	{0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
	{0xFF, 0x00}, {0x80, 0x00},
};

/**
 * @brief Inicializa un VL53L0X y lo deja midiendo en modo continuo. Bloquea hasta ~0,3 s.
 *
 * Pasos (los de Pololu): I/O a 2,8 V, leer la "stop variable", limite de senal 0,25 MCPS,
 * SPAD de referencia segun lo grabado en fabrica, ajustes de fabrica, interrupcion de
 * "medida nueva", calibraciones de VHV y de fase, y arranque continuo.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @return 1 si quedo midiendo; 0 si no responde, no es un VL53L0X o algo fallo.
 */
int tof_iniciar(int i)
{
	tof_ok[i] = 0;
	tof_falla = 0;
	if (tof_lee(i, 0xC0) != 0xEE || tof_falla) {	/* IDENTIFICATION_MODEL_ID */
		return 0;
	}

	tof_esc(i, 0x89, tof_lee(i, 0x89) | 0x01);	/* VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV: I/O a 2,8 V */
	tof_esc(i, 0x88, 0x00);						/* I2C en modo estandar */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_stop[i] = tof_lee(i, 0x91);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);

	tof_esc(i, 0x60, tof_lee(i, 0x60) | 0x12);	/* MSRC_CONFIG_CONTROL: sin chequeo de limite MSRC y pre-range */
	uint8_t lim[2] = {0x00, 0x20};				/* FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT: 0,25 MCPS (Q9.7) */
	if (!i2c_escribir(tof_bus[i], TOF_DIR, 0x44, lim, 2)) {
		tof_falla = 1;
	}
	tof_esc(i, 0x01, 0xFF);						/* SYSTEM_SEQUENCE_CONFIG */

	/* Cantidad y tipo de SPAD de referencia grabados en fabrica. */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_esc(i, 0xFF, 0x06);
	tof_esc(i, 0x83, tof_lee(i, 0x83) | 0x04);
	tof_esc(i, 0xFF, 0x07);
	tof_esc(i, 0x81, 0x01);
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0x94, 0x6B);
	tof_esc(i, 0x83, 0x00);
	tof_esperar(i, 0x83, 0xFF);
	tof_esc(i, 0x83, 0x01);
	uint8_t info = tof_lee(i, 0x92);
	tof_esc(i, 0x81, 0x00);
	tof_esc(i, 0xFF, 0x06);
	tof_esc(i, 0x83, tof_lee(i, 0x83) & ~0x04);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);
	uint8_t cuenta = info & 0x7F;
	uint8_t apertura = (info >> 7) & 1;

	/* Habilitar esa cantidad de SPAD, desde el 12 si son de apertura (GLOBAL_CONFIG_SPAD_ENABLES_REF_0..5). */
	uint8_t mapa[6];
	if (!i2c_leer(tof_bus[i], TOF_DIR, 0xB0, mapa, 6)) {
		tof_falla = 1;
	}
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x4F, 0x00);						/* DYNAMIC_SPAD_REF_EN_START_OFFSET */
	tof_esc(i, 0x4E, 0x2C);						/* DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD */
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0xB6, 0xB4);						/* GLOBAL_CONFIG_REF_EN_START_SELECT */
	uint8_t primero = apertura ? 12 : 0;
	uint8_t habilitados = 0;
	for (uint8_t k = 0; k < 48; k++) {
		uint8_t bit = 1 << (k % 8);
		if (k < primero || habilitados == cuenta) {
			mapa[k / 8] &= ~bit;
		} else if (mapa[k / 8] & bit) {
			habilitados++;
		}
	}
	if (!i2c_escribir(tof_bus[i], TOF_DIR, 0xB0, mapa, 6)) {
		tof_falla = 1;
	}

	for (uint32_t k = 0; k < sizeof(tof_ajustes) / sizeof(tof_ajustes[0]); k++) {
		tof_esc(i, tof_ajustes[k][0], tof_ajustes[k][1]);
	}

	/* Interrupcion (bit en RESULT_INTERRUPT_STATUS) cuando hay medida nueva. */
	tof_esc(i, 0x0A, 0x04);						/* SYSTEM_INTERRUPT_CONFIG_GPIO */
	tof_esc(i, 0x84, tof_lee(i, 0x84) & ~0x10);	/* GPIO_HV_MUX_ACTIVE_HIGH: activo en bajo */
	tof_esc(i, 0x0B, 0x01);						/* SYSTEM_INTERRUPT_CLEAR */

	tof_esc(i, 0x01, 0xE8);						/* secuencia: sin MSRC ni TCC */
	tof_esc(i, 0x01, 0x01);
	tof_calibrar(i, 0x40);						/* VHV */
	tof_esc(i, 0x01, 0x02);
	tof_calibrar(i, 0x00);						/* fase */
	tof_esc(i, 0x01, 0xE8);

	/* Modo continuo: una medida tras otra. */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_esc(i, 0x91, tof_stop[i]);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);
	tof_esc(i, 0x00, 0x02);						/* SYSRANGE_START: back-to-back */

	if (tof_falla) {
		return 0;
	}
	tof_mm[i] = TOF_FUERA;
	tof_ms[i] = ms;
	tof_ok[i] = 1;
	return 1;
}

/**
 * @brief Lee las medidas nuevas de los sensores que andan. Llamarla seguido desde el loop:
 *        pregunta cada TOF_PERIODO ms y no espera (un byte por sensor si no hay medida, tres
 *        transferencias si hay), para no frenar el lazo que comparte el bus.
 *
 * Si una lectura falla, el sensor queda marcado como caido; "tof" lo vuelve a iniciar.
 */
void tof_actualizar(void)
{
	if ((uint32_t)(ms - tof_revisado) < TOF_PERIODO) {
		return;
	}
	tof_revisado = ms;
	for (int i = 0; i < 2; i++) {
		if (!tof_ok[i]) {
			continue;
		}
		tof_falla = 0;
		if ((tof_lee(i, 0x13) & 0x07) != 0) {		/* RESULT_INTERRUPT_STATUS: medida nueva */
			uint8_t d[2];
			if (!i2c_leer(tof_bus[i], TOF_DIR, 0x1E, d, 2)) {	/* RESULT_RANGE_STATUS + 10 */
				tof_falla = 1;
			}
			tof_esc(i, 0x0B, 0x01);					/* SYSTEM_INTERRUPT_CLEAR */
			if (!tof_falla) {
				tof_mm[i] = ((uint16_t)d[0] << 8) | d[1];
				tof_ms[i] = ms;
			}
		}
		if (tof_falla) {
			tof_ok[i] = 0;
		}
	}
}

/**
 * @brief Escribe el estado de un sensor: "tof1=123 mm", "tof1=fuera de rango",
 *        "tof1=sin medida" (no hubo medida nueva en 0,5 s) o "tof1=no responde".
 * @param txt donde se escribe.
 * @param n tamano de txt (al menos 32).
 * @param i sensor.
 */
static void tof_texto(char *txt, size_t n, int i)
{
	if (!tof_ok[i]) {
		snprintf(txt, n, "%s=no responde", tof_nombre[i]);
	} else if ((uint32_t)(ms - tof_ms[i]) > 500) {
		snprintf(txt, n, "%s=sin medida", tof_nombre[i]);
	} else if (tof_mm[i] >= TOF_FUERA) {
		snprintf(txt, n, "%s=fuera de rango", tof_nombre[i]);
	} else {
		snprintf(txt, n, "%s=%u mm", tof_nombre[i], tof_mm[i]);
	}
}

/**
 * @brief tof [live]: distancia de los dos sensores TOF200C.
 *
 * - tof      -> una linea con los dos: "tof1=123 mm   tof2=no responde". Antes vuelve a
 *               iniciar los que no andan (bloquea hasta ~0,3 s por sensor).
 * - tof live -> la misma linea cada 100 ms hasta que llega cualquier tecla.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_tof(int argc, const char *const *argv)
{
	char t[2][40];
	char resp[96];
	int live = (argc == 2 && strcmp(argv[1], "live") == 0);

	if (argc > 2 || (argc == 2 && !live)) {
		enviar("ERROR: uso: tof [live]\r\n");
		return;
	}
	for (int i = 0; i < 2; i++) {
		if (!tof_ok[i]) {
			tof_iniciar(i);
		}
	}
	/* Esperar la primera medida de los recien iniciados (~33 ms). Igual que tof_iniciar,
	 * esto frena el loop: no usar "tof" con el brazo moviendose. */
	uint32_t t0 = ms;
	while ((uint32_t)(ms - t0) < 60) {
		tof_actualizar();
	}
	if (!live) {
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s\r\n", t[0], t[1]);
		enviar(resp);
		return;
	}

	/* tof live: se queda aca hasta que llegue un byte por la UART. */
	enviar("tof live: cualquier tecla para salir\r\n");
	uint32_t tl = ms;
	while (!consola_hay_tecla()) {
		int aviso = tareas_fondo();
		if (aviso) {
			enviar("\r\n");
		}
		if ((uint32_t)(ms - tl) < 100) {
			continue;
		}
		tl += 100;
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s\r\n", t[0], t[1]);
		enviar(resp);
	}
	consola_descartar_tecla();
}

/**
 * @file    config.c
 * @brief   Configuracion persistente: id Modbus, rol CAN, puntos A y B y ajustes del gripper.
 *
 * Se guarda en el sector 7 de la flash (0x08060000, 128 KB), que el linker deja fuera del
 * programa (FLASH LENGTH = 384K). Al arrancar se copia a cfg; si el sector esta borrado o la
 * suma no coincide, se usan los valores de fabrica.
 *
 * Borrar un sector frena al micro hasta ~2 s (la CPU no puede leer la flash mientras tanto, y
 * las interrupciones tampoco corren): por eso config_guardar() solo graba con el robot quieto,
 * y el watchdog esta en 4 s.
 */
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "sistema.h"
#include "consola.h"
#include "brazo.h"
#include "extremo.h"
#include "seguridad.h"

#define CONFIG_DIR		0x08060000UL	///< Comienzo del sector 7.
#define CONFIG_SECTOR	7				///< Sector donde se guarda.
#define CONFIG_MARCA	0x53434134UL	///< "SCA4": hay una configuracion grabada.
#define CONFIG_MARCA_V3	0x53434133UL	///< "SCA3": formato anterior (sin base); se migra al cargar.

/** Formato anterior de la configuracion (marca "SCA3"): se lee para no perder el id ni los puntos. */
typedef struct {
	uint32_t marca;
	uint8_t modbus_id, rol, garra_abre, libre;
	int16_t punto[2][2];
	int16_t giro_offset;
	uint16_t suma;
} config_v3_t;

/** Valores de fabrica. */
static const config_t fabrica = {
	.marca = CONFIG_MARCA,
	.modbus_id = 1,
	.rol = 0,
	.garra_abre = 0,
	.punto = {{2000, 2000}, {2000, -2000}},
	.giro_offset = 0,
	.base = {0, 0, 0},
};

config_t cfg;	///< Configuracion en uso.

/**
 * @brief Suma de control: suma de las palabras de 16 bits (config_suma: sin el campo suma).
 * @param c configuracion.
 * @param bytes cantidad de bytes que se suman.
 * @return suma.
 */
static uint16_t suma_palabras(const void *c, unsigned bytes)
{
	const uint16_t *p = (const uint16_t *)c;
	uint16_t s = 0x5A5A;
	for (unsigned i = 0; i < bytes / 2; i++) {
		s += p[i];
	}
	return s;
}

static uint16_t config_suma(const config_t *c)
{
	return suma_palabras(c, offsetof(config_t, suma));
}

/**
 * @brief Copia la configuracion de la flash a cfg, o carga la de fabrica si no hay una valida.
 */
void config_cargar(void)
{
	const config_t *f = (const config_t *)CONFIG_DIR;
	const config_v3_t *v = (const config_v3_t *)CONFIG_DIR;
	if (f->marca == CONFIG_MARCA && f->suma == config_suma(f)) {
		cfg = *f;
	} else if (v->marca == CONFIG_MARCA_V3 && v->suma == suma_palabras(v, offsetof(config_v3_t, suma))) {
		cfg = fabrica;				/* formato viejo: se conserva todo y la base queda en 0 */
		cfg.modbus_id = v->modbus_id;
		cfg.rol = v->rol;
		cfg.garra_abre = v->garra_abre;
		memcpy(cfg.punto, v->punto, sizeof(cfg.punto));
		cfg.giro_offset = v->giro_offset;
	} else {
		cfg = fabrica;
	}
}

static uint8_t guardar_pend;		///< 1 = hay que grabar cfg (pedido por Modbus).
static uint32_t guardar_t;			///< Cuando se pidio [ms].
#define GUARDAR_DEMORA_MS	100		///< Espera antes de grabar: que salga la respuesta Modbus.

/**
 * @brief Pide grabar cfg un rato despues. Lo usa Modbus: borrar el sector frena al micro ~2 s
 *        y la respuesta saldria tarde (el ESP la daria por perdida). Asi primero contesta.
 */
void config_guardar_luego(void)
{
	guardar_pend = 1;
	guardar_t = ms;
}

/**
 * @brief Desde el loop: graba lo pedido con config_guardar_luego(). Si el robot se esta moviendo
 *        lo deja pendiente y reintenta cuando quede quieto.
 * @return 0 (no escribe en la consola).
 */
int config_revisar(void)
{
	if (!guardar_pend || (uint32_t)(ms - guardar_t) < GUARDAR_DEMORA_MS) {
		return 0;
	}
	if (config_guardar() == NULL) {
		guardar_pend = 0;
	} else {
		guardar_t = ms;			/* se mueve: vuelve a probar en un rato */
	}
	return 0;
}

/**
 * @brief Graba cfg en la flash: borra el sector 7 y escribe la estructura de a 32 bits.
 *
 * Secuencia del manual (RM0383, "Flash program and erase"): desbloquear CR con las dos claves,
 * borrar el sector (SER + SNB + STRT), programar con PSIZE = x32 y volver a bloquear.
 * Solo graba con los servos, lazos y motores quietos.
 * @return NULL si grabo; si no, el motivo.
 */
const char *config_guardar(void)
{
	if (!brazo_quieto() || ext_moviendo() || lazos[0].activo || lazos[1].activo) {
		return "el robot se esta moviendo o tiene los lazos activos (lazo off)";
	}
	cfg.marca = CONFIG_MARCA;
	cfg.suma = config_suma(&cfg);

	watchdog_refrescar();
	__disable_irq();
	FLASH->KEYR = 0x45670123;
	FLASH->KEYR = 0xCDEF89AB;
	while (FLASH->SR & FLASH_SR_BSY) {
	}
	FLASH->SR = FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR | FLASH_SR_EOP;

	/* Borrar el sector (PSIZE x32: 2,7 a 3,6 V). */
	FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (CONFIG_SECTOR << FLASH_CR_SNB_Pos);
	FLASH->CR |= FLASH_CR_STRT;
	while (FLASH->SR & FLASH_SR_BSY) {
	}

	/* Programar palabra por palabra. */
	FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
	const uint32_t *src = (const uint32_t *)&cfg;
	volatile uint32_t *dst = (volatile uint32_t *)CONFIG_DIR;
	for (unsigned i = 0; i < (sizeof(config_t) + 3) / 4; i++) {
		dst[i] = src[i];
		while (FLASH->SR & FLASH_SR_BSY) {
		}
	}
	FLASH->CR = FLASH_CR_LOCK;
	uint32_t error = FLASH->SR & (FLASH_SR_PGSERR | FLASH_SR_PGPERR | FLASH_SR_PGAERR | FLASH_SR_WRPERR);
	__enable_irq();
	watchdog_refrescar();

	if (error || memcmp((const void *)CONFIG_DIR, &cfg, sizeof(config_t)) != 0) {
		return "fallo la grabacion de la flash";
	}
	return NULL;
}

/**
 * @brief config [guardar | fabrica | base <x> <y> <giro>]: muestra la configuracion, la graba,
 *        vuelve a la de fabrica o cambia la base en el sistema comun (mm, mm, grados). Nada se
 *        graba solo: para dejarlo hay que hacer "config guardar".
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_config(int argc, const char *const *argv)
{
	char resp[260];
	char ax[12], ay[12], bx[12], by[12], px[12], py[12], pr[12];
	int v[3];

	if (argc == 2 && strcmp(argv[1], "guardar") == 0) {
		const char *error = config_guardar();
		if (error != NULL) {
			snprintf(resp, sizeof(resp), "ERROR: config: %s\r\n", error);
			enviar(resp);
			return;
		}
	} else if (argc == 2 && strcmp(argv[1], "fabrica") == 0) {
		cfg = fabrica;
	} else if (argc == 5 && strcmp(argv[1], "base") == 0) {
		if (!leer_entero(argv[2], -2000, 2000, &v[0]) || !leer_entero(argv[3], -2000, 2000, &v[1])
			|| !leer_entero(argv[4], -180, 180, &v[2])) {
			enviar("ERROR: uso: config base <x> <y> <giro> (mm, mm, grados)\r\n");
			return;
		}
		cfg.base[0] = v[0] * 10;
		cfg.base[1] = v[1] * 10;
		cfg.base[2] = v[2] * 10;
	} else if (argc != 1) {
		enviar("ERROR: uso: config [guardar | fabrica | base <x> <y> <giro>]\r\n");
		return;
	}
	texto_decimas(ax, cfg.punto[0][0]);
	texto_decimas(ay, cfg.punto[0][1]);
	texto_decimas(bx, cfg.punto[1][0]);
	texto_decimas(by, cfg.punto[1][1]);
	texto_decimas(px, cfg.base[0]);
	texto_decimas(py, cfg.base[1]);
	texto_decimas(pr, cfg.base[2]);
	snprintf(resp, sizeof(resp), "config: modbus id %u, rol %s, A (%s, %s) mm, B (%s, %s) mm, garra abre en %u, giro offset %d, "
			 "base en el sistema comun (%s, %s) mm giro %s grados%s\r\n",
			 cfg.modbus_id, (cfg.rol == 1) ? "maestro" : (cfg.rol == 2) ? "esclavo" : "solo", ax, ay, bx, by,
			 cfg.garra_abre, cfg.giro_offset, px, py, pr,
			 (memcmp((const void *)CONFIG_DIR, &cfg, sizeof(config_t)) == 0) ? " (grabada)" : " (sin grabar)");
	enviar(resp);
}

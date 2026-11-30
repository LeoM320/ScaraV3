/**
 * @file    registros.c
 * @brief   Mapa de registros del robot (ver la tabla en registros.h): lo arma el loop cada
 *          REGS_PERIODO ms y lo leen y escriben las tramas Modbus.
 *
 * Organizacion:
 * - regs_actualizar(): arma los registros de lectura con el estado del robot.
 * - regs_escribir(): valida y aplica una escritura (Modbus funciones 06 y 16).
 */
#include <string.h>

#include "registros.h"
#include "sistema.h"
#include "brazo.h"
#include "cinematica.h"
#include "can.h"
#include "ciclo.h"
#include "config.h"
#include "buscar.h"
#include "seguridad.h"

#define REGS_PERIODO	100		///< Cada cuanto se rearma el mapa [ms].

uint16_t regs[REGS_N];				///< Registros 40001..40024.
static uint32_t regs_ms;			///< Ultimo armado del mapa [ms].

/**
 * @brief Desde el loop: cada REGS_PERIODO ms vuelve a armar los registros de lectura con los
 *        encoders (lectura nueva), el ciclo y el CAN. CMD_X y CMD_Y quedan con lo ultimo escrito.
 */
void regs_actualizar(void)
{
	int32_t q[2] = {0, 0};
	int ok = 1;

	if ((uint32_t)(ms - regs_ms) < REGS_PERIODO) {
		return;
	}
	regs_ms = ms;

	for (int i = 0; i < 2; i++) {
		uint16_t raw;
		const char *im;
		if (as5600_leer(pote_bus[i], &raw, &im)) {
			q[i] = pote_decimas(i, raw) * 10;
		} else {
			ok = 0;
		}
	}

	uint16_t *r = regs;
	uint8_t estado = ciclo_estado();
	r[REG_ROL] = cfg.rol;
	r[REG_ERROR] = (estado == EST_EMERGENCIA) ? 1 : (estado == EST_FALLA) ? 2 : 0;
	r[REG_PIEZA] = ciclo_pieza;
	r[REG_ZONA] = can_yo.interlock;
	r[REG_SYNC_CAN] = can_sync_bus();
	r[REG_INICIO] = (estado == EST_CICLO);
	r[REG_ACCION] = 0;
	r[REG_LARGO] = 0;
	for (int i = 0; i < 2; i++) {
		float v = (lazos[i].v < 0) ? -lazos[i].v : lazos[i].v;	/* centesimas / 20 ms */
		r[REG_VEL_HOMBRO + i] = lazos[i].activo ? (uint16_t)(v * 100.0f / 120.0f + 0.5f) : 0;	/* % de 60 grados/s */
	}
	r[REG_RADIO_ZONA] = ciclo_radio_mm();
	r[REG_RADIO_BUSCA] = buscar_radio_cfg();
	r[REG_MODO_BUSCA] = buscar_radio_mm() ? 1 : 0;	/* el simulador siempre es puntual */
	for (int i = REG_LIBRE4; i <= REG_LIBRE7; i++) {
		r[i] = 0;
	}
	if (ok) {
		float x, y;
		cin_directa(q[0], q[1], &x, &y);
		r[REG_X] = (uint16_t)(int16_t)(x * 10.0f);
		r[REG_Y] = (uint16_t)(int16_t)(y * 10.0f);
		r[REG_HOMBRO] = (uint16_t)(int16_t)(cin_angulo(0, q[0]) * 1800.0f / PI_F);
		r[REG_CODO] = (uint16_t)(int16_t)(cin_angulo(1, q[1]) * 1800.0f / PI_F);
		r[REG_ERROR_XY] = 0;
		if (lazos[0].activo && lazos[1].activo) {
			float xo, yo;
			cin_directa(lazos[0].objetivo, lazos[1].objetivo, &xo, &yo);
			r[REG_ERROR_XY] = (uint16_t)(raiz((xo - x) * (xo - x) + (yo - y) * (yo - y)) * 10.0f);
		}
	}
}

/**
 * @brief Escribe un registro (Modbus funciones 06 y 16) y aplica lo que pide.
 *
 * - REG_ROL: 1 maestro o 2 esclavo; se guarda en flash. No con el ciclo en marcha.
 * - REG_INICIO: solo en el maestro: 1 arranca el ciclo (con los homing que falten); 0 lo
 *   detiene (y rearma despues de una falla). El maestro lo pasa al esclavo por CAN (0x010:
 *   inicio de ciclo / espera); el esclavo contesta 0x04. En los dos, 1 tambien levanta la
 *   emergencia enclavada por el pulsador (en el esclavo solo eso: el ciclo se lo manda el maestro).
 * - REG_CMD_X, REG_CMD_Y: solo se guardan (ejes del robot, mm x10); los usa REG_ACCION.
 * - REG_ACCION: 1 mover a (CMD_X, CMD_Y); 2 grabar (CMD_X, CMD_Y) como A; 3 como B (ver
 *   ciclo_accion). Los puntos se guardan en flash.
 * - REG_RADIO_ZONA (40013, libre en el acuerdo, solo nuestro): radio de la zona de interlock
 *   [mm], 50..2550 en cm enteros. No con el ciclo en marcha. Se guarda en flash.
 * - REG_RADIO_BUSCA (40014, libre en el acuerdo, solo nuestro): radio de la busqueda de la caja
 *   alrededor de A [mm], 20..150 (0 pasa a puntual). No cambia el modo. Vale desde la proxima
 *   toma. Se guarda en flash.
 * - REG_MODO_BUSCA (40015, libre en el acuerdo, solo nuestro): 0 puntual (toma en A), 1 rastreo
 *   (recorre el radio de 40014). Conserva el radio. Vale desde la proxima toma. Se guarda en flash.
 * @param i offset del registro.
 * @param v valor.
 * @return 0 si se aplico; 0x02 si el registro no se escribe; 0x03 si el valor esta fuera de
 *         rango; 0x04 si ahora no se puede (por ejemplo, con el ciclo en marcha).
 */
uint8_t regs_escribir(uint16_t i, uint16_t v)
{
	switch (i) {
	case REG_ROL:
		if (v != 1 && v != 2) {
			return 0x03;
		}
		if (ciclo_estado() == EST_CICLO) {
			return 0x04;
		}
		cfg.rol = v;
		config_guardar_luego();	/* graba despues de contestar (borrar la flash tarda ~2 s) */
		break;
	case REG_INICIO:
		if (v > 1) {
			return 0x03;
		}
		if (cfg.rol == 2) {
			if (v == 1 && seguridad_liberar()) {
				return 0;			/* emergencia del pulsador levantada: el ciclo pasa a manual */
			}
			return 0x04;			/* el ciclo del esclavo lo manda el maestro por CAN (0x010) */
		}
		if (v) {
			if (ciclo_arrancar() != NULL) {
				return 0x04;
			}
		} else {
			ciclo_detener();
		}
		return 0;				/* el registro lo vuelve a armar regs_actualizar */
	case REG_CMD_X:
	case REG_CMD_Y:
		break;
	case REG_ACCION:
		return ciclo_accion(v, (int16_t)regs[REG_CMD_X], (int16_t)regs[REG_CMD_Y]);
	case REG_RADIO_ZONA:
		if (ciclo_estado() == EST_CICLO) {
			return 0x04;			/* los dos robots tienen que ver la misma zona todo el ciclo */
		}
		if (!ciclo_poner_radio(v)) {
			return 0x03;
		}
		config_guardar_luego();
		regs[i] = ciclo_radio_mm();
		return 0;
	case REG_RADIO_BUSCA:
		if (!buscar_poner_radio(v)) {
			return 0x03;
		}
		config_guardar_luego();		/* vale desde la proxima toma */
		regs[i] = buscar_radio_cfg();
		regs[REG_MODO_BUSCA] = buscar_radio_mm() ? 1 : 0;
		return 0;
	case REG_MODO_BUSCA:
		if (!buscar_poner_modo(v)) {
			return 0x03;
		}
		config_guardar_luego();		/* vale desde la proxima toma */
		regs[i] = buscar_radio_mm() ? 1 : 0;
		return 0;
	default:
		return 0x02;
	}
	regs[i] = v;
	return 0;
}

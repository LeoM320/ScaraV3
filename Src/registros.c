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
#include "extremo.h"
#include "seguridad.h"
#include "tof.h"
#include "modbus.h"
#include "can.h"
#include "ciclo.h"
#include "config.h"

#define REGS_PERIODO	100		///< Cada cuanto se rearma el mapa [ms].

uint16_t regs[REGS_N];				///< Registros 40001..40064.
static uint32_t regs_ms;			///< Ultimo armado del mapa [ms].

/**
 * @brief Codigo del estado del iman que devuelve as5600_leer().
 * @param iman "NO", "DEBIL", "OK" o "FUERTE".
 * @return 1 NO, 2 DEBIL, 3 OK, 4 FUERTE.
 */
static uint16_t iman_codigo(const char *iman)
{
	return (iman[0] == 'N') ? 1 : (iman[0] == 'D') ? 2 : (iman[0] == 'O') ? 3 : 4;
}

/**
 * @brief Indice en cfg.punto del punto A (0) o B (1) del acuerdo. El acuerdo pone B siempre en la
 *        zona I; adentro A es donde se toma y B donde se deja, asi que el esclavo los da vuelta.
 * @param k 0 punto A, 1 punto B del acuerdo.
 * @return indice en cfg.punto.
 */
static int punto_indice(int k)
{
	return (cfg.rol == 2) ? 1 - k : k;
}

/**
 * @brief Redondea decimas de mm a cm y lo limita a int8.
 * @param mm10 valor [decimas de mm].
 * @return cm (-128..127).
 */
static int8_t a_cm(float mm10)
{
	int v = (int)((mm10 >= 0) ? (mm10 + 50.0f) / 100.0f : (mm10 - 50.0f) / 100.0f);
	return (int8_t)((v > 127) ? 127 : (v < -128) ? -128 : v);
}

/**
 * @brief Registro de un punto del acuerdo: byte alto X, bajo Y, en cm (int8), sistema comun.
 * @param k 0 punto A, 1 punto B.
 * @return valor del registro.
 */
static uint16_t punto_leer(int k)
{
	const int16_t *p = cfg.punto[punto_indice(k)];
	float xc, yc;
	cin_a_comun(p[0] / 10.0f, p[1] / 10.0f, &xc, &yc);
	return ((uint8_t)a_cm(xc * 10.0f) << 8) | (uint8_t)a_cm(yc * 10.0f);
}

/**
 * @brief Escribe un punto del acuerdo (queda en RAM; "config guardar" para dejarlo).
 * @param k 0 punto A, 1 punto B.
 * @param v byte alto X, bajo Y [cm, int8], sistema comun.
 * @return 0 si se aplico; 0x03 si el brazo no llega; 0x04 si el robot se esta moviendo.
 */
static uint8_t punto_escribir(int k, uint16_t v)
{
	float xb, yb;
	int32_t q1, q2;
	cin_a_base((int8_t)(v >> 8) * 10.0f, (int8_t)(v & 0xFF) * 10.0f, &xb, &yb);
	if (!cin_inversa(xb, yb, 1, &q1, &q2) && !cin_inversa(xb, yb, -1, &q1, &q2)) {
		return 0x03;
	}
	if (ciclo_estado() == EST_CICLO || !brazo_quieto() || ext_moviendo()) {
		return 0x04;
	}
	cfg.punto[punto_indice(k)][0] = (int16_t)(xb * 10.0f);
	cfg.punto[punto_indice(k)][1] = (int16_t)(yb * 10.0f);
	return 0;
}

/**
 * @brief Desde el loop: cada REGS_PERIODO ms vuelve a armar los registros de lectura con los
 *        encoders (lectura nueva), el extremo, los sensores, el ciclo y el CAN. Los registros
 *        que se escriben (comandos) quedan con el ultimo valor escrito.
 */
void regs_actualizar(void)
{
	uint16_t raw[2];
	uint16_t iman[2] = {0, 0};
	int32_t q[2] = {0, 0};
	int ok = 1;

	if ((uint32_t)(ms - regs_ms) < REGS_PERIODO) {
		return;
	}
	regs_ms = ms;

	for (int i = 0; i < 2; i++) {
		const char *im;
		if (as5600_leer(pote_bus[i], &raw[i], &im)) {
			iman[i] = iman_codigo(im);
			q[i] = pote_decimas(i, raw[i]) * 10;
		} else {
			raw[i] = 0xFFFF;
			ok = 0;
		}
	}

	/* ---- Bloque del acuerdo (40001..40024). ---- */
	uint16_t *r = regs;
	uint8_t estado = ciclo_estado();
	r[REG_ROL] = cfg.rol;
	r[REG_ERROR] = (estado == EST_EMERGENCIA) ? 1 : (estado == EST_FALLA) ? 2 : 0;
	r[REG_PIEZA] = ciclo_pieza;
	r[REG_ZONA] = can_yo.interlock;
	r[REG_SYNC_CAN] = can_sync_bus();
	r[REG_PIEZAS] = ciclo_piezas;
	r[REG_PUNTO_A] = punto_leer(0);
	r[REG_PUNTO_B] = punto_leer(1);
	r[REG_EN_CICLO] = (estado == EST_CICLO);
	r[REG_LARGO] = 0;
	for (int i = 0; i < 2; i++) {
		float v = (lazos[i].v < 0) ? -lazos[i].v : lazos[i].v;	/* centesimas / 20 ms */
		r[REG_VEL_HOMBRO + i] = lazos[i].activo ? (uint16_t)(v * 100.0f / 120.0f + 0.5f) : 0;	/* % de 60 grados/s */
	}
	r[REG_CAT1] = r[REG_CAT2] = r[REG_CAT3] = r[REG_CAT] = 0;	/* no clasificamos piezas */
	r[REG_VUELTA] = ciclo_vuelta_ds;
	if (ok) {
		float x, y, xc, yc;
		cin_directa(q[0], q[1], &x, &y);
		cin_a_comun(x, y, &xc, &yc);
		r[REG_X] = (uint16_t)(int16_t)(xc * 10.0f);
		r[REG_Y] = (uint16_t)(int16_t)(yc * 10.0f);
		r[REG_HOMBRO] = (uint16_t)(int16_t)(cin_angulo(0, q[0]) * 1800.0f / PI_F);
		r[REG_CODO] = (uint16_t)(int16_t)(cin_angulo(1, q[1]) * 1800.0f / PI_F);
		r[REG_ERROR_XY] = 0;
		if (lazos[0].activo && lazos[1].activo) {
			float xo, yo;
			cin_directa(lazos[0].objetivo, lazos[1].objetivo, &xo, &yo);
			r[REG_ERROR_XY] = (uint16_t)(raiz((xo - x) * (xo - x) + (yo - y) * (yo - y)) * 10.0f);
		}
	}

	/* ---- Nuestros (40025..40040). ---- */
	for (int k = 0; k < 3; k++) {
		r[REG_BASE_X + k] = (uint16_t)cfg.base[k];
	}
	r[REG_CAN] = can_enlace() | (can_yo.interlock << 1) | (can_otro.interlock << 2) | (can_otro.estado << 8);
	r[REG_SYNC] = can_yo.sync | (can_otro.sync << 8);
	r[REG_CICLO] = (estado == EST_CICLO);
	r[REG_EMERG] = emerg_remota;
	r[REG_VEL] = brazo_vel_pct;
	r[REG_ESTADO] = estado;
	r[REG_PASO] = ciclo_paso();
	r[REG_Z] = (uint16_t)(int16_t)(mot_tope_ok ? ext_bajada_mm10() : 0);
	r[REG_GIRO] = (uint16_t)(int16_t)(ext_giro_grados() * 10);

	/* ---- Bloque de sensores (40041..40064), para la HMI. ---- */
	uint16_t *s = &regs[REG_SENS];
	memset(s, 0, (REGS_N - REG_SENS) * sizeof(uint16_t));
	s[0] = fin_pulsado[0] | (fin_pulsado[1] << 1) | (emerg_boton << 2) | (ext_fin[0] << 3)
		 | (ext_fin[1] << 4) | (pcf_ok << 5) | (emerg_remota << 6);
	for (int i = 0; i < 2; i++) {
		s[1 + i] = !tof_ok[i] ? 0xFFFF : ((uint32_t)(ms - tof_ms[i]) > 500) ? 0xFFFE : tof_mm[i];
		s[3 + i] = raw[i];
		s[6 + i] = (raw[i] == 0xFFFF) ? 0 : (uint16_t)(int16_t)(q[i] / 10);
		s[8 + i] = (uint16_t)(int16_t)(lazos[i].objetivo / 10);
	}
	s[5] = iman[0] | (iman[1] << 8);
	for (int k = 0; k < 3; k++) {
		s[10 + k] = servos[k].decimas;
		s[13] |= servos[k].activo << k;
	}
	s[13] |= (lazos[0].activo << 3) | (lazos[1].activo << 4) | ((homing[0] != 0) << 5)
		   | ((homing[1] != 0) << 6) | (tray.activo << 7) | ((mot_homing != 0) << 8)
		   | (ext_moviendo() << 9) | (mot_tope_ok << 10);
	s[14] = (uint16_t)(int16_t)mot_pos[0];
	s[15] = (uint16_t)(int16_t)mot_pos[1];
	s[16] = ext_parada;
	s[17] = homing[0] | (homing[1] << 4) | (mot_homing << 8);
	s[18] = (uint16_t)(ms / 1000);
	s[19] = modbus_ok;
	s[20] = modbus_crc_mal;
}

/**
 * @brief Escribe un registro (Modbus funciones 06 y 16) y aplica lo que pide.
 *
 * - REG_ROL: 0, 1 o 2; se guarda en flash si el robot esta quieto.
 * - REG_PUNTO_A, REG_PUNTO_B: puntos del acuerdo (ver punto_escribir).
 * - REG_CICLO: 1 arranca el ciclo automatico; 0 lo detiene (y rearma despues de una falla).
 * - REG_CMD_X, REG_CMD_Y: solo se guardan (sistema comun); los usa REG_ACCION.
 * - REG_ACCION: 1..5 (ver ciclo_accion); 2 y 3 guardan A y B con el sentido del acuerdo.
 * - REG_EMERG: 1 parada de emergencia (como el boton); 0 la libera.
 * - REG_VEL: 1..100 % de la velocidad de los recorridos.
 * @param i offset del registro.
 * @param v valor.
 * @return 0 si se aplico; 0x02 si el registro no se escribe; 0x03 si el valor esta fuera de
 *         rango; 0x04 si ahora no se puede (por ejemplo, arrancar el ciclo sin homing).
 */
uint8_t regs_escribir(uint16_t i, uint16_t v)
{
	switch (i) {
	case REG_ROL:
		if (v > 2) {
			return 0x03;
		}
		cfg.rol = v;
		config_guardar_luego();	/* graba despues de contestar (borrar la flash tarda ~2 s) */
		break;
	case REG_CICLO:
		if (v > 1) {
			return 0x03;
		}
		if (v) {
			if (ciclo_arrancar() != NULL) {
				return 0x04;
			}
		} else {
			ciclo_detener();
		}
		break;
	case REG_PUNTO_A:
	case REG_PUNTO_B: {
		uint8_t e = punto_escribir(i - REG_PUNTO_A, v);
		if (e) {
			return e;
		}
		return 0;				/* el registro lo vuelve a armar regs_actualizar */
	}
	case REG_CMD_X:
	case REG_CMD_Y:
		break;
	case REG_ACCION: {
		float xb, yb;
		cin_a_base((int16_t)regs[REG_CMD_X] / 10.0f, (int16_t)regs[REG_CMD_Y] / 10.0f, &xb, &yb);
		uint16_t a = v;
		if ((a == 2 || a == 3) && punto_indice(a - 2) != a - 2) {
			a = 5 - a;			/* esclavo: el A del acuerdo es su punto de dejado */
		}
		uint8_t e = ciclo_accion(a, (int16_t)(xb * 10.0f), (int16_t)(yb * 10.0f));
		if (e) {
			return e;
		}
		break;
	}
	case REG_EMERG:
		if (v > 1) {
			return 0x03;
		}
		if (v && !emerg_remota) {
			seguridad_emergencia(PARADA_REMOTA);
		}
		emerg_remota = v;
		break;
	case REG_VEL:
		if (v < 1 || v > 100) {
			return 0x03;
		}
		brazo_vel_pct = v;
		break;
	default:
		return 0x02;
	}
	regs[i] = v;
	return 0;
}

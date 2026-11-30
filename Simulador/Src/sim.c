/**
 * @file    sim.c
 * @brief   Simulador del robot para probar en la protoboard sin la mecanica (28/11/2026).
 *
 * Es el mismo firmware de la PCB; solo cambia donde se lee el hardware que no esta:
 *
 * | Real (PCB)                         | Simulado                                          |
 * |------------------------------------|---------------------------------------------------|
 * | AS5600 de hombro y codo (I2C)      | sim_as5600(): angulo del eje simulado             |
 * | finales de hombro y codo (PB2/PB1) | sim_fin(): eje en 0 grados o menos                |
 * | PCF8574 (emergencia, finales ext.) | sim_pcf(): boton suelto, axial y giro simulados   |
 * | sensores KY de los N20 (PB4/PB5)   | sim_ky(): flancos segun el PWM y los IN del L298N |
 * | tof1 (VL53L0X)                     | sim_tof(): piso y caja, con el cono del sensor    |
 *
 * Quedan reales: consola y UNER con el ESP32 (USART1), Modbus (USART6 + MAX485), CAN
 * (MCP2515), los PWM de los servos y del L298N (salen por los pines, sin nada conectado no
 * hacen nada), el LED, la flash de configuracion y el watchdog.
 *
 * Modelo:
 * - Brazo: cada eje va al angulo que da lazo_tabla para el pulso del servo (la misma tabla
 *   del lazo: el modelo es perfecto) a SIM_VEL_EJE como mucho, solo con el canal del PWM
 *   prendido. Tope fisico a SIM_TOPE_EJE (pasando el final). El final se pulsa en 0 grados.
 *   El encoder marca sim_cero + signo x angulo, como el real.
 * - Extremo: cada N20 da flancos a SIM_FLANCOS_S x (PWM - SIM_PWM_MIN) / (1000 - SIM_PWM_MIN)
 *   en el sentido de sus IN. Altura = (A + B) / 2 desde el final axial, giro = (A - B) / 2
 *   menos la torsion al bajar (sim_torsion, como la del robot). El final axial se pulsa
 *   arriba y frena la subida; el de giro, a SIM_GIRO_FIN flancos y solo cerca de arriba.
 * - tof1: a 20 mm del centro de la garra (-x del gripper, con y al frente a lo largo del
 *   antebrazo). Marca 72 mm con un plano en el borde de abajo de la lija; el piso esta 70 mm
 *   bajo la altura del "mot homing" (75 mm bajo el final axial). Promedia 9 puntos del cono.
 * - Caja: rectangulo con alto sobre el piso. Avisa si la garra la choca, la agarra (gripper a
 *   180 con la caja entre los planos) y la lleva con el brazo; al abrir la deja (o se cae).
 * - Caja automatica en el ciclo (sin consola, como en el examen): de esclavo, cuando el maestro
 *   avisa por CAN "pieza dejada en la zona I" aparece una caja en el punto de intercambio (el
 *   0,0 del sistema comun); de maestro o solo, aparece en el punto A cada vez que el ciclo sale
 *   a tomar. Asi el traspaso se ve como con dos robots reales.
 */
#include <stdio.h>
#include <string.h>

#include "sim.h"
#include "sistema.h"
#include "consola.h"
#include "brazo.h"
#include "cinematica.h"
#include "extremo.h"
#include "tof.h"
#include "config.h"
#include "can.h"
#include "ciclo.h"

/* ============================================================================ MODELO */

#define SIM_VEL_EJE		120.0f	///< Velocidad maxima de cada eje [grados/s].
#define SIM_TOPE_EJE	(-600)	///< Tope fisico pasando el final [centesimas de grado].
#define SIM_MAX_EJE		18000	///< Tope fisico del otro lado [centesimas de grado].
#define SIM_FLANCOS_S	75.0f	///< Flancos por segundo de un N20 a fondo.
#define SIM_PWM_MIN		150		///< PWM debajo del cual el N20 no se mueve [0..1000].
#define SIM_FONDO		765		///< Fondo del recorrido de la barra [flancos bajo el final axial] (~84 mm).
#define SIM_GIRO_FIN	(-22)	///< Final de giro [flancos de giro desde el frente] (-77 grados).
#define SIM_GIRO_ALTO	30		///< El final de giro solo se alcanza a menos de esto del final axial [flancos].
#define SIM_MM_FLANCO	0.11f	///< Bajada por flanco de altura [mm] (MOT_DECIMAS_MM_VUELTA / 60).
#define SIM_GRADOS_FLANCO 3.5f	///< Giro por flanco de giro [grados].
#define SIM_PISO_MM		75.0f	///< Piso bajo el borde de la lija con la barra en el final axial [mm].
#define SIM_TOF_BORDE	72.0f	///< tof1 con un plano en el borde de la lija [mm].
#define SIM_TOF_X		20.0f	///< tof1 a -20 mm en x del centro del gripper [mm].
#define SIM_TOF_PERIODO	33		///< Una medida del tof cada [ms].
#define SIM_LIJA_MM		40.0f	///< Alto de la lija [mm].
#define SIM_CAJA_LARGO	80.0f	///< Caja automatica: largo [mm].
#define SIM_CAJA_ANCHO	30.0f	///< Caja automatica: ancho [mm].
#define SIM_CAJA_ALTO	30.0f	///< Caja automatica: alto [mm].
#define SIM_DEMORA_ZONA_MS	0	///< Tiempo que se queda en el punto de la zona antes de tomar o dejar [ms]
									///< (con el interlock tomado: para ver al otro robot esperando). 0 = no.

/**
 * @brief SIMULADOR: reemplaza la de ciclo.c (weak). El robot simulado se queda
 *        SIM_DEMORA_ZONA_MS en el punto de la zona, asi el otro llega y la encuentra ocupada.
 * @return tiempo [ms].
 */
uint32_t ciclo_demora_zona_ms(void)
{
	return SIM_DEMORA_ZONA_MS;
}

/**
 * @brief SIMULADOR: reemplaza la de buscar.c (weak). La busqueda del centro de la caja es solo
 *        del robot (PCB): el simulado toma en A como antes, y 40014 lee 0.
 * @return 0 (sin busqueda).
 */
uint16_t buscar_radio_mm(void)
{
	return 0;
}

extern const int16_t lazo_tabla[2][17];

static const int8_t sim_signo[2] = {1, -1};	///< Como pote_signo: + al alejarse del final.
static uint16_t sim_cero[2] = {683, 4053};	///< Encoder en el final (lo que encuentra el homing).
static float sim_eje[2] = {4000.0f, 9000.0f};	///< Angulo real de hombro y codo [centesimas].

/* Extremo, en flancos de cada motor. Lo mueve sim_1ms() (SysTick). */
static volatile float sim_mot[2] = {304.0f, 296.0f};	///< A y B: altura 300, giro +4 al arrancar.
static int32_t sim_torsion = 25;			///< Flancos de giro cada 1000 de altura (como el robot).

/* Caja. */
typedef struct {
	uint8_t hay;		///< 1 si hay caja.
	uint8_t agarrada;	///< 1 si la lleva la garra.
	float x, y;			///< Centro [mm, sistema del robot].
	float ang;			///< Eje largo [rad].
	float largo, ancho, alto;	///< [mm].
	float fondo;		///< Profundidad de su base bajo el borde de la lija con la barra arriba [mm].
	float rx, ry, rang;	///< Agarrada: centro y angulo respecto de la garra.
	float rz;			///< Agarrada: base respecto del borde de la lija [mm].
} caja_t;
static caja_t caja = {1, 0, 0.0f, 300.0f, 0.0f, 80.0f, 30.0f, 30.0f, SIM_PISO_MM, 0, 0, 0, 0};

static uint8_t sim_emerg;		///< 1 = boton de emergencia apretado.
static uint16_t sim_tof_mm = 8190;
static uint32_t sim_tof_ms;
static uint32_t sim_ms;			///< Ultima pasada de sim_actualizar() [ms].
static uint8_t sim_choque;		///< 1 mientras hay choque (avisa una vez).
static uint32_t sim_azar = 12345;	///< Ruido del tof.
static uint8_t sim_sync_ant;	///< Sync del otro en la pasada anterior (para ver cuando cambia).
static uint8_t sim_paso_ant;	///< Paso del ciclo en la pasada anterior.

/* ============================================================================= AYUDAS */

/**
 * @brief Pone una caja nueva apoyada en el piso, a 0 grados, y avisa por la consola.
 * @param x centro [mm, ejes del robot].
 * @param y centro [mm, ejes del robot].
 * @param donde texto para el aviso.
 */
static void caja_nueva(float x, float y, const char *donde)
{
	char resp[96];
	caja.hay = 1;
	caja.agarrada = 0;
	caja.x = x;
	caja.y = y;
	caja.ang = 0.0f;
	caja.largo = SIM_CAJA_LARGO;
	caja.ancho = SIM_CAJA_ANCHO;
	caja.alto = SIM_CAJA_ALTO;
	caja.fondo = SIM_PISO_MM;
	snprintf(resp, sizeof(resp), "\r\nsim: caja nueva en %s (%d, %d) mm", donde, (int)x, (int)y);
	enviar(resp);
}

/**
 * @brief Caja automatica del ciclo (ver el encabezado).
 * @return 1 si escribio un aviso en la consola.
 */
static int caja_automatica(void)
{
	int aviso = 0;
	uint8_t sync = can_enlace() ? can_otro.sync : 0;
	uint8_t paso = ciclo_paso();

	if (cfg.rol == 2 && sync == 2 && sim_sync_ant != 2 && !caja.agarrada) {
		caja_nueva(cfg.punto[0][0] / 10.0f, cfg.punto[0][1] / 10.0f, "el intercambio (A)");
		aviso = 1;
	}
	if (cfg.rol != 2 && ciclo_estado() == EST_CICLO && paso == P_IR && sim_paso_ant != P_IR
		&& !ciclo_pieza && !caja.agarrada) {
		caja_nueva(cfg.punto[0][0] / 10.0f, cfg.punto[0][1] / 10.0f, "A");
		aviso = 1;
	}
	sim_sync_ant = sync;
	sim_paso_ant = paso;
	return aviso;
}

/**
 * @brief Altura y giro fisico del extremo.
 * @param h donde se deja la bajada desde el final axial [flancos].
 * @param g donde se deja el giro fisico, + horario [flancos de giro].
 */
static void extremo_estado(float *h, float *g)
{
	float a = sim_mot[0], b = sim_mot[1];
	*h = (a + b) / 2.0f;
	*g = (a - b) / 2.0f - sim_torsion * (*h) / 1000.0f;
}

/**
 * @brief Angulo del eje para un angulo de servo, con lazo_tabla (joint en servo 0, 10 .. 160).
 * @param i eje.
 * @param s servo [centesimas de grado].
 * @return angulo del eje [centesimas].
 */
static float tabla_eje(int i, float s)
{
	const int16_t *t = lazo_tabla[i];
	int k = (int)(s / 1000.0f);
	if (k < 0) {
		k = 0;
	} else if (k > 15) {
		k = 15;
	}
	return t[k] + (s - k * 1000.0f) * (t[k + 1] - t[k]) / 1000.0f;
}

/**
 * @brief Angulo del servo de un eje segun su pulso (la inversa de servo_aplicar()).
 * @param s servo.
 * @return angulo [centesimas de grado].
 */
static float servo_angulo(const servo_t *s)
{
	float d = ((float)*s->ccr - s->us_min) * 1800.0f / (s->us_max - s->us_min);
	if (s->invertido) {
		d = 1800.0f - d;
	}
	return d * 10.0f;
}

/**
 * @brief Posicion de la punta y angulo del eje y del gripper en el plano.
 * @param x punta [mm].
 * @param y punta [mm].
 * @param gy angulo del eje y del gripper (al frente) [rad].
 */
static void garra_pose(float *x, float *y, float *gy)
{
	float h, g;
	int32_t q1 = (int32_t)sim_eje[0], q2 = (int32_t)sim_eje[1];
	cin_directa(q1, q2, x, y);
	extremo_estado(&h, &g);
	float t12 = cin_angulo(0, q1) + cin_angulo(1, q2);
	*gy = t12 - g * SIM_GRADOS_FLANCO * PI_F / 180.0f;	/* giro + horario */
}

/**
 * @brief Dice si un punto del plano cae sobre la caja (apoyada).
 * @param px punto [mm].
 * @param py punto [mm].
 * @return 1 si esta sobre la caja.
 */
static int sobre_caja(float px, float py)
{
	if (!caja.hay) {
		return 0;
	}
	float dx = px - caja.x, dy = py - caja.y;
	float c = coseno(caja.ang), s = seno(caja.ang);
	float u = dx * c + dy * s, v = -dx * s + dy * c;
	return (u > -caja.largo / 2 && u < caja.largo / 2 && v > -caja.ancho / 2 && v < caja.ancho / 2);
}

/**
 * @brief Profundidad de la superficie bajo un punto, desde el borde de la lija con la barra
 *        arriba.
 * @param px punto [mm].
 * @param py punto [mm].
 * @return profundidad [mm].
 */
static float superficie(float px, float py)
{
	return sobre_caja(px, py) ? caja.fondo - caja.alto : SIM_PISO_MM;
}

/**
 * @brief Numero pseudoazar de -1 a 1.
 * @return ruido.
 */
static float azar(void)
{
	sim_azar = sim_azar * 1103515245u + 12345u;
	return ((int32_t)((sim_azar >> 16) & 0x7FFF) - 16384) / 16384.0f;
}

/**
 * @brief Una medida de tof1: promedio de 9 puntos del cono (25 grados: radio ~0,22 x d).
 */
static void medir_tof(void)
{
	float x, y, gy, h, g;
	garra_pose(&x, &y, &gy);
	extremo_estado(&h, &g);
	float bajada = h * SIM_MM_FLANCO;
	float gx = gy - PI_F / 2;					/* eje x del gripper */
	float tx = x - SIM_TOF_X * coseno(gx), ty = y - SIM_TOF_X * seno(gx);
	float d0 = SIM_TOF_BORDE + superficie(tx, ty) - bajada;
	float r = 0.22f * d0 / 2.0f, suma = d0;
	for (int k = 0; k < 8; k++) {
		float a = k * PI_F / 4;
		suma += SIM_TOF_BORDE + superficie(tx + r * coseno(a), ty + r * seno(a)) - bajada;
	}
	float d = suma / 9.0f + 2.0f * azar();
	sim_tof_mm = (d < 30.0f) ? 30 : (d > 1200.0f) ? TOF_FUERA : (uint16_t)d;
	sim_tof_ms = ms;
}

/**
 * @brief Gripper: cerrado, medio o abierto segun el ultimo pulso mandado (sin PWM el servo
 *        se queda donde estaba).
 * @return apertura entre los planos [mm].
 */
static float apertura(void)
{
	float s = servo_angulo(&servos[SERVO_GRIPPER]) / 100.0f;	/* 0 abre, 180 cierra */
	float a = 70.0f - s * 70.0f / 180.0f;
	return (a < 0) ? 0 : a;
}

/**
 * @brief Caja respecto de la garra: centro a lo largo de x del gripper y medio ancho que ocupa
 *        en ese eje.
 * @param x punta [mm].
 * @param y punta [mm].
 * @param gx eje x del gripper [rad].
 * @param c donde se deja el centro de la caja en x del gripper [mm].
 * @param e donde se deja el medio ancho de la caja en x del gripper [mm].
 * @param cy donde se deja el centro de la caja en y del gripper [mm].
 */
static void caja_en_garra(float x, float y, float gx, float *c, float *e, float *cy)
{
	float dx = caja.x - x, dy = caja.y - y;
	*c = dx * coseno(gx) + dy * seno(gx);
	*cy = -dx * seno(gx) + dy * coseno(gx);
	float d = caja.ang - gx;
	float cd = coseno(d), sd = seno(d);
	*e = caja.largo / 2 * ((cd < 0) ? -cd : cd) + caja.ancho / 2 * ((sd < 0) ? -sd : sd);
}

/* ============================================================================== API */

/**
 * @brief Arranque del simulador.
 */
void sim_iniciar(void)
{
	sim_ms = ms;
}

/**
 * @brief Extremo simulado: mueve los N20 segun su PWM y sus IN. La llama el SysTick cada
 *        1 ms, antes de ext_vigilar() (que lee los KY).
 */
void sim_1ms(void)
{
	static const uint8_t mas[2] = {4, 3}, menos[2] = {5, 2};	/* IN del L298N en GPIOA (extremo.c) */
	volatile uint32_t *const ccr[2] = {&TIM2->CCR2, &TIM2->CCR1};
	float d[2];
	uint32_t odr = GPIOA->ODR;

	for (int i = 0; i < 2; i++) {
		int s = (int)((odr >> mas[i]) & 1) - (int)((odr >> menos[i]) & 1);
		int32_t p = (int32_t)*ccr[i] - SIM_PWM_MIN;
		d[i] = (s == 0 || p <= 0) ? 0.0f : s * SIM_FLANCOS_S / 1000.0f * p / (1000 - SIM_PWM_MIN);
	}
	float h = (sim_mot[0] + sim_mot[1]) / 2.0f, g = (sim_mot[0] - sim_mot[1]) / 2.0f;
	float dh = (d[0] + d[1]) / 2.0f, dg = (d[0] - d[1]) / 2.0f;
	if (h + dh < 0.0f) {
		dh = -h;						/* final axial: no sube mas */
	} else if (h + dh > SIM_FONDO) {
		dh = SIM_FONDO - h;
	}
	float gf = g - sim_torsion * (h + dh) / 1000.0f;	/* giro fisico */
	if (h + dh < SIM_GIRO_ALTO && gf + dg < SIM_GIRO_FIN && dg < 0) {
		dg = 0.0f;						/* contra el final de giro */
	}
	sim_mot[0] = h + dh + g + dg;
	sim_mot[1] = h + dh - (g + dg);
}

/**
 * @brief Brazo, garra, caja y tof simulados. La llama tareas_fondo() en cada pasada.
 * @return 1 si escribio un aviso en la consola.
 */
int sim_actualizar(void)
{
	char resp[120];
	int aviso = 0;
	uint32_t dt = ms - sim_ms;
	if (dt == 0) {
		return 0;
	}
	sim_ms = ms;

	/* Hombro y codo: siguen al servo si su PWM esta prendido. */
	for (int i = 0; i < 2; i++) {
		if (!(TIM3->CCER & servos[i].habilitar)) {
			continue;
		}
		float obj = tabla_eje(i, servo_angulo(&servos[i]));
		if (obj < SIM_TOPE_EJE) {
			obj = SIM_TOPE_EJE;
		} else if (obj > SIM_MAX_EJE) {
			obj = SIM_MAX_EJE;
		}
		float paso = SIM_VEL_EJE * 100.0f * dt / 1000.0f;
		float e = obj - sim_eje[i];
		sim_eje[i] += (e > paso) ? paso : (e < -paso) ? -paso : e;
	}

	aviso |= caja_automatica();

	/* Garra y caja. */
	float x, y, gy, h, g;
	garra_pose(&x, &y, &gy);
	extremo_estado(&h, &g);
	float bajada = h * SIM_MM_FLANCO;
	float gx = gy - PI_F / 2;
	float ap = apertura();

	if (caja.agarrada) {
		caja.x = x + caja.rx * coseno(gx) - caja.ry * seno(gx);
		caja.y = y + caja.rx * seno(gx) + caja.ry * coseno(gx);
		caja.ang = gx + caja.rang;
		caja.fondo = bajada + caja.rz;
		if (caja.fondo > SIM_PISO_MM + 1.0f && !sim_choque) {
			sim_choque = 1;
			enviar("\r\nsim: CHOQUE: la caja agarrada empuja contra el piso");
			aviso = 1;
		}
		float c, e, cy;
		caja_en_garra(x, y, gx, &c, &e, &cy);
		if (ap > 2.0f * e + 4.0f) {			/* abrio: la deja */
			caja.agarrada = 0;
			float cae = SIM_PISO_MM - caja.fondo;
			caja.fondo = SIM_PISO_MM;
			snprintf(resp, sizeof(resp), "\r\nsim: caja dejada en (%d, %d) mm a %d grados%s",
					 (int)caja.x, (int)caja.y, (int)(caja.ang * 180.0f / PI_F),
					 (cae > 5.0f) ? " (se cayo desde arriba)" : "");
			enviar(resp);
			aviso = 1;
		}
	} else if (caja.hay) {
		float c, e, cy;
		caja_en_garra(x, y, gx, &c, &e, &cy);
		float tope = caja.fondo - caja.alto;		/* cara de arriba */
		int cerca = (cy > -caja.largo / 2 - 15.0f && cy < caja.largo / 2 + 15.0f)
				 && (c - e < ap / 2 + 8.0f && c + e > -ap / 2 - 8.0f);	/* planos de 8 mm */
		if (cerca && bajada > tope) {
			int entre = (c - e >= -ap / 2) && (c + e <= ap / 2);
			if (!entre && !sim_choque) {
				sim_choque = 1;
				snprintf(resp, sizeof(resp), "\r\nsim: CHOQUE con la caja (bajada %d mm, cara a %d; garra a %d grados del eje de la caja)",
						 (int)bajada, (int)tope, (int)((caja.ang - gy) * 180.0f / PI_F));
				enviar(resp);
				aviso = 1;
			} else if (entre && ap <= 2.0f * e + 1.0f && bajada > tope + 5.0f) {
				caja.agarrada = 1;
				caja.rx = c;
				caja.ry = cy;
				caja.rang = caja.ang - gx;
				caja.rz = caja.fondo - bajada;
				float dentro = bajada - tope;
				snprintf(resp, sizeof(resp), "\r\nsim: caja agarrada (%d mm en la lija, descentrada %d mm, eje a %d grados)",
						 (int)((dentro > SIM_LIJA_MM) ? SIM_LIJA_MM : dentro), (int)c,
						 (int)((caja.ang - gy) * 180.0f / PI_F));
				enviar(resp);
				aviso = 1;
			}
		} else if (bajada < tope - 2.0f) {
			sim_choque = 0;
		}
	}
	if (bajada > SIM_PISO_MM && !sim_choque) {
		sim_choque = 1;
		enviar("\r\nsim: CHOQUE: la garra toca el piso");
		aviso = 1;
	}

	if ((uint32_t)(ms - sim_tof_ms) >= SIM_TOF_PERIODO) {
		medir_tof();
	}
	return aviso;
}

/**
 * @brief AS5600 simulado: angulo crudo del eje.
 * @param i eje: 0 hombro, 1 codo.
 * @param raw donde se deja el angulo crudo (0..4095).
 * @param iman donde se deja el estado del iman ("OK").
 * @return 1 (siempre responde).
 */
int sim_as5600(int i, uint16_t *raw, const char **iman)
{
	int32_t c = sim_cero[i] + (int32_t)(sim_signo[i] * sim_eje[i] * 4096.0f / 36000.0f);
	*raw = (uint16_t)(((c % 4096) + 4096) % 4096);
	*iman = "OK";
	return 1;
}

/**
 * @brief Final de hombro o codo simulado.
 * @param i eje.
 * @return 1 = pulsado (el eje en 0 grados o menos).
 */
uint8_t sim_fin(int i)
{
	return sim_eje[i] <= 0.0f;
}

/**
 * @brief Nivel del sensor KY de un motor: cambia en cada flanco.
 * @param i motor: 0 = A, 1 = B.
 * @return nivel (0 o 1).
 */
uint8_t sim_ky(int i)
{
	float p = sim_mot[i];
	int32_t n = (int32_t)p;
	if (p < 0 && n != p) {
		n--;							/* piso, tambien con negativos */
	}
	return (uint8_t)(n & 1);
}

/**
 * @brief Byte del PCF8574 simulado: P0..P3 en 1, P4 axial y P5 giro (1 = pulsado), P6 en 1 y
 *        P7 el boton de emergencia (0 = apretado).
 * @return byte.
 */
uint8_t sim_pcf(void)
{
	float h, g;
	extremo_estado(&h, &g);
	uint8_t v = 0x4F;
	if (h <= 0.5f) {
		v |= 1 << 4;
	}
	if (h < SIM_GIRO_ALTO && g <= SIM_GIRO_FIN + 0.5f) {
		v |= 1 << 5;
	}
	if (!sim_emerg) {
		v |= 1 << 7;
	}
	return v;
}

/**
 * @brief Ultima medida simulada de tof1.
 * @return distancia [mm] (TOF_FUERA si no ve nada).
 */
uint16_t sim_tof(void)
{
	return sim_tof_mm;
}

/**
 * @brief sim: estado y ajustes del simulador.
 *
 * - sim                                         -> estado de ejes, extremo, garra y caja.
 * - sim caja <x> <y> <largo> <ancho> <alto> <angulo> -> pone una caja en el piso [mm, grados].
 * - sim caja off                                -> saca la caja.
 * - sim emergencia on|off                       -> aprieta o suelta el boton de emergencia.
 * - sim torsion <n>                             -> torsion al bajar [flancos de giro cada 1000].
 * - sim eje hombro|codo <grados>                -> mueve un eje a mano (con su servo apagado).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_sim(int argc, const char *const *argv)
{
	char resp[200];
	int v[6];

	if (argc == 8 && strcmp(argv[1], "caja") == 0) {
		if (!leer_entero(argv[2], -450, 450, &v[0]) || !leer_entero(argv[3], -450, 450, &v[1])
				|| !leer_entero(argv[4], 5, 300, &v[2]) || !leer_entero(argv[5], 5, 300, &v[3])
				|| !leer_entero(argv[6], 1, 70, &v[4]) || !leer_entero(argv[7], -180, 180, &v[5])) {
			enviar("ERROR: uso: sim caja <x> <y> <largo> <ancho> <alto> <angulo> | sim caja off\r\n");
			return;
		}
		caja.hay = 1;
		caja.agarrada = 0;
		caja.x = v[0];
		caja.y = v[1];
		caja.largo = v[2];
		caja.ancho = v[3];
		caja.alto = v[4];
		caja.ang = v[5] * PI_F / 180.0f;
		caja.fondo = SIM_PISO_MM;
	} else if (argc == 3 && strcmp(argv[1], "caja") == 0 && strcmp(argv[2], "off") == 0) {
		caja.hay = 0;
		caja.agarrada = 0;
	} else if (argc == 3 && strcmp(argv[1], "emergencia") == 0
			   && (strcmp(argv[2], "on") == 0 || strcmp(argv[2], "off") == 0)) {
		sim_emerg = (argv[2][1] == 'n');
	} else if (argc == 3 && strcmp(argv[1], "torsion") == 0) {
		if (!leer_entero(argv[2], -100, 100, &v[0])) {
			enviar("ERROR: la torsion va de -100 a 100\r\n");
			return;
		}
		sim_torsion = v[0];
	} else if (argc == 4 && strcmp(argv[1], "eje") == 0
			   && (strcmp(argv[2], "hombro") == 0 || strcmp(argv[2], "codo") == 0)) {
		int i = (argv[2][0] == 'c');
		if (!leer_entero(argv[3], -6, 180, &v[0])) {
			enviar("ERROR: el eje va de -6 a 180 grados\r\n");
			return;
		}
		if (TIM3->CCER & servos[i].habilitar) {
			enviar("ERROR: el servo de ese eje esta prendido (servo <eje> off o lazo off)\r\n");
			return;
		}
		sim_eje[i] = v[0] * 100.0f;
	} else if (argc != 1) {
		enviar("ERROR: uso: sim [caja <x> <y> <largo> <ancho> <alto> <angulo> | caja off |"
			   " emergencia on|off | torsion <n> | eje hombro|codo <grados>]\r\n");
		return;
	}

	float x, y, gy, h, g;
	garra_pose(&x, &y, &gy);
	extremo_estado(&h, &g);
	snprintf(resp, sizeof(resp), "sim: hombro %d.%02d, codo %d.%02d grados; punta (%d, %d) mm; barra %d.%d mm abajo,"
			 " giro %+d grados; gripper %d mm; tof1 %u mm%s\r\n",
			 (int)sim_eje[0] / 100, ((int)sim_eje[0] < 0 ? -(int)sim_eje[0] : (int)sim_eje[0]) % 100,
			 (int)sim_eje[1] / 100, ((int)sim_eje[1] < 0 ? -(int)sim_eje[1] : (int)sim_eje[1]) % 100,
			 (int)x, (int)y, (int)(h * SIM_MM_FLANCO), (int)(h * SIM_MM_FLANCO * 10) % 10,
			 (int)(g * SIM_GRADOS_FLANCO), (int)apertura(), sim_tof_mm, sim_emerg ? "; EMERGENCIA apretada" : "");
	enviar(resp);
	if (caja.hay) {
		snprintf(resp, sizeof(resp), "sim: caja %dx%dx%d mm en (%d, %d) a %d grados, base a %d mm%s\r\n",
				 (int)caja.largo, (int)caja.ancho, (int)caja.alto, (int)caja.x, (int)caja.y,
				 (int)(caja.ang * 180.0f / PI_F), (int)caja.fondo, caja.agarrada ? ", AGARRADA" : "");
	} else {
		snprintf(resp, sizeof(resp), "sim: sin caja\r\n");
	}
	enviar(resp);
}

/**
 * @file    cinematica.c
 * @brief   Cinematica directa e inversa del brazo de dos eslabones (sin libm).
 */
#include "cinematica.h"
#include "sistema.h"
#include "brazo.h"
#include "config.h"

#define PI_F	3.14159265f	///< Pi en float.
#define L1_MM	200.0f		///< Largo del eslabon del hombro: eje del hombro a eje del codo [mm].
#define L2_MM	200.0f		///< Largo del eslabon del codo: eje del codo a la punta [mm].

/**
 * @brief Lectura cruda de cada encoder en la posicion de referencia de la cinematica.
 *
 * - Hombro: eslabon horizontal (t1 = 0). El final de carrera toca un poco mas abajo.
 * - Codo: eslabon del codo a 90 grados del eslabon del hombro (t2 = 90).
 * Medidas el 19/11/2026 con el brazo puesto a mano por el usuario, con los ceros en los
 * switches nuevos (reubicados): hombro a 2,1 grados del lazo y codo a 19,4 (antes, 16/11:
 * 665 y 3836; 10/11: 3926 y 1951).
 */
static const uint16_t cin_raw[2] = {694, 3843};

/**
 * @brief Seno por serie de Taylor hasta x^11 (sin libm), error < 1e-7 en todo el circulo.
 *
 * Lleva x a -pi..pi y despues a -pi/2..pi/2 con sin(x) = sin(pi - x), donde la serie ya
 * converge bien.
 * @param x angulo [rad].
 * @return seno de x.
 */
float seno(float x)
{
	while (x > PI_F) {
		x -= 2.0f * PI_F;
	}
	while (x < -PI_F) {
		x += 2.0f * PI_F;
	}
	if (x > PI_F / 2) {
		x = PI_F - x;
	} else if (x < -PI_F / 2) {
		x = -PI_F - x;
	}
	float x2 = x * x;
	return x * (1 - x2 / 6 * (1 - x2 / 20 * (1 - x2 / 42 * (1 - x2 / 72 * (1 - x2 / 110)))));
}

/**
 * @brief Coseno: cos(x) = sin(x + pi/2).
 * @param x angulo [rad].
 * @return coseno de x.
 */
float coseno(float x)
{
	return seno(x + PI_F / 2);
}

/**
 * @brief Arco tangente de y/x en los cuatro cuadrantes (sin libm), error < 2e-5 rad.
 *
 * Polinomio de aproximacion de atan(z) para |z| <= 1; si |z| > 1 se usa
 * atan(z) = pi/2 - atan(1/z).
 * @param y componente y.
 * @param x componente x.
 * @return angulo [rad], de -pi a pi.
 */
float arco_tg2(float y, float x)
{
	float ax = (x < 0) ? -x : x;
	float ay = (y < 0) ? -y : y;
	if (ax == 0.0f && ay == 0.0f) {
		return 0.0f;
	}
	float z = (ax >= ay) ? ay / ax : ax / ay;
	float z2 = z * z;
	float a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f + z2 * (-0.11643287f
			  + z2 * (0.05265332f + z2 * -0.01172120f)))));
	if (ay > ax) {
		a = PI_F / 2 - a;
	}
	if (x < 0) {
		a = PI_F - a;
	}
	return (y < 0) ? -a : a;
}

/**
 * @brief Angulo de la articulacion para la cinematica, desde el angulo del lazo.
 *
 * El lazo mide desde el final de carrera; la cinematica usa:
 * - t1: hombro respecto del eje X (0 = eslabon horizontal, crece antihorario).
 * - t2: codo respecto del eslabon del hombro (0 = estirado, crece antihorario).
 * Las referencias salen de cin_raw: el hombro horizontal y el codo a 90 grados. El codo del
 * lazo crece horario (se aleja de su final), por eso t2 = 90 - (q - q a 90 grados).
 * @param i eje: 0 hombro, 1 codo.
 * @param q angulo del lazo [centesimas de grado].
 * @return angulo de la cinematica [rad].
 */
float cin_angulo(int i, int32_t q)
{
	int32_t ref = pote_decimas(i, cin_raw[i]) * 10;		/* q en la posicion de referencia */
	float grados = (i == 0) ? (q - ref) / 100.0f : 90.0f - (q - ref) / 100.0f;
	return grados * PI_F / 180.0f;
}

/**
 * @brief Inversa de cin_angulo(): angulo del lazo para un angulo de la cinematica.
 * @param i eje: 0 hombro, 1 codo.
 * @param t angulo de la cinematica [rad].
 * @return angulo del lazo [centesimas de grado].
 */
int32_t cin_lazo(int i, float t)
{
	int32_t ref = pote_decimas(i, cin_raw[i]) * 10;
	float grados = t * 180.0f / PI_F;
	float q = (i == 0) ? grados * 100.0f + ref : (90.0f - grados) * 100.0f + ref;
	return (int32_t)(q + ((q < 0) ? -0.5f : 0.5f));
}

/**
 * @brief Cinematica directa: posicion de la punta para dos angulos del lazo.
 *
 * x = L1 cos(t1) + L2 cos(t1 + t2);  y = L1 sin(t1) + L2 sin(t1 + t2).
 * Origen en el eje del hombro; X a lo largo del eslabon del hombro horizontal.
 * @param q1 hombro [centesimas de grado del lazo].
 * @param q2 codo [centesimas de grado del lazo].
 * @param x donde se deja x [mm].
 * @param y donde se deja y [mm].
 */
void cin_directa(int32_t q1, int32_t q2, float *x, float *y)
{
	float t1 = cin_angulo(0, q1);
	float t12 = t1 + cin_angulo(1, q2);
	*x = L1_MM * coseno(t1) + L2_MM * coseno(t12);
	*y = L1_MM * seno(t1) + L2_MM * seno(t12);
}

/**
 * @brief Cinematica inversa: angulos del lazo para llevar la punta a (x, y).
 *
 * cos(t2) = (x^2 + y^2 - L1^2 - L2^2) / (2 L1 L2); t2 = lado x acos(...) con el codo del
 * lado pedido (no se cambia de lado en un recorrido: pasaria por el brazo estirado).
 * t1 = atan2(y, x) - atan2(L2 sin t2, L1 + L2 cos t2).
 * Despues verifica que los dos angulos del lazo esten entre 3 grados y el maximo del eje.
 * @param x posicion [mm].
 * @param y posicion [mm].
 * @param lado +1 o -1: signo de t2 (de que lado queda el codo).
 * @param q1 donde se deja el angulo del hombro [centesimas].
 * @param q2 donde se deja el angulo del codo [centesimas].
 * @return 1 si se puede; 0 si esta fuera de alcance o fuera de los limites de los ejes.
 */
int cin_inversa(float x, float y, int lado, int32_t *q1, int32_t *q2)
{
	float c = (x * x + y * y - L1_MM * L1_MM - L2_MM * L2_MM) / (2.0f * L1_MM * L2_MM);
	if (c > 1.0f || c < -1.0f) {
		return 0;
	}
	float s = lado * raiz(1.0f - c * c);
	float t2 = arco_tg2(s, c);
	float t1 = arco_tg2(y, x) - arco_tg2(L2_MM * s, L1_MM + L2_MM * c);
	/* La resta puede salir de -180..180 (por ejemplo -197,9 grados para (-265, -124)):
	 * es el mismo angulo que +162,1 y el hombro llega (172 grados del lazo). */
	if (t1 > PI_F) {
		t1 -= 2.0f * PI_F;
	} else if (t1 < -PI_F) {
		t1 += 2.0f * PI_F;
	}
	*q1 = cin_lazo(0, t1);
	*q2 = cin_lazo(1, t2);
	for (int i = 0; i < 2; i++) {
		int32_t q = (i == 0) ? *q1 : *q2;
		if (q < 300 || q > lazos[i].max) {
			return 0;
		}
	}
	return 1;
}

/**
 * @brief Pasa un punto de los ejes de este robot al sistema comun del acuerdo (origen en el
 *        centro de la zona I): rota los ejes cfg.base[2] y suma la posicion de la base.
 * @param xb, yb punto en los ejes del robot [mm].
 * @param xc, yc donde se deja el punto en el sistema comun [mm].
 */
void cin_a_comun(float xb, float yb, float *xc, float *yc)
{
	float g = cfg.base[2] * PI_F / 1800.0f, c = coseno(g), s = seno(g);
	*xc = c * xb - s * yb + cfg.base[0] / 10.0f;
	*yc = s * xb + c * yb + cfg.base[1] / 10.0f;
}

/**
 * @brief Pasa un punto del sistema comun a los ejes de este robot (inversa de cin_a_comun).
 * @param xc, yc punto en el sistema comun [mm].
 * @param xb, yb donde se deja el punto en los ejes del robot [mm].
 */
void cin_a_base(float xc, float yc, float *xb, float *yb)
{
	float g = cfg.base[2] * PI_F / 1800.0f, c = coseno(g), s = seno(g);
	float dx = xc - cfg.base[0] / 10.0f, dy = yc - cfg.base[1] / 10.0f;
	*xb = c * dx + s * dy;
	*yb = -s * dx + c * dy;
}

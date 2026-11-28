/**
 * @file    cinematica.h
 * @brief   Cinematica directa e inversa del brazo de dos eslabones, y seno, coseno y arco
 *          tangente propios (el proyecto no usa libm).
 */
#ifndef CINEMATICA_H
#define CINEMATICA_H

#include <stdint.h>

#define PI_F	3.14159265f	///< Pi en float.
#define L1_MM	200.0f		///< Largo del eslabon del hombro: eje del hombro a eje del codo [mm].
#define L2_MM	200.0f		///< Largo del eslabon del codo: eje del codo a la punta [mm].

float seno(float x);
float coseno(float x);
float arco_tg2(float y, float x);
float cin_angulo(int i, int32_t q);
int32_t cin_lazo(int i, float t);
void cin_directa(int32_t q1, int32_t q2, float *x, float *y);
int cin_inversa(float x, float y, int lado, int32_t *q1, int32_t *q2);
void cin_a_comun(float xb, float yb, float *xc, float *yc);
void cin_a_base(float xc, float yc, float *xb, float *yb);

#endif

/**
 * @file    buscar.h
 * @brief   Busqueda del centro de la caja con tof1 alrededor del punto de toma (29/11/2026).
 */
#ifndef BUSCAR_H
#define BUSCAR_H

#include <stdint.h>

/** @brief Circulo que la busqueda no pisa (la zona de interlock sin tomar). */
typedef struct {
	float x, y;		///< Centro [mm, ejes del robot].
	float r;		///< Radio [mm]; 0 = no hay nada que evitar.
} buscar_zona_t;

uint16_t buscar_radio_mm(void);
uint16_t buscar_radio_cfg(void);
int buscar_rastreo(void);
int buscar_poner_radio(uint16_t mm);
int buscar_poner_modo(int rastreo);
const char *buscar_empezar(float x, float y, const buscar_zona_t *evitar);
int buscar_actualizar(void);
int buscar_resultado(void);
int buscar_sin_caja(void);
const char *buscar_motivo(void);
void buscar_centro(float *x, float *y);
void buscar_cortar(void);

#endif

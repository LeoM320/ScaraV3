/**
 * @file    tomar.h
 * @brief   Comandos "tomar", "tomar avanzado" y "trasladar", y las rutinas de toma y dejado
 *          que usa el ciclo automatico.
 */
#ifndef TOMAR_H
#define TOMAR_H

#include <stdint.h>

#include "buscar.h"

int tomar_actualizar(void);
int tomar_activo(void);
void cmd_tomar(int argc, const char *const *argv);
void cmd_trasladar(int argc, const char *const *argv);

int rutina_tomar(int buscar, float x, float y, const buscar_zona_t *evitar);
int rutina_dejar(void);
int rutina_resultado(void);
const char *rutina_motivo(void);
int rutina_sin_caja(void);
void rutina_cortar(void);
int32_t tomar_orientacion(void);
int32_t tomar_bajada_mm(void);

#endif

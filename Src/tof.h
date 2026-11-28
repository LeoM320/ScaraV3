/**
 * @file    tof.h
 * @brief   Sensores de distancia TOF200C (VL53L0X): tof1 en I2C1 y tof2 en I2C2, en modo
 *          continuo. El ciclo de toma usa solo tof1.
 */
#ifndef TOF_H
#define TOF_H

#include <stdint.h>

#define TOF_FUERA 8190		///< Lectura del sensor cuando no ve nada (fuera de rango) [mm].

extern uint8_t tof_ok[2];
extern uint16_t tof_mm[2];
extern uint32_t tof_ms[2];

int tof_iniciar(int i);
void tof_actualizar(void);

void cmd_tof(int argc, const char *const *argv);

#endif

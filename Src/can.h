/**
 * @file    can.h
 * @brief   Enlace CAN con el otro robot (MCP2515 por SPI2), 500 kbit/s, ids de 11 bits.
 */
#ifndef CAN_H
#define CAN_H

#include <stdint.h>

/** @brief Lo que intercambian los dos robots. Cada uno tiene el suyo (can_yo) y la copia del otro (can_otro). */
typedef struct {
	uint8_t estado;		///< 0x010: estado general (EST_*, ciclo.h; en el bus va con los codigos del PDF).
	uint8_t sync;		///< 0x020: pieza: 0 nada, 2 disponible en la zona intermedia, 3 ya tomada (1: solo informa).
	uint8_t interlock;	///< 0x030: 1 = ocupa la zona intermedia.
	int16_t x, y;		///< 0x040: posicion de la punta [mm x10].
	uint16_t eta;		///< 0x050: tiempo que le falta al movimiento en curso [ms].
	uint8_t vel[2];		///< 0x060: velocidad de hombro y codo [%].
} can_datos_t;

extern can_datos_t can_yo;
extern can_datos_t can_otro;
extern uint8_t can_ok;

void can_iniciar(void);
int can_actualizar(void);
int can_enlace(void);
uint8_t can_sync_bus(void);
void cmd_can(int argc, const char *const *argv);

#endif

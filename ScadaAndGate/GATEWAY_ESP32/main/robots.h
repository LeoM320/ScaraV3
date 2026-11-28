/**
 * @file robots.h
 * @brief Maestro Modbus RTU por RS-485: lee el mapa de registros de los dos robots y escribe
 *        los comandos. Los datos quedan en memoria compartida (con mutex) para la HMI y el SCADA.
 */

#ifndef ROBOTS_H
#define ROBOTS_H

#include <stdint.h>
#include <stdbool.h>

#define ROBOTS			2		///< Robots en el bus: direcciones Modbus 1 y 2.
#define ROBOT_REGS		64		///< Registros que se leen de cada uno: 40001..40064.
#define ROBOT_REGS_MIN	24		///< Lo que tiene un robot que solo cumple el acuerdo: 40001..40024.

/** Ultima lectura de un robot. */
typedef struct {
	bool online;				///< true si responde (pasa a false tras varios fallos seguidos).
	uint8_t n;					///< Registros que tiene: ROBOT_REGS, o ROBOT_REGS_MIN si solo cumple el acuerdo.
	uint16_t reg[ROBOT_REGS];	///< Registros crudos (40001 = reg[0]); lo que el robot no tiene queda en 0.
} robot_t;

/**
 * @brief Configura la UART en modo RS-485 (8E1, DE por RTS) y lanza la tarea del bus.
 */
void robots_iniciar(void);

/**
 * @brief Copia la ultima lectura de un robot.
 * @param robot 1 o 2.
 * @param destino donde se copia.
 * @return false si robot no es 1 ni 2.
 */
bool robots_leer(int robot, robot_t *destino);

/**
 * @brief Escribe un registro de un robot (funcion 06). Bloquea hasta que la tarea del bus lo
 *        manda entre dos consultas y llega la respuesta (como mucho ~1 s).
 * @param robot 1 o 2.
 * @param reg numero de registro (40001..40064).
 * @param valor valor.
 * @return true si el robot confirmo (eco correcto); false si no respondio, respondio una
 *         excepcion o los datos son invalidos.
 */
bool robots_escribir(int robot, int reg, uint16_t valor);

#endif /* ROBOTS_H */

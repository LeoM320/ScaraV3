/**
 * @file    registros.h
 * @brief   Mapa de registros del robot (holding registers 40001..40024), el que lee y escribe
 *          el maestro Modbus (ESP32).
 *
 * Es el de la version definitiva del acuerdo (versionDefinitivaModbus.pdf, "Mapa de Registros
 * Modbus RTU (40001-40024)"); no hay registros propios. Numero de registro = offset + 40001.
 * "x10" = decimas. Los valores con signo van en int16.
 *
 * Lo que el PDF no fija y se decidio aca:
 * - Las posiciones (real_x, real_y y CMD_X, CMD_Y) van en los EJES DE CADA ROBOT (origen en el
 *   eje del hombro), en mm x10 como real_x. El robot no sabe donde esta su base: la HMI/SCADA
 *   la tiene (boton "Vista") y pasa del sistema comun (0,0 en el intercambio) a los ejes de
 *   cada robot y al reves.
 * - Punto A = donde el robot toma la pieza y punto B = donde la deja: maestro A en la
 *   alimentacion y B en el intercambio; esclavo A en el intercambio y B donde deja. El punto
 *   de intercambio de cada robot (B del maestro, A del esclavo) es el centro de su interlock.
 * - El ciclo lo controla el maestro: la HMI/SCADA escribe inicio_ciclo solo en el maestro y
 *   este manda "inicio de ciclo" / "espera" al esclavo por el id CAN 0x010.
 * - inicio_ciclo = 1 hace antes, si hace falta, el homing del brazo y siempre el del extremo.
 *   La accion 1 (mover) hace lo mismo antes de moverse.
 * - Se leen tambien los registros de escritura: inicio_ciclo dice si el ciclo esta en marcha;
 *   CMD_X y CMD_Y, lo ultimo escrito; CMD_ACCION, 0. Los libres leen 0.
 *
 * | Reg   | Offset         | Acceso | Contenido                                                   |
 * |-------|----------------|--------|-------------------------------------------------------------|
 * | 40001 | REG_ROL        | L/E    | robot_role: 1 maestro CAN, 2 esclavo CAN. Se guarda          |
 * | 40002 | REG_ERROR      | L      | error_state: 0 OK, 1 parada de emergencia, 2 error en pick and place |
 * | 40003 | REG_PIEZA      | L      | is_holding_part: 0 vacio, 1 pieza sujetada                   |
 * | 40004 | REG_ZONA       | L      | in_intermediate_zone: 0 fuera, 1 en la zona I (interlock)    |
 * | 40005 | REG_SYNC_CAN   | L      | robot_sync_can: el byte de pieza que este robot manda en el id CAN 0x020 |
 * | 40006 | REG_INICIO     | E      | inicio_ciclo: 1 iniciar, 0 detener (y rearmar). Solo el maestro: se lo pasa al esclavo por CAN 0x010 |
 * | 40007 | REG_CMD_X      | E      | CMD_X [mm x10], ejes del robot                               |
 * | 40008 | REG_CMD_Y      | E      | CMD_Y [mm x10], ejes del robot                               |
 * | 40009 | REG_ACCION     | E      | CMD_ACCION: 1 mover a (X, Y), 2 grabar como A, 3 grabar como B |
 * | 40010 | REG_LARGO      | L      | pieza_largo_mm (todavia no se mide: 0)                       |
 * | 40011 | REG_VEL_HOMBRO | L      | speed_shoulder_pct [0..100 %]                                |
 * | 40012 | REG_VEL_CODO   | L      | speed_elbow_pct [0..100 %]                                   |
 * | 40013 | REG_RADIO_ZONA | L/E    | nuestro (libre en el acuerdo): radio de la zona de interlock [mm], 50..2550. No con el ciclo en marcha |
 * | 40014 | REG_RADIO_BUSCA| L/E    | nuestro (libre en el acuerdo): radio de la busqueda de la caja alrededor de A [mm], 20..150 (0 = pasa a puntual) |
 * | 40015 | REG_MODO_BUSCA | L/E    | nuestro (libre en el acuerdo): busqueda de la caja: 0 puntual (toma en A), 1 rastreo (recorre el radio) |
 * | 40016 | REG_LIBRE4..7  | --     | libres (leen 0)                                              |
 * | 40020 | REG_X          | L      | real_x [mm x10], ejes del robot                              |
 * | 40021 | REG_Y          | L      | real_y [mm x10], ejes del robot                              |
 * | 40022 | REG_HOMBRO     | L      | real_shoulder_deg [grados x10]                               |
 * | 40023 | REG_CODO       | L      | real_elbow_deg [grados x10]                                  |
 * | 40024 | REG_ERROR_XY   | L      | cartesian_error_mm: distancia objetivo - punta [mm x10]      |
 */
#ifndef REGISTROS_H
#define REGISTROS_H

#include <stdint.h>

#define REGS_N	24		///< Cantidad de registros (40001..40024).

/** Offset de cada registro (registro = offset + 40001). */
enum {
	REG_ROL = 0, REG_ERROR, REG_PIEZA, REG_ZONA, REG_SYNC_CAN, REG_INICIO, REG_CMD_X, REG_CMD_Y,
	REG_ACCION, REG_LARGO, REG_VEL_HOMBRO, REG_VEL_CODO, REG_RADIO_ZONA, REG_RADIO_BUSCA, REG_MODO_BUSCA,
	REG_LIBRE4, REG_LIBRE5, REG_LIBRE6, REG_LIBRE7, REG_X, REG_Y, REG_HOMBRO, REG_CODO, REG_ERROR_XY,
};

extern uint16_t regs[REGS_N];

void regs_actualizar(void);
uint8_t regs_escribir(uint16_t i, uint16_t v);

#endif

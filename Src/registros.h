/**
 * @file    registros.h
 * @brief   Mapa de registros del robot (holding registers 40001..40064), el que lee y escribe
 *          el maestro Modbus (ESP32).
 *
 * Numero de registro = offset + 40001. "x10" = decimas. Los valores con signo van en int16.
 *
 * 40001..40024 siguen el acuerdo con el otro grupo (acuerdo_modbus_puntos, sobre
 * "ModbusCorregido"); lo que el acuerdo no fija se tomo de registro_Modsbus. Las posiciones X, Y
 * de Modbus (y del CAN) van en el SISTEMA COMUN: origen en el centro de la zona I, mismos ejes
 * para los dos robots; cada robot pasa a sus ejes con cfg.base ("config base").
 * Del bloque del acuerdo solo se escriben 40001 (rol) y 40007/40008 (puntos). Todo lo nuestro
 * (comandos, emergencia, velocidad, inicio de ciclo) esta en 40025..40040, fuera del acuerdo.
 *
 * | Reg   | Offset         | Acceso | Contenido                                                   |
 * |-------|----------------|--------|-------------------------------------------------------------|
 * | 40001 | REG_ROL        | L/E    | rol CAN: 1 maestro, 2 esclavo (0 solo, sin CAN). Se guarda   |
 * | 40002 | REG_ERROR      | L      | 0 OK, 1 emergencia, 2 falla en el ciclo                      |
 * | 40003 | REG_PIEZA      | L      | 1 si tiene una pieza en la garra                             |
 * | 40004 | REG_ZONA       | L      | 1 si ocupa la zona intermedia (interlock tomado)             |
 * | 40005 | REG_SYNC_CAN   | L      | el byte de pieza que este robot manda en el id CAN 0x020     |
 * | 40006 | REG_PIEZAS     | L      | piezas pasadas en el ciclo (desde el arranque)               |
 * | 40007 | REG_PUNTO_A    | L/E    | punto A: byte alto X, bajo Y [cm, int8], sistema comun. Maestro: donde toma; esclavo: donde deja |
 * | 40008 | REG_PUNTO_B    | L/E    | punto B (zona I): maestro deja, esclavo toma. Escribir: 03 fuera de alcance, 04 si se mueve; queda en RAM |
 * | 40009 | REG_EN_CICLO   | L      | 1 = ciclo coordinado en marcha                               |
 * | 40010 | REG_LARGO      | L      | largo de la ultima pieza [mm] (todavia 0)                    |
 * | 40011 | REG_VEL_HOMBRO | L      | velocidad del hombro [% de la maxima]                        |
 * | 40012 | REG_VEL_CODO   | L      | velocidad del codo [%]                                       |
 * | 40013 | REG_CAT1..3    | L      | piezas por categoria 1, 2, 3 (no clasificamos: 0)            |
 * | 40016 | REG_CAT        | L      | categoria de la ultima pieza (0 ninguna)                     |
 * | 40017 | REG_VUELTA     | L      | duracion de la ultima vuelta [decimas de s]                  |
 * | 40020 | REG_X          | L      | x de la punta [mm x10], sistema comun                        |
 * | 40021 | REG_Y          | L      | y de la punta [mm x10], sistema comun                        |
 * | 40022 | REG_HOMBRO     | L      | angulo del hombro [grados x10]                               |
 * | 40023 | REG_CODO       | L      | angulo del codo [grados x10]                                 |
 * | 40024 | REG_ERROR_XY   | L      | distancia objetivo - punta [mm x10]                          |
 * | 40025 | REG_BASE_X..   | L      | base de este robot en el sistema comun: x, y [mm x10], giro [grados x10] |
 * | 40029 | REG_CAN        | L      | bits: 0 enlace, 1 mi interlock, 2 interlock del otro; byte alto: estado del otro |
 * | 40030 | REG_SYNC       | L      | byte bajo: mi sync de pieza; byte alto: el del otro          |
 * | 40031 | REG_CMD_X      | L/E    | x del comando [mm x10], sistema comun                        |
 * | 40032 | REG_CMD_Y      | L/E    | y del comando [mm x10], sistema comun                        |
 * | 40033 | REG_ACCION     | L/E    | 1 ir a (X, Y); 2 guardar (X, Y) como A; 3 como B; 4 homing brazo; 5 homing extremo |
 * | 40034 | REG_CICLO      | L/E    | inicio_ciclo: 1 arranca el ciclo automatico, 0 lo detiene     |
 * | 40035 | REG_EMERG      | L/E    | emergencia remota: 1 para todo, 0 la libera                  |
 * | 40036 | REG_VEL        | L/E    | velocidad de los recorridos [1..100 %]                       |
 * | 40037 | REG_ESTADO     | L      | estado general (EST_*, ciclo.h)                              |
 * | 40038 | REG_PASO       | L      | paso del ciclo automatico (P_*, ciclo.h)                     |
 * | 40039 | REG_Z          | L      | altura de la barra [mm x10, + abajo desde el final axial]    |
 * | 40040 | REG_GIRO       | L      | giro del gripper [grados x10, + horario]                     |
 * | 40041 | REG_SENS + 0   | L      | finales: bits 0 hombro, 1 codo, 2 boton, 3 axial, 4 giro, 5 PCF ok, 6 emergencia remota |
 * | 40042 | +1, +2         | L      | tof1, tof2 [mm]; 65535 no responde, 65534 sin medida, >= 8190 fuera de rango |
 * | 40044 | +3, +4         | L      | AS5600 crudo hombro, codo (0..4095; 65535 no responde)        |
 * | 40046 | +5             | L      | imanes: byte bajo hombro, alto codo (0 no responde, 1 NO, 2 DEBIL, 3 OK, 4 FUERTE) |
 * | 40047 | +6, +7         | L      | angulo del lazo hombro, codo [grados x10]                     |
 * | 40049 | +8, +9         | L      | objetivo del lazo hombro, codo [grados x10]                   |
 * | 40051 | +10..+12       | L      | servos hombro, codo, gripper [grados x10, ultimo pedido]      |
 * | 40054 | +13            | L      | bits: 0..2 servos, 3..4 lazos, 5..6 homing, 7 ir, 8 mot homing, 9 motores, 10 tope Z |
 * | 40055 | +14, +15       | L      | motor A, B [flancos]                                          |
 * | 40057 | +16            | L      | ultimo motivo de parada del extremo                           |
 * | 40058 | +17            | L      | homing: nibble 0 hombro, nibble 1 codo, byte alto mot homing  |
 * | 40059 | +18            | L      | segundos desde el arranque                                    |
 * | 40060 | +19, +20       | L      | Modbus: tramas atendidas, tramas con CRC mal                  |
 */
#ifndef REGISTROS_H
#define REGISTROS_H

#include <stdint.h>

#define REGS_N	64		///< Cantidad de registros (40001..40064).

/** Offset de cada registro (registro = offset + 40001). */
enum {
	/* Acuerdo (40001..40024). */
	REG_ROL = 0, REG_ERROR, REG_PIEZA, REG_ZONA, REG_SYNC_CAN, REG_PIEZAS, REG_PUNTO_A, REG_PUNTO_B,
	REG_EN_CICLO, REG_LARGO, REG_VEL_HOMBRO, REG_VEL_CODO, REG_CAT1, REG_CAT2, REG_CAT3, REG_CAT,
	REG_VUELTA, REG_LIBRE1, REG_LIBRE2, REG_X, REG_Y, REG_HOMBRO, REG_CODO, REG_ERROR_XY,
	/* Nuestros (40025..40040). */
	REG_BASE_X, REG_BASE_Y, REG_BASE_GIRO, REG_LIBRE3, REG_CAN, REG_SYNC,
	REG_CMD_X, REG_CMD_Y, REG_ACCION, REG_CICLO, REG_EMERG, REG_VEL, REG_ESTADO, REG_PASO, REG_Z, REG_GIRO,
	REG_SENS = 40,
};

extern uint16_t regs[REGS_N];

void regs_actualizar(void);
uint8_t regs_escribir(uint16_t i, uint16_t v);

#endif

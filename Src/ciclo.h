/**
 * @file    ciclo.h
 * @brief   Maquina de estados general del robot y ciclo automatico de toma y dejado de piezas,
 *          coordinado con el otro robot por CAN.
 */
#ifndef CICLO_H
#define CICLO_H

#include <stdint.h>

/** Estado general (registro 40015 y CAN 0x010). */
enum {
	EST_MANUAL = 1,		///< Comandos de consola, Modbus y HMI; el ciclo esta detenido.
	EST_CICLO,			///< Ciclo automatico (o una prueba de toma/dejado) en marcha.
	EST_FALLA,			///< El ciclo se corto por un error; se rearma con inicio_ciclo = 0.
	EST_EMERGENCIA,		///< Boton o emergencia remota; vuelve a MANUAL al liberarse.
};

/** Paso del ciclo automatico (registro 40016). */
enum {
	P_NADA = 0,			///< Sin ciclo.
	P_SUBIR,			///< Extremo a la altura de viaje.
	P_ESPERA,			///< Esperando al otro robot (zona intermedia libre / pieza disponible).
	P_CONFIRMA,			///< Interlock tomado: espera un intercambio CAN para confirmar.
	P_IR,				///< Brazo yendo al punto A o B.
	P_T_CERRAR,			///< Toma: cierra la garra para el barrido.
	P_T_BAJAR,			///< Toma: baja a la altura del barrido.
	P_T_GIRO_INI,		///< Toma: gira al principio del barrido.
	P_T_BARRIDO,		///< Toma: gira una vuelta midiendo con tof1.
	P_T_ABRIR,			///< Toma: abre la garra.
	P_T_ORIENTAR,		///< Toma: gira a la orientacion de la pieza.
	P_T_BAJAR_PIEZA,	///< Toma: baja hasta la pieza.
	P_T_TOMAR,			///< Toma: cierra la garra sobre la pieza.
	P_D_BAJAR,			///< Dejado: baja a la altura de toma.
	P_D_SOLTAR,			///< Dejado: abre la garra.
};

extern uint8_t ciclo_pieza;
extern uint16_t ciclo_piezas;
extern uint16_t ciclo_vuelta_ds;

uint8_t ciclo_estado(void);
uint8_t ciclo_paso(void);
uint8_t ciclo_listo(void);
const char *ciclo_arrancar(void);
void ciclo_detener(void);
uint8_t ciclo_accion(uint16_t accion, int16_t x, int16_t y);
int ciclo_actualizar(void);
void cmd_ciclo(int argc, const char *const *argv);

#endif

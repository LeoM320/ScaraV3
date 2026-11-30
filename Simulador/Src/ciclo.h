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
	P_HOMING,			///< Homing del brazo del arranque (si no estaba hecho).
	P_SUBIR,			///< mot homing del arranque (retirada vertical y referencia de altura).
	P_ESPERA,			///< Esperando al otro robot (interlock de la zona o pieza disponible).
	P_CONFIRMA,			///< Interlock tomado: espera un intercambio CAN para confirmar.
	P_IR,				///< Brazo yendo al punto A o B.
	P_T_RUTINA,			///< Toma: rutina de "tomar avanzado" (barrido, orienta, baja, cierra, homing).
	P_D_RUTINA,			///< Dejado: baja, abre, mot homing y cierra la garra.
	P_CAJA,				///< Toma: no habia caja; espera CAJA_REINTENTO_MS y vuelve a buscar.
	P_ACERCA,			///< Zona ocupada: va al borde de la zona y despues espera ahi (P_ESPERA).
	P_ESTACIONADO,		///< Esclavo: en B despues del homing, esperando "pieza disponible" del maestro.
};

extern uint8_t ciclo_pieza;
extern uint16_t ciclo_piezas;
extern uint16_t ciclo_vuelta_ds;

uint8_t ciclo_estado(void);
uint8_t ciclo_paso(void);
uint8_t ciclo_listo(void);
uint16_t ciclo_radio_mm(void);
int ciclo_poner_radio(uint16_t mm);
const char *ciclo_arrancar(void);
uint32_t ciclo_demora_zona_ms(void);
void ciclo_detener(void);
uint8_t ciclo_accion(uint16_t accion, int16_t x, int16_t y);
int ciclo_actualizar(void);
void cmd_ciclo(int argc, const char *const *argv);

#endif

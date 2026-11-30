/**
 * @file    seguridad.h
 * @brief   Seguridad: finales de carrera de hombro y codo, PCF8574 (boton de emergencia y
 *          finales del extremo), paradas de emergencia y watchdog independiente (IWDG).
 */
#ifndef SEGURIDAD_H
#define SEGURIDAD_H

#include <stdint.h>

/** Motivo de una parada de emergencia (valor de parada). */
enum {
	PARADA_NO = 0,			///< Sin parada pendiente.
	PARADA_FIN_HOMBRO,		///< Se toco el final del hombro fuera del homing.
	PARADA_FIN_CODO,		///< Se toco el final del codo fuera del homing.
	PARADA_BOTON,			///< Boton de emergencia (P7 del PCF8574).
	PARADA_REMOTA,			///< Emergencia pedida por Modbus (registro 40013).
};

extern volatile uint8_t parada;
extern uint8_t emerg_boton;
extern volatile uint8_t emerg_remota;
extern volatile uint8_t pcf_ok;
extern volatile uint8_t pcf_int;
extern uint8_t fin_pulsado[2];
extern uint8_t fin_alto[2];
extern volatile uint8_t ext_fin_crudo[2];

void seguridad_emergencia(uint8_t motivo);
int seguridad_en_emergencia(void);
int seguridad_liberar(void);
int finales_revisar(void);
int parada_revisar(void);
void leds_actualizar(void);
void cmd_leds(int argc, const char *const *argv);
int watchdog_iniciar(void);
void watchdog_refrescar(void);

void cmd_fin(void);

#endif

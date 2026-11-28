/**
 * @file    extremo.h
 * @brief   Extremo: dos motores DC N20 (L298N) que suben, bajan y giran la barra del gripper,
 *          sus sensores de barrera KY, los finales axial y de giro y el "mot homing".
 */
#ifndef EXTREMO_H
#define EXTREMO_H

#include <stdint.h>

#define MOT_PWM_MAX 1000		///< CCR de TIM2 para el 100 % (ARR + 1, periodo de ~1 ms).
#define MOT_GRADOS_FLANCO 6		///< Grados del gripper por flanco de giro ((A - B) / 2).
#define MOT_DECIMAS_MM_VUELTA 70	///< Avance de la barra por vuelta del disco (60 flancos) [decimas de mm].

/** Resultado del ultimo movimiento pedido con ext_ir_altura() o ext_ir_giro(). */
enum {
	EXT_EN_CURSO = 0,	///< Todavia se mueve (o no se pidio nada).
	EXT_LISTO,			///< Llego.
	EXT_ERROR,			///< Parada o error: no llego.
};

extern volatile uint8_t ext_fin[2];
extern volatile int32_t mot_pos[2];
extern int32_t mot_tope;
extern uint8_t mot_tope_ok;
extern uint8_t mot_homing;
extern volatile uint8_t ext_parada;
extern volatile uint8_t ext_resultado;

void extremo_iniciar(void);
void mot_cortar(int frenar);
void ext_vigilar(void);
int mot_actualizar(void);
int ext_moviendo(void);
int32_t ext_bajada_mm10(void);
int32_t ext_giro_grados(void);
int ext_ir_altura(int32_t bajada_mm10);
int ext_ir_giro(int32_t grados);

void cmd_mot(int argc, const char *const *argv);

#endif

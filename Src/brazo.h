/**
 * @file    brazo.h
 * @brief   Brazo: servos (hombro, codo, gripper), encoders AS5600, lazo angular de hombro y
 *          codo, recorridos ("mover", "ir", "ir libre") y homing de los dos ejes.
 */
#ifndef BRAZO_H
#define BRAZO_H

#include <stdint.h>

#include "stm32f4xx.h"

/* ============================================================================ TIPOS */

/** @brief Un servo: a que canal de timer esta conectado y como se convierte angulo a pulso. */
typedef struct {
	const char *nombre;			///< Nombre que se usa en los comandos.
	TIM_TypeDef *tim;			///< Timer que genera su PWM.
	volatile uint32_t *ccr;		///< Registro de comparacion del canal: ancho del pulso en us.
	uint32_t habilitar;			///< Bit de CCER que conecta el canal al pin.
	uint16_t us_min;			///< Pulso [us] para 0 grados.
	uint16_t us_max;			///< Pulso [us] para 180 grados.
	uint16_t decimas;			///< Ultimo angulo pedido [decimas de grado, 0..1800].
	uint8_t activo;				///< 1 si el PWM esta saliendo por el pin.
	uint8_t invertido;			///< 1 si el angulo se cuenta al reves del pulso (0 grados = us_max).
} servo_t;

/**
 * @brief Lazo de control angular de una articulacion (hombro o codo).
 *
 * El servo ya tiene su propio control de posicion; este lazo lo maneja desde afuera con
 * la medicion del AS5600, cada 20 ms. El comando del servo se arma asi:
 *
 *   servo = modelo(ref + integ + prop + dither) + comp
 *
 * - modelo: tabla medida servo <-> articulacion (lazo_tabla en brazo.c).
 * - ref: va hacia objetivo con perfil trapezoidal (acel y vel) y suavizado en S.
 * - comp: compensacion del juego de los engranajes segun el sentido de marcha.
 * - integ: correccion lenta del error que queda, con zona muerta y tope.
 * - prop: p/10 x error, limitado a +-3 grados.
 * - dither: vibracion chica opcional contra el rozamiento estatico.
 * Los angulos van en centesimas de grado para que la rampa lenta no se pierda por redondeo.
 * Ver el detalle de cada parte en lazo_actualizar() (brazo.c).
 */
typedef struct {
	uint8_t activo;		///< 1 si el lazo esta controlando el servo.
	int16_t b;			///< Recta aproximada: servo con la articulacion en 0 grados [centesimas].
	uint16_t g;			///< Recta aproximada: grados de servo por grado de articulacion [x 10000].
	uint16_t max;		///< Angulo maximo que se le puede pedir a la articulacion [centesimas].
	uint8_t vel;		///< Velocidad maxima de la rampa [grados/s].
	uint8_t acel;		///< Aceleracion y frenado de la rampa [grados/s2].
	float v;			///< Velocidad actual de la rampa [centesimas de grado por ciclo de 20 ms].
	float ref_f;		///< Salida de la rampa trapezoidal, con decimales [centesimas].
	float f1, f2;		///< Las dos etapas del suavizado de ref_f; ref = f2 redondeado.
	float escala;		///< Multiplica vel y acel (0..1): "mover" lo baja en el eje que recorre menos.
	uint8_t k;			///< Ganancia de la correccion lenta al llegar [% del error por ciclo].
	uint8_t km;			///< Ganancia de la correccion lenta en marcha [% del error por ciclo].
	uint8_t p;			///< Ganancia proporcional [decimas: 10 = 1 grado de servo por grado de error].
	int16_t juego;		///< Juego a compensar en cada sentido [centesimas de grado de servo].
	int16_t dither;		///< Amplitud del dither [centesimas de grado]; 0 = sin dither.
	int8_t sentido;		///< Ultimo sentido de la rampa: +1 sube, -1 baja, 0 todavia no se movio.
	int32_t objetivo;	///< Angulo pedido a la articulacion [centesimas de grado].
	int32_t ref;		///< Referencia en rampa, va hacia objetivo [centesimas de grado].
	int32_t comp;		///< Compensacion de juego aplicada ahora [centesimas de grado de servo].
	int32_t integ;		///< Correccion lenta acumulada [centesimas de grado].
	int32_t servo;		///< Comando del servo [centesimas de grado del servo, 0..18000].
	int32_t anterior;	///< Ultima medicion [centesimas], para el estado del lazo.
	uint8_t saltos;		///< Lecturas seguidas descartadas por saltar demasiado.
	uint8_t asentar;	///< Ciclos de 20 ms que la correccion lenta sigue sumando despues de llegar.
	uint8_t aprox_espera;	///< Modo simple: ciclos que faltan para volver a medir y corregir.
	uint8_t aprox_pasos;	///< Modo simple: correcciones hechas desde que llego.
	uint8_t aprox_listo;	///< Modo simple: 1 = ya quedo en el objetivo (o se agotaron los pasos).
} lazo_t;

/** @brief Recorrido en linea recta en curso ("ir"). */
typedef struct {
	uint8_t activo;		///< 1 mientras se recorre.
	int8_t lado;		///< Lado del codo (signo de t2), fijo en todo el recorrido.
	float x0, y0;		///< Punto de partida [mm].
	float dx, dy;		///< Direccion (vector unitario).
	float largo;		///< Largo de la recta [mm].
	float s;			///< Distancia recorrida [mm].
	float v;			///< Velocidad actual [mm por ciclo de 20 ms].
	float vmax;			///< Velocidad maxima [mm por ciclo].
	float a;			///< Aceleracion [mm por ciclo^2].
} tray_t;

/* ============================================================================ DATOS */

#define SERVOS_CCER (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)	///< Los tres servos (TIM3 CH1..CH3).
#define SERVO_GRIPPER 2		///< Indice del gripper en servos[].
#define HOMING_TOLERANCIA 100	///< Distancia maxima [decimas de grado] entre el cero nuevo y el guardado.

extern servo_t servos[3];
extern lazo_t lazos[2];
extern tray_t tray;
extern I2C_TypeDef *const pote_bus[2];
extern const char *const pote_nombre[2];
extern uint16_t pote_cero[2];
extern uint8_t pote_con_cero[2];
extern volatile uint8_t homing[2];
extern uint8_t homing_rapido[2];
extern uint8_t homing_cero[2];
extern uint8_t brazo_vel_pct;

/* ============================================================================== API */

int as5600_leer(I2C_TypeDef *bus, uint16_t *raw, const char **iman);
int32_t pote_decimas(int i, uint16_t raw);
void servo_aplicar(servo_t *s);
void servo_apagar(int i);
const char *lazo_iniciar(int i, int32_t objetivo);
int lazo_actualizar(void);
int homing_actualizar(void);
int homing_en_curso(void);
void homing_cortar(void);
float rampa_tiempo(float d, float v, float a);
void brazo_detener(void);
const char *brazo_ir_libre(float x, float y);
const char *brazo_ir_recta(float x, float y, float vel, float acel);
int brazo_quieto(void);
int brazo_medir(int32_t q[2]);

/* ===================================================================== COMANDOS */

void cmd_servo(int argc, const char *const *argv);
void cmd_pote(int argc, const char *const *argv);
void cmd_lazo(int argc, const char *const *argv);
void cmd_mover(int argc, const char *const *argv);
void cmd_homing(int argc, const char *const *argv);
void cmd_pos(void);
void cmd_ir(int argc, const char *const *argv);

#endif

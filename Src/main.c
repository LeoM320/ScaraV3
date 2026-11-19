/**
 * @file    main.c
 * @brief   Firmware del robot SCARA (v3) para STM32F411 Black Pill. CMSIS, sin HAL.
 *
 * Reloj al maximo del micro: 100 MHz desde el cristal de 25 MHz con el PLL.
 *
 * Consola de texto (microrl) por USART1 (PA9 TX, PA10 RX), 115200 8N1, conectada al
 * ESP32-S3. Cada linea que termina en Enter ('\r') se ejecuta como comando:
 *
 * | Comando                        | Que hace                                         |
 * |--------------------------------|--------------------------------------------------|
 * | help                           | lista de comandos                                |
 * | led [on/off]                   | prende o apaga PC13; sin dato, informa el estado |
 * | servo                          | estado y configuracion de los tres servos        |
 * | servo <nombre> <0..180>        | lleva el servo a ese angulo en rampa (sin saltar)|
 * | servo vel / acel               | velocidad y aceleracion de esa rampa             |
 * | servo <nombre> off             | apaga el PWM de ese servo (queda suelto)         |
 * | servo <nombre> pulso <min> <max> | pulso en us para 0 y 180 grados                |
 * | servo <nombre> invertir        | da vuelta el sentido del servo (apagado)         |
 * | servo hz <50..330>             | frecuencia del PWM de los servos (de fabrica 50) |
 * | pote                           | angulo de los encoders AS5600 y estado del iman  |
 * | pote live                      | angulos cada 100 ms hasta que llega una tecla    |
 * | pote cero <hombro/codo>        | la posicion actual del encoder pasa a ser 0      |
 * | i2c                            | nivel de SCL/SDA, BUSY y direcciones que responden |
 * | fin                            | estado de los finales de carrera                 |
 * | lazo                           | estado del control angular de hombro y codo      |
 * | lazo <nombre> <0..180>         | lleva el eje a ese angulo en rampa (0 a 180)     |
 * | lazo <nombre> off              | apaga el lazo (el servo queda quieto)            |
 * | lazo <nombre> vel <1..60>      | velocidad maxima del eje en grados/s             |
 * | lazo <nombre> k|juego|dither <v> | ajustes del lazo (ver cmd_lazo)               |
 * | lazo log on/off                | cada 20 ms: L,eje,ms,objetivo,ref,medido,servo,comp,integ |
 * | mover <hombro> <codo>          | mueve los dos ejes a la vez, llegando juntos     |
 * | homing [hombro/codo/off]       | busca el final, pone el cero y deja el eje en 5  |
 * | pos                            | posicion de la punta en mm (cinematica directa)  |
 * | ir <x> <y> / vel / acel / off  | punta en linea recta a (x, y) mm                 |
 * | ir libre <x> <y>               | a (x, y) mm girando los dos ejes juntos (arco)   |
 * | mot [igual/opuesto [+/-] / off] | motores del extremo al 100 % durante 2 s        |
 * | mot paso <sentido> [n]         | sube/baja/horario/antihorario n ranuras de motor |
 * | mot vel / ajuste / log / live  | ajustes, log y sensores del extremo              |
 * | mot giro <-90..90> / mot cero  | gripper a ese angulo en grados / motores en 0    |
 * | mot sube|baja <mm>             | desplaza la barra sin girarla                    |
 * | mot homing                     | sube hasta el final axial (referencia de altura) |
 * | tof [live]                     | distancia de los dos TOF200C (VL53L0X) en mm     |
 *
 * Extremo: dos motores DC N20 por un L298N (doble puente H). La barra tiene rosca de los dos
 * sentidos: los motores en el mismo sentido la desplazan y en sentidos opuestos la giran.
 * - Motor A: ENA en PA0 (TIM2_CH1, PWM ~1 kHz), IN1 en PB1, IN2 en PB7.
 * - Motor B: ENB en PA1 (TIM2_CH2, PWM ~1 kHz), IN3 en PA4, IN4 en PA5.
 * - Sensores de barrera KY (uno por motor): A en PB4 (ENC_A), B en PB5 (ENC_B), muestreados cada 1 ms; cuentan
 *   los dos flancos (discos de 30 ranuras: 60 flancos por vuelta). No dan el sentido: se
 *   toma del ultimo que se le mando al motor.
 * - Sentidos: A y B en + bajan la barra; A en + y B en - la giran en sentido horario.
 *   Desplazamiento = (A + B) / 2 y giro = (A - B) / 2: para que la barra no gire al
 *   desplazarse (ni al reves), "mot paso" hace avanzar a los dos motores juntos.
 * - Finales del extremo: axial (tope de arriba) en PB12 (FC_Z) y giro en PB0 (FC_ROT) (se toca girando
 *   antihorario, solo estando arriba). Normal cerrados a GND con pull-up, como los del brazo.
 *   Cortan cualquier movimiento que vaya hacia ellos.
 *
 * Angulos de hombro y codo: 0 en el final de carrera y positivos al alejarse de el.
 * Nombres de servo: hombro (PA6, TIM3_CH1), codo (PA7, TIM3_CH2), gripper (PB6, TIM4_CH1).
 * Al arrancar los tres PWM estan apagados hasta que se les da un angulo.
 *
 * Encoders AS5600 (I2C a 100 kHz, direccion 0x36): hombro en I2C1 (PB8 SCL, PB9 SDA),
 * codo en I2C2 (PB10 SCL, PB3 SDA).
 * Sensores de distancia TOF200C (VL53L0X, direccion 0x29, sin XSHUT): tof1 en I2C1 y tof2 en
 * I2C2, compartiendo el bus con el AS5600. Todo el I2C se usa solo desde el loop principal.
 *
 * Pinout: el de la PCB central (GUIA_PROTOBOARD.md, netlist del 10/11/2026).
 *
 * Finales de carrera: hombro en P4 y codo en P5 del PCF8574 (I2C1, 0x20); boton de
 * emergencia (normal abierto a GND) en P7. Normal cerrados a GND, con pull-up de 10 kΩ:
 * libre = 0, pulsado (o cable cortado) = 1. Se leen cada 5 ms desde el loop, con 20 ms de
 * antirrebote. Sin el PCF8574 todo lo demas anda: no hay finales ni homing. Durante el
 * homing, al pulsarse, la posicion actual del encoder pasa a ser 0 grados y se avisa por la
 * consola: "fin hombro: cero en raw=1234". Fuera del homing solo se avisa: un falso
 * contacto en el cable no puede correr el cero.
 *
 * Relacion absoluta: los servos estan fijos a los ejes y los encoders son absolutos, asi
 * que los ceros vienen guardados en el codigo (pote_cero) y el servo que corresponde a cada
 * angulo sale de un modelo medido (ver lazo_t). No hace falta homing al arrancar, y el
 * lazo enciende solo el servo en el angulo donde esta el brazo, sin saltos.
 *
 * Los errores se responden con una linea que empieza con "ERROR:".
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32f4xx.h"
#include "microrl.h"

#define RX_TAM	64	///< Tamano del buffer de recepcion. Potencia de 2 para dar la vuelta con & (RX_TAM - 1).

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
 *   servo = b + g x (ref + integ + prop + dither) + comp
 *
 * - b + g x angulo: relacion absoluta entre el servo y la articulacion, medida con un
 *   barrido sin correccion (k 0, p 0, juego 0, 10 grados/s, de 10 a 140-150 y vuelta) y
 *   ajustada por cuadrados minimos: servo = g x medido + b +- juego. Vale mientras el servo
 *   siga fijo al eje y con el mismo pulso (servo <nombre> pulso).
 * - ref: va hacia objetivo con perfil trapezoidal: acelera a acel grados/s2 hasta vel
 *   grados/s y frena a acel justo para llegar. Asi un brazo pesado arranca y frena de a
 *   poco, sin el golpe de pasar de 0 a vel en un ciclo. Es la parte principal: el servo
 *   sigue esta referencia directamente (prealimentacion).
 * - comp: compensacion del juego, en grados de servo. Al subir el servo va juego grados por
 *   encima del modelo y al bajar juego por debajo. Sin compensar, en cada cambio de sentido
 *   el servo recorre ese juego sin mover el brazo (parones). comp va a +juego al subir y a
 *   -juego al bajar, de a poco para no dar un golpe.
 * - integ: correccion lenta del error que queda (k % del error por ciclo), con zona muerta
 *   de 0,3 grados y limitada a +-8 grados (LAZO_INTEG_MAX) para que no se acumule sin fin
 *   durante un atasco y despues suelte el brazo de golpe. Hace falta tanto porque el
 *   servo cede bajo carga (el hombro levantando el brazo pide ~6 grados de mas). Solo
 *   acumula mientras la referencia se mueve; quieto en el objetivo queda congelada (si no,
 *   el eje pegado por rozamiento se soltaba de golpe y oscilaba).
 * - prop: p/10 x error, limitado a +-3 grados. Cuando el brazo se queda atras, el servo se
 *   adelanta mas y empuja con mas fuerza (el servo da fuerza segun cuanto lo separen de
 *   donde esta). De fabrica 0.
 * - dither: vibracion chica opcional (+-dither en ciclos alternados) que evita que el brazo
 *   se quede pegado por rozamiento estatico. De fabrica 0.
 * - Sin alarma: la vigila el operador con la fuente. Si el encoder no contesta en un
 *   ciclo, el servo se queda donde esta hasta la lectura siguiente.
 * Los angulos van en centesimas de grado para que la rampa lenta no se pierda por redondeo.
 */
typedef struct {
	uint8_t activo;		///< 1 si el lazo esta controlando el servo.
	int16_t b;			///< Modelo: servo con la articulacion en 0 grados, sin juego [centesimas].
	uint16_t g;			///< Modelo: grados de servo por grado de articulacion [x 10000].
	uint16_t max;		///< Angulo maximo que se le puede pedir a la articulacion [centesimas].
	uint8_t vel;		///< Velocidad maxima de la rampa [grados/s].
	uint8_t acel;		///< Aceleracion y frenado de la rampa [grados/s2].
	float v;			///< Velocidad actual de la rampa [centesimas de grado por ciclo de 20 ms].
	float ref_f;		///< Salida de la rampa trapezoidal, con decimales [centesimas].
	float f1, f2;		///< Las dos etapas del suavizado de ref_f (ver lazo_suave); ref = f2 redondeado.
	float escala;		///< Multiplica vel y acel (0..1). "mover" lo baja en el eje que recorre menos,
						///< para que los dos lleguen juntos; "lazo <nombre> <angulo>" lo vuelve a 1.
	uint8_t k;			///< Ganancia de la correccion lenta al llegar (LAZO_ASENTAR) [% del error por ciclo].
	uint8_t km;			///< Ganancia de la correccion lenta en marcha [% del error por ciclo].
	uint8_t p;			///< Ganancia proporcional [decimas: 10 = 1 grado de servo por grado de error].
	int16_t juego;		///< Juego a compensar en cada sentido [centesimas de grado de servo].
	int16_t dither;		///< Amplitud del dither [centesimas de grado]; 0 = sin dither.
	int8_t sentido;		///< Ultimo sentido de la rampa: +1 sube, -1 baja, 0 todavia no se movio.
	int32_t objetivo;	///< Angulo pedido a la articulacion [centesimas de grado].
	int32_t ref;		///< Referencia en rampa, va hacia objetivo [centesimas de grado].
	int32_t comp;		///< Compensacion de juego aplicada ahora [centesimas de grado de servo].
	int32_t integ;		///< Correccion lenta acumulada [centesimas de grado], +-LAZO_INTEG_MAX.
	int32_t servo;		///< Comando del servo [centesimas de grado del servo, 0..18000].
	int32_t anterior;	///< Ultima medicion [centesimas], para el estado del lazo.
	uint8_t saltos;		///< Lecturas seguidas descartadas por saltar demasiado (ver lazo_actualizar).
	uint8_t asentar;	///< Ciclos de 20 ms que la correccion lenta sigue sumando despues de llegar.
} lazo_t;

static volatile uint8_t rx_buf[RX_TAM];		///< Buffer circular: la interrupcion escribe, el loop lee.
static volatile uint8_t rx_escribir = 0;	///< Proxima posicion a escribir (la mueve solo la interrupcion).
static volatile uint8_t rx_leer = 0;		///< Proxima posicion a leer (la mueve solo el loop).

static volatile uint32_t ms = 0;	///< Milisegundos desde el arranque (lo incrementa el SysTick).

/* Articulaciones con encoder y final de carrera: [0] hombro, [1] codo. */
static I2C_TypeDef *const pote_bus[2] = {I2C1, I2C2};			///< I2C de cada encoder AS5600.
static const char *const pote_nombre[2] = {"hombro", "codo"};	///< Nombre en los comandos.
/**
 * @brief Lectura cruda (0..4095) que se toma como 0 grados: el final de carrera.
 *
 * Medidos con homing el 10/11/2026, despues de reacomodar los motores y girar el iman del
 * hombro: hombro 3865 a 3871, codo 2146 a 2150 (1 cuenta = 0,09 grados). El hombro queda
 * cerca de la vuelta del sensor:
 * al alejarse del final pasa por 4095 -> 0, y pote_decimas() lo resuelve. Si se desarma un
 * eje, hacer homing y copiar aca lo que avisa "fin <nombre>: cero en raw=...".
 */
/* 19/11/2026: ceros en los switches nuevos (PCF8574), con "pote cero" y el brazo apoyado
 * en cada final. Antes: 550 y 3940 (servos en 0, 16/11); 2777 y 2573 el 15/11. */
static uint16_t pote_cero[2] = {670, 4064};
static uint8_t pote_con_cero[2] = {1, 1};	///< 1 si el cero vale (0 solo mientras el homing lo busca).

/**
 * @brief Signo de la lectura de cada encoder, para que el angulo crezca positivo al
 *        alejarse del final de carrera.
 *
 * El hombro sale de su final girando antihorario y el sensor ya lo lee positivo (+1).
 * El codo sale de su final girando horario y el sensor lo lee negativo: se invierte (-1).
 */
static const int8_t pote_signo[2] = {1, -1};

/* Finales de hombro y codo y boton de emergencia: entradas del PCF8574 (I2C1, 0x20). */
#define PCF_DIR		0x20	///< Direccion I2C del PCF8574 (A0..A2 a GND).
#define PCF_PERIODO	5		///< Cada cuanto se lee el PCF8574 [ms].
#define PCF_FIN0	4		///< Bit del final del hombro (P4); el del codo es el siguiente (P5).
#define PCF_EMERG	7		///< Bit del boton de emergencia (P7, normal abierto a GND: 0 = apretado).
static uint8_t pcf_ok = 0;			///< 1 si el PCF8574 respondio en la ultima lectura.
static uint32_t pcf_revisado = 0;	///< Ultima lectura del PCF8574 [ms].
static uint8_t fin_pulsado[2] = {0, 0};	///< Estado ya filtrado del rebote: 1 = pulsado. Sin PCF8574, 0.
static uint32_t fin_desde[2] = {0, 0};	///< Desde cuando [ms] la lectura coincide con fin_pulsado.
static uint8_t fin_alto[2] = {0, 0};		///< Lecturas seguidas con el final en 1 estando libre:
											///< 2 o mas (5 a 10 ms) = el final se esta tocando.
static volatile uint8_t parada = 0;	///< Parada de emergencia sin avisar: 0 = no; 1 o 2 = la provoco
									///< el final del hombro o del codo; 3 = el boton de emergencia.

#define HOMING_SALIDA	500	///< Angulo donde queda el eje al terminar el homing [centesimas de grado].
#define HOMING_SALIDA_MAX 2000	///< Hasta donde sube buscando que el final se suelte [centesimas de grado].

#define PI_F	3.14159265f	///< Pi en float.
#define L1_MM	200.0f		///< Largo del eslabon del hombro: eje del hombro a eje del codo [mm].
#define L2_MM	200.0f		///< Largo del eslabon del codo: eje del codo a la punta [mm].
#define TRAY_EJE_MAX 3000	///< Velocidad maxima de cada eje durante "ir" [centesimas de grado/s].
#define TRAY_PUNTOS	100		///< Puntos en que se revisa la recta antes de arrancar.

/**
 * @brief Lectura cruda de cada encoder en la posicion de referencia de la cinematica.
 *
 * - Hombro: eslabon horizontal (t1 = 0). El final de carrera toca un poco mas abajo.
 * - Codo: eslabon del codo a 90 grados del eslabon del hombro (t2 = 90).
 * Medidas el 19/11/2026 con el brazo puesto a mano por el usuario, con los ceros en los
 * switches nuevos (reubicados): hombro a 2,1 grados del lazo y codo a 19,4 (antes, 16/11:
 * 665 y 3836; 10/11: 3926 y 1951).
 */
static const uint16_t cin_raw[2] = {694, 3843};
#define HOMING_TOLERANCIA 100	///< Distancia maxima [decimas de grado] entre el cero nuevo y el guardado.
/** Tope de la correccion lenta (integ) [centesimas de grado]. Era 300: con el hombro
 *  levantando el brazo a ~28 grados el servo cede y hacen falta ~6 grados por encima del
 *  modelo; con +-3 quedaba 1,2 grados corto. */
#define LAZO_INTEG_MAX 800
/** Ciclos de 20 ms que la correccion lenta sigue sumando despues de llegar (100 = 2 s). Con
 *  1 s el hombro seguia acomodandose despues y quedaba 1,5 a 2 grados corrido. */
#define LAZO_ASENTAR 100

/**
 * @brief Estado del homing de cada eje: 0 sin homing, 1 buscando el final (el servo baja a
 *        5 grados/s), 2 tocado (espera el cero), 3 saliendo con el lazo hasta 5 grados (o
 *        mas, hasta que se suelte el final), 4 abriendose (arranco con el final pulsado: el
 *        servo sube hasta soltarlo y HOMING_ABRE mas, y despues busca como en 1).
 *
 * Mientras no es 0, el SysTick no hace parada de emergencia con el final de ese eje.
 */
static volatile uint8_t homing[2] = {0, 0};
static uint16_t homing_cuenta[2] = {0, 0};	///< Ciclos de 20 ms en el estado actual (para los plazos).
#define HOMING_ABRE 30		///< Cuanto sigue subiendo el servo despues de soltar el final [decimas de grado].
#define HOMING_ABRE_MAX 300	///< Cuanto puede subir el servo sin que se suelte el final [decimas de grado].
#define HOMING_PASO_RAPIDO 4	///< Paso de la busqueda rapida [decimas de grado cada 20 ms]: 20 grados/s.
/** 1 = busqueda rapida: al tocar el final no pone el cero, se abre y lo busca a 5 grados/s. */
static uint8_t homing_rapido[2] = {0, 0};
static uint8_t homing_cero[2] = {0, 0};		///< 1 cuando el homing ya acepto el cero nuevo.
static uint8_t homing_hombro_despues = 0;	///< 1 = "homing" de los dos: el hombro arranca cuando el codo termina (bien o con error).
static uint32_t homing_ultimo = 0;		///< Instante [ms] del ultimo ciclo del homing.

static microrl_t rl;	///< Estado de la consola: linea que se esta escribiendo e historial.

/**
 * @brief Los tres servos. Pulsos de fabrica 500-2500 us: ajustarlos con "servo <nombre> pulso".
 *
 * Convencion: el angulo de hombro y codo crece al ALEJARSE de su final de carrera (igual
 * que el encoder), asi el servo y el encoder suben juntos. El final del hombro esta del
 * lado horario y el del codo del lado antihorario.
 * Probado en el brazo (de 90 a 100, los dos se alejan del final y el encoder sube ~10
 * grados): hombro directo (0), codo invertido (1). Se puede dar vuelta sin recompilar con
 * "servo <nombre> invertir".
 * Pulsos ampliados para que el servo llegue al final de carrera con margen (el homing lo
 * busca bajando el servo hasta 0):
 * - Hombro desde 350 us: con los motores reacomodados, con 400 us el final quedaba en servo
 *   0,1 bajando (sin margen). Con 350 queda en 4,2.
 * - Codo hasta 2650 us (invertido: 0 grados = us_max): con 2560 el final quedaba en servo
 *   -3,0, fuera de alcance. Con 2650 queda en 4,7. (19/11/2026: con 2700 el codo no bajaba
 *   mas que con 2650, frenado por un tope: se dejo 2650.)
 * La relacion de cada lazo (b, g) se midio con 400-2500 y 500-2560 us y se paso a estos
 * pulsos (el cambio es lineal: mismo pulso, otro angulo). Si se cambian, hay que pasarla de
 * nuevo o medirla.
 */
static servo_t servos[3] = {
	{"hombro",  TIM3, &TIM3->CCR1, TIM_CCER_CC1E, 350, 2500, 0, 0, 0},
	{"codo",    TIM3, &TIM3->CCR2, TIM_CCER_CC2E, 500, 2650, 0, 0, 1},
	{"gripper", TIM4, &TIM4->CCR1, TIM_CCER_CC1E, 500, 2500, 0, 0, 0},
};

/**
 * @brief Lazos del hombro [0] y del codo [1], apagados al arrancar. Velocidad de fabrica
 *        10 grados/s: con eslabones de 20 cm, la punta va a unos 7 cm/s por eje.
 *
 * El servo sale de la tabla lazo_tabla (ver lazo_modelo); b y g son la recta que mejor la
 * aproxima y se usan solo para pasar grados de servo a grados de articulacion al arrancar.
 * Medido el 16/11/2026 a la tarde, dos barridos por eje (a la manana el codo daba b = -0,39:
 * se corrio despues de una oscilacion fuerte):
 * - hombro: servo = 0,902 x angulo + 0,03; juego (bajando - subiendo) de 2 a 6 grados de
 *   articulacion, promedio 4: juego = 1,8 grados de servo para cada lado.
 * - codo:   servo = 0,895 x angulo + 7,3; juego de 1 a 3,5, promedio 2,5: juego = 1,1.
 *   En servo 0 (pulso 2650 us, invertido) el codo no repite la posicion: no mandarlo debajo
 *   de ~5 grados.
 * (Anteriores: 15/11 hombro 0,9528 / -0,98, codo 0,8901 / 6,72; 10/11 hombro 0,9701 / 7,93,
 * codo 0,9096 / 6,85.)
 * El 16/11 a la noche, con la tabla de 0 a 160 de servo: hombro servo = 0,9158 x angulo
 * - 3,35; codo servo = 0,9094 x angulo + 4,11.
 * Maximos: 180 en los dos (el encoder lee de -90 a 270, ver pote_decimas). La tabla llega
 * a servo 160 (hombro 178, codo 172 grados); mas arriba sigue con la pendiente del ultimo
 * tramo. Sin finales de carrera nada corta si el brazo pega contra un tope: lo cuida el
 * operador.
 * Juego: el del barrido incluye el atraso del brazo moviendose a 10 grados/s y al llegar lo
 * sobrecompensa. Ver README (ajuste de juego, p y k).
 * Dither apagado (1 grado casi no cambio nada).
 * Ajuste del 16/11/2026 para ir rapido (vel 50) con "mover": 5 movimientos de 20 a 70
 * grados con los dos ejes juntos, cada valor dos o mas veces.
 * - km = 0 en los dos (sin correccion lenta en marcha): en el hombro, con km = 5 se pasaba
 *   de 5 a 14 grados y a veces quedaba oscilando +-7; con km = 0, de 1,5 a 3,4 y nunca
 *   oscilo. En el codo bajo el sobrepaso de 2,5 a 0,9 grados.
 * - Hombro p = 3: con 5 y 8 a veces oscilaba; con 2 llega mas atrasado.
 * - Hombro acel 60: con 100 se pasa de 4 a 19 grados (el brazo entero tiene mucha inercia).
 * - Codo p = 15, k = 10, acel 100.
 * Resultado: hombro llega con 1,5 a 3 grados de sobrepaso y 3,5 grados rms de atraso en
 * marcha; codo con ~1 grado de sobrepaso y 1,3 rms.
 * Despues, con la tabla, se priorizo ir recto y despacio ("ir" a 15 mm/s por un
 * cuadrilatero de (271,204) (374,114) (121,372) (-12,339), dos vueltas por valor):
 * - km = 1 en los dos: punta a 5,0-5,2 mm rms y 15-16 mm de maximo; con km = 0, 7,3-7,7
 *   rms y 19-20 de maximo. Con km = 5 o 10 oscilaba 30-40 grados: no subirlo de 2.
 * - Hombro k = 5 (con 10 a veces quedaba oscilando al llegar), juego 1,8; codo juego 1,1.
 * - vel 30 (el usuario prefiere lento); los maximos de la punta salen al arrancar cada lado,
 *   cuando el hombro cambia de sentido y se atrasa por el juego (1,5 a 3 grados).
 * (Ajuste anterior, 11/11, con "ir" a 30 mm/s: hombro p 5, codo p 15, k 10 en los dos.)
 */
static lazo_t lazos[2] = {
	{.activo = 0, .b = 396, .g = 9593, .max = 15000, .vel = 30, .acel = 60, .escala = 1, .k = 5, .km = 1, .p = 3,
	 .juego = 180, .dither = 0},
	{.activo = 0, .b = 380, .g = 9374, .max = 16500, .vel = 30, .acel = 100, .escala = 1, .k = 10, .km = 1, .p = 15,
	 .juego = 110, .dither = 0},
};
static uint32_t lazo_ultimo = 0;	///< Instante [ms] del ultimo ciclo de los lazos.
static uint16_t lazo_suave = 150;	///< Constante de tiempo de cada etapa del suavizado en S [ms]; 0 = sin suavizar.
static uint8_t lazo_log = 0;		///< 1 = cada ciclo de un lazo activo imprime una linea "L,..." para analizar.

/* ============================================================================ RELOJ */

/**
 * @brief Lleva el micro a su frecuencia maxima: SYSCLK = 100 MHz desde el cristal de 25 MHz.
 *
 * PLL: 25 MHz / M(25) = 1 MHz -> x N(200) = 200 MHz -> / P(2) = 100 MHz.
 * Q = 5 deja la salida de 48 MHz (USB, sin uso) en 40 MHz, por debajo de su maximo.
 * Buses: AHB = 100 MHz, APB1 = 50 MHz (su maximo), APB2 = 100 MHz.
 * Los timers de APB1 (TIM2..TIM5) reciben el doble de APB1: 100 MHz.
 */
static void reloj_100mhz(void)
{
	/* Regulador en escala 1: obligatorio para pasar de 84 MHz. */
	RCC->APB1ENR |= RCC_APB1ENR_PWREN;
	(void)RCC->APB1ENR;
	PWR->CR |= PWR_CR_VOS;

	/* Encender el cristal externo y esperar a que se estabilice. */
	RCC->CR |= RCC_CR_HSEON;
	while ((RCC->CR & RCC_CR_HSERDY) == 0) {
	}

	/* Configurar el PLL (con el PLL apagado, como esta despues del reset) y encenderlo. */
	RCC->PLLCFGR = (25 << RCC_PLLCFGR_PLLM_Pos)
				 | (200 << RCC_PLLCFGR_PLLN_Pos)
				 | (0 << RCC_PLLCFGR_PLLP_Pos)		/* 0 = dividir por 2 */
				 | (5 << RCC_PLLCFGR_PLLQ_Pos)
				 | RCC_PLLCFGR_PLLSRC_HSE;
	RCC->CR |= RCC_CR_PLLON;
	while ((RCC->CR & RCC_CR_PLLRDY) == 0) {
	}

	/* Flash: 3 wait states para 100 MHz a 3,3 V, con prefetch y caches. Antes de subir el reloj. */
	FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

	/* APB1 / 2 y pasar SYSCLK al PLL. */
	RCC->CFGR = RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_SW_PLL;
	while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
	}

	SystemCoreClockUpdate();	/* SystemCoreClock = 100000000 */
}

/* ========================================================================== AYUDAS */

/**
 * @brief Envia un texto por USART1. microrl la usa para el eco y el prompt; los comandos,
 *        para responder.
 * @param texto cadena terminada en '\0'.
 */
static void enviar(const char *texto)
{
	while (*texto != '\0') {
		while ((USART1->SR & USART_SR_TXE) == 0) {
			/* esperar a que se libere el registro de transmision */
		}
		USART1->DR = *texto;
		texto++;
	}
}

/**
 * @brief Convierte un texto a entero y verifica que este en [min, max].
 *
 * atoi("hola") devuelve 0 sin avisar; strtol dice hasta donde pudo leer: si no llego al
 * final del texto, habia algo que no era numero.
 * @param texto texto a convertir.
 * @param min valor minimo aceptado.
 * @param max valor maximo aceptado.
 * @param valor donde se deja el numero si es valido.
 * @return 1 si es un entero dentro del rango; 0 si no.
 */
static int leer_entero(const char *texto, int min, int max, int *valor)
{
	char *fin;
	long v = strtol(texto, &fin, 10);
	if (fin == texto || *fin != '\0' || v < min || v > max) {
		return 0;
	}
	*valor = (int)v;
	return 1;
}

/**
 * @brief Carga en el timer el pulso que corresponde al angulo del servo y conecta el PWM al pin.
 *
 * pulso = us_min + (us_max - us_min) * decimas / 1800. El timer cuenta de a 1 us, asi que
 * el pulso en us va directo al registro de comparacion. Si el servo esta invertido se usa
 * 1800 - decimas: 0 grados da us_max y 180 da us_min.
 *
 * Si hay una parada de emergencia sin atender, no conecta el PWM. Se mira con las
 * interrupciones apagadas: asi una parada que llega justo en el medio no queda pisada.
 * @param s servo a mover (con decimas, us_min y us_max ya cargados).
 */
static void servo_aplicar(servo_t *s)
{
	uint32_t d = s->invertido ? 1800 - s->decimas : s->decimas;
	*s->ccr = s->us_min + ((uint32_t)(s->us_max - s->us_min) * d) / 1800;
	__disable_irq();
	if (!parada) {
		s->tim->CCER |= s->habilitar;
		s->activo = 1;
	}
	__enable_irq();
}

/*
 * Rampa del comando "servo <nombre> <angulo>": en vez de saltar al angulo, el servo va con
 * perfil trapezoidal (acelera, va a servo_vel y frena) para no dar golpes al brazo.
 */
/* Con 10 grados/s el servo avanza como mucho 0,2 grados por pulso (cada 20 ms); al arrancar
 * y al frenar, de a 0,008 grados mas por pulso. */
static uint8_t servo_vel = 10;		///< Velocidad maxima de la rampa [grados/s].
static uint8_t servo_acel = 20;		///< Aceleracion y frenado de la rampa [grados/s2].
static uint8_t srv_rampa[3];		///< 1 mientras el servo va hacia srv_obj.
static uint16_t srv_obj[3];			///< Angulo pedido [decimas de grado].
static float srv_pos[3];			///< Angulo actual de la rampa [decimas de grado].
static float srv_v[3];				///< Velocidad actual de la rampa [decimas por ciclo de 20 ms].

/**
 * @brief Un ciclo (20 ms) de la rampa de los servos movidos con "servo <nombre> <angulo>".
 *
 * Misma rampa que la del lazo: si la distancia para frenar (v^2 / 2a) ya alcanza lo que
 * falta, frena; si no, acelera hasta servo_vel. En decimas por ciclo de 20 ms:
 * vel grados/s -> 0,2 x vel;  acel grados/s2 -> 10 x 0,02 x 0,02 x acel = 0,004 x acel.
 * Se corta sola si el servo se apago (servo off, parada) o si lo tomo el lazo o el homing.
 * La llama lazo_actualizar(), que corre cada 20 ms en el loop y en los comandos "live".
 */
static void servo_rampa_ciclo(void)
{
	for (int i = 0; i < 3; i++) {
		if (!srv_rampa[i]) {
			continue;
		}
		if (!servos[i].activo || (i < 2 && (lazos[i].activo || homing[i]))) {
			srv_rampa[i] = 0;
			continue;
		}
		float paso = 0.2f * servo_vel;
		float a = 0.004f * servo_acel;
		float falta = (float)srv_obj[i] - srv_pos[i];
		float s = (falta > 0) ? 1.0f : -1.0f;
		float falta_abs = falta * s;
		float v_abs = (srv_v[i] < 0) ? -srv_v[i] : srv_v[i];
		if (falta_abs < 0.5f && v_abs <= a) {
			srv_pos[i] = srv_obj[i];		/* llego */
			srv_v[i] = 0;
			srv_rampa[i] = 0;
		} else {
			if (srv_v[i] * s < 0 || srv_v[i] * srv_v[i] / (2 * a) < falta_abs) {
				srv_v[i] += s * a;			/* acelerar hacia el objetivo (o frenar si iba al reves) */
				if (srv_v[i] > paso) {
					srv_v[i] = paso;
				} else if (srv_v[i] < -paso) {
					srv_v[i] = -paso;
				}
			} else {
				srv_v[i] -= s * a;			/* frenar para llegar justo */
				if (srv_v[i] * s < a) {
					srv_v[i] = s * a;		/* no frenar del todo antes de llegar */
				}
			}
			srv_pos[i] += srv_v[i];
			if ((srv_obj[i] - srv_pos[i]) * s < 0) {
				srv_pos[i] = srv_obj[i];	/* se paso por redondeo */
				srv_v[i] = 0;
				srv_rampa[i] = 0;
			}
		}
		servos[i].decimas = (uint16_t)(srv_pos[i] + 0.5f);
		servo_aplicar(&servos[i]);
	}
}

/* ============================================================================= I2C */

/**
 * @brief Resetea el I2C y lo deja configurado a 100 kHz y encendido.
 *
 * Con APB1 = 50 MHz: FREQ = 50, CCR = 50 MHz / (2 x 100 kHz) = 250,
 * TRISE = 1000 ns x 50 MHz + 1 = 51. El reset borra cualquier estado trabado (BUSY).
 * @param i2c periferico (I2C1 o I2C2).
 */
static void i2c_iniciar(I2C_TypeDef *i2c)
{
	i2c->CR1 = I2C_CR1_SWRST;
	i2c->CR1 = 0;
	i2c->CR2 = 50;
	i2c->CCR = 250;
	i2c->TRISE = 51;
	i2c->CR1 = I2C_CR1_PE;
}

/**
 * @brief Destraba el bus I2C cuando un esclavo quedo sosteniendo SDA en bajo (por
 *        ejemplo, si un falso contacto le corto una transferencia a la mitad).
 *
 * Pasa SCL y SDA a GPIO, da hasta 9 pulsos de reloj para que el esclavo termine su byte
 * y suelte SDA, genera un STOP a mano, devuelve los pines al I2C y lo reinicia.
 * @param i2c periferico (I2C1 o I2C2).
 */
static void i2c_recuperar(I2C_TypeDef *i2c)
{
	uint32_t scl = (i2c == I2C1) ? 8 : 10;		/* I2C1: PB8 y PB9; I2C2: PB10 y PB3 */
	uint32_t sda = (i2c == I2C1) ? 9 : 3;
	uint32_t mascara = (3UL << (scl * 2)) | (3UL << (sda * 2));

	i2c->CR1 = 0;

	/* Pines como salidas open-drain, sueltos (en alto por las pull-up). */
	GPIOB->BSRR = (1UL << scl) | (1UL << sda);
	GPIOB->MODER = (GPIOB->MODER & ~mascara) | (1UL << (scl * 2)) | (1UL << (sda * 2));

	/* Pulsos de reloj de ~10 kHz hasta que el esclavo suelte SDA (como mucho 9). */
	for (int i = 0; i < 9 && (GPIOB->IDR & (1UL << sda)) == 0; i++) {
		GPIOB->BSRR = 1UL << (scl + 16);
		for (volatile uint32_t k = 0; k < 500; k++) {
		}
		GPIOB->BSRR = 1UL << scl;
		for (volatile uint32_t k = 0; k < 500; k++) {
		}
	}

	/* STOP: con SCL en alto, SDA pasa de bajo a alto. */
	GPIOB->BSRR = 1UL << (sda + 16);
	for (volatile uint32_t k = 0; k < 500; k++) {
	}
	GPIOB->BSRR = 1UL << sda;
	for (volatile uint32_t k = 0; k < 500; k++) {
	}

	/* Pines de vuelta a funcion alternativa (el numero de AF ya esta en AFR) y reinicio. */
	GPIOB->MODER = (GPIOB->MODER & ~mascara) | (2UL << (scl * 2)) | (2UL << (sda * 2));
	i2c_iniciar(i2c);
}

/**
 * @brief Espera a que se prenda un bit de SR1 del I2C.
 * @param i2c periferico (I2C1 o I2C2).
 * @param bit bit de SR1 a esperar (I2C_SR1_SB, I2C_SR1_ADDR, ...).
 * @return 1 si se prendio; 0 si el esclavo no respondio (NACK), hubo un error de bus
 *         o pasaron unos ms.
 */
static int i2c_esperar(I2C_TypeDef *i2c, uint32_t bit)
{
	for (uint32_t i = 0; i < 100000; i++) {
		if (i2c->SR1 & bit) {
			return 1;
		}
		if (i2c->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) {
			return 0;
		}
	}
	return 0;
}

/**
 * @brief Corta una transferencia que fallo y deja el bus listo para la proxima.
 *
 * - Si el esclavo contesto NACK (no esta o no quiso): alcanza con un STOP.
 * - Si fue otra cosa (error de bus, arbitraje perdido o se agoto el tiempo): el bus
 *   quedo trabado y se recupera con i2c_recuperar().
 * @param i2c periferico (I2C1 o I2C2).
 * @return siempre 0, para usarla como "return i2c_error(i2c);".
 */
static int i2c_error(I2C_TypeDef *i2c)
{
	if ((i2c->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) == I2C_SR1_AF) {
		i2c->CR1 |= I2C_CR1_STOP;
		i2c->CR1 &= ~I2C_CR1_POS;
		i2c->SR1 &= ~I2C_SR1_AF;
		/* El hardware borra STOP cuando lo termino de generar. */
		for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
		}
	} else {
		i2c_recuperar(i2c);
	}
	return 0;
}

/**
 * @brief Pregunta si hay un esclavo en una direccion: manda START y la direccion, y mira
 *        si contesta (ACK).
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits.
 * @return 1 si contesto; 0 si no.
 */
static int i2c_probar(I2C_TypeDef *i2c, uint8_t dir)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;
	i2c->CR1 |= I2C_CR1_STOP;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}

/**
 * @brief Lee n registros seguidos de un esclavo I2C, desde el registro reg.
 *
 * Secuencia del manual de referencia (RM0383, "Master receiver"): escribe el numero de
 * registro, repite START y lee. El ultimo byte se recibe con NACK y STOP; como depende
 * de cuantos bytes se leen, hay tres casos (1, 2, o 3 o mas).
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param reg primer registro a leer.
 * @param datos donde se dejan los bytes leidos.
 * @param n cantidad de bytes (al menos 1).
 * @return 1 si leyo bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
static int i2c_leer(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, uint8_t *datos, uint8_t n)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}

	/* Escribir el numero de registro. */
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;				/* direccion + escritura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;					/* leer SR1 y SR2 borra ADDR */
	i2c->DR = reg;
	if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);

	/* START repetido y direccion + lectura. */
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = (dir << 1) | 1;
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);

	if (n == 1) {
		/* Un byte: NACK y STOP antes de que llegue. */
		i2c->CR1 &= ~I2C_CR1_ACK;
		__disable_irq();
		(void)i2c->SR2;
		i2c->CR1 |= I2C_CR1_STOP;
		__enable_irq();
		if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
		datos[0] = i2c->DR;
	} else if (n == 2) {
		/* Dos bytes: POS hace que el NACK se aplique al segundo. */
		i2c->CR1 |= I2C_CR1_POS;
		__disable_irq();
		(void)i2c->SR2;
		i2c->CR1 &= ~I2C_CR1_ACK;
		__enable_irq();
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 |= I2C_CR1_STOP;
		datos[0] = i2c->DR;
		datos[1] = i2c->DR;
		i2c->CR1 &= ~I2C_CR1_POS;
	} else {
		/* Tres o mas: ACK en todos menos el ultimo. Los ultimos tres se manejan con BTF
		 * (dos bytes esperando: uno en DR y otro en el registro de desplazamiento). */
		i2c->CR1 |= I2C_CR1_ACK;
		(void)i2c->SR2;
		for (uint8_t i = 0; i < n - 3; i++) {
			if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
			datos[i] = i2c->DR;
		}
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 &= ~I2C_CR1_ACK;
		datos[n - 3] = i2c->DR;
		if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
		i2c->CR1 |= I2C_CR1_STOP;
		datos[n - 2] = i2c->DR;
		datos[n - 1] = i2c->DR;
	}
	return 1;
}

/**
 * @brief Lee un byte de un esclavo I2C sin registros (como el PCF8574): START, direccion +
 *        lectura y un byte con NACK y STOP.
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param dato donde se deja el byte leido.
 * @return 1 si leyo bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
static int i2c_leer_byte(I2C_TypeDef *i2c, uint8_t dir, uint8_t *dato)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = (dir << 1) | 1;		/* direccion + lectura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	i2c->CR1 &= ~I2C_CR1_ACK;		/* un byte: NACK y STOP antes de que llegue */
	__disable_irq();
	(void)i2c->SR2;
	i2c->CR1 |= I2C_CR1_STOP;
	__enable_irq();
	if (!i2c_esperar(i2c, I2C_SR1_RXNE)) return i2c_error(i2c);
	*dato = i2c->DR;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}

/**
 * @brief Escribe n registros seguidos de un esclavo I2C, desde el registro reg.
 *
 * Con n = 0 manda un solo byte (reg): sirve para esclavos sin registros, como el PCF8574.
 * @param i2c periferico (I2C1 o I2C2).
 * @param dir direccion de 7 bits del esclavo.
 * @param reg primer registro a escribir.
 * @param datos bytes a escribir.
 * @param n cantidad de bytes (0 = solo reg).
 * @return 1 si escribio bien; 0 si el esclavo no respondio o el bus no termino a tiempo.
 */
static int i2c_escribir(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, const uint8_t *datos, uint8_t n)
{
	if (i2c->SR2 & I2C_SR2_BUSY) {		/* bus ocupado sin que estemos transmitiendo: trabado */
		i2c_recuperar(i2c);
	}
	i2c->CR1 |= I2C_CR1_START;
	if (!i2c_esperar(i2c, I2C_SR1_SB)) return i2c_error(i2c);
	i2c->DR = dir << 1;				/* direccion + escritura */
	if (!i2c_esperar(i2c, I2C_SR1_ADDR)) return i2c_error(i2c);
	(void)i2c->SR2;					/* leer SR1 y SR2 borra ADDR */
	i2c->DR = reg;
	for (uint8_t i = 0; i < n; i++) {
		if (!i2c_esperar(i2c, I2C_SR1_TXE)) return i2c_error(i2c);
		i2c->DR = datos[i];
	}
	if (!i2c_esperar(i2c, I2C_SR1_BTF)) return i2c_error(i2c);
	i2c->CR1 |= I2C_CR1_STOP;
	for (uint32_t i = 0; i < 100000 && (i2c->CR1 & I2C_CR1_STOP); i++) {
	}
	return 1;
}


/**
 * @brief Lee un encoder AS5600: angulo crudo y estado del iman.
 *
 * Lee de una vez STATUS (0x0B) y RAW ANGLE (0x0C-0x0D, 12 bits: 0..4095 = una vuelta).
 * @param bus I2C donde esta el sensor (direccion 0x36).
 * @param raw donde se deja el angulo crudo (0..4095).
 * @param iman donde se deja el estado del iman: "OK", "DEBIL" (lejos), "FUERTE" (muy
 *             cerca) o "NO" (no lo detecta).
 * @return 1 si leyo bien; 0 si el sensor no respondio.
 */
static int as5600_leer(I2C_TypeDef *bus, uint16_t *raw, const char **iman)
{
	uint8_t datos[3];

	if (!i2c_leer(bus, 0x36, 0x0B, datos, 3)) {
		return 0;
	}
	*raw = ((datos[1] & 0x0F) << 8) | datos[2];

	/* STATUS: bit 5 = iman detectado, bit 4 = muy debil, bit 3 = muy fuerte. */
	if ((datos[0] & 0x20) == 0) {
		*iman = "NO";
	} else if (datos[0] & 0x10) {
		*iman = "DEBIL";
	} else if (datos[0] & 0x08) {
		*iman = "FUERTE";
	} else {
		*iman = "OK";
	}
	return 1;
}

/**
 * @brief Angulo de un encoder respecto de su cero, en decimas de grado.
 *
 * La diferencia con el cero se lleva a una vuelta, de -90.0 a +270.0 grados (ya con
 * pote_signo, positivo al alejarse del final de carrera). Los ejes van de 0 a 180: asi la
 * vuelta del encoder cae del lado del final, lejos del recorrido. (Con -180..180, cerca de
 * 180 el lazo podia leer -180 y el servo saltar.)
 * @param i encoder: 0 = hombro, 1 = codo.
 * @param raw lectura cruda del sensor (0..4095).
 * @return angulo relativo en decimas de grado.
 */
static int32_t pote_decimas(int i, uint16_t raw)
{
	int32_t cuentas = (int32_t)raw - pote_cero[i];
	if (cuentas >= 2048) {
		cuentas -= 4096;
	} else if (cuentas < -2048) {
		cuentas += 4096;
	}
	int32_t d = pote_signo[i] * cuentas * 3600 / 4096;
	if (d < -900) {
		d += 3600;
	}
	return d;
}

/* ============================================================== FINALES DE CARRERA */

static void ext_emergencia(void);

/**
 * @brief Lee el PCF8574 (finales de hombro y codo, boton de emergencia) cada PCF_PERIODO
 *        ms; corta los servos si se toca un final y, cuando uno se pulsa, pone el cero.
 *
 * Los finales son normal cerrados a GND con pull-up de 10 kΩ a 3,3 V: el bit en 1 es pulsado
 * (o cable cortado, que asi tambien se toma como tope). El boton de emergencia (P7) es normal
 * abierto a GND: 0 = apretado.
 *
 * - Parada: un final en 1 en dos lecturas seguidas (5 a 10 ms), estando libre, sin homing en
 *   ese eje y con algun PWM andando, corta los PWM de los tres servos y anota parada; el aviso
 *   y el apagado de los lazos los hace parada_revisar(). El boton corta servos y motores.
 * - Antirrebote: el estado (fin_pulsado) cambia cuando la lectura se mantiene 20 ms.
 * - Al pasar a pulsado durante el homing pone el cero y avisa: "fin hombro: cero en raw=1234".
 *   Fuera del homing solo avisa "fin hombro: pulsado": el cero esta guardado y un falso
 *   contacto en el cable lo correria (paso con el brazo a 138 y a 152 grados).
 *
 * Sin el PCF8574 (no conectado o sin responder) no hay finales ni boton: fin_pulsado queda en
 * 0, no hay parada por final y el homing no arranca. El lazo anda igual con los ceros
 * guardados (pote_cero). Se avisa una vez cuando deja de responder y cuando vuelve.
 * Antes los finales iban directo a PB12 y PB13 con interrupcion; con la PCB nueva PB12 es el
 * final axial del extremo y PB13 el SCK del CAN.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int finales_revisar(void)
{
	int aviso = 0;
	uint16_t raw;
	const char *iman;
	char resp[112];
	uint8_t v;

	if ((uint32_t)(ms - pcf_revisado) < PCF_PERIODO) {
		return 0;
	}
	pcf_revisado = ms;
	if (!i2c_leer_byte(I2C1, PCF_DIR, &v)) {
		if (pcf_ok) {
			pcf_ok = 0;
			fin_pulsado[0] = fin_pulsado[1] = 0;
			fin_alto[0] = fin_alto[1] = 0;
			enviar("\r\nfin: el PCF8574 no responde; sin finales de hombro y codo ni boton de emergencia");
			aviso = 1;
		}
		return aviso;
	}
	if (!pcf_ok) {
		/* Recien aparece (o al arrancar): todos los pines en 1, que es como el PCF8574 los lee
		 * como entradas, y los LEDs de P0..P3 (activos en bajo) apagados. */
		pcf_ok = 1;
		i2c_escribir(I2C1, PCF_DIR, 0xFF, NULL, 0);
		for (int i = 0; i < 2; i++) {
			fin_pulsado[i] = (v >> (PCF_FIN0 + i)) & 1;	/* estado inicial, sin aviso ni cero */
			fin_desde[i] = ms;
		}
		if (ms > 1000) {
			enviar("\r\nfin: PCF8574 conectado");
			aviso = 1;
		}
	}

	/* Boton de emergencia: al apretarlo corta servos y motores y avisa; mientras siga
	 * apretado, los servos no se pueden volver a encender. */
	static uint8_t emerg_antes = 0;
	uint8_t emerg = (v & (1 << PCF_EMERG)) == 0;
	if (emerg) {
		TIM3->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
		TIM4->CCER &= ~TIM_CCER_CC1E;
		if (!emerg_antes) {
			ext_emergencia();
			parada = 3;
		}
	}
	emerg_antes = emerg;

	for (int i = 0; i < 2; i++) {
		uint8_t pin = (v >> (PCF_FIN0 + i)) & 1;	/* 1 = pulsado */

		/* Parada: en homing el final se toca a proposito, no hay parada para ese eje. */
		fin_alto[i] = (!fin_pulsado[i] && pin) ? ((fin_alto[i] < 255) ? fin_alto[i] + 1 : 255) : 0;
		if (fin_alto[i] == 2 && !homing[i] && ((TIM3->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) || (TIM4->CCER & TIM_CCER_CC1E))) {
			TIM3->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
			TIM4->CCER &= ~TIM_CCER_CC1E;
			parada = i + 1;
		}

		/* Antirrebote: 20 ms con la lectura distinta del estado. */
		if (pin == fin_pulsado[i]) {
			fin_desde[i] = ms;
			continue;
		}
		if ((uint32_t)(ms - fin_desde[i]) < 20) {
			continue;
		}
		fin_pulsado[i] = pin;
		fin_desde[i] = ms;
		if (!pin) {
			continue;				/* se libero: no hay nada que hacer */
		}

		/* Se pulso. Fuera del homing buscando el final, solo se avisa. */
		if ((homing[i] != 1 && homing[i] != 2) || homing_rapido[i]) {
			snprintf(resp, sizeof(resp), "\r\nfin %s: pulsado", pote_nombre[i]);
		} else if (as5600_leer(pote_bus[i], &raw, &iman)) {
			int32_t d = pote_decimas(i, raw);	/* respecto del cero guardado */
			if (labs(d) > HOMING_TOLERANCIA) {
				/* Lejos del cero guardado: falso contacto. Se corta el homing y el servo
				 * queda quieto donde esta. */
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: final pulsado a %ld grados del cero guardado, no se toma",
						 pote_nombre[i], d / 10);
			} else {
				/* Homing: la posicion actual pasa a ser el cero. */
				pote_cero[i] = raw;
				pote_con_cero[i] = 1;
				homing_cero[i] = 1;
				snprintf(resp, sizeof(resp), "\r\nfin %s: cero en raw=%u", pote_nombre[i], raw);
			}
		} else {
			snprintf(resp, sizeof(resp), "\r\nfin %s: ERROR: el encoder no responde", pote_nombre[i]);
		}
		enviar(resp);
		aviso = 1;
	}
	return aviso;
}

/**
 * @brief Termina de atender una parada de emergencia que hizo la interrupcion de los
 *        finales: marca los servos como apagados, apaga los lazos y avisa.
 *
 * Los PWM ya los corto la interrupcion. Despues de la parada, "lazo", "mover" u "homing"
 * vuelven a encender los servos segun el modelo, donde quedo el brazo.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int parada_revisar(void)
{
	char resp[80];

	if (!parada) {
		return 0;
	}
	for (int k = 0; k < 3; k++) {
		servos[k].activo = 0;
	}
	lazos[0].activo = 0;
	lazos[1].activo = 0;
	homing[0] = 0;
	homing[1] = 0;
	if (parada == 3) {
		snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: boton; PWM y motores apagados");
	} else {
		snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: final del %s; PWM apagados",
				 pote_nombre[parada - 1]);
	}
	enviar(resp);
	parada = 0;		/* atendida: ya se pueden volver a encender los servos */
	return 1;
}

/* ==================================================================== LAZO ANGULAR */

/**
 * @brief Escribe un angulo en decimas de grado como texto con un decimal: -123 -> "-12.3".
 * @param txt donde se escribe (al menos 12 caracteres).
 * @param d angulo en decimas de grado.
 */
static void texto_decimas(char *txt, int32_t d)
{
	snprintf(txt, 12, "%s%ld.%ld", (d < 0) ? "-" : "", labs(d) / 10, labs(d) % 10);
}

/**
 * @brief Angulo de la articulacion [centesimas] con el servo en 0, 10, 20 ... 160 grados,
 *        a mitad de camino entre subiendo y bajando (el juego lo agrega comp).
 *
 * Medido el 16/11/2026 a la noche, un barrido de ida y vuelta por eje de 0 a 160 grados de
 * servo (antes llegaba a 120 y arriba se extrapolaba: ahi el brazo se iba). La recta
 * b + g x angulo deja 2 a 3 grados rms: el servo no es lineal.
 * Juego (bajando - subiendo): hombro de 2,5 a 6 grados hasta servo 110 y unos 10 de 120 a
 * 150; codo de 2,5 a 4. En 0 y 160 hay un solo sentido medido: se les sumo o resto la
 * mitad del juego de al lado.
 */
static const int16_t lazo_tabla[2][17] = {
	/* 19/11/2026, con los switches nuevos y servo vel/acel 30, de 20 a 160 de servo y vuelta.
	 * 0 y 10 extrapolados (el final se toca cerca de servo 10). Hombro barrido con el codo en
	 * 90: se traba en 152,8 (150 y 160 extrapolados); con el codo plegado (servo 20) choca en
	 * ~128. Codo barrido con el hombro en 5. */
	{-150, 850, 1855, 2720, 3830, 4780, 5880, 6910, 7800, 8815, 9850, 10915, 11945, 13020, 14220, 15420,
	 16620},	/* hombro */
	{-100, 750, 1690, 2580, 3830, 5040, 6310, 7340, 8185, 9060, 10100, 11180, 12385, 13515, 14595, 15605,
	 16670},	/* codo */
};

/**
 * @brief Servo que corresponde a un angulo de la articulacion, sin juego.
 *
 * Interpola en lazo_tabla (un tramo cada 10 grados de servo). Fuera de la tabla sigue con
 * la pendiente del ultimo tramo.
 * @param l lazo del eje.
 * @param q angulo de la articulacion [centesimas de grado].
 * @return angulo del servo [centesimas de grado].
 */
static int32_t lazo_modelo(const lazo_t *l, int32_t q)
{
	const int16_t *t = lazo_tabla[l - lazos];
	int k = 0;
	while (k < 15 && q >= t[k + 1]) {
		k++;
	}
	return k * 1000 + (q - t[k]) * 1000 / (t[k + 1] - t[k]);
}

/**
 * @brief Enciende el servo de un eje apagado en el angulo que da el modelo para donde esta
 *        el brazo, sin juego.
 *
 * El brazo no se mueve: el servo queda en el medio de su juego (como mucho recorre el juego,
 * ~3 grados, sin arrastrar el eje), mas el error del modelo (~1 grado rms).
 * Solo vale si el angulo medido esta dentro del recorrido (de -10 a max + 10 grados): fuera
 * de ahi el cero no corresponde o el brazo esta donde el modelo no se midio, y el servo
 * podria saltar. En ese caso no enciende nada.
 * @param i eje: 0 hombro, 1 codo.
 * @param medido angulo de la articulacion [centesimas de grado].
 * @return NULL si lo encendio; si no, el texto del error (sin "ERROR: ").
 */
static const char *servo_encender(int i, int32_t medido)
{
	if (medido < -1000 || medido > lazos[i].max + 1000) {
		return "el encoder marca fuera del recorrido (cero corrido o brazo fuera de lugar): no se enciende";
	}
	int32_t s = lazo_modelo(&lazos[i], medido);
	if (s < 0 && s >= -300) {
		s = 0;		/* hasta 3 grados bajo 0: es el error del modelo cerca del extremo del servo */
	}
	if (s < 0 || s > 18000) {
		return "el modelo da un servo fuera de 0..180: no se enciende";
	}
	servos[i].decimas = s / 10;
	servo_aplicar(&servos[i]);
	if (!servos[i].activo) {
		return "hay una parada de emergencia sin atender";
	}
	return NULL;
}

/* ===================================================================== CINEMATICA */

static float raiz(float x);
static int mot_actualizar(void);
static volatile uint8_t ext_fin[2];	/* definicion tentativa: el valor inicial esta en EXTREMO */

/**
 * @brief Seno por serie de Taylor hasta x^11 (sin libm), error < 1e-7 en todo el circulo.
 *
 * Lleva x a -pi..pi y despues a -pi/2..pi/2 con sin(x) = sin(pi - x), donde la serie ya
 * converge bien.
 * @param x angulo [rad].
 * @return seno de x.
 */
static float seno(float x)
{
	while (x > PI_F) {
		x -= 2.0f * PI_F;
	}
	while (x < -PI_F) {
		x += 2.0f * PI_F;
	}
	if (x > PI_F / 2) {
		x = PI_F - x;
	} else if (x < -PI_F / 2) {
		x = -PI_F - x;
	}
	float x2 = x * x;
	return x * (1 - x2 / 6 * (1 - x2 / 20 * (1 - x2 / 42 * (1 - x2 / 72 * (1 - x2 / 110)))));
}

/**
 * @brief Coseno: cos(x) = sin(x + pi/2).
 * @param x angulo [rad].
 * @return coseno de x.
 */
static float coseno(float x)
{
	return seno(x + PI_F / 2);
}

/**
 * @brief Arco tangente de y/x en los cuatro cuadrantes (sin libm), error < 2e-5 rad.
 *
 * Polinomio de aproximacion de atan(z) para |z| <= 1; si |z| > 1 se usa
 * atan(z) = pi/2 - atan(1/z).
 * @param y componente y.
 * @param x componente x.
 * @return angulo [rad], de -pi a pi.
 */
static float arco_tg2(float y, float x)
{
	float ax = (x < 0) ? -x : x;
	float ay = (y < 0) ? -y : y;
	if (ax == 0.0f && ay == 0.0f) {
		return 0.0f;
	}
	float z = (ax >= ay) ? ay / ax : ax / ay;
	float z2 = z * z;
	float a = z * (0.99997726f + z2 * (-0.33262347f + z2 * (0.19354346f + z2 * (-0.11643287f
			  + z2 * (0.05265332f + z2 * -0.01172120f)))));
	if (ay > ax) {
		a = PI_F / 2 - a;
	}
	if (x < 0) {
		a = PI_F - a;
	}
	return (y < 0) ? -a : a;
}

/**
 * @brief Angulo de la articulacion para la cinematica, desde el angulo del lazo.
 *
 * El lazo mide desde el final de carrera; la cinematica usa:
 * - t1: hombro respecto del eje X (0 = eslabon horizontal, crece antihorario).
 * - t2: codo respecto del eslabon del hombro (0 = estirado, crece antihorario).
 * Las referencias salen de cin_raw: el hombro horizontal y el codo a 90 grados. El codo del
 * lazo crece horario (se aleja de su final), por eso t2 = 90 - (q - q a 90 grados).
 * @param i eje: 0 hombro, 1 codo.
 * @param q angulo del lazo [centesimas de grado].
 * @return angulo de la cinematica [rad].
 */
static float cin_angulo(int i, int32_t q)
{
	int32_t ref = pote_decimas(i, cin_raw[i]) * 10;		/* q en la posicion de referencia */
	float grados = (i == 0) ? (q - ref) / 100.0f : 90.0f - (q - ref) / 100.0f;
	return grados * PI_F / 180.0f;
}

/**
 * @brief Inversa de cin_angulo(): angulo del lazo para un angulo de la cinematica.
 * @param i eje: 0 hombro, 1 codo.
 * @param t angulo de la cinematica [rad].
 * @return angulo del lazo [centesimas de grado].
 */
static int32_t cin_lazo(int i, float t)
{
	int32_t ref = pote_decimas(i, cin_raw[i]) * 10;
	float grados = t * 180.0f / PI_F;
	float q = (i == 0) ? grados * 100.0f + ref : (90.0f - grados) * 100.0f + ref;
	return (int32_t)(q + ((q < 0) ? -0.5f : 0.5f));
}

/**
 * @brief Cinematica directa: posicion de la punta para dos angulos del lazo.
 *
 * x = L1 cos(t1) + L2 cos(t1 + t2);  y = L1 sin(t1) + L2 sin(t1 + t2).
 * Origen en el eje del hombro; X a lo largo del eslabon del hombro horizontal.
 * @param q1 hombro [centesimas de grado del lazo].
 * @param q2 codo [centesimas de grado del lazo].
 * @param x donde se deja x [mm].
 * @param y donde se deja y [mm].
 */
static void cin_directa(int32_t q1, int32_t q2, float *x, float *y)
{
	float t1 = cin_angulo(0, q1);
	float t12 = t1 + cin_angulo(1, q2);
	*x = L1_MM * coseno(t1) + L2_MM * coseno(t12);
	*y = L1_MM * seno(t1) + L2_MM * seno(t12);
}

/**
 * @brief Cinematica inversa: angulos del lazo para llevar la punta a (x, y).
 *
 * cos(t2) = (x^2 + y^2 - L1^2 - L2^2) / (2 L1 L2); t2 = lado x acos(...) con el codo del
 * lado pedido (no se cambia de lado en un recorrido: pasaria por el brazo estirado).
 * t1 = atan2(y, x) - atan2(L2 sin t2, L1 + L2 cos t2).
 * Despues verifica que los dos angulos del lazo esten entre 3 grados y el maximo del eje.
 * @param x posicion [mm].
 * @param y posicion [mm].
 * @param lado +1 o -1: signo de t2 (de que lado queda el codo).
 * @param q1 donde se deja el angulo del hombro [centesimas].
 * @param q2 donde se deja el angulo del codo [centesimas].
 * @return 1 si se puede; 0 si esta fuera de alcance o fuera de los limites de los ejes.
 */
static int cin_inversa(float x, float y, int lado, int32_t *q1, int32_t *q2)
{
	float c = (x * x + y * y - L1_MM * L1_MM - L2_MM * L2_MM) / (2.0f * L1_MM * L2_MM);
	if (c > 1.0f || c < -1.0f) {
		return 0;
	}
	float s = lado * raiz(1.0f - c * c);
	float t2 = arco_tg2(s, c);
	float t1 = arco_tg2(y, x) - arco_tg2(L2_MM * s, L1_MM + L2_MM * c);
	/* La resta puede salir de -180..180 (por ejemplo -197,9 grados para (-265, -124)):
	 * es el mismo angulo que +162,1 y el hombro llega (172 grados del lazo). */
	if (t1 > PI_F) {
		t1 -= 2.0f * PI_F;
	} else if (t1 < -PI_F) {
		t1 += 2.0f * PI_F;
	}
	*q1 = cin_lazo(0, t1);
	*q2 = cin_lazo(1, t2);
	for (int i = 0; i < 2; i++) {
		int32_t q = (i == 0) ? *q1 : *q2;
		if (q < 300 || q > lazos[i].max) {
			return 0;
		}
	}
	return 1;
}

/**
 * @brief Recorrido en linea recta en curso ("ir").
 *
 * La punta va de (x0, y0) a (x0 + largo dx, y0 + largo dy) con perfil trapezoidal sobre la
 * distancia recorrida s. Cada 20 ms se calcula el punto de la recta, la cinematica inversa
 * da los angulos y se le pasan a los dos lazos como referencia: cada lazo sigue cerrando
 * con su encoder, asi la punta sigue la recta aunque los ejes no sean lineales.
 */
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

static tray_t tray = {0};
static uint8_t tray_vel = 15;	///< Velocidad de "ir" [mm/s] (la baja si algun eje pasaria de TRAY_EJE_MAX).
static uint8_t tray_acel = 30;	///< Aceleracion y frenado de "ir" [mm/s2].

/**
 * @brief Un ciclo del recorrido en linea recta: avanza s con la rampa y pone la referencia
 *        de los dos lazos en el punto que corresponde.
 *
 * Se llama desde lazo_actualizar() antes de mover los lazos. La referencia se escribe en
 * objetivo y ref_f a la vez: la rampa de cada eje ve que ya llego y no agrega nada; el
 * avance de ref sigue alimentando la compensacion de juego.
 * Si algun lazo se apago (parada, lazo off, servo off), el recorrido se corta.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int tray_avanzar(void)
{
	char resp[96];
	char t1[12], t2[12];
	int32_t q[2];

	if (!tray.activo) {
		return 0;
	}
	if (!lazos[0].activo || !lazos[1].activo) {
		tray.activo = 0;
		enviar("\r\nir: cortado (se apago un lazo)");
		return 1;
	}

	/* Rampa trapezoidal sobre s, igual que la de los ejes. */
	float falta = tray.largo - tray.s;
	if (tray.v * tray.v / (2 * tray.a) >= falta) {
		tray.v -= tray.a;
		if (tray.v < tray.a) {
			tray.v = tray.a;		/* no frenar del todo antes de llegar */
		}
	} else if (tray.v < tray.vmax) {
		tray.v += tray.a;
		if (tray.v > tray.vmax) {
			tray.v = tray.vmax;
		}
	}
	tray.s += tray.v;
	int llego = (tray.s >= tray.largo);
	if (llego) {
		tray.s = tray.largo;
	}

	float x = tray.x0 + tray.s * tray.dx;
	float y = tray.y0 + tray.s * tray.dy;
	if (!cin_inversa(x, y, tray.lado, &q[0], &q[1])) {
		tray.activo = 0;		/* no pasa: se verifico al arrancar */
		enviar("\r\nir: ERROR: punto fuera de alcance, cortado");
		return 1;
	}
	for (int i = 0; i < 2; i++) {
		lazos[i].objetivo = q[i];
		lazos[i].ref_f = q[i];
		lazos[i].v = 0;
	}
	if (!llego) {
		return 0;
	}
	tray.activo = 0;
	texto_decimas(t1, (int32_t)(x * 10));
	texto_decimas(t2, (int32_t)(y * 10));
	snprintf(resp, sizeof(resp), "\r\nir: llego a x=%s y=%s mm (los lazos siguen activos)", t1, t2);
	enviar(resp);
	return 1;
}

/**
 * @brief Un ciclo de los lazos activos. Hay que llamarla seguido desde el loop: trabaja
 *        cada 20 ms (un periodo del PWM, el servo no puede seguir algo mas rapido).
 *
 * Por cada lazo activo:
 * 1. Lee el encoder. Si no responde, ese ciclo no hace nada (el servo queda quieto).
 * 2. Avanza ref hacia objetivo como mucho vel x 20 ms (rampa).
 * 3. Arma el comando del servo: b + g x (ref + integ + prop + dither) + comp. Ver lazo_t.
 * Sin alarma: la vigila el operador.
 * Ajustes desde la consola: lazo <nombre> vel | k | p | juego | dither.
 * Si hay un recorrido en linea recta ("ir"), antes pone la referencia de los dos ejes
 * (tray_avanzar).
 * @return 1 si escribio un aviso en la consola (fin del recorrido); 0 si no.
 */
static int lazo_actualizar(void)
{
	uint16_t raw;
	const char *iman;

	if ((uint32_t)(ms - lazo_ultimo) < 20) {
		return 0;
	}
	lazo_ultimo = ms;	/* si el loop estuvo trabado, sigue de a un ciclo: no recupera de golpe */
	servo_rampa_ciclo();
	int aviso = tray_avanzar();

	for (int i = 0; i < 2; i++) {
		lazo_t *l = &lazos[i];
		if (!l->activo) {
			continue;
		}

		/* 1. Medir. Si el encoder no contesta, este ciclo se saltea: el servo sigue donde esta. */
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			continue;
		}
		int32_t medido = pote_decimas(i, raw) * 10;	/* centesimas */

		/* 2. Lectura falsa: mas de 15 grados en 20 ms (750 grados/s) no lo hace ningun eje.
		 *    Se vio en el codo una lectura de -133,8 con el brazo en 80,8: cargaba la correccion
		 *    lenta al tope y el eje se pasaba 7 grados. Se descartan hasta 3 seguidas; si sigue,
		 *    es real (por ejemplo, alguien movio el brazo con la mano) y se acepta. */
		if (labs(medido - l->anterior) > 1500 && l->saltos < 3) {
			l->saltos++;
			continue;
		}
		l->saltos = 0;
		l->anterior = medido;

		/* 3. Rampa trapezoidal, en centesimas por ciclo de 20 ms:
		 *    vel grados/s -> 2 x vel;  acel grados/s2 -> acel x 100 x 0,02 x 0,02 = 0,04 x acel.
		 *    Si la distancia que necesita para frenar (v^2 / 2a) ya alcanza lo que falta,
		 *    frena; si no, acelera hasta vel. Si el objetivo cambia de lado, primero frena. */
		float paso = 2.0f * l->vel * l->escala;
		float a = 0.04f * l->acel * l->escala;
		float falta = (float)l->objetivo - l->ref_f;
		float s = (falta > 0) ? 1.0f : -1.0f;
		float falta_abs = falta * s;
		float v_abs = (l->v < 0) ? -l->v : l->v;
		if (falta_abs < 1.0f && v_abs <= a) {
			l->ref_f = l->objetivo;		/* llego: queda clavado en el objetivo */
			l->v = 0;
		} else {
			if (l->v * s < 0 || l->v * l->v / (2 * a) < falta_abs) {
				l->v += s * a;			/* acelerar hacia el objetivo (o frenar si iba al reves) */
				if (l->v > paso) {
					l->v = paso;
				} else if (l->v < -paso) {
					l->v = -paso;
				}
			} else {
				l->v -= s * a;			/* frenar para llegar justo */
				if (l->v * s < a) {
					l->v = s * a;		/* no frenar del todo antes de llegar */
				}
			}
			l->ref_f += l->v;
			if ((l->objetivo - l->ref_f) * s < 0) {
				l->ref_f = l->objetivo;	/* se paso por redondeo: queda en el objetivo */
				l->v = 0;
			}
		}
		/* 3b. Suavizado en S: dos filtros de primer orden en cascada sobre la salida de la
		 *     rampa. La rampa sola cambia la aceleracion de golpe (de 0 a acel al arrancar y
		 *     al frenar): el brazo pegaba un tiron y seguia por inercia. Filtrada, la
		 *     aceleracion sube y baja de a poco y no hay sobrepaso (las dos etapas no
		 *     oscilan). Llega unos 2 x lazo_suave mas tarde. Cerca del final se clava en el
		 *     objetivo para no tardar en recorrer los ultimos decimos de grado. */
		float al = (lazo_suave == 0) ? 1.0f : 20.0f / (lazo_suave + 20.0f);
		l->f1 += al * (l->ref_f - l->f1);
		l->f2 += al * (l->f1 - l->f2);
		float d1 = l->f1 - l->objetivo;
		float d2 = l->f2 - l->objetivo;
		if (l->ref_f == l->objetivo && l->v == 0 && d1 < 20.0f && d1 > -20.0f && d2 < 20.0f && d2 > -20.0f) {
			l->f1 = l->objetivo;
			l->f2 = l->objetivo;
		}
		int32_t nueva = (int32_t)(l->f2 + ((l->f2 < 0) ? -0.5f : 0.5f));
		int32_t avance = nueva - l->ref;
		l->ref = nueva;

		/* 4a. Juego: al cambiar de sentido, comp va de un lado al otro avanzando lo mismo que
		 *     ref en cada ciclo: asi la toma del juego tambien acelera y frena con la rampa
		 *     (el servo va al doble de la rampa hasta tomar el juego). Antes cambiaba a ritmo
		 *     fijo y el arranque al reves salia de golpe (~35 grados/s medido). Quieto, se
		 *     mantiene el ultimo sentido.
		 *     La correccion lenta se reinicia: lo que acumulo es del sentido anterior y,
		 *     al reves, frena el arranque (en el hombro tardaba 0,6 s en descargarse). */
		int8_t nuevo = (avance > 0) ? 1 : (avance < 0) ? -1 : l->sentido;
		if (nuevo != l->sentido) {
			l->integ = 0;
			l->sentido = nuevo;
		}
		int32_t comp_obj = l->sentido * l->juego;
		int32_t paso_comp = (avance < 0) ? -avance : avance;
		if (comp_obj > l->comp + paso_comp) {
			l->comp += paso_comp;
		} else if (comp_obj < l->comp - paso_comp) {
			l->comp -= paso_comp;
		} else {
			l->comp = comp_obj;
		}

		/* 4b. Correccion lenta, con zona muerta de 0,3 grados y limitada a +-LAZO_INTEG_MAX.
		 *     Solo mientras la referencia se mueve: quieto en el objetivo queda congelada con
		 *     lo que junto (lo que hace falta para sostener el peso). Si seguia acumulando, el
		 *     eje pegado por rozamiento se soltaba de golpe y se pasaba del otro lado: el
		 *     hombro oscilaba ~2,4 grados cada ~3 s en el destino.
		 *     Excepcion: el primer segundo despues de llegar (asentar) sigue sumando. Lo que junto
		 *     en marcha incluye lo que hacia falta para empujar la inercia; al llegar rapido
		 *     (vel 50) sobraba y el eje quedaba 2 a 4 grados corrido. Un segundo alcanza para
		 *     sacarlo y es poco para que arranque la oscilacion por rozamiento.
		 *     En marcha usa km y al llegar k: en el hombro a vel 50, lo que se junta en marcha
		 *     es el atraso por inercia y al frenar sobra (sin lazo se pasaba 2 a 4 grados; con
		 *     km = k = 5, de 5 a 14 y a veces quedaba oscilando). */
		int32_t error = l->ref - medido;
		int quieto = (avance == 0 && l->ref == l->objetivo);
		if (!quieto) {
			l->asentar = LAZO_ASENTAR;
		} else if (l->asentar > 0) {
			l->asentar--;
		}
		if ((!quieto || l->asentar > 0) && labs(error) > 30) {
			l->integ += error * (quieto ? l->k : l->km) / 100;
			if (l->integ > LAZO_INTEG_MAX) {
				l->integ = LAZO_INTEG_MAX;
			} else if (l->integ < -LAZO_INTEG_MAX) {
				l->integ = -LAZO_INTEG_MAX;
			}
		}

		/* 4c. Proporcional: el servo se adelanta p/10 grados por grado de error, +-3 grados. */
		int32_t prop = error * l->p / 10;
		if (prop > 300) {
			prop = 300;
		} else if (prop < -300) {
			prop = -300;
		}

		/* 4d. Dither: +dither y -dither en ciclos alternados (25 Hz). */
		int32_t dith = ((ms / 20) & 1) ? l->dither : -l->dither;

		/* Servo segun el modelo absoluto, sin salir de 0..180. */
		l->servo = lazo_modelo(l, l->ref + l->integ + prop + dith) + l->comp;
		if (l->servo < 0) {
			l->servo = 0;
		} else if (l->servo > 18000) {
			l->servo = 18000;
		}
		servos[i].decimas = l->servo / 10;
		servo_aplicar(&servos[i]);

		/* Registro para analizar en la PC: eje, ms, objetivo, ref, medido, servo, comp e
		 * integ, en centesimas de grado. ~55 caracteres: 5 ms a 115200, entra en 20 ms. */
		if (lazo_log) {
			char linea[80];
			snprintf(linea, sizeof(linea), "L,%d,%lu,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
					 i, ms, l->objetivo, l->ref, medido, l->servo, l->comp, l->integ);
			enviar(linea);
		}
	}
	return aviso;
}

/**
 * @brief Le da un objetivo al lazo de un eje y, si estaba apagado, lo arranca sin saltos.
 *
 * Al arrancar, la rampa sale de donde esta el brazo (ref = medido) y comp e integ se sacan
 * del servo actual, para que el primer comando sea el mismo servo y no haya salto:
 * - x = servo - (b + g x medido): cuanto se aparta el servo del modelo.
 * - comp = x, limitado a +-juego (de que lado del juego esta el servo); sentido, su signo.
 * - integ = lo que sobra, pasado a grados de articulacion, limitado a +-LAZO_INTEG_MAX.
 * Si el servo esta apagado, primero lo enciende segun el modelo (servo_encender): x = 0.
 * Asi da lo mismo como se dejo el lazo (apagado, parada, servo movido a mano por consola).
 * Hace falta el cero: el guardado en el codigo, o el del homing cuando termina.
 * La escala vuelve a 1 (velocidad y aceleracion completas).
 * @param i eje: 0 hombro, 1 codo.
 * @param objetivo angulo pedido [centesimas de grado], de 0 a max.
 * @return NULL si arranco; si no, el texto del error (sin "ERROR: ").
 */
static const char *lazo_iniciar(int i, int32_t objetivo)
{
	lazo_t *l = &lazos[i];
	uint16_t raw;
	const char *iman;

	if (objetivo > l->max) {
		return "pasa del maximo del eje (lazos[].max, 180 grados)";
	}
	if (!l->activo) {
		if (!pote_con_cero[i]) {
			return "falta el cero: hace homing";
		}
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			return "el encoder no responde";
		}
		int32_t medido = pote_decimas(i, raw) * 10;
		if (!servos[i].activo) {
			const char *error = servo_encender(i, medido);
			if (error != NULL) {
				return error;
			}
		}
		int32_t x = servos[i].decimas * 10 - lazo_modelo(l, medido);
		int32_t comp = (x > l->juego) ? l->juego : (x < -l->juego) ? -l->juego : x;
		int32_t integ = (x - comp) * 10000 / l->g;
		if (integ > LAZO_INTEG_MAX) {
			integ = LAZO_INTEG_MAX;
		} else if (integ < -LAZO_INTEG_MAX) {
			integ = -LAZO_INTEG_MAX;
		}
		/* Si comp e integ no alcanzan para explicar donde esta el servo, el primer comando
		 * del lazo lo haria saltar: no se arranca. Pasa si el cero no corresponde (por ejemplo,
		 * un final que se leyo pulsado lejos de 0) o si el servo se puso a mano lejos del brazo. */
		if (labs(lazo_modelo(l, medido + integ) + comp - servos[i].decimas * 10) > 100) {
			return "el servo esta lejos de donde lo pondria el lazo (cero corrido?): no se arranca para no saltar";
		}
		l->comp = comp;
		l->integ = integ;
		l->sentido = (l->comp > 0) ? 1 : (l->comp < 0) ? -1 : 0;
		l->anterior = medido;
		l->saltos = 0;
		l->asentar = 0;
		l->ref = medido;
		l->servo = servos[i].decimas * 10;
		l->ref_f = l->ref;
		l->f1 = l->ref;
		l->f2 = l->ref;
		l->v = 0;
		lazo_ultimo = ms;
		l->activo = 1;
	}
	l->objetivo = objetivo;
	l->escala = 1.0f;
	return NULL;
}

/**
 * @brief Raiz cuadrada por Newton (sin libm). Para los tiempos de la rampa sobra.
 * @param x numero >= 0.
 * @return raiz de x.
 */
static float raiz(float x)
{
	float r = (x > 1.0f) ? x : 1.0f;
	if (x <= 0.0f) {
		return 0.0f;
	}
	for (int k = 0; k < 20; k++) {
		r = 0.5f * (r + x / r);
	}
	return r;
}

/**
 * @brief Tiempo que tarda la rampa trapezoidal en recorrer una distancia, saliendo y
 *        llegando quieta.
 *
 * Si alcanza la velocidad maxima (d >= v^2 / a): acelera v/a, va a v y frena v/a, en total
 * d/v + v/a. Si no, es un triangulo: 2 x raiz(d/a).
 * @param d distancia [grados].
 * @param v velocidad maxima [grados/s].
 * @param a aceleracion [grados/s2].
 * @return tiempo [s].
 */
static float rampa_tiempo(float d, float v, float a)
{
	if (d >= v * v / a) {
		return d / v + v / a;
	}
	return 2.0f * raiz(d / a);
}

/**
 * @brief Arranca el homing de un eje: el servo baja hacia el final de carrera hasta tocarlo.
 *
 * Si el final ya esta pulsado, pone el cero ahora y pasa directo a salir hasta 5 grados.
 * Si el servo esta apagado lo enciende segun el modelo, con el cero que habia (sin cero no
 * se sabe donde esta el brazo y al encenderlo saltaria: primero "servo <nombre> <angulo>").
 * El cero nuevo solo se acepta si queda a menos de HOMING_TOLERANCIA del guardado: un final
 * que se lee pulsado lejos de 0 es un falso contacto (paso con el hombro entre 40 y 55
 * grados) y tomarlo como cero hacia saltar el brazo al salir. Si de verdad cambio el cero
 * (se desarmo un eje), ponerlo a mano con "pote cero <nombre>" con el brazo en el final.
 * @param i eje: 0 hombro, 1 codo.
 * @return NULL si arranco; si no, el texto del error (sin "ERROR: ").
 */
static const char *homing_iniciar(int i)
{
	uint16_t raw;
	const char *iman;
	const char *error;

	if (!pcf_ok) {
		return "sin finales de carrera (el PCF8574 no responde): no hay homing; el lazo usa los ceros guardados";
	}
	if (!as5600_leer(pote_bus[i], &raw, &iman)) {
		return "el encoder no responde";
	}
	int32_t medido = pote_decimas(i, raw);	/* decimas, con el cero guardado */
	if (fin_pulsado[i] && pote_con_cero[i] && labs(medido) > HOMING_TOLERANCIA) {
		return "el final se lee pulsado lejos del cero guardado (falso contacto?): no se mueve nada";
	}
	if (!servos[i].activo) {
		if (!pote_con_cero[i]) {
			return "sin cero no se sabe donde esta el brazo: primero servo <nombre> <angulo>, cerca de donde esta";
		}
		error = servo_encender(i, medido * 10);
		if (error != NULL) {
			return error;
		}
	}
	lazos[i].activo = 0;
	homing_cuenta[i] = 0;
	homing_cero[i] = 0;		/* lo pone el final al tocarlo (finales_revisar) */
	/* Con el final ya pulsado, primero se abre hasta soltarlo y despues lo vuelve a buscar:
	 * el cero sale siempre de una pulsacion llegando desde el mismo lado. */
	homing[i] = fin_pulsado[i] ? 4 : 1;
	homing_rapido[i] = !fin_pulsado[i];	/* libre: primero lo busca rapido */
	return NULL;
}

/**
 * @brief Arranca el homing de un eje y arma el aviso para la consola.
 * @param i eje: 0 hombro, 1 codo.
 * @param resp donde se escribe el aviso (sin salto de linea al final).
 * @param tam tamano de resp.
 * @return 1 si arranco; 0 si dio error.
 */
static int homing_arrancar(int i, char *resp, int tam)
{
	const char *error = homing_iniciar(i);
	if (error != NULL) {
		snprintf(resp, tam, "homing %s: ERROR: %s", pote_nombre[i], error);
		return 0;
	}
	if (homing[i] == 1) {
		snprintf(resp, tam, "homing %s: buscando el final rapido (%d grados/s)", pote_nombre[i],
				 HOMING_PASO_RAPIDO * 5);
	} else {
		snprintf(resp, tam, "homing %s: final pulsado; abriendo hasta soltarlo y vuelve a buscarlo", pote_nombre[i]);
	}
	return 1;
}

/**
 * @brief Un ciclo del homing de los dos ejes (cada 20 ms, desde el loop).
 *
 * Estados (ver homing):
 * 1. Buscando: el servo baja 0,1 grado por ciclo (5 grados/s, sin encoder: todavia no hay
 *    cero) hasta que el SysTick ve el final pulsado 3 ms seguidos. Si el servo llega a 0
 *    sin tocarlo, error.
 * 2. Tocado: el servo queda quieto hasta que finales_revisar() confirma el pulsado (20 ms de
 *    antirrebote) y pone el cero. Si en 200 ms no se confirma y el pin volvio a 0, fue
 *    ruido: vuelve a buscar.
 * 3. Saliendo: el lazo lleva el eje a 5 grados en rampa. Si al llegar el final sigue
 *    pulsado, sigue subiendo de a 1 grado hasta que se suelta y se queda ahi; si no se suelta
 *    hasta HOMING_SALIDA_MAX (20 grados), error. El cero es el de la primera pulsacion.
 * Con "homing" de los dos, cuando el codo termina bien arranca el hombro. Si el codo se
 * corta (error, homing off, parada), el hombro no arranca.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int homing_actualizar(void)
{
	char resp[160];
	const char *error;
	int aviso = 0;

	if ((uint32_t)(ms - homing_ultimo) < 20) {
		return 0;
	}
	homing_ultimo = ms;

	/* "homing" de los dos: termino el codo (bien o con error): arranca el hombro igual. Solo
	 * "homing off" (que borra homing_hombro_despues) lo evita. */
	if (homing_hombro_despues && homing[1] == 0) {
		homing_hombro_despues = 0;
		resp[0] = '\r';
		resp[1] = '\n';
		homing_arrancar(0, resp + 2, sizeof(resp) - 2);
		enviar(resp);
		aviso = 1;
	}

	for (int i = 0; i < 2; i++) {
		resp[0] = '\0';
		switch (homing[i]) {
		case 4:
			/* Abriendose: sube 0,1 grado por ciclo mientras el final siga pulsado; ya suelto,
			 * HOMING_ABRE mas y pasa a buscarlo. homing_cuenta cuenta las decimas subidas. */
			if (!fin_pulsado[i] && fin_alto[i] == 0) {
				if (homing_cuenta[i] < HOMING_ABRE_MAX) {
					homing_cuenta[i] = HOMING_ABRE_MAX;		/* desde aca cuenta lo de despues de soltar */
				}
				if (homing_cuenta[i] >= HOMING_ABRE_MAX + HOMING_ABRE) {
					homing[i] = 1;
					homing_cuenta[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: final suelto; buscandolo despacio a 5 grados/s",
							 pote_nombre[i]);
					break;
				}
			} else if (homing_cuenta[i] >= HOMING_ABRE_MAX) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el final no se solto subiendo %d grados",
						 pote_nombre[i], HOMING_ABRE_MAX / 10);
				break;
			}
			if (servos[i].decimas >= 1800) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el servo llego a 180 abriendose", pote_nombre[i]);
				break;
			}
			servos[i].decimas++;
			servo_aplicar(&servos[i]);
			homing_cuenta[i]++;
			break;

		case 1:
			/* fin_pulsado tambien: si el antirrebote ya lo confirmo, fin_alto volvio a 0. */
			if (fin_alto[i] >= 2 || fin_pulsado[i]) {
				if (homing_rapido[i]) {
					/* Tocado en la busqueda rapida: no da el cero. Se abre y lo busca despacio. */
					homing_rapido[i] = 0;
					homing[i] = 4;
					homing_cuenta[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: tocado rapido; abriendo para buscarlo despacio",
							 pote_nombre[i]);
				} else {
					homing[i] = 2;
					homing_cuenta[i] = 0;
				}
			} else if (servos[i].decimas == 0) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el servo llego a 0 sin tocar el final",
						 pote_nombre[i]);
			} else {
				int paso = homing_rapido[i] ? HOMING_PASO_RAPIDO : 1;
				servos[i].decimas = (servos[i].decimas > paso) ? servos[i].decimas - paso : 0;
				servo_aplicar(&servos[i]);
			}
			break;

		case 2:
			if (fin_pulsado[i] && homing_cero[i]) {
				error = lazo_iniciar(i, HOMING_SALIDA);
				if (error != NULL) {
					homing[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: %s", pote_nombre[i], error);
				} else {
					homing[i] = 3;
					homing_cuenta[i] = 0;
				}
			} else if (++homing_cuenta[i] >= 10 && fin_alto[i] == 0 && !fin_pulsado[i]) {
				homing[i] = 1;		/* fue ruido: seguir buscando */
			}
			break;

		case 3:
			if (!lazos[i].activo) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: se apago el lazo al salir", pote_nombre[i]);
			} else if (fin_pulsado[i]) {
				/* Todavia pulsado: si ya llego al objetivo, se corre 1 grado mas, hasta que se
				 * suelte (como mucho HOMING_SALIDA_MAX). El cero no cambia: es el de la
				 * primera pulsacion. */
				if (lazos[i].ref != lazos[i].objetivo) {
					break;
				}
				if (lazos[i].objetivo + 100 <= HOMING_SALIDA_MAX) {
					lazos[i].objetivo += 100;
				} else {
					homing[i] = 0;
					lazos[i].activo = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el final no se solto hasta %d grados",
							 pote_nombre[i], HOMING_SALIDA_MAX / 100);
				}
			} else if (lazos[i].objetivo > HOMING_SALIDA || lazos[i].ref == lazos[i].objetivo) {
				/* Suelto: en 5 grados, o donde se solto si hizo falta pasar de 5. */
				if (lazos[i].objetivo > HOMING_SALIDA) {
					lazos[i].objetivo = lazos[i].ref;
					lazos[i].ref_f = lazos[i].ref;
					lazos[i].f1 = lazos[i].ref;
					lazos[i].f2 = lazos[i].ref;
					lazos[i].v = 0;
				}
				homing[i] = 0;
				char t[12];
				texto_decimas(t, lazos[i].ref / 10);
				snprintf(resp, sizeof(resp), "\r\nhoming %s: listo, en %s grados con el lazo activo",
						 pote_nombre[i], t);
			}
			break;

		default:
			break;
		}
		if (resp[0] != '\0') {
			enviar(resp);
			aviso = 1;
		}
	}
	return aviso;
}

/* ======================================================================== COMANDOS */

/**
 * @brief help: lista los comandos.
 */
static void cmd_help(void)
{
	enviar("help                              esta lista\r\n");
	enviar("led [on|off]                      prende o apaga el LED; sin dato, su estado\r\n");
	enviar("servo                             estado de los servos\r\n");
	enviar("servo <nombre> <0..180>           va a ese angulo acelerando y frenando (rampa)\r\n");
	enviar("servo vel <1..90> | acel <1..255> velocidad [grados/s] (10) y aceleracion [grados/s2] (20)\r\n");
	enviar("servo <nombre> off                apaga el PWM del servo\r\n");
	enviar("servo <nombre> pulso <min> <max>  pulso en us para 0 y 180 grados\r\n");
	enviar("servo <nombre> invertir           da vuelta el sentido (con el servo apagado)\r\n");
	enviar("servo hz <50..330>                frecuencia del PWM de los servos (de fabrica 50)\r\n");
	enviar("nombres: hombro, codo, gripper\r\n");
	enviar("pote                              angulo de los encoders AS5600\r\n");
	enviar("pote live                         angulo cada 100 ms, cualquier tecla corta\r\n");
	enviar("pote cero <hombro|codo>           la posicion actual pasa a ser 0 grados\r\n");
	enviar("i2c                               diagnostico de los buses I2C\r\n");
	enviar("fin                               estado de los finales de carrera\r\n");
	enviar("lazo                              estado del control angular\r\n");
	enviar("lazo <hombro|codo> <0..180>       lleva el eje a ese angulo en rampa\r\n");
	enviar("lazo <hombro|codo> off            apaga el lazo (el servo queda quieto)\r\n");
	enviar("lazo <hombro|codo> vel <1..60>    velocidad maxima en grados/s\r\n");
	enviar("lazo <hombro|codo> acel <1..200>  aceleracion y frenado en grados/s2\r\n");
	enviar("lazo <hombro|codo> k <0..20>      correccion lenta al llegar, % del error por ciclo\r\n");
	enviar("lazo <hombro|codo> km <0..20>     correccion lenta en marcha, % del error por ciclo\r\n");
	enviar("lazo <hombro|codo> p <0..30>      proporcional, decimas por grado de error\r\n");
	enviar("lazo <hombro|codo> juego <0..50>  juego a compensar, decimas de grado\r\n");
	enviar("lazo <hombro|codo> dither <0..20> vibracion contra el rozamiento, decimas\r\n");
	enviar("lazo suave <0..500>               arranque y frenado en S, ms (0 = sin suavizar)\r\n");
	enviar("lazo log on|off                   cada 20 ms: L,eje,ms,objetivo,ref,medido,servo,comp,integ\r\n");
	enviar("mover <hombro> <codo>             los dos ejes a la vez (0..180), llegan juntos\r\n");
	enviar("homing [hombro|codo]              busca el final, pone el cero y queda en 5 grados\r\n");
	enviar("homing off                        corta el homing (el servo queda donde esta)\r\n");
	enviar("pos                               posicion de la punta en mm (cinematica directa)\r\n");
	enviar("ir <x> <y>                        lleva la punta en linea recta a (x, y) mm\r\n");
	enviar("ir libre <x> <y>                  a (x, y) mm girando los dos ejes juntos (arco, no recta)\r\n");
	enviar("ir vel <5..100> | acel <10..255>  velocidad [mm/s] y aceleracion [mm/s2] de ir\r\n");
	enviar("ir off                            corta el recorrido (los ejes quedan donde estan)\r\n");
	enviar("mot                               posicion de los motores del extremo y finales\r\n");
	enviar("mot igual|opuesto [+|-] [ms]      al 100 % (2 s): igual + baja, opuesto + gira horario\r\n");
	enviar("mot homing                        finales axial y de giro; termina recto (0) y 5 mm abajo\r\n");
	enviar("mot sube|baja <mm>                desplaza la barra (0.1..100 mm, de a 0.12), sin limites\r\n");
	enviar("mot paso sube|baja|horario|antihorario [n]  n ranuras (1), los dos motores juntos\r\n");
	enviar("mot vel <1..70>                   velocidad de mot paso [flancos/s] (30)\r\n");
	enviar("mot ajuste <pwm0> <kv> <kp>       control de mot paso (300 7 120)\r\n");
	enviar("mot log on|off                    M,ms,ref,A,B,potA,potB cada 10 ms durante mot paso\r\n");
	enviar("mot live                          flancos y pin de cada KY cada 100 ms, cualquier tecla corta\r\n");
	enviar("mot giro <-720..720>              gripper a ese angulo [grados, + horario, de a 6]\r\n");
	enviar("mot cero                          posicion de los dos motores en 0 (gripper en su 0)\r\n");
	enviar("mot off                           suelta los dos motores\r\n");
	enviar("tof                               distancia de los dos TOF200C [mm] (reinicia los caidos)\r\n");
	enviar("tof live                          la misma linea cada 100 ms, cualquier tecla corta\r\n");
}

/**
 * @brief led [on|off]: prende o apaga el LED de PC13 y responde el estado que quedo.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_led(int argc, const char *const *argv)
{
	if (argc == 2 && strcmp(argv[1], "on") == 0) {
		GPIOC->BSRR = GPIO_BSRR_BR13;	/* LED activo en bajo: pin en 0 = prendido */
	} else if (argc == 2 && strcmp(argv[1], "off") == 0) {
		GPIOC->BSRR = GPIO_BSRR_BS13;
	} else if (argc != 1) {
		enviar("ERROR: uso: led [on|off]\r\n");
		return;
	}
	/* Responde el estado que quedo (lee el pin, no lo que se pidio). */
	if (GPIOC->ODR & GPIO_ODR_OD13) {
		enviar("led=off\r\n");
	} else {
		enviar("led=on\r\n");
	}
}

/**
 * @brief servo: mueve, apaga o configura un servo, o lista los tres.
 *
 * - servo                           -> una linea por servo con su estado y su pulso.
 * - servo <nombre> <0..180>         -> va al angulo en rampa trapezoidal (servo_vel,
 *                                      servo_acel): "codo: 60.0 -> 90 a 10 grados/s, llega
 *                                      en 3.5 s". Hombro y codo apagados se encienden donde
 *                                      esta el brazo segun el encoder; el gripper apagado
 *                                      va directo (no tiene encoder).
 * - servo vel <1..90> / acel <1..255> -> rampa de los tres servos.
 * - servo <nombre> off              -> nombre=off
 * - servo <nombre> pulso <min> <max> -> nombre: pulso min-max us. Si el servo estaba
 *                                      activo, se reaplica su angulo con el pulso nuevo.
 * - servo <nombre> invertir          -> da vuelta el sentido del servo (solo con el servo
 *                                      apagado, para que no salte al angulo espejo).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_servo(int argc, const char *const *argv)
{
	char resp[112];
	servo_t *s = NULL;
	int angulo, us_min, us_max;

	/* servo: listar los tres */
	if (argc == 1) {
		for (int i = 0; i < 3; i++) {
			const char *sentido = servos[i].invertido ? "invertido" : "directo";
			if (servos[i].activo && srv_rampa[i]) {
				snprintf(resp, sizeof(resp), "%s=%d.%d yendo a %d.%d (pulso %d-%d us, %s)\r\n", servos[i].nombre,
						 servos[i].decimas / 10, servos[i].decimas % 10, srv_obj[i] / 10, srv_obj[i] % 10,
						 servos[i].us_min, servos[i].us_max, sentido);
			} else if (servos[i].activo) {
				snprintf(resp, sizeof(resp), "%s=%d.%d (pulso %d-%d us, %s)\r\n", servos[i].nombre,
						 servos[i].decimas / 10, servos[i].decimas % 10, servos[i].us_min, servos[i].us_max,
						 sentido);
			} else {
				snprintf(resp, sizeof(resp), "%s=off (pulso %d-%d us, %s)\r\n", servos[i].nombre,
						 servos[i].us_min, servos[i].us_max, sentido);
			}
			enviar(resp);
		}
		return;
	}

	/* servo hz <50..330>: frecuencia del PWM de los tres servos. El timer cuenta de a 1 us,
	 * asi que el periodo es ARR + 1 us; el ancho del pulso no cambia. Con la precarga de ARR,
	 * el periodo nuevo arranca en el ciclo siguiente (sin pulsos cortados). */
	if (argc == 3 && strcmp(argv[1], "hz") == 0) {
		if (!leer_entero(argv[2], 50, 330, &angulo)) {
			enviar("ERROR: la frecuencia va de 50 a 330 Hz\r\n");
			return;
		}
		TIM3->ARR = 1000000 / angulo - 1;
		TIM4->ARR = 1000000 / angulo - 1;
		snprintf(resp, sizeof(resp), "PWM de los servos: %d Hz (periodo %lu us)\r\n", angulo, TIM3->ARR + 1);
		enviar(resp);
		return;
	}

	/* servo vel <1..90> | servo acel <1..255>: rampa de "servo <nombre> <angulo>", los tres. */
	if (argc == 3 && (strcmp(argv[1], "vel") == 0 || strcmp(argv[1], "acel") == 0)) {
		int vel = (argv[1][0] == 'v');
		if (!leer_entero(argv[2], 1, vel ? 90 : 255, &angulo)) {
			enviar(vel ? "ERROR: la velocidad va de 1 a 90 grados/s\r\n" : "ERROR: la aceleracion va de 1 a 255 grados/s2\r\n");
			return;
		}
		if (vel) {
			servo_vel = angulo;
		} else {
			servo_acel = angulo;
		}
		snprintf(resp, sizeof(resp), "servo: vel=%d grados/s acel=%d grados/s2\r\n", servo_vel, servo_acel);
		enviar(resp);
		return;
	}

	/* Buscar el servo por nombre. */
	for (int i = 0; i < 3; i++) {
		if (strcmp(argv[1], servos[i].nombre) == 0) {
			s = &servos[i];
		}
	}
	if (s == NULL) {
		enviar("ERROR: servo desconocido (hombro, codo, gripper)\r\n");
		return;
	}

	/* Hombro y codo pueden estar manejados por su lazo (el gripper no tiene). */
	int idx = s - servos;
	int con_lazo = (idx < 2) && lazos[idx].activo;

	/* servo <nombre> off: apaga el PWM y, si lo tenia, tambien el lazo. */
	if (argc == 3 && strcmp(argv[2], "off") == 0) {
		s->tim->CCER &= ~s->habilitar;
		s->activo = 0;
		if (idx < 2) {
			lazos[idx].activo = 0;
			homing[idx] = 0;
		}
		snprintf(resp, sizeof(resp), "%s=off\r\n", s->nombre);
		enviar(resp);
		return;
	}

	/* servo <nombre> <0..180>: con rampa (servo_rampa_ciclo), sin saltar. */
	if (argc == 3 && strcmp(argv[2], "invertir") != 0) {
		if (con_lazo || (idx < 2 && homing[idx])) {
			enviar("ERROR: ese servo lo maneja el lazo o el homing; apagalo con lazo <nombre> off\r\n");
			return;
		}
		if (!leer_entero(argv[2], 0, 180, &angulo)) {
			enviar("ERROR: el angulo va de 0 a 180\r\n");
			return;
		}
		/* Gripper: sin rampa, el pulso cambia al instante (pedido del usuario). */
		if (idx == 2) {
			srv_rampa[idx] = 0;
			s->decimas = angulo * 10;
			servo_aplicar(s);
			snprintf(resp, sizeof(resp), "%s: %d (directo)\r\n", s->nombre, angulo);
			enviar(resp);
			return;
		}
		/* Punto de partida de la rampa: donde esta el servo. Si esta apagado, hombro y codo
		 * se encienden donde esta el brazo segun su encoder (servo_encender). */
		if (!s->activo) {
			uint16_t raw;
			const char *iman;
			if (!as5600_leer(pote_bus[idx], &raw, &iman)) {
				enviar("ERROR: el encoder no responde: no se enciende para no saltar\r\n");
				return;
			}
			const char *error = servo_encender(idx, pote_decimas(idx, raw) * 10);
			if (error != NULL) {
				snprintf(resp, sizeof(resp), "ERROR: %s\r\n", error);
				enviar(resp);
				return;
			}
		}
		if (!srv_rampa[idx]) {
			srv_pos[idx] = s->decimas;		/* si ya iba en rampa, sigue con su velocidad */
			srv_v[idx] = 0;
		}
		srv_obj[idx] = angulo * 10;
		srv_rampa[idx] = 1;
		servo_aplicar(s);
		char t[12], tt[12];
		texto_decimas(t, (int32_t)(srv_pos[idx] + 0.5f));
		float d = srv_obj[idx] - srv_pos[idx];
		texto_decimas(tt, (int32_t)(10.0f * rampa_tiempo(((d < 0) ? -d : d) / 10.0f, servo_vel, servo_acel) + 0.5f));
		snprintf(resp, sizeof(resp), "%s: %s -> %d a %d grados/s, llega en %s s\r\n", s->nombre, t, angulo,
				 servo_vel, tt);
		enviar(resp);
		return;
	}

	/* servo <nombre> invertir */
	if (argc == 3 && strcmp(argv[2], "invertir") == 0) {
		if (s->activo) {
			enviar("ERROR: primero apaga el servo (servo <nombre> off)\r\n");
			return;
		}
		s->invertido = !s->invertido;
		snprintf(resp, sizeof(resp), "%s: %s\r\n", s->nombre, s->invertido ? "invertido" : "directo");
		enviar(resp);
		return;
	}

	/* servo <nombre> pulso <min> <max> */
	if (argc == 5 && strcmp(argv[2], "pulso") == 0) {
		if (!leer_entero(argv[3], 300, 2700, &us_min) || !leer_entero(argv[4], 300, 2700, &us_max)
				|| us_min >= us_max) {
			enviar("ERROR: pulso entre 300 y 2700 us, con min < max\r\n");
			return;
		}
		s->us_min = us_min;
		s->us_max = us_max;
		if (s->activo) {
			servo_aplicar(s);
		}
		snprintf(resp, sizeof(resp), "%s: pulso %d-%d us\r\n", s->nombre, s->us_min, s->us_max);
		enviar(resp);
		return;
	}

	enviar("ERROR: uso: servo [<nombre> <0..180> | <nombre> off | <nombre> invertir | <nombre> pulso <min> <max>]\r\n");
}

/**
 * @brief pote [live | cero <nombre>]: lee los dos encoders AS5600.
 *
 * Los angulos se informan respecto del cero de cada encoder, de -180.0 a +179.9 grados.
 * - pote: una linea por encoder, con la lectura cruda, el angulo y el estado del iman:
 *   hombro: raw=1234 angulo=-12.3 iman=OK
 * - pote live: cada 100 ms una linea con los dos angulos, hasta que llega cualquier
 *   tecla (que se descarta):  hombro=-12.3 OK   codo=45.2 OK
 * - pote cero <nombre>: la posicion actual de ese encoder pasa a ser 0 grados.
 * - Si un sensor no responde, en su lugar aparece ERROR.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_pote(int argc, const char *const *argv)
{
	uint16_t raw;
	const char *iman;
	int32_t d;
	char resp[64];

	/* pote */
	if (argc == 1) {
		for (int i = 0; i < 2; i++) {
			if (as5600_leer(pote_bus[i], &raw, &iman)) {
				d = pote_decimas(i, raw);
				snprintf(resp, sizeof(resp), "%s: raw=%u angulo=%s%ld.%ld iman=%s\r\n", pote_nombre[i],
						 raw, (d < 0) ? "-" : "", labs(d) / 10, labs(d) % 10, iman);
			} else {
				snprintf(resp, sizeof(resp), "%s: ERROR: no responde\r\n", pote_nombre[i]);
			}
			enviar(resp);
		}
		return;
	}

	/* pote live: se queda aca hasta que llegue un byte por la UART. */
	if (argc == 2 && strcmp(argv[1], "live") == 0) {
		enviar("pote live: cualquier tecla para salir\r\n");
		uint32_t t = ms;
		while (rx_leer == rx_escribir) {
			/* Los finales de carrera y los lazos se siguen atendiendo mientras se imprime. */
			int aviso = parada_revisar();
			aviso |= finales_revisar();
			aviso |= homing_actualizar();
			aviso |= lazo_actualizar();
			aviso |= mot_actualizar();
			if (aviso) {
				enviar("\r\n");
			}
			if ((uint32_t)(ms - t) < 100) {
				continue;
			}
			t += 100;
			for (int i = 0; i < 2; i++) {
				if (as5600_leer(pote_bus[i], &raw, &iman)) {
					d = pote_decimas(i, raw);
					snprintf(resp, sizeof(resp), "%s=%s%ld.%ld %s   ", pote_nombre[i],
							 (d < 0) ? "-" : "", labs(d) / 10, labs(d) % 10, iman);
				} else {
					snprintf(resp, sizeof(resp), "%s=ERROR   ", pote_nombre[i]);
				}
				enviar(resp);
			}
			enviar("\r\n");
		}
		rx_leer = (rx_leer + 1) & (RX_TAM - 1);	/* descartar la tecla que corto */
		return;
	}

	/* pote cero <nombre> */
	if (argc == 3 && strcmp(argv[1], "cero") == 0) {
		for (int i = 0; i < 2; i++) {
			if (strcmp(argv[2], pote_nombre[i]) == 0) {
				if (!as5600_leer(pote_bus[i], &raw, &iman)) {
					snprintf(resp, sizeof(resp), "%s: ERROR: no responde\r\n", pote_nombre[i]);
				} else {
					pote_cero[i] = raw;
					pote_con_cero[i] = 1;
					snprintf(resp, sizeof(resp), "%s: cero en raw=%u\r\n", pote_nombre[i], raw);
				}
				enviar(resp);
				return;
			}
		}
		enviar("ERROR: encoder desconocido (hombro, codo)\r\n");
		return;
	}

	enviar("ERROR: uso: pote [live | cero <hombro|codo>]\r\n");
}

/**
 * @brief fin: estado de los finales de carrera, ya filtrado del rebote.
 *
 * Responde: hombro=libre codo=pulsado axial=libre giro=libre (los dos ultimos son los
 * del extremo, PB12 y PB0). Sin el PCF8574, hombro y codo dicen "sin PCF8574".
 */
static void cmd_fin(void)
{
	char resp[112];
	const char *t[2];
	for (int i = 0; i < 2; i++) {
		t[i] = !pcf_ok ? "sin PCF8574" : fin_pulsado[i] ? "pulsado" : "libre";
	}
	snprintf(resp, sizeof(resp), "%s=%s %s=%s axial=%s giro=%s\r\n",
			 pote_nombre[0], t[0], pote_nombre[1], t[1],
			 ext_fin[0] ? "pulsado" : "libre", ext_fin[1] ? "pulsado" : "libre");
	enviar(resp);
}

/**
 * @brief lazo: control angular de hombro o codo con el encoder, de a un eje.
 *
 * - lazo                       -> una linea por eje:
 *                                 hombro: on objetivo=45.0 ref=30.1 medido=29.8 servo=97.3 vel=10
 * - lazo <nombre> <3..max>     -> lleva la articulacion a ese angulo en rampa (desde 3 para
 *                                 no pisar el final, que es 0 y dispara la parada; max: hombro
 *                                 145, codo 170). Si el lazo estaba apagado, arranca desde donde
 *                                 esta el brazo, sin saltos; si el servo estaba apagado, lo
 *                                 enciende segun el modelo (ver lazo_iniciar).
 * - lazo <nombre> off          -> apaga el lazo; el servo queda quieto donde esta.
 * - lazo <nombre> vel <1..60>  -> velocidad maxima en grados/s (de fabrica 10).
 * - lazo <nombre> acel <1..200> -> aceleracion y frenado en grados/s2 (de fabrica 20).
 * - lazo <nombre> k <0..20>    -> correccion lenta, % del error por ciclo (de fabrica 2).
 * - lazo <nombre> p <0..30>    -> proporcional, decimas por grado de error (de fabrica 0).
 * - lazo <nombre> juego <0..50> -> juego a compensar, en decimas de grado de servo.
 * - lazo <nombre> dither <0..20> -> vibracion contra el rozamiento, en decimas (de fabrica 0).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_lazo(int argc, const char *const *argv)
{
	char resp[96];
	char t1[12], t2[12], t3[12], t4[12];
	int i, valor;

	/* lazo: estado de los dos */
	if (argc == 1) {
		for (i = 0; i < 2; i++) {
			lazo_t *l = &lazos[i];
			if (!l->activo) {
				snprintf(resp, sizeof(resp), "%s: off", pote_nombre[i]);
			} else {
				texto_decimas(t1, l->objetivo / 10);
				texto_decimas(t2, l->ref / 10);
				texto_decimas(t3, l->anterior / 10);
				texto_decimas(t4, l->servo / 10);
				snprintf(resp, sizeof(resp), "%s: on objetivo=%s ref=%s medido=%s servo=%s", pote_nombre[i],
						 t1, t2, t3, t4);
			}
			enviar(resp);
			snprintf(resp, sizeof(resp), " vel=%d acel=%d k=%d km=%d p=%d juego=%d dither=%d\r\n",
					 l->vel, l->acel, l->k, l->km, l->p, l->juego / 10, l->dither / 10);
			enviar(resp);
		}
		return;
	}

	/* lazo log on|off */
	if (argc == 3 && strcmp(argv[1], "log") == 0) {
		if (strcmp(argv[2], "on") == 0) {
			lazo_log = 1;
			enviar("log on: L,eje,ms,objetivo,ref,medido,servo,comp,integ (centesimas de grado)\r\n");
		} else if (strcmp(argv[2], "off") == 0) {
			lazo_log = 0;
			enviar("log off\r\n");
		} else {
			enviar("ERROR: uso: lazo log on|off\r\n");
		}
		return;
	}

	/* lazo suave <0..500>: suavizado en S de la referencia, para los dos ejes. */
	if (argc == 3 && strcmp(argv[1], "suave") == 0) {
		if (!leer_entero(argv[2], 0, 500, &valor)) {
			enviar("ERROR: uso: lazo suave <0..500> (ms; 0 = sin suavizar)\r\n");
			return;
		}
		lazo_suave = valor;
		snprintf(resp, sizeof(resp), "lazo: suave=%d ms\r\n", lazo_suave);
		enviar(resp);
		return;
	}

	/* Buscar la articulacion. */
	for (i = 0; i < 2 && strcmp(argv[1], pote_nombre[i]) != 0; i++) {
	}
	if (i == 2) {
		enviar("ERROR: eje desconocido (hombro, codo)\r\n");
		return;
	}
	lazo_t *l = &lazos[i];

	/* lazo <nombre> off */
	if (argc == 3 && strcmp(argv[2], "off") == 0) {
		tray.activo = 0;
		l->activo = 0;
		homing[i] = 0;
		snprintf(resp, sizeof(resp), "%s: lazo off\r\n", pote_nombre[i]);
		enviar(resp);
		return;
	}

	/* lazo <nombre> vel | acel | k | p | juego | dither <valor> */
	if (argc == 4) {
		if (strcmp(argv[2], "vel") == 0 && leer_entero(argv[3], 1, 60, &valor)) {
			l->vel = valor;
		} else if (strcmp(argv[2], "acel") == 0 && leer_entero(argv[3], 1, 200, &valor)) {
			l->acel = valor;
		} else if (strcmp(argv[2], "k") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->k = valor;
		} else if (strcmp(argv[2], "km") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->km = valor;
		} else if (strcmp(argv[2], "p") == 0 && leer_entero(argv[3], 0, 30, &valor)) {
			l->p = valor;
		} else if (strcmp(argv[2], "juego") == 0 && leer_entero(argv[3], 0, 50, &valor)) {
			l->juego = valor * 10;		/* decimas -> centesimas */
		} else if (strcmp(argv[2], "dither") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->dither = valor * 10;
		} else {
			enviar("ERROR: vel 1..60 grados/s | acel 1..200 grados/s2 | k 0..20 % | km 0..20 % | p 0..30 | juego 0..50 decimas | dither 0..20 decimas\r\n");
			return;
		}
		snprintf(resp, sizeof(resp), "%s: vel=%d acel=%d k=%d km=%d p=%d juego=%d dither=%d (decimas)\r\n",
				 pote_nombre[i], l->vel, l->acel, l->k, l->km, l->p, l->juego / 10, l->dither / 10);
		enviar(resp);
		return;
	}

	/* lazo <nombre> <0..180> */
	if (argc == 3) {
		if (!leer_entero(argv[2], 0, 180, &valor)) {
			enviar("ERROR: el angulo va de 0 a 180\r\n");
			return;
		}
		if (homing[i]) {
			enviar("ERROR: ese eje esta haciendo homing (homing off para cortarlo)\r\n");
			return;
		}
		tray.activo = 0;	/* un eje solo corta el recorrido en linea recta */
		const char *error = lazo_iniciar(i, valor * 100);
		if (error != NULL) {
			snprintf(resp, sizeof(resp), "ERROR: %s\r\n", error);
			enviar(resp);
			return;
		}
		texto_decimas(t1, l->ref / 10);
		snprintf(resp, sizeof(resp), "%s: lazo hacia %d desde %s a %d grados/s\r\n",
				 pote_nombre[i], valor, t1, l->vel);
		enviar(resp);
		return;
	}

	enviar("ERROR: uso: lazo [<nombre> <3..170> | <nombre> off | <nombre> vel|k|juego|dither <valor> | log on|off]\r\n");
}

static void mover_ejes(const int32_t ang[2], const char *quien);

/**
 * @brief mover <hombro> <codo>: mueve los dos ejes a la vez, con sus lazos, y hace que
 *        lleguen juntos.
 *
 * Cada eje usa su rampa (vel y acel). El que tardaria menos se hace mas lento: si se
 * multiplican vel y acel por s, la rampa recorre s veces la distancia en el mismo tiempo.
 * Entonces se busca la distancia D que el eje rapido recorreria, con su vel y acel
 * completas, en el tiempo T del lento, y s = d / D:
 * - si T >= 2 v / a (llega a vel): D = v (T - v / a);
 * - si no (triangulo):             D = a T^2 / 4.
 * Angulos desde 3 hasta el max de cada eje (hombro 145, codo 170). Los lazos que estaban
 * apagados arrancan como con "lazo" (y encienden su servo si hace falta).
 * Responde: mover: hombro 30.0 -> 60, codo 30.0 -> 90, llegan en 4.6 s
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_mover(int argc, const char *const *argv)
{
	int ang[2];

	if (argc != 3 || !leer_entero(argv[1], 0, 180, &ang[0]) || !leer_entero(argv[2], 0, 180, &ang[1])) {
		enviar("ERROR: uso: mover <hombro 0..180> <codo 0..180>\r\n");
		return;
	}
	int32_t q[2] = {ang[0] * 100, ang[1] * 100};
	mover_ejes(q, "mover");
}

/**
 * @brief Lleva los dos ejes a la vez a sus angulos, con sus lazos, para que lleguen juntos
 *        (lo que hace "mover"; ver cmd_mover). Lo usan "mover" e "ir libre".
 * @param ang angulo de cada eje [centesimas de grado del lazo].
 * @param quien nombre del comando para la respuesta ("mover" o "ir libre").
 */
static void mover_ejes(const int32_t ang[2], const char *quien)
{
	char resp[112];
	char t1[12], t2[12], o1[12], o2[12];
	float d[2], t[2];
	const char *error;

	/* Revisar los dos antes de arrancar ninguno, para no mover uno solo. */
	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			enviar("ERROR: hay un eje haciendo homing\r\n");
			return;
		}
		if (ang[i] > lazos[i].max || ang[i] < 0) {
			snprintf(resp, sizeof(resp), "ERROR: el %s llega hasta %d\r\n", pote_nombre[i], lazos[i].max / 100);
			enviar(resp);
			return;
		}
		if (!lazos[i].activo && !pote_con_cero[i]) {
			snprintf(resp, sizeof(resp), "ERROR: %s sin cero (homing)\r\n", pote_nombre[i]);
			enviar(resp);
			return;
		}
	}
	tray.activo = 0;
	for (int i = 0; i < 2; i++) {
		error = lazo_iniciar(i, ang[i]);
		if (error != NULL) {
			lazos[0].activo = 0;	/* que no quede uno solo andando */
			lazos[1].activo = 0;
			snprintf(resp, sizeof(resp), "ERROR: %s: %s\r\n", pote_nombre[i], error);
			enviar(resp);
			return;
		}
		float falta = lazos[i].objetivo - lazos[i].ref_f;
		d[i] = ((falta < 0) ? -falta : falta) / 100.0f;
		t[i] = rampa_tiempo(d[i], lazos[i].vel, lazos[i].acel);
	}

	/* El eje mas rapido se escala para llegar en el tiempo del lento. */
	int lento = (t[0] >= t[1]) ? 0 : 1;
	int rapido = 1 - lento;
	float T = t[lento];
	float v = lazos[rapido].vel;
	float a = lazos[rapido].acel;
	if (d[rapido] > 0.0f && t[rapido] < T) {
		float D = (T >= 2.0f * v / a) ? v * (T - v / a) : a * T * T / 4.0f;
		lazos[rapido].escala = d[rapido] / D;
	}

	texto_decimas(t1, lazos[0].ref / 10);
	texto_decimas(t2, lazos[1].ref / 10);
	texto_decimas(o1, ang[0] / 10);
	texto_decimas(o2, ang[1] / 10);
	snprintf(resp, sizeof(resp), "%s: hombro %s -> %s, codo %s -> %s, llegan en %d.%d s\r\n",
			 quien, t1, o1, t2, o2, (int)(T * 10) / 10, (int)(T * 10) % 10);
	enviar(resp);
}

/**
 * @brief homing [hombro|codo|off]: busca el final de carrera, pone el cero y deja el eje en
 *        5 grados con el lazo activo.
 *
 * - homing          -> los dos ejes: primero el codo y, cuando termina bien, el hombro (asi
 *                      el codo ya esta recogido cuando se mueve el hombro).
 * - homing <nombre> -> solo ese eje.
 * - homing off      -> corta el homing de los dos; los servos quedan donde estan.
 * Corre en segundo plano (desde el loop): la consola sigue andando y avisa al terminar.
 * Los servos apagados se encienden segun el modelo (ver homing_iniciar).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_homing(int argc, const char *const *argv)
{
	char resp[128];
	int eje;

	homing_hombro_despues = 0;
	tray.activo = 0;
	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		for (int i = 0; i < 2; i++) {
			if (homing[i]) {
				homing[i] = 0;
				lazos[i].activo = 0;
			}
		}
		enviar("homing off\r\n");
		return;
	}
	if (argc == 2) {
		for (eje = 0; eje < 2 && strcmp(argv[1], pote_nombre[eje]) != 0; eje++) {
		}
		if (eje == 2) {
			enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
			return;
		}
	} else if (argc == 1) {
		eje = 1;	/* los dos: primero el codo */
	} else {
		enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
		return;
	}

	if (homing_arrancar(eje, resp, sizeof(resp) - 2) && argc == 1) {
		homing_hombro_despues = 1;
		strcat(resp, " (despues el hombro)");
	}
	strcat(resp, "\r\n");
	enviar(resp);
}

/**
 * @brief i2c: diagnostico de los dos buses. Una linea por bus:
 *
 * I2C2: SCL=1 SDA=1 BUSY=0 responde: 0x36
 * - SCL y SDA: nivel real de los pines. En reposo los dos tienen que estar en 1; un 0
 *   indica pull-up faltante, cable a GND o sensor sin alimentar.
 * - BUSY=1 en reposo: el periferico quedo trabado.
 * - responde: direcciones que contestaron (el AS5600 es 0x36); "nada" si ninguna.
 */
static void cmd_i2c(void)
{
	I2C_TypeDef *bus[2] = {I2C1, I2C2};
	const char *nombre[2] = {"I2C1", "I2C2"};
	uint32_t pin_scl[2] = {GPIO_IDR_ID8, GPIO_IDR_ID10};	/* I2C1: PB8, I2C2: PB10 */
	uint32_t pin_sda[2] = {GPIO_IDR_ID9, GPIO_IDR_ID3};		/* I2C1: PB9, I2C2: PB3 */
	char resp[64];

	for (int i = 0; i < 2; i++) {
		snprintf(resp, sizeof(resp), "%s: SCL=%d SDA=%d BUSY=%d responde:", nombre[i],
				 (GPIOB->IDR & pin_scl[i]) ? 1 : 0, (GPIOB->IDR & pin_sda[i]) ? 1 : 0,
				 (bus[i]->SR2 & I2C_SR2_BUSY) ? 1 : 0);
		enviar(resp);

		int alguno = 0;
		for (uint8_t dir = 0x08; dir < 0x78; dir++) {	/* direcciones validas de 7 bits */
			if (i2c_probar(bus[i], dir)) {
				snprintf(resp, sizeof(resp), " 0x%02X", dir);
				enviar(resp);
				alguno = 1;
			}
		}
		enviar(alguno ? "\r\n" : " nada\r\n");
	}
}

/**
 * @brief pos: posicion de la punta segun los encoders (cinematica directa).
 *
 * Responde: pos: x=200.0 y=200.0 mm (hombro 0.0, codo 90.0 grados)
 * Los angulos son los de la cinematica: hombro respecto de la horizontal, codo respecto del
 * eslabon del hombro (0 = estirado).
 */
static void cmd_pos(void)
{
	uint16_t raw;
	const char *iman;
	int32_t q[2];
	char resp[96];
	char tx[12], ty[12], t1[12], t2[12];

	for (int i = 0; i < 2; i++) {
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			snprintf(resp, sizeof(resp), "ERROR: %s: el encoder no responde\r\n", pote_nombre[i]);
			enviar(resp);
			return;
		}
		q[i] = pote_decimas(i, raw) * 10;
	}
	float x, y;
	cin_directa(q[0], q[1], &x, &y);
	texto_decimas(tx, (int32_t)(x * 10));
	texto_decimas(ty, (int32_t)(y * 10));
	texto_decimas(t1, (int32_t)(cin_angulo(0, q[0]) * 1800.0f / PI_F));
	texto_decimas(t2, (int32_t)(cin_angulo(1, q[1]) * 1800.0f / PI_F));
	snprintf(resp, sizeof(resp), "pos: x=%s y=%s mm (hombro %s, codo %s grados)\r\n", tx, ty, t1, t2);
	enviar(resp);
}

/**
 * @brief ir: lleva la punta en linea recta hasta una coordenada en mm.
 *
 * - ir <x> <y>         -> recta desde donde esta la referencia de los lazos hasta (x, y).
 * - ir libre <x> <y>   -> sin recta: cinematica inversa del destino y los dos ejes giran
 *                         a la vez como con "mover" (la punta hace un arco). Usa vel y
 *                         acel de cada lazo, no las de "ir". Usa el codo del lado de
 *                         ahora; si de ese lado no llega, lo invierte.
 * - ir vel <5..100>    -> velocidad de la punta [mm/s] (de fabrica 30).
 * - ir acel <10..255>  -> aceleracion y frenado [mm/s2] (de fabrica 60).
 * - ir off             -> corta el recorrido; los ejes se quedan donde estan.
 * Antes de arrancar revisa TRAY_PUNTOS puntos de la recta con la cinematica inversa: todos
 * tienen que estar al alcance, con el codo del mismo lado que ahora y dentro de los limites
 * de cada eje. Ahi mismo mide cuanto gira cada eje por mm y, si a la velocidad pedida algun
 * eje pasaria de TRAY_EJE_MAX, baja la velocidad (cerca del brazo estirado los ejes giran
 * mucho por mm).
 * Los lazos apagados se encienden como con "lazo" (sin saltos).
 * Responde: ir: (200.0, 200.0) -> (250, 100) mm, 111.8 mm a 30 mm/s
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_ir(int argc, const char *const *argv)
{
	char resp[128];
	char t1[12], t2[12];
	int x, y, valor;
	int32_t q[2], qa[2];

	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		tray.activo = 0;
		for (int i = 0; i < 2; i++) {
			lazos[i].objetivo = lazos[i].ref;
			lazos[i].ref_f = lazos[i].ref;
			lazos[i].f1 = lazos[i].ref;
			lazos[i].f2 = lazos[i].ref;
			lazos[i].v = 0;
		}
		enviar("ir off\r\n");
		return;
	}
	if (argc == 3 && strcmp(argv[1], "vel") == 0) {
		if (!leer_entero(argv[2], 5, 100, &valor)) {
			enviar("ERROR: la velocidad va de 5 a 100 mm/s\r\n");
			return;
		}
		tray_vel = valor;
		snprintf(resp, sizeof(resp), "ir: vel=%d mm/s acel=%d mm/s2\r\n", tray_vel, tray_acel);
		enviar(resp);
		return;
	}
	if (argc == 3 && strcmp(argv[1], "acel") == 0) {
		if (!leer_entero(argv[2], 10, 255, &valor)) {
			enviar("ERROR: la aceleracion va de 10 a 255 mm/s2\r\n");
			return;
		}
		tray_acel = valor;
		snprintf(resp, sizeof(resp), "ir: vel=%d mm/s acel=%d mm/s2\r\n", tray_vel, tray_acel);
		enviar(resp);
		return;
	}
	/* ir libre <x> <y>: cada eje gira derecho a su angulo (la punta hace un arco). */
	if (argc == 4 && strcmp(argv[1], "libre") == 0) {
		if (!leer_entero(argv[2], -450, 450, &x) || !leer_entero(argv[3], -450, 450, &y)) {
			enviar("ERROR: uso: ir libre <x> <y> (mm)\r\n");
			return;
		}
		/* Lado del codo: el de ahora (la referencia del lazo, o el encoder si esta apagado). */
		int32_t qc = lazos[1].ref;
		if (!lazos[1].activo) {
			uint16_t raw;
			const char *iman;
			if (!as5600_leer(pote_bus[1], &raw, &iman)) {
				enviar("ERROR: el encoder del codo no responde\r\n");
				return;
			}
			qc = pote_decimas(1, raw) * 10;
		}
		/* Si de este lado no llega, prueba con el codo del otro lado: los ejes giran derecho
		 * y el codo pasa por el brazo estirado en el camino. */
		int lado = (cin_angulo(1, qc) >= 0) ? 1 : -1;
		const char *quien = "ir libre";
		if (!cin_inversa(x, y, lado, &q[0], &q[1])) {
			if (!cin_inversa(x, y, -lado, &q[0], &q[1])) {
				enviar("ERROR: fuera de alcance o de los limites de los ejes (con el codo de los dos lados)\r\n");
				return;
			}
			quien = "ir libre (invierte el codo)";
		}
		mover_ejes(q, quien);
		return;
	}
	if (argc != 3 || !leer_entero(argv[1], -450, 450, &x) || !leer_entero(argv[2], -450, 450, &y)) {
		enviar("ERROR: uso: ir <x> <y> (mm) | ir libre <x> <y> | ir vel <mm/s> | ir acel <mm/s2> | ir off\r\n");
		return;
	}
	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			enviar("ERROR: hay un eje haciendo homing\r\n");
			return;
		}
	}

	/* Encender los lazos que esten apagados y dejar los dos quietos donde estan. */
	tray.activo = 0;
	for (int i = 0; i < 2; i++) {
		const char *error = lazo_iniciar(i, lazos[i].activo ? lazos[i].ref : 300);
		if (error != NULL) {
			lazos[0].activo = 0;
			lazos[1].activo = 0;
			snprintf(resp, sizeof(resp), "ERROR: %s: %s\r\n", pote_nombre[i], error);
			enviar(resp);
			return;
		}
		lazos[i].objetivo = lazos[i].ref;
		lazos[i].ref_f = lazos[i].ref;
		lazos[i].f1 = lazos[i].ref;
		lazos[i].f2 = lazos[i].ref;
		lazos[i].v = 0;
	}

	/* Recta desde la referencia actual. */
	float x0, y0;
	cin_directa(lazos[0].ref, lazos[1].ref, &x0, &y0);
	float dx = x - x0;
	float dy = y - y0;
	float largo = raiz(dx * dx + dy * dy);
	int lado = (cin_angulo(1, lazos[1].ref) >= 0) ? 1 : -1;

	/* Revisar la recta y medir cuanto gira cada eje por mm. */
	float giro = 0;		/* maximo de centesimas de grado por mm, de los dos ejes */
	qa[0] = lazos[0].ref;
	qa[1] = lazos[1].ref;
	for (int k = 1; k <= TRAY_PUNTOS; k++) {
		float f = (float)k / TRAY_PUNTOS;
		if (!cin_inversa(x0 + f * dx, y0 + f * dy, lado, &q[0], &q[1])) {
			texto_decimas(t1, (int32_t)((x0 + f * dx) * 10));
			texto_decimas(t2, (int32_t)((y0 + f * dy) * 10));
			snprintf(resp, sizeof(resp), "ERROR: (%s, %s) mm fuera de alcance o de los limites de los ejes (codo de este lado)\r\n",
					 t1, t2);
			enviar(resp);
			return;
		}
		for (int i = 0; i < 2; i++) {
			float g = labs(q[i] - qa[i]) / (largo / TRAY_PUNTOS);
			if (g > giro) {
				giro = g;
			}
			qa[i] = q[i];
		}
	}
	if (largo < 0.5f) {
		enviar("ir: ya esta ahi\r\n");
		return;
	}

	float vel = tray_vel;
	if (giro * vel > TRAY_EJE_MAX) {
		vel = TRAY_EJE_MAX / giro;
	}
	tray.x0 = x0;
	tray.y0 = y0;
	tray.dx = dx / largo;
	tray.dy = dy / largo;
	tray.largo = largo;
	tray.s = 0;
	tray.v = 0;
	tray.vmax = vel * 0.02f;
	tray.a = tray_acel * 0.02f * 0.02f;
	tray.lado = lado;
	tray.activo = 1;

	char t3[12], t4[12];
	texto_decimas(t1, (int32_t)(x0 * 10));
	texto_decimas(t2, (int32_t)(y0 * 10));
	texto_decimas(t3, (int32_t)(largo * 10));
	texto_decimas(t4, (int32_t)(vel * 10));
	snprintf(resp, sizeof(resp), "ir: (%s, %s) -> (%d, %d) mm, %s mm a %s mm/s\r\n", t1, t2, x, y, t3, t4);
	enviar(resp);
}

/* ======================================================================== EXTREMO */

#define MOT_PWM_MAX 1000	///< CCR de TIM2 para el 100 % (ARR + 1, periodo de 1 ms).
#define MOT_TIEMPO 2000		///< Duracion de "mot igual/opuesto" [ms].
#define MOT_FLANCOS_RANURA 2	///< El KY cuenta los dos flancos: 2 por ranura, 60 por vuelta del disco (30 ranuras).
#define MOT_QUIETO 50		///< ms sin flancos para dar a un motor por quieto.
#define MOT_REBOTE 3		///< Muestras (ms) seguidas que tiene que durar un nivel del KY para contar el flanco.
#define MOT_SIN_PULSOS 400	///< ms con potencia y sin ningun flanco: sensor que no cuenta o motor trabado.
#define MOT_DESVIO_MAX 20	///< Flancos que un motor puede atrasarse o adelantarse de la referencia.
#define MOT_PERIODO 10		///< Periodo del control de movimiento [ms].
#define MOT_LOG 32			///< Lineas de log que entran en el buffer (potencia de 2).

/** Pines de cada motor: IN1/IN2 (sentido, en el mismo puerto) y el CCR de su PWM (EN). */
typedef struct {
	GPIO_TypeDef *puerto;		///< Puerto de los dos pines de sentido.
	uint8_t in1;				///< Pin que va en alto para el sentido +.
	uint8_t in2;				///< Pin que va en alto para el sentido -.
	volatile uint32_t *ccr;		///< Ciclo de trabajo del pin EN [0..MOT_PWM_MAX].
	uint8_t ky;					///< Pin (de GPIOB) del sensor KY.
} mot_hw_t;

static const mot_hw_t mot_hw[2] = {
	/* Pinout de la PCB central (GUIA_PROTOBOARD, 10/11/2026). En el cableado anterior los KY
	 * estaban cruzados (PB5 miraba el motor A); con la PCB, ENC_A (PB4) es el del motor A.
	 * Sin probar todavia: verificarlo con "mot live" girando a mano cada disco.
	 * El motor A estaba al reves con la PCB ("mot igual +" giraba antihorario en vez de
	 * bajar): el sentido + pone en alto PB7 (IN2) en lugar de PB1 (IN1). */
	{GPIOB, 7, 1, &TIM2->CCR1, 4},		/* A: + con IN2 PB7, - con IN1 PB1, ENA PA0 (TIM2_CH1), KY PB4 */
	{GPIOA, 4, 5, &TIM2->CCR2, 5},		/* B: IN3 PA4, IN4 PA5, ENB PA1 (TIM2_CH2), KY PB5 */
};

static volatile uint32_t mot_pulsos[2];		///< Flancos contados por cada sensor KY, sin signo.
static volatile uint32_t mot_rebotes[2];	///< Flancos descartados como rebote.
static volatile int32_t mot_pos[2];			///< Posicion de cada motor en flancos, con signo.
static volatile int8_t mot_sentido[2];		///< Sentido mandado: +1, -1, o 0 (suelto).
static volatile int8_t mot_cuenta[2] = {1, 1};	///< Sentido con que se cuentan los flancos: el ultimo
												///< mandado (sigue valiendo mientras va suelto).
static volatile uint8_t mot_nivel[2];		///< Nivel del KY en el ultimo flanco contado.
static volatile uint32_t mot_flanco_ms[2];	///< Instante del ultimo flanco contado [ms].
static volatile uint32_t mot_marcha_ms[2];	///< Instante desde el que el motor tiene potencia [ms].
#define MOT_GRADOS_FLANCO 6	///< Grados del gripper por flanco de giro ((A - B) / 2): 30 ranuras = 360 grados.
#define MOT_DECIMAS_MM_VUELTA 70	///< Avance de la barra por vuelta del disco (30 ranuras, 60 flancos) [decimas
									///< de mm]: medido 7 mm. 1 flanco = 0,117 mm.
#define MOT_RECORRIDO 722	///< Recorrido de la barra desde el fondo hasta el final axial [flancos]: medido 84,2 mm.
#define MOT_BAJADA_MAX (MOT_RECORRIDO - 17)	///< Cuanto puede bajar desde el final axial [flancos]: 2 mm de margen.

static int32_t mot_tope;		///< (A + B) / 2 con la barra arriba, en el final axial [flancos].
static uint8_t mot_tope_ok;		///< 1 = mot_tope es valido (se vio el final axial desde que se puso el cero).
/** Fases de "mot homing" (mot_homing). */
enum {
	HOM_NO = 0,		///< Sin homing.
	HOM_BAJA,		///< Arranco en el final axial: baja MOT_HOMING_BAJA para tocarlo de nuevo.
	HOM_SUBE,		///< Sube hasta el final axial.
	HOM_BAJA_GIRO,	///< Baja MOT_HOMING_BAJA_GIRO desde el final axial para buscar el de giro.
	HOM_GIRA,		///< Gira antihorario hasta el final de giro, sin el limite de +-90 grados.
	HOM_RECTO,		///< Gira hasta 0 grados (gripper recto).
	HOM_BAJA_FIN,	///< Baja lo que falta para quedar MOT_HOMING_BAJA bajo el final axial.
};
#define MOT_HOMING_BAJA 43	///< Cuanto baja antes de buscar el final axial si ya lo tocaba [flancos]: 5 mm.
#define MOT_HOMING_BAJA_GIRO 17	///< Cuanto baja desde el final axial antes de buscar el de giro [flancos]:
								///< 2 mm. Pegada arriba la garra se trababa a 180 grados sin pulsar el
								///< final de giro; con 4 mm no lo alcanzaba (16/11/2026).
#define MOT_HOMING_GIRO 60	///< Giro maximo buscando el final de giro [flancos de giro]: una vuelta,
							///< solo por si el final no anda.
#define MOT_GIRO_FIN_MEDIDO 1	///< 1 = MOT_GIRO_FIN ya se midio y el homing pone el cero de giro.
#define MOT_GIRO_FIN (-28)	///< Giro en el tope de giro respecto del 0 del gripper [flancos de giro]:
							///< el 16/11/2026, desde la garra frontal, se trabo a -180, -180 y -174
							///< grados (el ultimo ya bajando 2 mm). Con -29 la garra quedaba 3 grados
							///< horario de frontal; con -28 queda 3 antihorario (la resolucion es 6).
							///< Antes: -144 (final de giro).
static uint8_t mot_homing;		///< Fase de "mot homing" (HOM_*).
static int32_t hom_giro_antes;	///< Giro al empezar el homing [flancos de giro].
static int mov_arrancar(int desp, int giro, int32_t d);
static volatile uint8_t mot_activo;			///< 1 mientras corre "mot igual/opuesto".
static uint32_t mot_inicio;					///< Instante en que arranco [ms].
static uint32_t mot_tiempo = MOT_TIEMPO;	///< Cuanto dura la corrida actual [ms].

/** Ajustes del control de movimiento. */
static int32_t mot_vel = 30;		///< Velocidad maxima de la referencia [flancos/s] (a fondo andan ~70).
static int32_t mot_acel = 150;		///< Aceleracion de la referencia [flancos/s^2].
static int32_t mot_pwm0 = 300;		///< Potencia minima para que el motor se mueva [0..1000] (andan desde ~250).
static int32_t mot_kv = 7;			///< Potencia por flanco/s de la referencia (avance directo; ~500 da 30 flancos/s).
static int32_t mot_kp = 120;		///< Potencia por flanco de atraso respecto de la referencia.

/** Estado de un movimiento ("mot paso"). Las posiciones van en milesimas de flanco. */
static struct {
	volatile uint8_t activo;	///< 1 mientras corre.
	int32_t total;				///< Recorrido de cada motor [milesimas de flanco].
	int32_t r;					///< Referencia recorrida [milesimas de flanco].
	int32_t v;					///< Velocidad de la referencia [milesimas de flanco/s].
	int32_t inicio[2];			///< Posicion de cada motor al arrancar [flancos].
	int8_t dir[2];				///< Sentido de cada motor (+1/-1).
	int32_t u[2];				///< Ultima potencia mandada, con signo relativo a dir.
	uint32_t llego_ms;			///< Instante en que la referencia llego al final [ms].
	volatile uint8_t fin;		///< 1 = llego, 2 = no se acomodo, 3 = se aparto de la referencia.
} mov;

static volatile int8_t mov_desp;			///< Movimiento en curso: +1 baja, -1 sube, 0 nada.
static volatile int8_t mov_giro;			///< Movimiento en curso: +1 horario, -1 antihorario, 0 nada.

static const uint8_t ext_fin_pin[2] = {12, 0};	///< Finales del extremo en GPIOB: axial FC_Z (arriba), giro FC_ROT.
static volatile uint8_t ext_fin[2] = {1, 1};	///< 1 = pulsado, filtrado 3 ms. Arranca pulsado hasta leerlo.
static volatile uint8_t ext_fin_cuenta[2];		///< ms seguidos con el pin distinto del estado filtrado.
static volatile uint8_t ext_parada;			///< Motivo de la ultima parada (ver mot_actualizar).

/** Log del movimiento: una linea cada MOT_PERIODO ms, la escribe el SysTick y la manda el loop. */
static uint8_t mot_log_on;
static struct {
	uint32_t t;
	int32_t r, a, b, ua, ub;
} mot_log[MOT_LOG];
static volatile uint8_t mot_log_esc, mot_log_lee;

/**
 * @brief Pone un motor en un sentido y potencia.
 *
 * Si cambia el sentido, primero baja el PWM a 0 (EN en bajo: el puente queda abierto y el
 * motor suelto), despues cambia IN1/IN2 y recien ahi pone la potencia. Si el sentido es el
 * mismo, solo cambia la potencia.
 * @param i motor: 0 = A, 1 = B.
 * @param sentido +1, -1, o 0 para soltarlo (los dos IN en bajo, EN en 0).
 * @param potencia 0..MOT_PWM_MAX.
 */
static void mot_poner(int i, int sentido, uint32_t potencia)
{
	const mot_hw_t *m = &mot_hw[i];
	if (potencia > MOT_PWM_MAX) {
		potencia = MOT_PWM_MAX;
	}
	if (sentido == 0 || potencia == 0) {
		*m->ccr = 0;
		m->puerto->BSRR = (1UL << (m->in1 + 16)) | (1UL << (m->in2 + 16));
		mot_sentido[i] = 0;
		return;
	}
	if (sentido != mot_sentido[i]) {
		*m->ccr = 0;
		if (sentido > 0) {
			m->puerto->BSRR = (1UL << m->in1) | (1UL << (m->in2 + 16));
		} else {
			m->puerto->BSRR = (1UL << (m->in1 + 16)) | (1UL << m->in2);
		}
		mot_cuenta[i] = sentido;
		mot_sentido[i] = sentido;
		mot_marcha_ms[i] = ms;
	}
	*m->ccr = potencia;
}

/**
 * @brief Frena un motor: los dos IN en alto con EN al 100 %. El L298 pone en corto los bornes
 *        del motor. Solo para paradas: con un motor frenado el otro no puede mover la barra.
 * @param i motor: 0 = A, 1 = B.
 */
static void mot_frenar(int i)
{
	const mot_hw_t *m = &mot_hw[i];
	*m->ccr = 0;
	m->puerto->BSRR = (1UL << m->in1) | (1UL << m->in2);
	mot_sentido[i] = 0;
	*m->ccr = MOT_PWM_MAX;
}

/**
 * @brief Corta todo movimiento del extremo y termina "mot igual/opuesto" y "mot paso".
 *        Llamarla con las interrupciones apagadas o desde una interrupcion.
 * @param frenar 1 = frenar los motores; 0 = dejarlos sueltos.
 */
static void mot_cortar(int frenar)
{
	for (int i = 0; i < 2; i++) {
		if (frenar) {
			mot_frenar(i);
		} else {
			mot_poner(i, 0, 0);
		}
	}
	mot_activo = 0;
	mov.activo = 0;
	mov_desp = 0;
	mov_giro = 0;
}

/**
 * @brief Boton de emergencia: frena los dos motores y deja el motivo para el aviso
 *        (mot_actualizar). La llama finales_revisar() desde el loop.
 */
static void ext_emergencia(void)
{
	__disable_irq();
	mot_cortar(1);
	ext_parada = 7;
	__enable_irq();
}

static uint8_t mot_distinto[2];	///< ms seguidos con el KY en un nivel distinto de mot_nivel.

/**
 * @brief Lee los sensores KY y cuenta los flancos. La llama el SysTick cada 1 ms.
 *
 * Por muestreo y no por interrupcion: con los motores andando la salida del KY tiene
 * rebotes y picos (hubo 60 flancos falsos en 3 ranuras), y leer el nivel dentro de la
 * interrupcion perdia flancos reales. Un cambio de nivel cuenta si se mantiene MOT_REBOTE
 * muestras seguidas; a fondo cada nivel dura ~14 ms.
 * El KY no da el sentido: se suma con el ultimo mandado (mot_cuenta).
 */
static void mot_muestrear(void)
{
	for (int i = 0; i < 2; i++) {
		uint8_t nivel = (GPIOB->IDR >> mot_hw[i].ky) & 1;
		if (nivel == mot_nivel[i]) {
			if (mot_distinto[i] != 0) {
				mot_rebotes[i]++;
				mot_distinto[i] = 0;
			}
		} else if (++mot_distinto[i] >= MOT_REBOTE) {
			mot_distinto[i] = 0;
			mot_nivel[i] = nivel;
			mot_pulsos[i]++;
			mot_pos[i] += mot_cuenta[i];
			mot_flanco_ms[i] = ms;
		}
	}
}

/**
 * @brief Control de "mot paso", cada MOT_PERIODO ms. La llama el SysTick con las
 *        interrupciones apagadas.
 *
 * Una referencia comun avanza en trapecio (acelera con mot_acel hasta mot_vel y frena para
 * llegar justo al final). Cada motor sigue esa referencia en su sentido:
 *     potencia = mot_pwm0 + mot_kv x velocidad + mot_kp x atraso
 * Los dos siguen la misma referencia, asi avanzan lo mismo y la barra va derecha (sin girar
 * al desplazarse, ni desplazarse al girar). Ningun motor se frena mientras el otro anda: los
 * dos estan acoplados por la barra y uno frenado traba al otro. Si uno se adelanta, queda
 * suelto hasta que la referencia lo alcance.
 * Al final cada motor se corrige solo si quedo a mas de 1 flanco; termina con los dos a
 * +-1 flanco y quietos, o al segundo de llegar la referencia.
 */
static void mov_controlar(void)
{
	/* Referencia: velocidad en trapecio. Distancia de frenado = v^2 / (2 a). */
	int32_t falta = mov.total - mov.r;
	int32_t frenado = (int32_t)((int64_t)mov.v * mov.v / (2000LL * mot_acel));
	int32_t dv = mot_acel * MOT_PERIODO;
	if (falta <= frenado) {
		mov.v = (mov.v > dv) ? mov.v - dv : dv / 2;
	} else if (mov.v < mot_vel * 1000) {
		mov.v = (mov.v + dv > mot_vel * 1000) ? mot_vel * 1000 : mov.v + dv;
	}
	if (mov.r < mov.total) {
		mov.r += mov.v * MOT_PERIODO / 1000;
		if (mov.r >= mov.total) {
			mov.r = mov.total;
			mov.llego_ms = ms;
		}
	}
	int final = (mov.r == mov.total);
	int listo = final;
	int llegaron[2];
	for (int i = 0; i < 2; i++) {
		llegaron[i] = (mov.dir[i] * (mot_pos[i] - mov.inicio[i]) * 1000 >= mov.total);
	}

	for (int i = 0; i < 2; i++) {
		/* atraso en milesimas de flanco, positivo = el motor esta detras de la referencia */
		int32_t atraso = mov.r - mov.dir[i] * (mot_pos[i] - mov.inicio[i]) * 1000;
		if (labs(atraso) > MOT_DESVIO_MAX * 1000) {
			mot_cortar(1);
			mov.fin = 3;
			return;
		}
		/* Nunca se invierte: el KY no da el sentido y contaria mal, y empujar para atras
		 * con el otro motor suelto arrastra la barra. Adelantado = suelto; en el final,
		 * llegado (o pasado) = frenado. */
		int32_t u = 0;
		if (llegaron[i]) {
			/* En el objetivo: se frena cuando llegaron los dos. Si el otro todavia anda,
			 * queda suelto: frenado trababa la barra y el otro se quedaba sin pulsos a
			 * pocos flancos del final (16/11/2026, homing cortado por "motor B sin pulsos"). */
			if (llegaron[1 - i]) {
				mot_frenar(i);
			} else {
				mot_poner(i, 0, 0);
			}
		} else if (!final) {
			u = mot_pwm0 + mot_kv * mov.v / 1000 + mot_kp * atraso / 1000;
			if (u < mot_pwm0 / 2) {
				u = 0;
			}
			mot_poner(i, u ? mov.dir[i] : 0, (uint32_t)u);
		} else if (atraso >= 1000) {
			u = mot_pwm0 + mot_kp * (atraso - 1000) / 1000;
			mot_poner(i, mov.dir[i], (uint32_t)u);
		} else {
			mot_frenar(i);
		}
		mov.u[i] = u;
		if (u != 0 || (uint32_t)(ms - mot_flanco_ms[i]) < MOT_QUIETO) {
			listo = 0;
		}
	}

	if (mot_log_on) {
		uint8_t sig = (mot_log_esc + 1) & (MOT_LOG - 1);
		if (sig != mot_log_lee) {
			mot_log[mot_log_esc].t = ms;
			mot_log[mot_log_esc].r = mov.r;
			mot_log[mot_log_esc].a = mot_pos[0];
			mot_log[mot_log_esc].b = mot_pos[1];
			mot_log[mot_log_esc].ua = mov.u[0];
			mot_log[mot_log_esc].ub = mov.u[1];
			mot_log_esc = sig;
		}
	}

	if (listo) {
		mot_cortar(0);
		mov.fin = 1;
	} else if (final && (uint32_t)(ms - mov.llego_ms) >= 1000) {
		mot_cortar(0);
		mov.fin = 2;
	}
}

/**
 * @brief Vigila los finales y los sensores del extremo y corre el control de movimiento.
 *        La llama el SysTick cada 1 ms.
 *
 * - Finales: PB12 axial (arriba) y PB0 giro (girando antihorario estando arriba). Normal
 *   cerrados a GND con pull-up: 1 = pulsado (o cable cortado). Un cambio cuenta si dura 3 ms.
 *   Si el movimiento va hacia un final pulsado, frena los dos motores.
 * - Motor con potencia y sin flancos durante MOT_SIN_PULSOS ms: frena los dos.
 * - (Sin limite de giro del gripper: se saco a pedido del usuario.)
 * El motivo queda en ext_parada.
 */
static void ext_vigilar(void)
{
	__disable_irq();
	mot_muestrear();
	for (int j = 0; j < 2; j++) {
		uint8_t pin = (GPIOB->IDR >> ext_fin_pin[j]) & 1;
		if (pin == ext_fin[j]) {
			ext_fin_cuenta[j] = 0;
		} else if (++ext_fin_cuenta[j] >= 3) {
			ext_fin[j] = pin;
			ext_fin_cuenta[j] = 0;
		}
	}
	/* Con el final axial pulsado la barra esta arriba: es la referencia del recorrido. Se
	 * espera a la primera lectura filtrada (ext_fin arranca en 1 hasta leerlo). */
	if (ms >= 20 && ext_fin[0]) {
		mot_tope = (mot_pos[0] + mot_pos[1]) / 2;
		mot_tope_ok = 1;
	}
	if (ext_fin[0] && mov_desp < 0) {
		mot_cortar(1);
		ext_parada = 1;
	} else if (mov_desp > 0 && (!mot_tope_ok || (mot_pos[0] + mot_pos[1]) / 2 - mot_tope > MOT_BAJADA_MAX)) {
		mot_cortar(1);
		ext_parada = 6;
	} else if (ext_fin[1] && mov_giro < 0) {
		mot_cortar(1);
		ext_parada = 2;
	}
	for (int i = 0; i < 2; i++) {
		uint32_t desde = mot_marcha_ms[i];
		if ((uint32_t)(mot_flanco_ms[i] - desde) < 0x80000000UL) {
			desde = mot_flanco_ms[i];	/* el mas reciente de los dos */
		}
		/* En la correccion final (la referencia ya llego) no se corta: con el PWM bajo de
		 * corregir 1 o 2 flancos el N20 puede no arrancar y el gripper ya esta en su lugar
		 * (19/11/2026: "motor B sin pulsos" al enderezar en el homing). El movimiento
		 * termina solo al segundo de llegar (mov.fin = 2). */
		if (mot_sentido[i] != 0 && !(mov.activo && mov.r == mov.total)
			&& (uint32_t)(ms - desde) >= MOT_SIN_PULSOS) {
			mot_cortar(1);
			ext_parada = 3 + i;
		}
	}
	/* Sin parada por el limite de giro de +-90 grados (sacada a pedido del usuario). */
	if (mov.activo && (ms % MOT_PERIODO) == 0) {
		mov_controlar();
	}
	__enable_irq();
}

/**
 * @brief Escribe la subida de la barra en mm, con un decimal.
 * @param txt donde se escribe (al menos 12 caracteres).
 * @param suma -(A + B) en flancos (2 veces los flancos de avance de cada motor).
 */
static void texto_mm(char *txt, int32_t suma)
{
	/* (A + B) / 2 flancos de avance x MOT_DECIMAS_MM_VUELTA / 60 flancos por vuelta. */
	texto_decimas(txt, suma * MOT_DECIMAS_MM_VUELTA / (2 * 60));
}

/**
 * @brief Escribe la altura de la barra: "bajada 12.3 mm" desde el final axial si se conoce,
 *        o "subida 12.3 mm sin tope" desde el cero si todavia no se hizo homing.
 * @param txt donde se escribe.
 * @param n tamano de txt (al menos 32).
 */
static void texto_altura(char *txt, size_t n)
{
	char mm[12];
	int32_t avance = (mot_pos[0] + mot_pos[1]) / 2;		/* + = abajo */
	if (mot_tope_ok) {
		texto_mm(mm, 2 * (avance - mot_tope));
		snprintf(txt, n, "bajada %s mm", mm);
	} else {
		texto_mm(mm, -2 * avance);
		snprintf(txt, n, "subida %s mm sin tope", mm);
	}
}

/**
 * @brief Lee un numero positivo con hasta un decimal ("12", "3.5" o "3,5") en decimas.
 * @param texto lo que escribio el usuario.
 * @param max maximo [decimas].
 * @param valor donde deja el resultado [decimas].
 * @return 1 si es valido y esta entre 1 y max; 0 si no.
 */
static int leer_decimas(const char *texto, int32_t max, int32_t *valor)
{
	int32_t d = 0;
	int dig = 0, dec = -1;
	for (const char *p = texto; *p; p++) {
		if (*p >= '0' && *p <= '9' && dec < 1) {
			d = d * 10 + (*p - '0');
			dig++;
			if (dec >= 0) {
				dec++;
			}
			if (d > 100000) {
				return 0;
			}
		} else if ((*p == '.' || *p == ',') && dec < 0) {
			dec = 0;
		} else {
			return 0;
		}
	}
	if (dig == 0) {
		return 0;
	}
	if (dec <= 0) {
		d *= 10;	/* sin decimal (o "3."): pasar a decimas */
	}
	if (d < 1 || d > max) {
		return 0;
	}
	*valor = d;
	return 1;
}

/**
 * @brief Sigue "mot homing" con cada fin de movimiento o parada. La llama mot_actualizar.
 *
 * Fases: (si arranco en el final axial, baja 5 mm) -> sube hasta el final axial -> baja
 * 2 mm -> gira antihorario hasta el final de giro, sin el limite de +-90 grados -> gira
 * hasta 0 grados (gripper recto) -> baja 3 mm mas: queda 5 mm bajo el final axial. Si MOT_GIRO_FIN_MEDIDO,
 * en el final de giro corre la cuenta para que el giro valga MOT_GIRO_FIN ahi.
 * Cualquier otra cosa (error, parada distinta) corta el homing y se informa como siempre.
 * @param p motivo de parada leido por mot_actualizar (ext_parada), 0 = ninguno.
 * @param f fin de movimiento leido por mot_actualizar (mov.fin), 0 = ninguno.
 * @return 0 si no era del homing (lo informa mot_actualizar); 1 si lo tomo el homing; 2 si
 *         corto el homing y mot_actualizar tiene que informar la parada o el error igual.
 */
static int homing_seguir(uint8_t p, uint8_t f)
{
	char resp[128];

	if (mot_homing == HOM_NO || (p == 0 && f == 0)) {
		return 0;
	}
	int32_t giro = (mot_pos[0] - mot_pos[1]) / 2;
	int ok = 1;
	if (mot_homing == HOM_BAJA && (f == 1 || f == 2)) {
		mot_homing = HOM_SUBE;
		ok = mov_arrancar(-1, 0, MOT_RECORRIDO + 60);
		enviar("\r\nmot homing: subiendo hasta el final axial");
	} else if (mot_homing == HOM_SUBE && p == 1) {
		mot_homing = HOM_BAJA_GIRO;
		ok = mov_arrancar(1, 0, MOT_HOMING_BAJA_GIRO);
		enviar("\r\nmot homing: arriba; bajando 2 mm para buscar el final de giro");
	} else if (mot_homing == HOM_BAJA_GIRO && (f == 1 || f == 2)) {
		mot_homing = HOM_GIRA;
		ok = mov_arrancar(0, -1, MOT_HOMING_GIRO);
		enviar("\r\nmot homing: girando antihorario hasta el final de giro");
	} else if (mot_homing == HOM_GIRA && (p == 2 || p == 3 || p == 4 || f == 3)) {
		/* p 3 o 4: un motor trabado (sin pulsos); f 3: un motor se aparto de la referencia.
		 * Girando contra el tope un motor pierde pulsos y es normal: la garra frena siempre
		 * en el mismo tope (~174 grados) antes de pulsar el final de giro y se toma como la
		 * referencia. */
		int32_t k = 0;
#if MOT_GIRO_FIN_MEDIDO
		k = MOT_GIRO_FIN - giro;
		/* Arranca desde aca: los dos contadores se reescriben como si nunca hubieran perdido
		 * pulsos. La altura es la de antes de girar (2 mm bajo el final axial, girar no la
		 * cambia) y el giro el del tope. Asi el enderezado no arranca con un motor
		 * desfasado del otro, que disparaba "sin pulsos" o "se aparto". */
		int32_t avance = mot_tope + MOT_HOMING_BAJA_GIRO;
		__disable_irq();
		mot_pos[0] = avance + MOT_GIRO_FIN;		/* A = avance + giro, B = avance - giro */
		mot_pos[1] = avance - MOT_GIRO_FIN;
		__enable_irq();
#endif
		snprintf(resp, sizeof(resp), "\r\nmot homing: final de giro a %+ld grados del cero anterior y %+ld del angulo"
				 " de partida; enderezando a 0", giro * MOT_GRADOS_FLANCO, (giro - hom_giro_antes) * MOT_GRADOS_FLANCO);
		enviar(resp);
		int32_t delta = -(giro + k);	/* hasta giro 0: el gripper recto */
		if (delta > 0) {
			mot_homing = HOM_RECTO;
			ok = mov_arrancar(0, 1, delta);
		} else {
			mot_homing = HOM_BAJA_FIN;	/* ya esta en 0 (no deberia pasar: el final esta a -144) */
			ok = mov_arrancar(1, 0, MOT_HOMING_BAJA - MOT_HOMING_BAJA_GIRO);
		}
	} else if (mot_homing == HOM_RECTO && (f == 1 || f == 2)) {
		/* Enderezado: el gripper queda recto aunque la cuenta diga un par de flancos menos
		 * (19/11/2026: "giro -12" con el gripper recto en la realidad; un motor no completa
		 * la correccion final y el juego de los engranajes). Se toma el giro como 0 aca,
		 * sin tocar la altura. */
		int32_t g0 = (mot_pos[0] - mot_pos[1]) / 2;
		__disable_irq();
		mot_pos[0] -= g0;
		mot_pos[1] += g0;
		__enable_irq();
		mot_homing = HOM_BAJA_FIN;
		ok = mov_arrancar(1, 0, MOT_HOMING_BAJA - MOT_HOMING_BAJA_GIRO);
		enviar("\r\nmot homing: bajando 3 mm mas (5 mm bajo el final axial)");
	} else if (mot_homing == HOM_BAJA_FIN && (f == 1 || f == 2)) {
		mot_homing = HOM_NO;
		char t1[40];
		texto_altura(t1, sizeof(t1));
		snprintf(resp, sizeof(resp), "\r\nmot homing: listo; %s, giro %+ld grados", t1, giro * MOT_GRADOS_FLANCO);
		enviar(resp);
	} else {
		mot_homing = HOM_NO;
		enviar("\r\nmot homing: ERROR, se corto");
		return 2;
	}
	if (!ok) {
		mot_homing = HOM_NO;	/* mov_arrancar ya mando el ERROR */
	}
	return 1;
}

/**
 * @brief Avisos del extremo para la consola: fin de "mot igual/opuesto", fin de un
 *        movimiento, paradas y log. Llamarla seguido desde el loop.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int mot_actualizar(void)
{
	char resp[128];
	char t1[40];
	int aviso = 0;

	while (mot_log_lee != mot_log_esc) {
		uint8_t k = mot_log_lee;
		snprintf(resp, sizeof(resp), "\r\nM,%lu,%ld,%ld,%ld,%ld,%ld", mot_log[k].t, mot_log[k].r / 100,
				 mot_log[k].a, mot_log[k].b, mot_log[k].ua, mot_log[k].ub);
		mot_log_lee = (k + 1) & (MOT_LOG - 1);
		enviar(resp);
		aviso = 1;
	}
	if (mot_activo && (uint32_t)(ms - mot_inicio) >= mot_tiempo) {
		__disable_irq();
		mot_cortar(0);
		__enable_irq();
		snprintf(resp, sizeof(resp), "\r\nmot: apagados; A %+ld B %+ld flancos", mot_pos[0], mot_pos[1]);
		enviar(resp);
		aviso = 1;
	}
	/* Parada y fin de movimiento: se leen y se borran juntos con las interrupciones apagadas.
	 * Antes el homing y el aviso comun los leian por separado, y una parada que llegaba en el
	 * medio se informaba como comun y el homing quedaba colgado (paso dos veces). */
	__disable_irq();
	uint8_t p = ext_parada, f = mov.fin;
	ext_parada = 0;
	mov.fin = 0;
	__enable_irq();
	int h = homing_seguir(p, f);
	if (h != 0) {
		aviso = 1;
	}
	if (h == 1) {
		return aviso;
	}
	if (p) {
		static const char *const motivo[7] = {
			"final axial pulsado", "final de giro pulsado", "motor A sin pulsos del sensor",
			"motor B sin pulsos del sensor", "gripper en el limite de giro (+-90 grados)",
			"fondo del recorrido (o falta mot homing)", "boton de emergencia"};
		snprintf(resp, sizeof(resp), "\r\nmot: PARADA: %s; motores frenados; A %+ld B %+ld flancos",
				 motivo[p - 1], mot_pos[0], mot_pos[1]);
		enviar(resp);
		aviso = 1;
	}
	if (f) {
		static const char *const estado[3] = {
			"listo", "ERROR: no se acomodo en 1 s", "ERROR: un motor se aparto de la referencia"};
		int32_t a = mot_pos[0], b = mot_pos[1];
		texto_altura(t1, sizeof(t1));
		snprintf(resp, sizeof(resp), "\r\nmot: %s; A %+ld B %+ld flancos; %s, giro %+ld grados",
				 estado[f - 1], a, b, t1, (a - b) / 2 * MOT_GRADOS_FLANCO);
		enviar(resp);
		aviso = 1;
	}
	return aviso;
}

/**
 * @brief Arranca un movimiento del extremo, salvo que vaya hacia un final pulsado o pase el
 *        limite de giro.
 * @param desp +1 baja, -1 sube, 0 no se desplaza.
 * @param giro +1 horario, -1 antihorario, 0 no gira.
 * @param giro_final giro del gripper al terminar [flancos de (A - B) / 2].
 * @return 1 si puede arrancar; 0 si respondio el error.
 */
static int mot_permitido(int desp, int giro, int32_t giro_final, int32_t bajada_final)
{
	if (mot_activo || mov.activo) {
		enviar("ERROR: los motores se estan moviendo\r\n");
		return 0;
	}
	if (desp < 0 && ext_fin[0]) {
		enviar("ERROR: final axial pulsado: no puede subir mas\r\n");
		return 0;
	}
	/* 19/11/2026: a pedido del usuario no hay limites de software: ni el fondo del
	 * recorrido, ni pedir homing para bajar, ni el +-90 del giro. Solo cortan los finales
	 * y la falta de pulsos de un KY (motor trabado o sensor sin senal). */
	(void)giro_final;
	(void)bajada_final;
	if (giro < 0 && ext_fin[1]) {
		enviar("ERROR: final de giro pulsado: no puede girar mas en sentido antihorario\r\n");
		return 0;
	}
	return 1;
}

/**
 * @brief Arranca un movimiento con control ("mot paso", "mot giro").
 *
 * Desplazar = A y B en el mismo sentido (+ baja); girar = A + y B - (horario).
 * @param desp +1 baja, -1 sube, 0 no se desplaza.
 * @param giro +1 horario, -1 antihorario, 0 no gira (uno de los dos tiene que ser 0).
 * @param d flancos que gira cada motor (> 0).
 * @return 1 si arranco; 0 si no (ya respondio el error).
 */
static int mov_arrancar(int desp, int giro, int32_t d)
{
	int8_t da = (desp != 0) ? desp : giro;
	int8_t db = (desp != 0) ? desp : -giro;
	int32_t giro_final = (mot_pos[0] + da * d - (mot_pos[1] + db * d)) / 2;
	int32_t bajada_final = (mot_pos[0] + da * d + mot_pos[1] + db * d) / 2 - mot_tope;
	if (!mot_permitido(desp, giro, giro_final, bajada_final)) {
		return 0;
	}
	__disable_irq();
	mov.inicio[0] = mot_pos[0];
	mov.inicio[1] = mot_pos[1];
	mov.dir[0] = da;
	mov.dir[1] = db;
	mov.total = d * 1000;
	mov.r = 0;
	mov.v = 0;
	mov.fin = 0;
	mot_log_lee = mot_log_esc;
	mov_desp = desp;
	mov_giro = giro;
	mov.activo = 1;
	__enable_irq();
	return 1;
}

/**
 * @brief mot: motores del extremo.
 *
 * - mot                       -> posicion de cada motor, ejes, finales y ajustes.
 * - mot paso sube|baja|horario|antihorario [n] -> cada motor gira n ranuras (de fabrica 1,
 *                                hasta 300) siguiendo la misma referencia: la barra va derecha.
 * - mot vel <1..70>           -> velocidad maxima [flancos/s; 2 flancos = 1 ranura].
 * - mot ajuste <pwm0> <kv> <kp> -> ajustes del control (ver mov_controlar).
 * - mot log on|off            -> durante "mot paso", cada 10 ms: M,ms,ref [decimas de
 *                                flanco],A,B,potencia A,potencia B.
 * - mot live                  -> flancos y pin de cada KY cada 100 ms.
 * - mot igual [+|-] [ms]      -> los dos en el mismo sentido al 100 % (+ baja), sin control.
 * - mot opuesto [+|-] [ms]    -> A en el sentido pedido y B al reves (+ horario), sin control.
 * - mot giro <-90..90>        -> gripper a ese angulo absoluto [grados, + horario], de a 6.
 * - mot sube|baja <mm>        -> desplaza la barra (0.1 a 50 mm, de a 0,117 mm), sin girarla.
 *                                Bajar pide conocer el final axial y no pasa de MOT_BAJADA_MAX.
 * - mot homing                -> sube hasta el final axial; ahi queda la referencia de altura.
 * - mot cero                  -> posicion de los dos motores en 0 (gripper en su 0).
 * - mot off                   -> suelta los dos ya.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_mot(int argc, const char *const *argv)
{
	char resp[200];
	char t1[40];
	int v;

	if (argc == 1) {
		int32_t a = mot_pos[0], b = mot_pos[1];
		texto_altura(t1, sizeof(t1));
		snprintf(resp, sizeof(resp), "mot: %s; A %+ld B %+ld flancos (rebotes %lu %lu); %s, giro %+ld grados;"
				 " finales axial %s, giro %s; vel %ld, ajuste %ld %ld %ld\r\n",
				 mov.activo ? "paso" : (mot_activo ? "girando" : "quietos"), a, b, mot_rebotes[0], mot_rebotes[1], t1,
				 (a - b) / 2 * MOT_GRADOS_FLANCO,
				 ext_fin[0] ? "pulsado" : "libre", ext_fin[1] ? "pulsado" : "libre", mot_vel, mot_pwm0, mot_kv, mot_kp);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		__disable_irq();
		mot_cortar(0);
		__enable_irq();
		snprintf(resp, sizeof(resp), "mot off; A %+ld B %+ld flancos\r\n", mot_pos[0], mot_pos[1]);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "cero") == 0) {
		if (mot_activo || mov.activo) {
			enviar("ERROR: los motores se estan moviendo\r\n");
			return;
		}
		__disable_irq();
		mot_pos[0] = mot_pos[1] = 0;
		mot_tope_ok = 0;	/* el tope estaba en la cuenta vieja */
		__enable_irq();
		enviar("mot cero: A y B en 0\r\n");
		return;
	}
	/* mot live: se queda aca hasta que llegue un byte por la UART. */
	if (argc == 2 && strcmp(argv[1], "live") == 0) {
		enviar("mot live: cualquier tecla para salir\r\n");
		uint32_t t = ms;
		while (rx_leer == rx_escribir) {
			int aviso = parada_revisar();
			aviso |= finales_revisar();
			aviso |= homing_actualizar();
			aviso |= lazo_actualizar();
			aviso |= mot_actualizar();
			if (aviso) {
				enviar("\r\n");
			}
			if ((uint32_t)(ms - t) < 100) {
				continue;
			}
			t += 100;
			snprintf(resp, sizeof(resp), "A %+ld (pulsos %lu, rebotes %lu, pin %lu)   B %+ld (pulsos %lu, rebotes %lu, pin %lu)\r\n",
					 mot_pos[0], mot_pulsos[0], mot_rebotes[0], (GPIOB->IDR >> mot_hw[0].ky) & 1,
					 mot_pos[1], mot_pulsos[1], mot_rebotes[1], (GPIOB->IDR >> mot_hw[1].ky) & 1);
			enviar(resp);
		}
		rx_leer = (rx_leer + 1) & (RX_TAM - 1);	/* descartar la tecla que corto */
		return;
	}
	if (strcmp(argv[1], "log") == 0 && argc == 3) {
		mot_log_on = (strcmp(argv[2], "on") == 0);
		enviar(mot_log_on ? "mot log on\r\n" : "mot log off\r\n");
		return;
	}
	if (strcmp(argv[1], "giro") == 0) {
		/* Angulo absoluto del gripper, redondeado a MOT_GRADOS_FLANCO. */
		if (argc != 3 || !leer_entero(argv[2], -720, 720, &v)) {
			enviar("ERROR: uso: mot giro <-720..720 grados> (+ horario)\r\n");
			return;
		}
		int32_t obj = (v >= 0) ? (v + MOT_GRADOS_FLANCO / 2) / MOT_GRADOS_FLANCO
							   : -((-v + MOT_GRADOS_FLANCO / 2) / MOT_GRADOS_FLANCO);
		int32_t delta = obj - (mot_pos[0] - mot_pos[1]) / 2;
		if (delta == 0) {
			enviar("mot giro: ya esta ahi\r\n");
			return;
		}
		mov_arrancar(0, (delta > 0) ? 1 : -1, labs(delta));
		return;
	}
	if (strcmp(argv[1], "vel") == 0) {
		if (argc != 3 || !leer_entero(argv[2], 1, 70, &v)) {
			enviar("ERROR: uso: mot vel <1..70 flancos/s>\r\n");
			return;
		}
		mot_vel = v;
		snprintf(resp, sizeof(resp), "mot vel %d flancos/s\r\n", v);
		enviar(resp);
		return;
	}
	if (strcmp(argv[1], "ajuste") == 0) {
		int p0, kv, kp;
		if (argc != 5 || !leer_entero(argv[2], 0, MOT_PWM_MAX, &p0) || !leer_entero(argv[3], 0, 100, &kv)
			|| !leer_entero(argv[4], 0, 1000, &kp)) {
			enviar("ERROR: uso: mot ajuste <pwm0 0..1000> <kv 0..100> <kp 0..1000>\r\n");
			return;
		}
		mot_pwm0 = p0;
		mot_kv = kv;
		mot_kp = kp;
		snprintf(resp, sizeof(resp), "mot ajuste pwm0 %d kv %d kp %d\r\n", p0, kv, kp);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "homing") == 0) {
		/* Las fases siguientes las sigue homing_seguir. Si ya toca el final axial, primero baja
		 * 5 mm para tocarlo de nuevo; si no, sube un poco mas que el recorrido entero: si no
		 * encuentra el final, termina con error. */
		hom_giro_antes = (mot_pos[0] - mot_pos[1]) / 2;
		if (ext_fin[0]) {
			if (mov_arrancar(1, 0, MOT_HOMING_BAJA)) {
				mot_homing = HOM_BAJA;
				enviar("mot homing: bajando 5 mm del final axial\r\n");
			}
		} else if (mov_arrancar(-1, 0, MOT_RECORRIDO + 60)) {
			mot_homing = HOM_SUBE;
			enviar("mot homing: subiendo hasta el final axial\r\n");
		}
		return;
	}
	if (strcmp(argv[1], "sube") == 0 || strcmp(argv[1], "baja") == 0) {
		int32_t d;
		if (argc != 3 || !leer_decimas(argv[2], 1000, &d)) {
			enviar("ERROR: uso: mot sube|baja <0.1..100 mm>\r\n");
			return;
		}
		/* mm -> flancos de cada motor, redondeado: 60 flancos = MOT_DECIMAS_MM_VUELTA. */
		int32_t f = (d * 60 + MOT_DECIMAS_MM_VUELTA / 2) / MOT_DECIMAS_MM_VUELTA;
		mov_arrancar((argv[1][0] == 's') ? -1 : 1, 0, f);
		return;
	}
	if (strcmp(argv[1], "paso") == 0) {
		int desp = 0, giro = 0, n = 1;
		if (argc >= 3) {
			if (strcmp(argv[2], "sube") == 0) desp = -1;
			else if (strcmp(argv[2], "baja") == 0) desp = 1;
			else if (strcmp(argv[2], "horario") == 0) giro = 1;
			else if (strcmp(argv[2], "antihorario") == 0) giro = -1;
		}
		if (argc < 3 || argc > 4 || (desp == 0 && giro == 0) || (argc == 4 && !leer_entero(argv[3], 1, 300, &n))) {
			enviar("ERROR: uso: mot paso sube|baja|horario|antihorario [1..300 ranuras]\r\n");
			return;
		}
		mov_arrancar(desp, giro, n * MOT_FLANCOS_RANURA);
		return;
	}

	int igual = (strcmp(argv[1], "igual") == 0);
	int opuesto = (strcmp(argv[1], "opuesto") == 0);
	int s = 1;
	int tiempo = MOT_TIEMPO;
	if (argc >= 3 && strcmp(argv[2], "-") == 0) {
		s = -1;
	} else if (argc >= 3 && strcmp(argv[2], "+") != 0) {
		igual = opuesto = 0;
	}
	if (argc == 4 && !leer_entero(argv[3], 100, 10000, &tiempo)) {
		igual = opuesto = 0;
	}
	if (argc > 4 || (!igual && !opuesto)) {
		enviar("ERROR: uso: mot [paso|vel|ajuste|log|live|igual|opuesto|giro max|cero|off] (ver help)\r\n");
		return;
	}
	int32_t g = (mot_pos[0] - mot_pos[1]) / 2;
	if (!mot_permitido(igual ? s : 0, opuesto ? s : 0, opuesto ? g + s : g, (mot_pos[0] + mot_pos[1]) / 2 - mot_tope)) {
		return;
	}
	mot_tiempo = tiempo;
	__disable_irq();
	mov_desp = igual ? s : 0;
	mov_giro = opuesto ? s : 0;
	mot_poner(0, s, MOT_PWM_MAX);
	mot_poner(1, igual ? s : -s, MOT_PWM_MAX);
	mot_inicio = ms;
	mot_activo = 1;
	__enable_irq();
	snprintf(resp, sizeof(resp), "mot %s: A %c, B %c al 100 %% durante %d ms\r\n", argv[1],
			 (s > 0) ? '+' : '-', (mot_sentido[1] > 0) ? '+' : '-', tiempo);
	enviar(resp);
}

/* ============================================================================= TOF */

/*
 * Sensores de distancia TOF200C (VL53L0X, laser de tiempo de vuelo, hasta ~2 m): uno en
 * cada bus I2C, compartido con el AS5600 de ese bus (0x36), los dos en la direccion de
 * fabrica 0x29. Sin XSHUT: no hace falta cambiarles la direccion porque estan en buses
 * distintos.
 *
 * El VL53L0X no tiene un mapa de registros documentado: ST da una API en C. La secuencia de
 * tof_iniciar() es la de la libreria de Pololu (VL53L0X.cpp, basada en esa API): ajustes de
 * fabrica, calibracion de SPAD y calibracion de referencia. Despues mide solo en modo
 * continuo (una medida tras otra, ~33 ms cada una) y tof_actualizar() lee la ultima.
 *
 * Diferencia con Pololu: no recalcula el "timing budget" al desactivar los pasos MSRC y
 * TCC (eso pide las funciones de timeouts, ~200 lineas); la medida final queda con el
 * timeout de los ajustes de fabrica.
 */

#define TOF_DIR 0x29			///< Direccion I2C de fabrica del VL53L0X.
#define TOF_FUERA 8190			///< Lectura del sensor cuando no ve nada (fuera de rango) [mm].
#define TOF_ESPERA 100			///< Tiempo maximo de cada espera de la inicializacion [ms].
#define TOF_PERIODO 10			///< Cada cuanto el loop pregunta si hay medida nueva [ms].

static const char *const tof_nombre[2] = {"tof1", "tof2"};	///< tof1 en I2C1, tof2 en I2C2.
static I2C_TypeDef *const tof_bus[2] = {I2C1, I2C2};	///< Bus de cada sensor.
static uint8_t tof_ok[2];			///< 1 = inicializado y midiendo.
static uint8_t tof_stop[2];			///< "stop variable" que lee la inicializacion y pide el arranque.
static uint16_t tof_mm[2];			///< Ultima distancia medida [mm] (TOF_FUERA o mas = fuera de rango).
static uint32_t tof_ms[2];			///< Instante de la ultima medida [ms].
static uint32_t tof_revisado;		///< Ultima vez que tof_actualizar() pregunto [ms].
static uint8_t tof_falla;			///< Lo pone cualquier escritura o lectura que falle.

/**
 * @brief Escribe un registro de 8 bits del VL53L0X. Si falla, prende tof_falla.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @param reg registro.
 * @param v valor.
 */
static void tof_esc(int i, uint8_t reg, uint8_t v)
{
	if (!i2c_escribir(tof_bus[i], TOF_DIR, reg, &v, 1)) {
		tof_falla = 1;
	}
}

/**
 * @brief Lee un registro de 8 bits del VL53L0X. Si falla, prende tof_falla y devuelve 0.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @param reg registro.
 * @return valor leido.
 */
static uint8_t tof_lee(int i, uint8_t reg)
{
	uint8_t v = 0;
	if (!i2c_leer(tof_bus[i], TOF_DIR, reg, &v, 1)) {
		tof_falla = 1;
	}
	return v;
}

/**
 * @brief Espera a que (registro & mascara) sea distinto de 0, hasta TOF_ESPERA ms.
 * @param i sensor.
 * @param reg registro.
 * @param mascara bits a mirar.
 * @return 1 si se cumplio; 0 si se agoto el tiempo o fallo el bus (prende tof_falla).
 */
static int tof_esperar(int i, uint8_t reg, uint8_t mascara)
{
	uint32_t tl = ms;
	while ((tof_lee(i, reg) & mascara) == 0) {
		if (tof_falla || (uint32_t)(ms - tl) >= TOF_ESPERA) {
			tof_falla = 1;
			return 0;
		}
	}
	return 1;
}

/**
 * @brief Una calibracion de referencia (VHV o fase) del VL53L0X.
 * @param i sensor.
 * @param vhv 0x40 para la de VHV; 0x00 para la de fase.
 */
static void tof_calibrar(int i, uint8_t vhv)
{
	tof_esc(i, 0x00, 0x01 | vhv);		/* SYSRANGE_START */
	tof_esperar(i, 0x13, 0x07);			/* RESULT_INTERRUPT_STATUS */
	tof_esc(i, 0x0B, 0x01);				/* SYSTEM_INTERRUPT_CLEAR */
	tof_esc(i, 0x00, 0x00);
}

/** Ajustes de fabrica del VL53L0X (DefaultTuningSettings de la API de ST): pares registro, valor. */
static const uint8_t tof_ajustes[][2] = {
	{0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00}, {0x11, 0x00},
	{0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01}, {0x4E, 0x2C}, {0x48, 0x00},
	{0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09}, {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03},
	{0x40, 0x83}, {0x46, 0x25}, {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00},
	{0x52, 0x96}, {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
	{0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14}, {0x49, 0xFF},
	{0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00}, {0x78, 0x21}, {0xFF, 0x01},
	{0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF}, {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40},
	{0x0E, 0x06}, {0x20, 0x1A}, {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44},
	{0xFF, 0x01}, {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
	{0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00}, {0x70, 0x04},
	{0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00}, {0xFF, 0x01}, {0x0D, 0x01},
	{0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8}, {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01},
	{0xFF, 0x00}, {0x80, 0x00},
};

/**
 * @brief Inicializa un VL53L0X y lo deja midiendo en modo continuo. Bloquea hasta ~0,3 s.
 *
 * Pasos (los de Pololu): I/O a 2,8 V, leer la "stop variable", limite de senal 0,25 MCPS,
 * SPAD de referencia segun lo grabado en fabrica, ajustes de fabrica, interrupcion de
 * "medida nueva", calibraciones de VHV y de fase, y arranque continuo.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @return 1 si quedo midiendo; 0 si no responde, no es un VL53L0X o algo fallo.
 */
static int tof_iniciar(int i)
{
	tof_ok[i] = 0;
	tof_falla = 0;
	if (tof_lee(i, 0xC0) != 0xEE || tof_falla) {	/* IDENTIFICATION_MODEL_ID */
		return 0;
	}

	tof_esc(i, 0x89, tof_lee(i, 0x89) | 0x01);	/* VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV: I/O a 2,8 V */
	tof_esc(i, 0x88, 0x00);						/* I2C en modo estandar */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_stop[i] = tof_lee(i, 0x91);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);

	tof_esc(i, 0x60, tof_lee(i, 0x60) | 0x12);	/* MSRC_CONFIG_CONTROL: sin chequeo de limite MSRC y pre-range */
	uint8_t lim[2] = {0x00, 0x20};				/* FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT: 0,25 MCPS (Q9.7) */
	if (!i2c_escribir(tof_bus[i], TOF_DIR, 0x44, lim, 2)) {
		tof_falla = 1;
	}
	tof_esc(i, 0x01, 0xFF);						/* SYSTEM_SEQUENCE_CONFIG */

	/* Cantidad y tipo de SPAD de referencia grabados en fabrica. */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_esc(i, 0xFF, 0x06);
	tof_esc(i, 0x83, tof_lee(i, 0x83) | 0x04);
	tof_esc(i, 0xFF, 0x07);
	tof_esc(i, 0x81, 0x01);
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0x94, 0x6B);
	tof_esc(i, 0x83, 0x00);
	tof_esperar(i, 0x83, 0xFF);
	tof_esc(i, 0x83, 0x01);
	uint8_t info = tof_lee(i, 0x92);
	tof_esc(i, 0x81, 0x00);
	tof_esc(i, 0xFF, 0x06);
	tof_esc(i, 0x83, tof_lee(i, 0x83) & ~0x04);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);
	uint8_t cuenta = info & 0x7F;
	uint8_t apertura = (info >> 7) & 1;

	/* Habilitar esa cantidad de SPAD, desde el 12 si son de apertura (GLOBAL_CONFIG_SPAD_ENABLES_REF_0..5). */
	uint8_t mapa[6];
	if (!i2c_leer(tof_bus[i], TOF_DIR, 0xB0, mapa, 6)) {
		tof_falla = 1;
	}
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x4F, 0x00);						/* DYNAMIC_SPAD_REF_EN_START_OFFSET */
	tof_esc(i, 0x4E, 0x2C);						/* DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD */
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0xB6, 0xB4);						/* GLOBAL_CONFIG_REF_EN_START_SELECT */
	uint8_t primero = apertura ? 12 : 0;
	uint8_t habilitados = 0;
	for (uint8_t k = 0; k < 48; k++) {
		uint8_t bit = 1 << (k % 8);
		if (k < primero || habilitados == cuenta) {
			mapa[k / 8] &= ~bit;
		} else if (mapa[k / 8] & bit) {
			habilitados++;
		}
	}
	if (!i2c_escribir(tof_bus[i], TOF_DIR, 0xB0, mapa, 6)) {
		tof_falla = 1;
	}

	for (uint32_t k = 0; k < sizeof(tof_ajustes) / sizeof(tof_ajustes[0]); k++) {
		tof_esc(i, tof_ajustes[k][0], tof_ajustes[k][1]);
	}

	/* Interrupcion (bit en RESULT_INTERRUPT_STATUS) cuando hay medida nueva. */
	tof_esc(i, 0x0A, 0x04);						/* SYSTEM_INTERRUPT_CONFIG_GPIO */
	tof_esc(i, 0x84, tof_lee(i, 0x84) & ~0x10);	/* GPIO_HV_MUX_ACTIVE_HIGH: activo en bajo */
	tof_esc(i, 0x0B, 0x01);						/* SYSTEM_INTERRUPT_CLEAR */

	tof_esc(i, 0x01, 0xE8);						/* secuencia: sin MSRC ni TCC */
	tof_esc(i, 0x01, 0x01);
	tof_calibrar(i, 0x40);						/* VHV */
	tof_esc(i, 0x01, 0x02);
	tof_calibrar(i, 0x00);						/* fase */
	tof_esc(i, 0x01, 0xE8);

	/* Modo continuo: una medida tras otra. */
	tof_esc(i, 0x80, 0x01);
	tof_esc(i, 0xFF, 0x01);
	tof_esc(i, 0x00, 0x00);
	tof_esc(i, 0x91, tof_stop[i]);
	tof_esc(i, 0x00, 0x01);
	tof_esc(i, 0xFF, 0x00);
	tof_esc(i, 0x80, 0x00);
	tof_esc(i, 0x00, 0x02);						/* SYSRANGE_START: back-to-back */

	if (tof_falla) {
		return 0;
	}
	tof_mm[i] = TOF_FUERA;
	tof_ms[i] = ms;
	tof_ok[i] = 1;
	return 1;
}

/**
 * @brief Lee las medidas nuevas de los sensores que andan. Llamarla seguido desde el loop:
 *        pregunta cada TOF_PERIODO ms y no espera (un byte por sensor si no hay medida, tres
 *        transferencias si hay), para no frenar el lazo que comparte el bus.
 *
 * Si una lectura falla, el sensor queda marcado como caido; "tof" lo vuelve a iniciar.
 */
static void tof_actualizar(void)
{
	if ((uint32_t)(ms - tof_revisado) < TOF_PERIODO) {
		return;
	}
	tof_revisado = ms;
	for (int i = 0; i < 2; i++) {
		if (!tof_ok[i]) {
			continue;
		}
		tof_falla = 0;
		if ((tof_lee(i, 0x13) & 0x07) != 0) {		/* RESULT_INTERRUPT_STATUS: medida nueva */
			uint8_t d[2];
			if (!i2c_leer(tof_bus[i], TOF_DIR, 0x1E, d, 2)) {	/* RESULT_RANGE_STATUS + 10 */
				tof_falla = 1;
			}
			tof_esc(i, 0x0B, 0x01);					/* SYSTEM_INTERRUPT_CLEAR */
			if (!tof_falla) {
				tof_mm[i] = ((uint16_t)d[0] << 8) | d[1];
				tof_ms[i] = ms;
			}
		}
		if (tof_falla) {
			tof_ok[i] = 0;
		}
	}
}

/**
 * @brief Escribe el estado de un sensor: "tof1=123 mm", "tof1=fuera de rango",
 *        "tof1=sin medida" (no hubo medida nueva en 0,5 s) o "tof1=no responde".
 * @param txt donde se escribe.
 * @param n tamano de txt (al menos 32).
 * @param i sensor.
 */
static void tof_texto(char *txt, size_t n, int i)
{
	if (!tof_ok[i]) {
		snprintf(txt, n, "%s=no responde", tof_nombre[i]);
	} else if ((uint32_t)(ms - tof_ms[i]) > 500) {
		snprintf(txt, n, "%s=sin medida", tof_nombre[i]);
	} else if (tof_mm[i] >= TOF_FUERA) {
		snprintf(txt, n, "%s=fuera de rango", tof_nombre[i]);
	} else {
		snprintf(txt, n, "%s=%u mm", tof_nombre[i], tof_mm[i]);
	}
}

/**
 * @brief tof [live]: distancia de los dos sensores TOF200C.
 *
 * - tof      -> una linea con los dos: "tof1=123 mm   tof2=no responde". Antes vuelve a
 *               iniciar los que no andan (bloquea hasta ~0,3 s por sensor).
 * - tof live -> la misma linea cada 100 ms hasta que llega cualquier tecla.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_tof(int argc, const char *const *argv)
{
	char t[2][40];
	char resp[96];
	int live = (argc == 2 && strcmp(argv[1], "live") == 0);

	if (argc > 2 || (argc == 2 && !live)) {
		enviar("ERROR: uso: tof [live]\r\n");
		return;
	}
	for (int i = 0; i < 2; i++) {
		if (!tof_ok[i]) {
			tof_iniciar(i);
		}
	}
	/* Esperar la primera medida de los recien iniciados (~33 ms). Igual que tof_iniciar,
	 * esto frena el loop: no usar "tof" con el brazo moviendose. */
	uint32_t t0 = ms;
	while ((uint32_t)(ms - t0) < 60) {
		tof_actualizar();
	}
	if (!live) {
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s\r\n", t[0], t[1]);
		enviar(resp);
		return;
	}

	/* tof live: se queda aca hasta que llegue un byte por la UART. */
	enviar("tof live: cualquier tecla para salir\r\n");
	uint32_t tl = ms;
	while (rx_leer == rx_escribir) {
		int aviso = parada_revisar();
		aviso |= finales_revisar();
		aviso |= homing_actualizar();
		aviso |= lazo_actualizar();
		aviso |= mot_actualizar();
		tof_actualizar();
		if (aviso) {
			enviar("\r\n");
		}
		if ((uint32_t)(ms - tl) < 100) {
			continue;
		}
		tl += 100;
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s\r\n", t[0], t[1]);
		enviar(resp);
	}
	rx_leer = (rx_leer + 1) & (RX_TAM - 1);	/* descartar la tecla que corto */
}

/**
 * @brief Ejecuta un comando. microrl la llama al apretar Enter, con la linea separada en palabras.
 * @param argc cantidad de palabras.
 * @param argv palabras: argv[0] es el comando, argv[1] el primer dato.
 * @return siempre 0 (microrl pide que devuelva int).
 */
static int execute(int argc, const char *const *argv)
{
	if (strcmp(argv[0], "help") == 0) {
		cmd_help();
	} else if (strcmp(argv[0], "led") == 0) {
		cmd_led(argc, argv);
	} else if (strcmp(argv[0], "servo") == 0) {
		cmd_servo(argc, argv);
	} else if (strcmp(argv[0], "pote") == 0) {
		cmd_pote(argc, argv);
	} else if (strcmp(argv[0], "i2c") == 0) {
		cmd_i2c();
	} else if (strcmp(argv[0], "fin") == 0) {
		cmd_fin();
	} else if (strcmp(argv[0], "lazo") == 0) {
		cmd_lazo(argc, argv);
	} else if (strcmp(argv[0], "mover") == 0) {
		cmd_mover(argc, argv);
	} else if (strcmp(argv[0], "homing") == 0) {
		cmd_homing(argc, argv);
	} else if (strcmp(argv[0], "pos") == 0) {
		cmd_pos();
	} else if (strcmp(argv[0], "ir") == 0) {
		cmd_ir(argc, argv);
	} else if (strcmp(argv[0], "mot") == 0) {
		cmd_mot(argc, argv);
	} else if (strcmp(argv[0], "tof") == 0) {
		cmd_tof(argc, argv);
	} else {
		enviar("ERROR: comando desconocido: ");
		enviar(argv[0]);
		enviar("\r\n");
	}
	return 0;
}

/* ===================================================================== INTERRUPCION */

/**
 * @brief Interrupcion del SysTick (cada 1 ms): cuenta milisegundos y vigila el extremo.
 *
 * Los finales de hombro y codo ya no se vigilan aca: estan en el PCF8574, que se lee por
 * I2C desde el loop (finales_revisar).
 */
void SysTick_Handler(void)
{
	ms++;
	ext_vigilar();
}

/**
 * @brief Interrupcion de USART1: guarda el byte recibido en el buffer circular.
 *
 * Leer SR y despues DR tambien borra el error de overrun, si lo hubo.
 * Si el buffer esta lleno, el byte se descarta.
 */
void USART1_IRQHandler(void)
{
	if (USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) {
		uint8_t dato = USART1->DR;
		uint8_t siguiente = (rx_escribir + 1) & (RX_TAM - 1);
		if (siguiente != rx_leer) {
			rx_buf[rx_escribir] = dato;
			rx_escribir = siguiente;
		}
	}
}

/* ============================================================================= MAIN */

/**
 * @brief Configura el reloj, el LED, USART1, los PWM de los servos, los I2C y la consola, y
 *        procesa los bytes que deja la interrupcion.
 */
int main(void)
{
	reloj_100mhz();

	/* SysTick: una interrupcion por milisegundo (100 MHz / 1000). */
	SysTick_Config(SystemCoreClock / 1000);

	/* Relojes de los perifericos. */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN | RCC_APB1ENR_I2C1EN
				  | RCC_APB1ENR_I2C2EN;
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_SYSCFGEN;
	(void)RCC->APB2ENR;	/* esperar a que el reloj quede habilitado (errata del F4) */

	/* ---- LED: PC13 como salida, apagado. ---- */
	GPIOC->BSRR = GPIO_BSRR_BS13;
	GPIOC->MODER |= GPIO_MODER_MODER13_0;

	/* ---- USART1: PA9 (TX) y PA10 (RX) en funcion alternativa 7. RX con pull-up. ---- */
	GPIOA->MODER |= GPIO_MODER_MODER9_1 | GPIO_MODER_MODER10_1;
	GPIOA->AFR[1] |= (7 << GPIO_AFRH_AFSEL9_Pos) | (7 << GPIO_AFRH_AFSEL10_Pos);
	GPIOA->PUPDR |= GPIO_PUPDR_PUPDR10_0;

	/* 115200 baudios: BRR = 100 MHz / 115200 = 868. 8N1 es la configuracion de reset.
	 * RXNEIE: interrupcion por cada byte recibido. */
	USART1->BRR = 868;
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
	NVIC_EnableIRQ(USART1_IRQn);

	/* ---- Servos: PA6 (TIM3_CH1), PA7 (TIM3_CH2) y PB6 (TIM4_CH1) en funcion alternativa 2. ---- */
	GPIOA->MODER |= GPIO_MODER_MODER6_1 | GPIO_MODER_MODER7_1;
	GPIOA->AFR[0] |= (2 << GPIO_AFRL_AFSEL6_Pos) | (2 << GPIO_AFRL_AFSEL7_Pos);
	GPIOB->MODER |= GPIO_MODER_MODER6_1;
	GPIOB->AFR[0] |= (2 << GPIO_AFRL_AFSEL6_Pos);

	/* PWM de 50 Hz: el timer cuenta de a 1 us (100 MHz / (99 + 1)) y da la vuelta cada
	 * 20000 us. Modo PWM 1 (pin en alto mientras la cuenta < CCR), con precarga para que
	 * el pulso nuevo arranque recien en el periodo siguiente. Los canales quedan
	 * desconectados del pin (CCER = 0) hasta que un comando les da un angulo. */
	TIM3->PSC = 99;
	TIM3->ARR = 19999;
	TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE
				| (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
	TIM3->EGR = TIM_EGR_UG;		/* carga PSC y ARR ahora */
	TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

	TIM4->PSC = 99;
	TIM4->ARR = 19999;
	TIM4->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
	TIM4->EGR = TIM_EGR_UG;
	TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

	/* ---- I2C (encoders AS5600): I2C1 en PB8 (SCL) y PB9 (SDA), funcion alternativa 4;
	 *      I2C2 en PB10 (SCL, AF4) y PB3 (SDA, AF9). Salidas open-drain con pull-up
	 *      interno (los modulos AS5600 suelen traer sus propias resistencias). ---- */
	GPIOB->MODER |= GPIO_MODER_MODER3_1 | GPIO_MODER_MODER8_1 | GPIO_MODER_MODER9_1 | GPIO_MODER_MODER10_1;
	GPIOB->OTYPER |= GPIO_OTYPER_OT3 | GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9 | GPIO_OTYPER_OT10;
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR3_0 | GPIO_PUPDR_PUPDR8_0 | GPIO_PUPDR_PUPDR9_0 | GPIO_PUPDR_PUPDR10_0;
	GPIOB->AFR[0] |= (9 << GPIO_AFRL_AFSEL3_Pos);
	GPIOB->AFR[1] |= (4 << GPIO_AFRH_AFSEL8_Pos) | (4 << GPIO_AFRH_AFSEL9_Pos) | (4 << GPIO_AFRH_AFSEL10_Pos);

	/* 100 kHz, con reset previo: si al arrancar el I2C vio un flanco raro en los pines,
	 * puede quedar marcado como ocupado (BUSY) y no generar nunca el START. */
	i2c_iniciar(I2C1);
	i2c_iniciar(I2C2);

	/* ---- Finales de hombro y codo: en el PCF8574 (I2C1), los lee finales_revisar() desde el
	 *      loop. Si no esta conectado, el resto anda igual (sin finales ni homing). ----
	 *
	 * Pines que la PCB nueva reserva y que aca no se tocan (quedan entradas, como despues del
	 * reset): PA2/PA3/PA12 (RS-485), PA8/PA15/PB13/PB14/PB15 (CAN: SCK, MOSI y CS tienen
	 * pull-up a 5 V, no se pueden manejar en push-pull) y PA11 (INT del PCF8574). */

	/* ---- Motores del extremo (L298N): IN1 PB1, IN2 PB7, IN3 PA4, IN4 PA5 como salidas en
	 *      bajo (motores sueltos). ENA PA0 y ENB PA1 en funcion alternativa 1 (TIM2_CH1 y
	 *      TIM2_CH2): PWM de ~1 kHz, el timer cuenta de a 0,99 us (100 MHz / 99) hasta 999.
	 *      1010 Hz y no 1000: asi el SysTick, que muestrea los KY cada 1 ms, no cae siempre
	 *      en la misma fase del PWM (donde puede haber un pico de conmutacion).
	 *      Arrancan en 0 % (EN en bajo). ---- */
	GPIOB->BSRR = GPIO_BSRR_BR1 | GPIO_BSRR_BR7;
	GPIOA->BSRR = GPIO_BSRR_BR4 | GPIO_BSRR_BR5;
	GPIOB->MODER |= GPIO_MODER_MODER1_0 | GPIO_MODER_MODER7_0;
	GPIOA->MODER |= GPIO_MODER_MODER4_0 | GPIO_MODER_MODER5_0;
	GPIOA->MODER |= GPIO_MODER_MODER0_1 | GPIO_MODER_MODER1_1;
	GPIOA->AFR[0] |= (1 << GPIO_AFRL_AFSEL0_Pos) | (1 << GPIO_AFRL_AFSEL1_Pos);
	TIM2->PSC = 98;
	TIM2->ARR = MOT_PWM_MAX - 1;
	TIM2->CCR1 = 0;
	TIM2->CCR2 = 0;
	TIM2->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
	TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

	/* ---- Sensores KY (ENC_A PB4 = motor A, ENC_B PB5 = motor B) como entradas con pull-up
	 *      (la placa tiene filtro RC y la pull-up la trae la barrera). Los muestrea el SysTick
	 *      cada 1 ms (mot_muestrear). ---- */
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR4_0 | GPIO_PUPDR_PUPDR5_0;
	for (volatile int k = 0; k < 1000; k++) {
	}										/* que la pull-up asiente */
	mot_nivel[0] = (GPIOB->IDR >> mot_hw[0].ky) & 1;	/* nivel de partida */
	mot_nivel[1] = (GPIOB->IDR >> mot_hw[1].ky) & 1;

	/* ---- Finales del extremo: FC_Z PB12 (axial, arriba) y FC_ROT PB0 (giro) como entradas
	 *      con pull-up (la placa ademas trae 10 kΩ a 3,3 V y filtro RC). Los lee el SysTick
	 *      cada 1 ms (ext_vigilar), sin interrupcion. ---- */
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR12_0 | GPIO_PUPDR_PUPDR0_0;

	/* ---- Sensores TOF200C: ya con el I2C y el SysTick andando. Si alguno no responde,
	 *      queda "no responde" y el comando tof lo vuelve a intentar. El VL53L0X tarda
	 *      ~2 ms en arrancar despues de alimentarse: el resto del arranque ya lo cubre. ---- */
	tof_iniciar(0);
	tof_iniciar(1);

	/* ---- Consola: microrl escribe con enviar() y al Enter llama a execute(). ---- */
	microrl_init(&rl, enviar);
	microrl_set_execute_callback(&rl, execute);
	/* La fecha de compilacion confirma que la placa tiene el firmware nuevo. */
	enviar("\r\nSCARA v3 (compilado " __DATE__ " " __TIME__ ") - escribi help\r\n");
	microrl_insert_char(&rl, KEY_CR);	/* muestra el prompt */

	while (1) {
		/* Pasar a la consola todo lo que haya en el buffer. */
		while (rx_leer != rx_escribir) {
			uint8_t dato = rx_buf[rx_leer];
			rx_leer = (rx_leer + 1) & (RX_TAM - 1);
			microrl_insert_char(&rl, dato);
		}

		/* Parada de emergencia, finales de carrera y lazos. Si alguno aviso algo, redibujar
		 * el prompt y lo que se estaba escribiendo (Ctrl+R en microrl). */
		int aviso = parada_revisar();
		aviso |= finales_revisar();
		aviso |= homing_actualizar();
		aviso |= lazo_actualizar();
		aviso |= mot_actualizar();
		tof_actualizar();
		if (aviso) {
			microrl_insert_char(&rl, KEY_DC2);
		}
	}
}

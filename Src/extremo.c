/**
 * @file    extremo.c
 * @brief   Extremo: motores N20 (L298N) que suben, bajan y giran la barra del gripper.
 *
 * Pines: IN1 PA2, IN2 PA3, IN3 PA4, IN4 PA5; ENA PA0 (TIM2_CH1), ENB PA1 (TIM2_CH2);
 * sensores KY: PB5 (motor A) y PB4 (motor B), muestreados por el SysTick cada 1 ms.
 * Finales axial y de giro: P4 y P5 del PCF8574 (seguridad.c los lee, ext_vigilar los filtra).
 *
 * Organizacion: datos, salidas a los motores, muestreo y control (desde el SysTick),
 * avisos (mot_actualizar, desde el loop), comando mot y la API que usa el ciclo.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "extremo.h"
#include "sistema.h"
#include "consola.h"
#include "seguridad.h"

/* ======================================================================== EXTREMO */

#define MOT_PWM_MAX 1000	///< CCR de TIM2 para el 100 % (ARR + 1, periodo de 1 ms).
#define MOT_TIEMPO 2000		///< Duracion de "mot igual/opuesto" [ms].
#define MOT_FLANCOS_RANURA 2	///< El KY cuenta los dos flancos: 2 por ranura, 60 por vuelta del disco (30 ranuras).
#define MOT_QUIETO 50		///< ms sin flancos para dar a un motor por quieto.
#define MOT_REBOTE 4		///< Muestras (ms) de mas que tiene que juntar un nivel nuevo del KY para contar
							///< el flanco (filtro integrador, ver mot_muestrear). 28/11/2026, N20 nuevos: con
							///< muestras seguidas y 8 ms el ruido cortaba cada nivel y no contaba casi nada.
#define MOT_SIN_PULSOS 400	///< ms con potencia y sin ningun flanco: sensor que no cuenta o motor trabado.
#define MOT_DESVIO_MAX 20	///< Flancos que un motor puede atrasarse o adelantarse de la referencia.
#define MOT_IGUALAR 3		///< Flancos de mas que puede andar un motor para igualar al otro, que se paso.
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
	/* 19/11/2026: el usuario cambio los cables; "mot igual +" giraba horario y "mot opuesto +"
	 * subia. Cuadra con los canales cruzados: el canal B del L298N mueve el motor A y el
	 * canal A mueve el B al reves. Los KY siguen a su motor (PB4 = A, PB5 = B). */
	/* 28/11/2026, N20 nuevos: los KY quedaron cruzados. Con "mot paso sube 3" solo el B tenia
	 * potencia y contaba el KY de PB4 (~100 flancos/s), mientras el de PB5 no se movia: el
	 * motor A se lee en PB5 y el B en PB4. */
	{GPIOA, 4, 5, &TIM2->CCR2, 5},		/* A: + con IN3 PA4, - con IN4 PA5, ENB PA1 (TIM2_CH2), KY PB5 */
	/* 26/11/2026, PCB nueva: IN1/IN2 pasan de PB1/PB7 a PA2/PA3, mismo sentido. Sin probar:
	 * verificarlo con "mot igual +" (tiene que bajar).
	 * 28/11/2026, N20 de menos rpm: "mot igual" giraba horario y "mot opuesto" bajaba: el B
	 * nuevo gira al reves. Se invierten IN1/IN2 del B. */
	{GPIOA, 3, 2, &TIM2->CCR1, 4},		/* B: + con IN2 PA3, - con IN1 PA2, ENA PA0 (TIM2_CH1), KY PB4 */
};

static volatile uint32_t mot_pulsos[2];		///< Flancos contados por cada sensor KY, sin signo.
static volatile uint32_t mot_rebotes[2];	///< Flancos descartados como rebote.
volatile int32_t mot_pos[2];			///< Posicion de cada motor en flancos, con signo.
static volatile int8_t mot_sentido[2];		///< Sentido mandado: +1, -1, o 0 (suelto).
static volatile int8_t mot_cuenta[2] = {1, 1};	///< Sentido con que se cuentan los flancos: el ultimo
												///< mandado (sigue valiendo mientras va suelto).
static volatile uint8_t mot_nivel[2];		///< Nivel del KY en el ultimo flanco contado.
static volatile uint32_t mot_flanco_ms[2];	///< Instante del ultimo flanco contado [ms].
static volatile uint32_t mot_marcha_ms[2];	///< Instante desde el que el motor tiene potencia [ms].
static volatile uint32_t mot_potencia_ms[2];	///< Ultimo instante con potencia en el motor [ms].
static volatile uint32_t mot_ignorados[2];	///< Flancos sin potencia, que no se sumaron a mot_pos.
static volatile int8_t mot_dir_ult[2];		///< Sentido del ultimo "mot paso"/"mot giro" de cada motor; 0 =
											///< no se sabe de que lado quedo apoyado el engranaje.
static int32_t mot_juego = 2;				///< Juego del engranaje al invertir el sentido [flancos de cada
											///< motor]. 28/11/2026, N20 nuevos: 2 flancos (7 grados), probado a ojo
											///< con +90/0/-90/0 (con 6 se pasaba 15 grados al volver). Antes,
											///< "mot paso baja 1" despues de subir no movia la barra.
#define MOT_INERCIA 100		///< ms despues de cortar la potencia en que todavia se cuentan flancos (el
							///< N20 sigue 2 o 3 flancos por inercia). Despues no: con el disco parado
							///< en el borde de una ranura el KY oscila y contaba solo (28/11/2026: el A
							///< sumo 80 flancos quieto, con 4884 rebotes).
/* MOT_MGRADOS_FLANCO y MOT_DECIMAS_MM_VUELTA estan en extremo.h. Las distancias en flancos de
 * aca abajo se pasaron el 28/11/2026 a la escala medida con los N20 de menos rpm (0,11 mm
 * por flanco); el recorrido no se volvio a medir. */
/** Grados del gripper para un giro en flancos ((A - B) / 2). */
static int32_t giro_grados(int32_t giro)
{
	return giro * MOT_MGRADOS_FLANCO / 1000;
}

/** Flancos de giro ((A - B) / 2) mas cercanos a un angulo del gripper en grados (redondea a los dos lados). */
static int32_t giro_flancos(int32_t grados)
{
	return (grados >= 0) ? (grados * 1000 + MOT_MGRADOS_FLANCO / 2) / MOT_MGRADOS_FLANCO
						 : -((-grados * 1000 + MOT_MGRADOS_FLANCO / 2) / MOT_MGRADOS_FLANCO);
}

/* Torsion del extremo: 28/11/2026, con los dos motores contando lo mismo, bajar 25 mm (227
 * flancos) giraba la garra ~20 grados antihorario y subirlos la volvia al frente: el mecanismo
 * gira la garra en proporcion al desplazamiento (los KY cuentan bien, rebotes ~0). Se compensa
 * en los desplazamientos haciendo andar al A un poco mas que al B (mov.escala), y el giro real
 * descuenta lo que esa diferencia mete en (A - B) / 2 desde la altura del ultimo cero de giro.
 * 29/11/2026, recalibrada con los sensores arreglados: con 25, bajar 50 mm giraba la garra +30
 * grados (se pasaba); con 9, de +3 a +3 grados. */
static int32_t mot_torsion = 9;		///< Flancos de giro cada 1000 flancos de altura ("mot torsion n").
static int32_t mot_giro_ref;		///< (A + B) / 2 donde el giro real valia (A - B) / 2 (homing, cero).

/** Giro real del gripper [flancos de giro, + horario], sin la compensacion de la torsion. */
static int32_t giro_actual(void)
{
	int32_t a = mot_pos[0], b = mot_pos[1];
	return (a - b) / 2 - mot_torsion * ((a + b) / 2 - mot_giro_ref) / 1000;
}

#define MOT_RECORRIDO 765	///< Recorrido de la barra desde el fondo hasta el final axial [flancos]: 84,2 mm
							///< (722 con los primeros N20).

int32_t mot_tope;		///< (A + B) / 2 con la barra arriba, en el final axial [flancos].
uint8_t mot_tope_ok;		///< 1 = mot_tope es valido (se vio el final axial desde que se puso el cero).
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
#define MOT_HOMING_BAJA 45	///< Cuanto baja antes de buscar el final axial si ya lo tocaba [flancos]: 5 mm.
#define MOT_HOMING_BAJA_GIRO 18	///< Cuanto baja desde el final axial antes de buscar el de giro [flancos]:
								///< 2 mm. Pegada arriba la garra se trababa a 180 grados sin pulsar el
								///< final de giro; con 4 mm no lo alcanzaba (16/11/2026).
#define MOT_GIRO_FIN_MEDIDO 1	///< 1 = MOT_GIRO_FIN ya se midio y el homing pone el cero de giro.
#define MOT_GIRO_FIN (-22)	///< Giro en el tope de giro respecto del 0 del gripper [flancos de giro]:
							///< el 16/11/2026, desde la garra frontal, se trabo a -180, -180 y -174
							///< grados (el ultimo ya bajando 2 mm). Con -29 la garra quedaba 3 grados
							///< horario de frontal; con -28 queda 3 antihorario (la resolucion es 6).
							///< 27/11/2026, PCB nueva: con -28 quedaba cruzada hacia horario; -27
							///< endereza 6 grados menos.
							///< Antes: -144 (final de giro).
							///< 28/11/2026: -30 = -105 grados: ahi se pulso el final de giro en un
							///< "mot homing" que arranco con la garra de frente (N20 de menos rpm). El
							///< -147 de antes era un motor frenado, no el final.
							///< 28/11/2026, final de giro nuevo: -22 (-77 grados). Despues del homing
							///< con -30 el frente quedaba a -7/-8,6 flancos de la cuenta.
#define MOT_HOMING_PWM 800	///< Potencia fija con que el homing empuja el giro contra el final [0..1000]:
							///< con 600 no llegaba a pulsarlo (28/11/2026).
#define MOT_HOMING_GIRO_MS 20000	///< Tiempo maximo empujando el giro sin pulsar el final [ms].
uint8_t mot_homing;		///< Fase de "mot homing" (HOM_*).
uint8_t mot_homing_ok;		///< 1 si el ultimo "mot homing" termino bien (0 mientras corre o si fallo).
static int32_t hom_giro_antes;	///< Giro al empezar el homing [flancos de giro].
static int32_t hom_a0, hom_b0;	///< Posicion de A y B al empezar a empujar el giro [flancos].
static int mov_arrancar(int desp, int giro, int32_t d);
static volatile uint8_t mot_activo;			///< 1 mientras corre "mot igual/opuesto".
static uint32_t mot_inicio;					///< Instante en que arranco [ms].
static uint32_t mot_tiempo = MOT_TIEMPO;	///< Cuanto dura la corrida actual [ms].

/** Ajustes del control de movimiento. */
static int32_t mot_vel = 60;		///< Velocidad maxima de la referencia [flancos/s]. 28/11/2026, N20 de
									///< menos rpm: a 70 el B llegaba a 1000 de potencia; 60 deja margen
									///< (6,6 mm/s, 210 grados/s). Antes 30.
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
	int32_t escala[2];			///< Flancos de cada motor cada 1000 de la referencia (torsion).
	int32_t u[2];				///< Ultima potencia mandada, con signo relativo a dir.
	uint32_t llego_ms;			///< Instante en que la referencia llego al final [ms].
	volatile uint8_t fin;		///< 1 = llego, 2 = no se acomodo, 3 = se aparto de la referencia.
} mov;

static volatile int8_t mov_desp;			///< Movimiento en curso: +1 baja, -1 sube, 0 nada.
static volatile int8_t mov_giro;			///< Movimiento en curso: +1 horario, -1 antihorario, 0 nada.

volatile uint8_t ext_fin[2] = {1, 1};	///< 1 = pulsado, filtrado 3 ms. Arranca pulsado hasta leerlo.
static volatile uint8_t ext_fin_cuenta[2];		///< ms seguidos con el pin distinto del estado filtrado.
volatile uint8_t ext_parada;			///< Motivo de la ultima parada (ver mot_actualizar).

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
void mot_cortar(int frenar)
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

static uint8_t mot_distinto[2];	///< Integrador: muestras de mas con el KY en un nivel distinto de mot_nivel.

/**
 * @brief Lee los sensores KY y cuenta los flancos. La llama el SysTick cada 1 ms.
 *
 * Por muestreo y no por interrupcion: con los motores andando la salida del KY tiene
 * rebotes y picos (hubo 60 flancos falsos en 3 ranuras), y leer el nivel dentro de la
 * interrupcion perdia flancos reales. Filtro integrador: cada muestra del nivel nuevo suma 1
 * y cada una del nivel viejo resta 1; el flanco cuenta al juntar MOT_REBOTE. Un pico suelto
 * solo atrasa el flanco 1 ms, en vez de volver la cuenta a cero. A fondo cada nivel dura ~14 ms.
 * El KY no da el sentido: se suma con el ultimo mandado (mot_cuenta). Sin potencia desde
 * hace MOT_INERCIA ms los flancos solo van a mot_pulsos (diagnostico), no a la posicion.
 */
static void mot_muestrear(void)
{
	for (int i = 0; i < 2; i++) {
		if (mot_sentido[i] != 0) {
			mot_potencia_ms[i] = ms;
		}
		uint8_t nivel = (GPIOB->IDR >> mot_hw[i].ky) & 1;
		if (nivel == mot_nivel[i]) {
			if (mot_distinto[i] != 0) {
				mot_rebotes[i]++;
				mot_distinto[i]--;
			}
		} else if (++mot_distinto[i] >= MOT_REBOTE) {
			mot_distinto[i] = 0;
			mot_nivel[i] = nivel;
			mot_pulsos[i]++;
			if ((uint32_t)(ms - mot_potencia_ms[i]) < MOT_INERCIA) {
				mot_pos[i] += mot_cuenta[i];
				mot_flanco_ms[i] = ms;
			} else {
				mot_ignorados[i]++;
				mot_dir_ult[i] = 0;	/* lo movieron a mano (o el KY oscila): el juego no se sabe */
			}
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
	int32_t avance[2];	/* recorrido de cada motor [milesimas de flanco] */
	int32_t meta[2];	/* donde termina cada motor [milesimas de flanco] */
	for (int i = 0; i < 2; i++) {
		/* Normalizado a la referencia: en un desplazamiento el A tiene que andar mas (torsion). */
		avance[i] = mov.dir[i] * (mot_pos[i] - mov.inicio[i]) * 1000000 / mov.escala[i];
	}
	/* Si un motor se paso del final (inercia al frenar), el otro avanza lo mismo, hasta
	 * MOT_IGUALAR flancos: cada flanco de diferencia entre A y B gira la garra 3 grados, y uno
	 * o dos flancos de mas en el recorrido no importan (28/11/2026: el B se pasaba 1 a 3
	 * flancos y la garra quedaba girada). Se iguala hasta quedar a 1 flanco, la resolucion
	 * del KY: igualando justo, el que avanzaba tambien se pasaba 1 por inercia y los dos se
	 * iban empujando hasta el tope. */
	for (int i = 0; i < 2; i++) {
		int32_t exceso = avance[1 - i] - mov.total - 1000;
		if (exceso < 0) {
			exceso = 0;
		} else if (exceso > MOT_IGUALAR * 1000) {
			exceso = MOT_IGUALAR * 1000;
		}
		meta[i] = mov.total + exceso;
		llegaron[i] = (avance[i] >= meta[i]);
	}

	for (int i = 0; i < 2; i++) {
		/* atraso en milesimas de flanco, positivo = el motor esta detras de la referencia */
		int32_t atraso = mov.r - avance[i];
		if (labs(atraso) > MOT_DESVIO_MAX * 1000) {
			mot_cortar(1);
			mov.fin = 3;
			return;
		}
		/* "Sin pulsos" cuenta solo mientras el motor esta atrasado 2 flancos o mas: ahi tiene
		 * que moverse. Adelantado o al dia puede quedarse quieto esperando a la referencia con
		 * poca potencia, y con el juego del engranaje al cambiar de sentido tarda en arrancar
		 * (28/11/2026, N20 nuevos: cortaba con los dos motores adelantados). */
		if (atraso < 2000) {
			mot_marcha_ms[i] = ms;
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
			/* Adelantado de la referencia: suelto. Con mot_pwm0 el N20 ya anda mas rapido que
			 * una referencia corta, y empujarlo hasta 1,25 flancos adelante lo hacia ir a
			 * tirones, cada motor por su lado (28/11/2026). */
			if (atraso <= 0) {
				/* Frenado y no suelto: suelto seguia de largo por inercia y en un giro de 90
				 * grados los dos se pasaban 3 flancos (18 grados, 28/11/2026). */
				mot_frenar(i);
			} else {
				u = mot_pwm0 + mot_kv * mov.v / 1000 + mot_kp * atraso / 1000;
				mot_poner(i, mov.dir[i], (uint32_t)u);
			}
		} else if (meta[i] - avance[i] >= 1000) {
			/* Mas 1 por ms desde que llego la referencia: arrancando desde quieto el N20 pide
			 * mas que andando, y sin esto el motor A quedaba a 3 o 4 flancos (28/11/2026, 7 V). */
			u = mot_pwm0 + mot_kp * (meta[i] - avance[i] - 1000) / 1000 + (int32_t)(ms - mov.llego_ms);
			if (u > MOT_PWM_MAX) {
				u = MOT_PWM_MAX;
			}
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
 * - Finales: P4 axial (arriba) y P5 giro (girando antihorario estando arriba) del PCF8574, que
 *   lee el loop (ext_fin_crudo). Normal cerrados a GND con pull-up: 1 = pulsado (o cable
 *   cortado; sin PCF8574 tambien). Un cambio cuenta si dura 3 ms.
 *   Si el movimiento va hacia un final pulsado, frena los dos motores.
 * - Motor con potencia y sin flancos durante MOT_SIN_PULSOS ms: frena los dos.
 * - (Sin limite de giro del gripper: se saco a pedido del usuario.)
 * El motivo queda en ext_parada.
 */
void ext_vigilar(void)
{
	__disable_irq();
	mot_muestrear();
	for (int j = 0; j < 2; j++) {
		uint8_t pin = ext_fin_crudo[j];
		if (pin == ext_fin[j]) {
			ext_fin_cuenta[j] = 0;
		} else if (++ext_fin_cuenta[j] >= 3) {
			ext_fin[j] = pin;
			ext_fin_cuenta[j] = 0;
		}
	}
	/* Con el final axial pulsado la barra esta arriba: es la referencia del recorrido. Solo
	 * con el PCF8574 leido (sin el, o hasta leerlo, ext_fin queda en 1). */
	if (pcf_ok && ext_fin_crudo[0] && ext_fin[0]) {
		mot_tope = (mot_pos[0] + mot_pos[1]) / 2;
		mot_tope_ok = 1;
	}
	/* Sin corte por el fondo del recorrido ni por bajar sin mot homing: a pedido del usuario
	 * (19/11/2026). Habia quedado aca al pasar a modulos el 27/11 y freno un "mot paso baja 1"
	 * el 28/11. */
	if (ext_fin[0] && mov_desp < 0) {
		mot_cortar(1);
		ext_parada = 1;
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
		if (mot_sentido[i] != 0 && !mot_activo && !(mov.activo && mov.r == mov.total)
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
 * @brief Empuja el giro antihorario contra el final de giro, con potencia fija.
 * @return 1 (arranco).
 */
static int hom_empujar(void)
{
	/* Sin control y sin cortar por "sin pulsos": para pulsar el final la barra tiene que hacer
	 * fuerza y en ese tramo un disco puede frenarse (28/11/2026). Lo corta el final de giro
	 * (ext_vigilar, con mov_giro < 0) o mot_actualizar por angulo o por tiempo. */
	__disable_irq();
	hom_a0 = mot_pos[0];
	hom_b0 = mot_pos[1];
	mov_desp = 0;
	mov_giro = -1;
	mot_poner(0, -1, MOT_HOMING_PWM);	/* antihorario: A - y B + */
	mot_poner(1, 1, MOT_HOMING_PWM);
	mot_dir_ult[0] = -1;				/* el enderezado compensa el juego */
	mot_dir_ult[1] = 1;
	mot_inicio = ms;
	mot_tiempo = MOT_HOMING_GIRO_MS;
	mot_activo = 1;
	__enable_irq();
	return 1;
}

/**
 * @brief Sigue "mot homing" con cada fin de movimiento o parada. La llama mot_actualizar.
 *
 * Fases: (si arranco en el final axial, baja 5 mm) -> sube hasta el final axial -> baja
 * 2 mm -> empuja el giro antihorario hasta pulsar el final de giro (hom_empujar) -> gira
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
		ok = mov_arrancar(-1, 0, MOT_RECORRIDO + 100);
		enviar("\r\nmot homing: subiendo hasta el final axial");
	} else if (mot_homing == HOM_SUBE && p == 1) {
		mot_homing = HOM_BAJA_GIRO;
		ok = mov_arrancar(1, 0, MOT_HOMING_BAJA_GIRO);
		enviar("\r\nmot homing: arriba; bajando 2 mm para buscar el final de giro");
	} else if (mot_homing == HOM_BAJA_GIRO && (f == 1 || f == 2)) {
		mot_homing = HOM_GIRA;
		ok = hom_empujar();
		enviar("\r\nmot homing: girando antihorario hasta el final de giro");
	} else if (mot_homing == HOM_GIRA && p == 2) {
		/* Solo el final de giro es la referencia. Antes tambien un motor frenado (sin pulsos
		 * o apartado), y el 28/11/2026 tomo como final un disco frenado a -147 grados. */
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
				 " de partida; enderezando a 0", giro_grados(giro), giro_grados(giro) - giro_grados(hom_giro_antes));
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
		mot_giro_ref = (mot_pos[0] + mot_pos[1]) / 2;	/* el giro real vale 0 a esta altura */
		__enable_irq();
		mot_homing = HOM_BAJA_FIN;
		ok = mov_arrancar(1, 0, MOT_HOMING_BAJA - MOT_HOMING_BAJA_GIRO);
		enviar("\r\nmot homing: bajando 3 mm mas (5 mm bajo el final axial)");
	} else if (mot_homing == HOM_BAJA_FIN && (f == 1 || f == 2)) {
		mot_homing = HOM_NO;
		mot_homing_ok = 1;
		char t1[40];
		texto_altura(t1, sizeof(t1));
		snprintf(resp, sizeof(resp), "\r\nmot homing: listo; %s, giro %+ld grados", t1, giro_grados(giro));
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
int mot_actualizar(void)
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
	if (mot_homing == HOM_GIRA && mot_activo) {
		/* Empujando el giro: corta solo por tiempo si no pulsa el final. Sin limite de angulo,
		 * a pedido del usuario (28/11/2026): para pulsar el final la barra tiene que hacer
		 * fuerza y las cuentas no sirven ahi. Antes del giro de 180 hay un tope mecanico. */
		int32_t g = ((mot_pos[0] - hom_a0) - (mot_pos[1] - hom_b0)) / 2;
		if ((uint32_t)(ms - mot_inicio) >= mot_tiempo) {
			__disable_irq();
			mot_cortar(1);
			__enable_irq();
			mot_homing = HOM_NO;
			snprintf(resp, sizeof(resp), "\r\nmot homing: ERROR, no se pulso el final de giro (giro %+ld grados, %lu ms)",
					 giro_grados(g), (unsigned long)(ms - mot_inicio));
			enviar(resp);
			aviso = 1;
		}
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
	if (h != 1 && (p || f)) {
		ext_resultado = (f == 1 && !p) ? EXT_LISTO : EXT_ERROR;	/* para el ciclo */
	}
	if (h != 0) {
		aviso = 1;
	}
	if (h == 1) {
		return aviso;
	}
	if (p) {
		static const char *const motivo[8] = {
			"final axial pulsado", "final de giro pulsado", "motor A sin pulsos del sensor",
			"motor B sin pulsos del sensor", "gripper en el limite de giro (+-90 grados)",
			"fondo del recorrido (o falta mot homing)", "boton de emergencia", "emergencia remota (Modbus)"};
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
				 estado[f - 1], a, b, t1, giro_grados(giro_actual()));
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
	/* Juego: si los dos invierten el sentido, primero recorren mot_juego flancos que no mueven
	 * la barra. Se agregan al recorrido y se descuentan de la posicion antes de arrancar, asi al
	 * terminar mot_pos dice donde quedo la barra. Con el sentido desconocido (despues de un
	 * reset, "mot cero" o de moverlo a mano) no se compensa: a lo sumo se queda corto. Si
	 * invierte uno solo, tampoco (los dos siguen la misma referencia). */
	int32_t juego = (mot_dir_ult[0] == -da && mot_dir_ult[1] == -db) ? mot_juego : 0;
	__disable_irq();
	mot_pos[0] -= da * juego;
	mot_pos[1] -= db * juego;
	mot_dir_ult[0] = da;
	mot_dir_ult[1] = db;
	mov.inicio[0] = mot_pos[0];
	mov.inicio[1] = mot_pos[1];
	mov.dir[0] = da;
	mov.dir[1] = db;
	mov.escala[0] = (desp != 0) ? 1000 + mot_torsion : 1000;
	mov.escala[1] = (desp != 0) ? 1000 - mot_torsion : 1000;
	mov.total = (d + juego) * 1000;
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
 * - mot juego <0..30>         -> flancos que se agregan al invertir el sentido (juego del engranaje).
 * - mot torsion <-100..100>   -> giro que mete cada 1000 flancos de desplazamiento (se compensa).
 * - mot log on|off            -> durante "mot paso", cada 10 ms: M,ms,ref [decimas de
 *                                flanco],A,B,potencia A,potencia B.
 * - mot live                  -> flancos y pin de cada KY cada 100 ms.
 * - mot igual [+|-] [ms]      -> los dos en el mismo sentido al 100 % (+ baja), sin control.
 * - mot opuesto [+|-] [ms]    -> A en el sentido pedido y B al reves (+ horario), sin control.
 * - mot giro <-90..90>        -> gripper a ese angulo absoluto [grados, + horario], de a 3,5.
 * - mot sube|baja <mm>        -> desplaza la barra (0.1 a 50 mm, de a 0,11 mm), sin girarla.
 *                                Sin limite abajo: el usuario lo pidio asi (19/11/2026).
 * - mot homing                -> sube hasta el final axial; ahi queda la referencia de altura.
 * - mot cero                  -> posicion de los dos motores en 0 (gripper en su 0).
 * - mot off                   -> suelta los dos ya.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_mot(int argc, const char *const *argv)
{
	char resp[200];
	char t1[40];
	int v;

	if (argc == 1) {
		int32_t a = mot_pos[0], b = mot_pos[1];
		texto_altura(t1, sizeof(t1));
		snprintf(resp, sizeof(resp), "mot: %s; A %+ld B %+ld flancos (rebotes %lu %lu, sin potencia %lu %lu); %s, giro %+ld grados;"
				 " finales axial %s, giro %s; vel %ld, ajuste %ld %ld %ld\r\n",
				 mov.activo ? "paso" : (mot_activo ? "girando" : "quietos"), a, b, mot_rebotes[0], mot_rebotes[1], mot_ignorados[0], mot_ignorados[1], t1,
				 giro_grados(giro_actual()),
				 ext_fin[0] ? "pulsado" : "libre", ext_fin[1] ? "pulsado" : "libre", mot_vel, mot_pwm0, mot_kv, mot_kp);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		__disable_irq();
		mot_cortar(0);
		__enable_irq();
		mot_homing = HOM_NO;	/* corta tambien el mot homing */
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
		mot_dir_ult[0] = mot_dir_ult[1] = 0;	/* la pusieron a mano: el juego no se sabe */
		mot_giro_ref = 0;
		mot_tope_ok = 0;	/* el tope estaba en la cuenta vieja */
		__enable_irq();
		enviar("mot cero: A y B en 0\r\n");
		return;
	}
	/* mot live: se queda aca hasta que llegue un byte por la UART. */
	if (argc == 2 && strcmp(argv[1], "live") == 0) {
		enviar("mot live: cualquier tecla para salir\r\n");
		uint32_t t = ms;
		while (!consola_hay_tecla()) {
			int aviso = tareas_fondo();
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
		consola_descartar_tecla();
		return;
	}
	if (strcmp(argv[1], "log") == 0 && argc == 3) {
		mot_log_on = (strcmp(argv[2], "on") == 0);
		enviar(mot_log_on ? "mot log on\r\n" : "mot log off\r\n");
		return;
	}
	if (strcmp(argv[1], "giro") == 0) {
		/* Angulo absoluto del gripper, redondeado al flanco de giro mas cercano. */
		if (argc != 3 || !leer_entero(argv[2], -720, 720, &v)) {
			enviar("ERROR: uso: mot giro <-720..720 grados> (+ horario)\r\n");
			return;
		}
		int32_t obj = giro_flancos(v);
		int32_t delta = obj - giro_actual();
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
	if (argc == 3 && strcmp(argv[1], "torsion") == 0) {
		int t;
		if (mov.activo || mot_activo) {
			enviar("ERROR: los motores se estan moviendo\r\n");
			return;
		}
		if (!leer_entero(argv[2], -100, 100, &t)) {
			enviar("ERROR: uso: mot torsion <-100..100 flancos de giro cada 1000 de altura>\r\n");
			return;
		}
		/* El giro real no cambia: se corre la referencia para que la cuenta nueva de lo mismo. */
		int32_t g = giro_actual();
		mot_torsion = t;
		int32_t av = (mot_pos[0] + mot_pos[1]) / 2;
		int32_t raw = (mot_pos[0] - mot_pos[1]) / 2;
		mot_giro_ref = (t != 0) ? av - (raw - g) * 1000 / t : 0;
		snprintf(resp, sizeof(resp), "mot torsion %d flancos de giro cada 1000 de altura\r\n", t);
		enviar(resp);
		return;
	}
	if (argc == 3 && strcmp(argv[1], "juego") == 0) {
		int j;
		if (!leer_entero(argv[2], 0, 30, &j)) {
			enviar("ERROR: uso: mot juego <0..30 flancos>\r\n");
			return;
		}
		mot_juego = j;
		snprintf(resp, sizeof(resp), "mot juego %d flancos\r\n", j);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "homing") == 0) {
		if (!pcf_ok) {
			enviar("ERROR: el PCF8574 no responde: sin final axial no hay homing\r\n");
			return;
		}
		/* Las fases siguientes las sigue homing_seguir. Si ya toca el final axial, primero baja
		 * 5 mm para tocarlo de nuevo; si no, sube un poco mas que el recorrido entero: si no
		 * encuentra el final, termina con error. */
		hom_giro_antes = giro_actual();
		mot_homing_ok = 0;
		if (ext_fin[0]) {
			if (mov_arrancar(1, 0, MOT_HOMING_BAJA)) {
				mot_homing = HOM_BAJA;
				enviar("mot homing: bajando 5 mm del final axial\r\n");
			}
		} else if (mov_arrancar(-1, 0, MOT_RECORRIDO + 100)) {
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
	/* Prueba libre (19/11/2026, a pedido del usuario para probar el cableado): sin
	 * limites ni cortes por finales, fondo o KY sin pulsos. Solo corta el tiempo. */
	if (mot_activo || mov.activo) {
		enviar("ERROR: los motores se estan moviendo\r\n");
		return;
	}
	mot_tiempo = tiempo;
	__disable_irq();
	mov_desp = 0;		/* 0: ext_vigilar no corta por finales ni por el fondo */
	mov_giro = 0;
	mot_poner(0, s, MOT_PWM_MAX);
	mot_poner(1, igual ? s : -s, MOT_PWM_MAX);
	mot_inicio = ms;
	mot_activo = 1;
	mot_dir_ult[0] = mot_dir_ult[1] = 0;	/* sin control: no se sigue el juego */
	__enable_irq();
	snprintf(resp, sizeof(resp), "mot %s: A %c, B %c al 100 %% durante %d ms\r\n", argv[1],
			 (s > 0) ? '+' : '-', (mot_sentido[1] > 0) ? '+' : '-', tiempo);
	enviar(resp);
}


/* ===================================================================== API DEL CICLO */

volatile uint8_t ext_resultado;		///< Como termino el ultimo ext_ir_altura() / ext_ir_giro() (EXT_*).

/**
 * @brief Prepara la cuenta de los sensores KY con el nivel actual de cada pin. Llamarla una
 *        vez, con los pines ya configurados (perifericos_iniciar).
 */
void extremo_iniciar(void)
{
	mot_nivel[0] = (GPIOB->IDR >> mot_hw[0].ky) & 1;
	mot_nivel[1] = (GPIOB->IDR >> mot_hw[1].ky) & 1;
}

/**
 * @brief Dice si los motores del extremo se estan moviendo.
 * @return 1 si hay un movimiento en curso.
 */
int ext_moviendo(void)
{
	return mov.activo || mot_activo;
}

/**
 * @brief Cuanto esta bajada la barra desde el final axial (vale con mot_tope_ok).
 * @return bajada [decimas de mm, + abajo].
 */
int32_t ext_bajada_mm10(void)
{
	return ((mot_pos[0] + mot_pos[1]) / 2 - mot_tope) * MOT_DECIMAS_MM_VUELTA / 60;
}

/**
 * @brief Giro actual del gripper respecto de su 0.
 * @return giro [grados, + horario], de a 3,5.
 */
int32_t ext_giro_grados(void)
{
	return giro_grados(giro_actual());
}

/**
 * @brief Lleva la barra a una altura, medida desde el final axial. Pide "mot homing" antes.
 *        Como termina lo deja mot_actualizar() en ext_resultado.
 * @param bajada_mm10 bajada pedida [decimas de mm, + abajo].
 * @return 1 si arranco (o ya estaba ahi); 0 si no (ya respondio el error en la consola).
 */
int ext_ir_altura(int32_t bajada_mm10)
{
	if (!mot_tope_ok) {
		enviar("ERROR: extremo sin referencia de altura (mot homing)\r\n");
		return 0;
	}
	int32_t d = mot_tope + bajada_mm10 * 60 / MOT_DECIMAS_MM_VUELTA - (mot_pos[0] + mot_pos[1]) / 2;
	ext_resultado = (d == 0) ? EXT_LISTO : EXT_EN_CURSO;
	return (d == 0) || mov_arrancar((d > 0) ? 1 : -1, 0, labs(d));
}

/**
 * @brief Gira el gripper a un angulo absoluto. Como termina lo deja mot_actualizar() en
 *        ext_resultado.
 * @param grados giro pedido [grados, + horario].
 * @return 1 si arranco (o ya estaba ahi); 0 si no (ya respondio el error en la consola).
 */
int ext_ir_giro(int32_t grados)
{
	int32_t d = giro_flancos(grados) - giro_actual();
	ext_resultado = (d == 0) ? EXT_LISTO : EXT_EN_CURSO;
	return (d == 0) || mov_arrancar(0, (d > 0) ? 1 : -1, labs(d));
}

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
 * | servo <nombre> <0..180>        | lleva el servo a ese angulo (activa su PWM)      |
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
 * | lazo <nombre> <3..max>         | lleva el eje a ese angulo en rampa (hombro 145, codo 170) |
 * | lazo <nombre> off              | apaga el lazo (el servo queda quieto)            |
 * | lazo <nombre> vel <1..60>      | velocidad maxima del eje en grados/s             |
 * | lazo <nombre> k|juego|dither <v> | ajustes del lazo (ver cmd_lazo)               |
 * | lazo log on/off                | cada 20 ms: L,eje,ms,objetivo,ref,medido,servo,comp,integ |
 * | mover <hombro> <codo>          | mueve los dos ejes a la vez, llegando juntos     |
 * | homing [hombro/codo/off]       | busca el final, pone el cero y deja el eje en 5  |
 *
 * Angulos de hombro y codo: 0 en el final de carrera y positivos al alejarse de el.
 * Nombres de servo: hombro (PA6, TIM3_CH1), codo (PA7, TIM3_CH2), gripper (PB6, TIM4_CH1).
 * Al arrancar los tres PWM estan apagados hasta que se les da un angulo.
 *
 * Encoders AS5600 (I2C a 100 kHz, direccion 0x36): hombro en I2C1 (PB8 SCL, PB9 SDA),
 * codo en I2C2 (PB10 SCL, PB3 SDA).
 *
 * Finales de carrera: hombro en PB12, codo en PB13. Normal cerrados a GND, con pull-up
 * interna: libre = pin en 0, pulsado (o cable cortado) = pin en 1. Se detectan por
 * interrupcion (EXTI12 y EXTI13, los dos flancos), con 20 ms de antirrebote. Durante el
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
 *   de 0,3 grados y limitada a +-3 grados para que no se acumule durante un atasco y
 *   despues suelte el brazo de golpe (eso era lo que hacia la version anterior).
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
	float ref_f;		///< ref con decimales, para que la aceleracion chica no se pierda al redondear.
	float escala;		///< Multiplica vel y acel (0..1). "mover" lo baja en el eje que recorre menos,
						///< para que los dos lleguen juntos; "lazo <nombre> <angulo>" lo vuelve a 1.
	uint8_t k;			///< Ganancia de la correccion lenta [% del error por ciclo].
	uint8_t p;			///< Ganancia proporcional [decimas: 10 = 1 grado de servo por grado de error].
	int16_t juego;		///< Juego a compensar en cada sentido [centesimas de grado de servo].
	int16_t dither;		///< Amplitud del dither [centesimas de grado]; 0 = sin dither.
	int8_t sentido;		///< Ultimo sentido de la rampa: +1 sube, -1 baja, 0 todavia no se movio.
	int32_t objetivo;	///< Angulo pedido a la articulacion [centesimas de grado].
	int32_t ref;		///< Referencia en rampa, va hacia objetivo [centesimas de grado].
	int32_t comp;		///< Compensacion de juego aplicada ahora [centesimas de grado de servo].
	int32_t integ;		///< Correccion lenta acumulada [centesimas de grado], +-300.
	int32_t servo;		///< Comando del servo [centesimas de grado del servo, 0..18000].
	int32_t anterior;	///< Ultima medicion [centesimas], para el estado del lazo.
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
 * Medidos con homing el 10/11/2026, con los servos ya fijos a los ejes: hombro 1900 y
 * 1901, codo 2140 a 2149 (1 cuenta = 0,09 grados). Si se desarma un eje, hacer homing y
 * copiar aca lo que avisa "fin <nombre>: cero en raw=...".
 */
static uint16_t pote_cero[2] = {1900, 2144};
static uint8_t pote_con_cero[2] = {1, 1};	///< 1 si el cero vale (0 solo mientras el homing lo busca).

/**
 * @brief Signo de la lectura de cada encoder, para que el angulo crezca positivo al
 *        alejarse del final de carrera.
 *
 * El hombro sale de su final girando antihorario y el sensor ya lo lee positivo (+1).
 * El codo sale de su final girando horario y el sensor lo lee negativo: se invierte (-1).
 */
static const int8_t pote_signo[2] = {1, -1};

static const uint32_t fin_pin[2] = {12, 13};	///< Pin (de GPIOB) y linea EXTI de cada final de carrera.
static volatile uint8_t fin_pulsado[2] = {0, 0};	///< Estado ya filtrado del rebote: 1 = pulsado.
static volatile uint8_t parada = 0;	///< Parada de emergencia sin avisar: 0 = no; 1 o 2 = la provoco
									///< el final del hombro o del codo (la pone la interrupcion).
static volatile uint8_t fin_pendiente[2] = {1, 1};	///< 1 = la interrupcion vio un flanco que el loop todavia no confirmo.
													///< Arranca en 1 para leer el estado inicial.
static volatile uint32_t fin_flanco[2] = {0, 0};	///< Instante [ms] del ultimo flanco (lo escribe la interrupcion).
static volatile uint8_t fin_alto[2] = {0, 0};		///< ms seguidos con el pin en 1 estando libre (lo cuenta el
													///< SysTick); 3 o mas = el final se esta tocando.

#define HOMING_SALIDA	500	///< Angulo donde queda el eje al terminar el homing [centesimas de grado].
#define HOMING_ESPERA	50	///< Ciclos de 20 ms (1 s) que espera a que el final se suelte al salir.

/**
 * @brief Estado del homing de cada eje: 0 sin homing, 1 buscando el final (el servo baja a
 *        5 grados/s), 2 tocado (espera el cero), 3 saliendo hasta 5 grados con el lazo.
 *
 * Mientras no es 0, el SysTick no hace parada de emergencia con el final de ese eje.
 */
static volatile uint8_t homing[2] = {0, 0};
static uint8_t homing_cuenta[2] = {0, 0};	///< Ciclos de 20 ms en el estado actual (para los plazos).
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
 * - Hombro desde 400 us: con 440 el servo llego a 0 sin tocar el final. Con 400 el final
 *   queda en servo 1,7 bajando.
 * - Codo hasta 2560 us (invertido: 0 grados = us_max): con 2500 el final quedaba en servo
 *   -1,4, fuera de alcance. Con 2560 queda en 4,6.
 * La relacion de cada lazo (b, g) se midio con estos pulsos: si se cambian, hay que medirla
 * de nuevo.
 */
static servo_t servos[3] = {
	{"hombro",  TIM3, &TIM3->CCR1, TIM_CCER_CC1E, 400, 2500, 0, 0, 0},
	{"codo",    TIM3, &TIM3->CCR2, TIM_CCER_CC2E, 500, 2560, 0, 0, 1},
	{"gripper", TIM4, &TIM4->CCR1, TIM_CCER_CC1E, 500, 2500, 0, 0, 0},
};

/**
 * @brief Lazos del hombro [0] y del codo [1], apagados al arrancar. Velocidad de fabrica
 *        10 grados/s: con eslabones de 20 cm, la punta va a unos 7 cm/s por eje.
 *
 * Modelo medido el 10/11/2026 (barrido sin correccion, ajuste entre 10 y 135-145 grados):
 * - hombro: servo = 0,9396 x angulo + 5,06 +- 3,40 (residuo rms 0,99 grados).
 * - codo:   servo = 0,9483 x angulo + 7,44 +- 2,79 (residuo rms 0,71 grados).
 * Maximos: hombro 145 (a ~152 grados el brazo pisa su final de carrera); codo 170 (el servo
 * queda en ~171, con lugar para la correccion antes de 180).
 * Juego: el del barrido (3,4 y 2,8) incluye el atraso del brazo moviendose a 10 grados/s y
 * al llegar lo sobrecompensa (sin correccion, el hombro se pasaba 3,1 grados). Al llegar
 * anda mejor 1,0 (hombro) y 1,2 (codo).
 * Ajuste con 30 <-> 60 a 10 grados/s (ver README): p 10 y k 10 en los dos. Error rms en la
 * rampa: hombro 0,8, codo 0,45 grados; llegada a 0,3-0,5 grados. Con p 15 o k 15 los dos
 * oscilan (sobrepaso de 3 a 6 grados).
 * Dither apagado (1 grado casi no cambio nada).
 */
static lazo_t lazos[2] = {
	{.activo = 0, .b = 506, .g = 9396, .max = 14500, .vel = 10, .acel = 20, .escala = 1, .k = 10, .p = 10,
	 .juego = 100, .dither = 0},
	{.activo = 0, .b = 744, .g = 9483, .max = 17000, .vel = 10, .acel = 20, .escala = 1, .k = 10, .p = 10,
	 .juego = 120, .dither = 0},
};
static uint32_t lazo_ultimo = 0;	///< Instante [ms] del ultimo ciclo de los lazos.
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
 * La diferencia con el cero se lleva a -2048..2047 cuentas (media vuelta para cada lado),
 * asi el resultado va de -180.0 a +180.0 grados. Se le aplica pote_signo para que sea
 * positivo al alejarse del final de carrera.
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
	return pote_signo[i] * cuentas * 3600 / 4096;
}

/* ============================================================== FINALES DE CARRERA */

/**
 * @brief Confirma los flancos que marco la interrupcion y, cuando un final se pulsa, pone
 *        el cero de su encoder.
 *
 * Normal cerrados a GND con pull-up: el pin en 1 es pulsado (o cable cortado, que asi
 * tambien se toma como tope).
 *
 * Reparto del trabajo:
 * - La interrupcion EXTI solo anota que hubo un flanco y cuando (fin_pendiente, fin_flanco).
 *   Cada rebote vuelve a anotar el tiempo, asi que el plazo se reinicia solo.
 * - Esta funcion, desde el loop, espera 20 ms sin flancos (antirrebote), lee el pin y, si
 *   quedo pulsado, lee el AS5600 y fija el cero. La lectura I2C se hace aca y no en la
 *   interrupcion: tarda casi 1 ms y podria cortar a la mitad otra lectura del mismo bus.
 *   Asi el I2C se usa siempre desde un solo lugar (el loop) y nunca se pisa.
 *
 * Al pasar a pulsado durante el homing pone el cero y avisa: "fin hombro: cero en raw=1234".
 * Fuera del homing solo avisa "fin hombro: pulsado": el cero esta guardado y un falso
 * contacto en el cable lo correria (paso con el brazo a 138 y a 152 grados).
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int finales_revisar(void)
{
	int aviso = 0;
	uint16_t raw;
	const char *iman;
	char resp[64];

	for (int i = 0; i < 2; i++) {
		if (!fin_pendiente[i]) {
			continue;				/* no hubo flancos */
		}

		/* Antirrebote: 20 ms sin flancos. Se mira y se borra la marca con las
		 * interrupciones apagadas, para no perder un flanco que llegue justo en el medio. */
		__disable_irq();
		int estable = (uint32_t)(ms - fin_flanco[i]) >= 20;
		if (estable) {
			fin_pendiente[i] = 0;
		}
		__enable_irq();
		if (!estable) {
			continue;
		}

		uint8_t pin = (GPIOB->IDR >> fin_pin[i]) & 1;	/* 1 = pulsado */
		if (pin == fin_pulsado[i]) {
			continue;				/* fue un rebote y volvio al mismo estado */
		}
		fin_pulsado[i] = pin;
		if (!pin) {
			continue;				/* se libero: no hay nada que hacer */
		}

		/* Se pulso. Fuera del homing solo se avisa. */
		if (!homing[i]) {
			snprintf(resp, sizeof(resp), "\r\nfin %s: pulsado", pote_nombre[i]);
		} else if (as5600_leer(pote_bus[i], &raw, &iman)) {
			/* Homing: la posicion actual pasa a ser el cero. */
			pote_cero[i] = raw;
			pote_con_cero[i] = 1;
			snprintf(resp, sizeof(resp), "\r\nfin %s: cero en raw=%u", pote_nombre[i], raw);
			/* El cero cambio debajo del lazo: se detiene y el servo queda donde esta. */
			if (lazos[i].activo) {
				lazos[i].activo = 0;
				strcat(resp, " (lazo detenido)");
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
	snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: final del %s; PWM apagados",
			 pote_nombre[parada - 1]);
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
 * @brief Servo que corresponde a un angulo de la articulacion segun el modelo absoluto,
 *        sin juego: b + g x angulo.
 * @param l lazo del eje (con b y g).
 * @param q angulo de la articulacion [centesimas de grado].
 * @return angulo del servo [centesimas de grado].
 */
static int32_t lazo_modelo(const lazo_t *l, int32_t q)
{
	return l->b + q * l->g / 10000;
}

/**
 * @brief Enciende el servo de un eje apagado en el angulo que da el modelo para donde esta
 *        el brazo, sin juego.
 *
 * El brazo no se mueve: el servo queda en el medio de su juego (como mucho recorre el juego,
 * ~3 grados, sin arrastrar el eje), mas el error del modelo (~1 grado rms).
 * @param i eje: 0 hombro, 1 codo.
 * @param medido angulo de la articulacion [centesimas de grado].
 */
static void servo_encender(int i, int32_t medido)
{
	int32_t s = lazo_modelo(&lazos[i], medido);
	if (s < 0) {
		s = 0;
	} else if (s > 18000) {
		s = 18000;
	}
	servos[i].decimas = s / 10;
	servo_aplicar(&servos[i]);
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
 * @return siempre 0 (no escribe avisos en la consola).
 */
static int lazo_actualizar(void)
{
	uint16_t raw;
	const char *iman;

	if ((uint32_t)(ms - lazo_ultimo) < 20) {
		return 0;
	}
	lazo_ultimo = ms;	/* si el loop estuvo trabado, sigue de a un ciclo: no recupera de golpe */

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
		int32_t nueva = (int32_t)(l->ref_f + ((l->ref_f < 0) ? -0.5f : 0.5f));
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

		/* 4b. Correccion lenta, con zona muerta de 0,3 grados y limitada a +-3 grados. */
		int32_t error = l->ref - medido;
		if (labs(error) > 30) {
			l->integ += error * l->k / 100;
			if (l->integ > 300) {
				l->integ = 300;
			} else if (l->integ < -300) {
				l->integ = -300;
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
	return 0;
}

/**
 * @brief Le da un objetivo al lazo de un eje y, si estaba apagado, lo arranca sin saltos.
 *
 * Al arrancar, la rampa sale de donde esta el brazo (ref = medido) y comp e integ se sacan
 * del servo actual, para que el primer comando sea el mismo servo y no haya salto:
 * - x = servo - (b + g x medido): cuanto se aparta el servo del modelo.
 * - comp = x, limitado a +-juego (de que lado del juego esta el servo); sentido, su signo.
 * - integ = lo que sobra, pasado a grados de articulacion, limitado a +-3 grados.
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
		return (i == 0) ? "el hombro llega hasta 145" : "el codo llega hasta 170";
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
			servo_encender(i, medido);
			if (!servos[i].activo) {
				return "hay una parada de emergencia sin atender";
			}
		}
		int32_t x = servos[i].decimas * 10 - lazo_modelo(l, medido);
		l->comp = (x > l->juego) ? l->juego : (x < -l->juego) ? -l->juego : x;
		l->integ = (x - l->comp) * 10000 / l->g;
		if (l->integ > 300) {
			l->integ = 300;
		} else if (l->integ < -300) {
			l->integ = -300;
		}
		l->sentido = (l->comp > 0) ? 1 : (l->comp < 0) ? -1 : 0;
		l->anterior = medido;
		l->ref = medido;
		l->servo = servos[i].decimas * 10;
		l->ref_f = l->ref;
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
 * @param i eje: 0 hombro, 1 codo.
 * @return NULL si arranco; si no, el texto del error (sin "ERROR: ").
 */
static const char *homing_iniciar(int i)
{
	uint16_t raw;
	const char *iman;

	if (!servos[i].activo) {
		if (!pote_con_cero[i]) {
			return "sin cero no se sabe donde esta el brazo: primero servo <nombre> <angulo>, cerca de donde esta";
		}
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			return "el encoder no responde";
		}
		servo_encender(i, pote_decimas(i, raw) * 10);
		if (!servos[i].activo) {
			return "hay una parada de emergencia sin atender";
		}
	}
	lazos[i].activo = 0;
	homing_cuenta[i] = 0;
	if (fin_pulsado[i]) {
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			return "el encoder no responde";
		}
		pote_cero[i] = raw;
		pote_con_cero[i] = 1;
		homing[i] = 2;
	} else {
		pote_con_cero[i] = 0;	/* el cero viejo no vale: lo pone el final al tocarlo */
		homing[i] = 1;
	}
	return NULL;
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
 * 3. Saliendo: el lazo lleva el eje a 5 grados en rampa. Termina cuando llega y el final ya
 *    se solto; si sigue pulsado 1 s despues de llegar, error.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int homing_actualizar(void)
{
	char resp[96];
	const char *error;
	int aviso = 0;

	if ((uint32_t)(ms - homing_ultimo) < 20) {
		return 0;
	}
	homing_ultimo = ms;

	for (int i = 0; i < 2; i++) {
		resp[0] = '\0';
		switch (homing[i]) {
		case 1:
			/* fin_pulsado tambien: si el antirrebote ya lo confirmo, fin_alto volvio a 0. */
			if (fin_alto[i] >= 3 || fin_pulsado[i]) {
				homing[i] = 2;
				homing_cuenta[i] = 0;
			} else if (servos[i].decimas == 0) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el servo llego a 0 sin tocar el final",
						 pote_nombre[i]);
			} else {
				servos[i].decimas--;
				servo_aplicar(&servos[i]);
			}
			break;

		case 2:
			if (fin_pulsado[i] && pote_con_cero[i]) {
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
			} else if (lazos[i].ref == lazos[i].objetivo) {
				if (!fin_pulsado[i]) {
					homing[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: listo, en %d grados con el lazo activo",
							 pote_nombre[i], HOMING_SALIDA / 100);
				} else if (++homing_cuenta[i] >= HOMING_ESPERA) {
					homing[i] = 0;
					lazos[i].activo = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el final no se solto en %d grados",
							 pote_nombre[i], HOMING_SALIDA / 100);
				}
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
	enviar("servo <nombre> <0..180>           mueve el servo a ese angulo\r\n");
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
	enviar("lazo <hombro|codo> <3..170>       lleva el eje a ese angulo en rampa\r\n");
	enviar("lazo <hombro|codo> off            apaga el lazo (el servo queda quieto)\r\n");
	enviar("lazo <hombro|codo> vel <1..60>    velocidad maxima en grados/s\r\n");
	enviar("lazo <hombro|codo> acel <1..200>  aceleracion y frenado en grados/s2\r\n");
	enviar("lazo <hombro|codo> k <0..20>      correccion lenta, % del error por ciclo\r\n");
	enviar("lazo <hombro|codo> p <0..30>      proporcional, decimas por grado de error\r\n");
	enviar("lazo <hombro|codo> juego <0..50>  juego a compensar, decimas de grado\r\n");
	enviar("lazo <hombro|codo> dither <0..20> vibracion contra el rozamiento, decimas\r\n");
	enviar("lazo log on|off                   cada 20 ms: L,eje,ms,objetivo,ref,medido,servo,comp,integ\r\n");
	enviar("mover <hombro> <codo>             los dos ejes a la vez (3..170), llegan juntos\r\n");
	enviar("homing [hombro|codo]              busca el final, pone el cero y queda en 5 grados\r\n");
	enviar("homing off                        corta el homing (el servo queda donde esta)\r\n");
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
 * - servo <nombre> <0..180>         -> nombre=angulo (pulso us)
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
	char resp[80];
	servo_t *s = NULL;
	int angulo, us_min, us_max;

	/* servo: listar los tres */
	if (argc == 1) {
		for (int i = 0; i < 3; i++) {
			const char *sentido = servos[i].invertido ? "invertido" : "directo";
			if (servos[i].activo) {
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

	/* servo <nombre> <0..180> */
	if (argc == 3) {
		if (con_lazo || (idx < 2 && homing[idx])) {
			enviar("ERROR: ese servo lo maneja el lazo o el homing; apagalo con lazo <nombre> off\r\n");
			return;
		}
		if (!leer_entero(argv[2], 0, 180, &angulo)) {
			enviar("ERROR: el angulo va de 0 a 180\r\n");
			return;
		}
		s->decimas = angulo * 10;
		servo_aplicar(s);
		snprintf(resp, sizeof(resp), "%s=%d (%lu us)\r\n", s->nombre, angulo, *s->ccr);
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
		if (!leer_entero(argv[3], 400, 2600, &us_min) || !leer_entero(argv[4], 400, 2600, &us_max)
				|| us_min >= us_max) {
			enviar("ERROR: pulso entre 400 y 2600 us, con min < max\r\n");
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
 * Responde: hombro=libre codo=pulsado
 */
static void cmd_fin(void)
{
	char resp[64];
	snprintf(resp, sizeof(resp), "%s=%s %s=%s\r\n",
			 pote_nombre[0], fin_pulsado[0] ? "pulsado" : "libre",
			 pote_nombre[1], fin_pulsado[1] ? "pulsado" : "libre");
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
			snprintf(resp, sizeof(resp), " vel=%d acel=%d k=%d p=%d juego=%d dither=%d\r\n",
					 l->vel, l->acel, l->k, l->p, l->juego / 10, l->dither / 10);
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
		} else if (strcmp(argv[2], "p") == 0 && leer_entero(argv[3], 0, 30, &valor)) {
			l->p = valor;
		} else if (strcmp(argv[2], "juego") == 0 && leer_entero(argv[3], 0, 50, &valor)) {
			l->juego = valor * 10;		/* decimas -> centesimas */
		} else if (strcmp(argv[2], "dither") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->dither = valor * 10;
		} else {
			enviar("ERROR: vel 1..60 grados/s | acel 1..200 grados/s2 | k 0..20 % | p 0..30 | juego 0..50 decimas | dither 0..20 decimas\r\n");
			return;
		}
		snprintf(resp, sizeof(resp), "%s: vel=%d acel=%d k=%d p=%d juego=%d dither=%d (decimas)\r\n",
				 pote_nombre[i], l->vel, l->acel, l->k, l->p, l->juego / 10, l->dither / 10);
		enviar(resp);
		return;
	}

	/* lazo <nombre> <3..170> */
	if (argc == 3) {
		if (!leer_entero(argv[2], 3, 170, &valor)) {
			enviar("ERROR: el angulo va de 3 a 170 (0 es el final de carrera)\r\n");
			return;
		}
		if (homing[i]) {
			enviar("ERROR: ese eje esta haciendo homing (homing off para cortarlo)\r\n");
			return;
		}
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
	char resp[96];
	char t1[12], t2[12];
	int ang[2];
	float d[2], t[2];
	const char *error;

	if (argc != 3 || !leer_entero(argv[1], 3, 170, &ang[0]) || !leer_entero(argv[2], 3, 170, &ang[1])) {
		enviar("ERROR: uso: mover <hombro 3..170> <codo 3..170>\r\n");
		return;
	}
	/* Revisar los dos antes de arrancar ninguno, para no mover uno solo. */
	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			enviar("ERROR: hay un eje haciendo homing\r\n");
			return;
		}
		if (ang[i] * 100 > lazos[i].max) {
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
	for (int i = 0; i < 2; i++) {
		error = lazo_iniciar(i, ang[i] * 100);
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
	snprintf(resp, sizeof(resp), "mover: hombro %s -> %d, codo %s -> %d, llegan en %d.%d s\r\n",
			 t1, ang[0], t2, ang[1], (int)(T * 10) / 10, (int)(T * 10) % 10);
	enviar(resp);
}

/**
 * @brief homing [hombro|codo|off]: busca el final de carrera, pone el cero y deja el eje en
 *        5 grados con el lazo activo.
 *
 * - homing          -> los dos ejes a la vez.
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
	const char *error;
	int desde = 0, hasta = 1;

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
		for (desde = 0; desde < 2 && strcmp(argv[1], pote_nombre[desde]) != 0; desde++) {
		}
		if (desde == 2) {
			enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
			return;
		}
		hasta = desde;
	} else if (argc != 1) {
		enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
		return;
	}

	for (int i = desde; i <= hasta; i++) {
		error = homing_iniciar(i);
		if (error != NULL) {
			snprintf(resp, sizeof(resp), "ERROR: %s: %s\r\n", pote_nombre[i], error);
		} else if (homing[i] == 1) {
			snprintf(resp, sizeof(resp), "homing %s: buscando el final a 5 grados/s\r\n", pote_nombre[i]);
		} else {
			snprintf(resp, sizeof(resp), "homing %s: ya estaba en el final, cero puesto\r\n", pote_nombre[i]);
		}
		enviar(resp);
	}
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
	} else {
		enviar("ERROR: comando desconocido: ");
		enviar(argv[0]);
		enviar("\r\n");
	}
	return 0;
}

/* ===================================================================== INTERRUPCION */

/**
 * @brief Interrupcion del SysTick (cada 1 ms): cuenta milisegundos y vigila los finales
 *        para la parada de emergencia.
 *
 * Parada: si un final que estaba libre (estado ya filtrado) aparece pulsado 3 ms seguidos
 * con algun PWM andando, corta ahi mismo los PWM de los tres servos y lo anota en parada;
 * el aviso y el apagado de los lazos los hace parada_revisar() desde el loop.
 * - Los 3 ms filtran pulsos de ruido (en el brazo, la corriente del servo a 15 grados/s
 *   genero un pulso que paraba todo sin que el final se tocara). Un pulsado real sigue
 *   frenando en 3 ms.
 * - "Estaba libre": los rebotes al soltar el final no la disparan, porque mientras tanto
 *   sigue figurando pulsado.
 * - Con los PWM apagados, pulsar un final a mano solo pone el cero.
 */
void SysTick_Handler(void)
{
	ms++;
	for (int i = 0; i < 2; i++) {
		if (!fin_pulsado[i] && (GPIOB->IDR & (1UL << fin_pin[i]))) {
			if (fin_alto[i] < 255) {
				fin_alto[i]++;
			}
		} else {
			fin_alto[i] = 0;
		}
		/* En homing el final se toca a proposito: no hay parada para ese eje. */
		if (fin_alto[i] == 3 && !homing[i] && ((TIM3->CCER & (TIM_CCER_CC1E | TIM_CCER_CC2E)) || (TIM4->CCER & TIM_CCER_CC1E))) {
			TIM3->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
			TIM4->CCER &= ~TIM_CCER_CC1E;
			parada = i + 1;
		}
	}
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

/**
 * @brief Interrupcion de las lineas EXTI 10 a 15: finales de carrera PB12 (hombro) y
 *        PB13 (codo), en los dos flancos.
 *
 * Anota el flanco y el instante; el antirrebote y el cero los hace finales_revisar()
 * desde el loop. Escribir 1 en PR borra el pedido de esa linea.
 *
 * La parada de emergencia la vigila el SysTick (ver SysTick_Handler).
 */
void EXTI15_10_IRQHandler(void)
{
	for (int i = 0; i < 2; i++) {
		uint32_t linea = 1UL << fin_pin[i];
		if (EXTI->PR & linea) {
			EXTI->PR = linea;
			fin_flanco[i] = ms;
			fin_pendiente[i] = 1;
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
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN | RCC_APB1ENR_I2C1EN | RCC_APB1ENR_I2C2EN;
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

	/* ---- Finales de carrera: PB12 (hombro) y PB13 (codo) como entradas (ya lo son
	 *      despues del reset) con pull-up interna, e interrupcion en los dos flancos.
	 *      La linea EXTI n corresponde al pin n: SYSCFG elige de que puerto (1 = GPIOB). ---- */
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR12_0 | GPIO_PUPDR_PUPDR13_0;
	SYSCFG->EXTICR[3] = (SYSCFG->EXTICR[3] & ~(SYSCFG_EXTICR4_EXTI12 | SYSCFG_EXTICR4_EXTI13))
					  | SYSCFG_EXTICR4_EXTI12_PB | SYSCFG_EXTICR4_EXTI13_PB;
	EXTI->RTSR |= EXTI_RTSR_TR12 | EXTI_RTSR_TR13;	/* flanco de subida: se pulsa */
	EXTI->FTSR |= EXTI_FTSR_TR12 | EXTI_FTSR_TR13;	/* flanco de bajada: se libera */
	EXTI->PR = EXTI_PR_PR12 | EXTI_PR_PR13;			/* borrar pedidos viejos */
	EXTI->IMR |= EXTI_IMR_MR12 | EXTI_IMR_MR13;
	NVIC_EnableIRQ(EXTI15_10_IRQn);
	/* fin_pendiente arranca en 1: a los 20 ms el loop lee el estado inicial, y si un
	 * final ya esta pulsado al encender, pone el cero igual. */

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
		if (aviso) {
			microrl_insert_char(&rl, KEY_DC2);
		}
	}
}

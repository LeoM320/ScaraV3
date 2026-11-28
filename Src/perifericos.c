/**
 * @file    perifericos.c
 * @brief   Inicializacion del reloj y de todos los perifericos, solo con registros (CMSIS).
 *
 * Mapa de pines de la PCB nueva:
 *
 * | Pin        | Funcion                     | Configuracion                                   |
 * |------------|-----------------------------|-------------------------------------------------|
 * | PC13       | LED de la placa             | salida, activo en bajo                          |
 * | PB6 / PB7  | USART1 TX / RX (P2, ESP32)  | AF7; RX con pull-up                             |
 * | PA11/PA12  | USART6 TX / RX (MAX485)     | AF8; RX llega por un divisor 1k/2k              |
 * | PA10       | DE y /RE del MAX485         | salida, en bajo (escucha); 10k a GND en la placa|
 * | PA6 / PA7  | servo hombro / codo         | AF2, TIM3_CH1 / TIM3_CH2                        |
 * | PB0        | servo gripper               | AF2, TIM3_CH3                                   |
 * | PA0 / PA1  | ENA / ENB del L298N         | AF1, TIM2_CH1 / TIM2_CH2 (PWM ~1 kHz)           |
 * | PA2..PA5   | IN1..IN4 del L298N          | salidas, en bajo (motores sueltos)              |
 * | PB4 / PB5  | sensores KY motor A / B     | entradas con pull-up                            |
 * | PB8 / PB9  | I2C1 SCL / SDA              | AF4, open-drain con pull-up                     |
 * | PB10 / PB3 | I2C2 SCL / SDA              | AF4 / AF9, open-drain con pull-up               |
 * | PB2 / PB1  | final hombro / codo         | entradas con pull-up (1 = pulsado)              |
 * | PA15       | INT del PCF8574             | entrada con pull-up, EXTI15 por flanco de bajada|
 * | PA8        | CS del MCP2515              | salida open-drain (1k a 5 V en la placa)        |
 * | PB13/PB15  | SCK / MOSI del MCP2515      | AF5 open-drain (1k a 5 V en la placa)           |
 * | PB14       | MISO del MCP2515            | AF5                                             |
 * | PB12       | INT del MCP2515             | entrada (se mira desde el loop)                 |
 * | PA13/PA14  | SWD (ST-Link)               | sin tocar                                       |
 *
 * Prioridades de interrupcion (0 = la mas urgente): USART6 1 y USART1 2 (sin FIFO: un byte
 * cada 87 us, no pueden esperar), SysTick 3 (ms y control del extremo), EXTI15 4.
 */
#include "perifericos.h"
#include "sistema.h"
#include "i2c.h"
#include "extremo.h"

/* ============================================================================ RELOJ */

/**
 * @brief Lleva el micro a su frecuencia maxima: SYSCLK = 100 MHz desde el cristal de 25 MHz.
 *
 * PLL: 25 MHz / M(25) = 1 MHz -> x N(200) = 200 MHz -> / P(2) = 100 MHz.
 * Q = 5 deja la salida de 48 MHz (USB, sin uso) en 40 MHz, por debajo de su maximo.
 * Buses: AHB = 100 MHz, APB1 = 50 MHz (su maximo), APB2 = 100 MHz.
 * Los timers de APB1 (TIM2..TIM5) reciben el doble de APB1: 100 MHz.
 */
void reloj_100mhz(void)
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

/* ====================================================================== PERIFERICOS */

/**
 * @brief Habilita los relojes de los perifericos que se usan.
 */
static void relojes_iniciar(void)
{
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_I2C1EN
				  | RCC_APB1ENR_I2C2EN | RCC_APB1ENR_SPI2EN;
	RCC->APB2ENR |= RCC_APB2ENR_USART1EN | RCC_APB2ENR_USART6EN | RCC_APB2ENR_SYSCFGEN;
	(void)RCC->APB2ENR;	/* esperar a que el reloj quede habilitado (errata del F4) */
}

/**
 * @brief LED de PC13 (activo en bajo) apagado.
 */
static void led_iniciar(void)
{
	GPIOC->BSRR = GPIO_BSRR_BS13;
	GPIOC->MODER |= GPIO_MODER_MODER13_0;
}

/**
 * @brief USART1 (consola y UNER con el ESP32): PB6 TX, PB7 RX, 115200 8N1.
 *
 * BRR = 100 MHz / 115200 = 868 (mantisa 54, fraccion 4: 115207 baudios, +0,006 %).
 * Interrupcion por cada byte recibido; la de transmision la prende uner.c cuando manda.
 */
static void usart1_iniciar(void)
{
	GPIOB->MODER |= GPIO_MODER_MODER6_1 | GPIO_MODER_MODER7_1;
	GPIOB->AFR[0] |= (7 << GPIO_AFRL_AFSEL6_Pos) | (7 << GPIO_AFRL_AFSEL7_Pos);
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR7_0;
	USART1->BRR = 868;
	USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
	NVIC_SetPriority(USART1_IRQn, 2);
	NVIC_EnableIRQ(USART1_IRQn);
}

/**
 * @brief USART6 (Modbus RTU por el MAX485): PA11 TX, PA12 RX, PA10 DE/RE; 115200 8E1.
 *
 * 8E1: M = 1 (9 bits en la linea: 8 de datos + paridad) y PCE = 1 con PS = 0 (par).
 * RXNE e IDLE generan interrupcion: IDLE marca el fin de cada trama.
 */
static void usart6_iniciar(void)
{
	GPIOA->BSRR = GPIO_BSRR_BR10;							/* DE en bajo: escucha */
	GPIOA->MODER |= GPIO_MODER_MODER10_0 | GPIO_MODER_MODER11_1 | GPIO_MODER_MODER12_1;
	GPIOA->AFR[1] |= (8 << GPIO_AFRH_AFSEL11_Pos) | (8 << GPIO_AFRH_AFSEL12_Pos);
	USART6->BRR = 868;
	USART6->CR1 = USART_CR1_UE | USART_CR1_M | USART_CR1_PCE | USART_CR1_TE | USART_CR1_RE
				| USART_CR1_RXNEIE | USART_CR1_IDLEIE;
	NVIC_SetPriority(USART6_IRQn, 1);
	NVIC_EnableIRQ(USART6_IRQn);
}

/**
 * @brief TIM3: PWM de 50 Hz para los tres servos (PA6 CH1 hombro, PA7 CH2 codo, PB0 CH3 gripper).
 *
 * El timer cuenta de a 1 us (100 MHz / (99 + 1)) y da la vuelta cada 20000 us. Modo PWM 1
 * (pin en alto mientras la cuenta < CCR) con precarga, para que el pulso nuevo arranque recien
 * en el periodo siguiente. Los canales quedan desconectados del pin (CCER = 0): un servo
 * recibe pulsos recien cuando un comando le da un angulo (siempre desde su encoder).
 */
static void servos_iniciar(void)
{
	GPIOA->MODER |= GPIO_MODER_MODER6_1 | GPIO_MODER_MODER7_1;
	GPIOA->AFR[0] |= (2 << GPIO_AFRL_AFSEL6_Pos) | (2 << GPIO_AFRL_AFSEL7_Pos);
	GPIOB->MODER |= GPIO_MODER_MODER0_1;
	GPIOB->AFR[0] |= (2 << GPIO_AFRL_AFSEL0_Pos);
	TIM3->PSC = 99;
	TIM3->ARR = 19999;
	TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
	TIM3->CCMR2 = (6 << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
	TIM3->EGR = TIM_EGR_UG;		/* carga PSC y ARR ahora */
	TIM3->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

/**
 * @brief Motores del extremo (L298N) y sus sensores KY.
 *
 * IN1..IN4 (PA2..PA5) salidas en bajo: motores sueltos. ENA PA0 y ENB PA1 con TIM2_CH1/CH2:
 * PWM de ~1 kHz (100 MHz / 99 / 1000 = 1010 Hz; no 1000 justos, asi el SysTick que muestrea
 * los KY cada 1 ms no cae siempre en la misma fase del PWM). Arrancan en 0 %.
 * KY: PB4 (motor A) y PB5 (motor B) con pull-up; los muestrea el SysTick.
 */
static void motores_iniciar(void)
{
	GPIOA->BSRR = GPIO_BSRR_BR2 | GPIO_BSRR_BR3 | GPIO_BSRR_BR4 | GPIO_BSRR_BR5;
	GPIOA->MODER |= GPIO_MODER_MODER2_0 | GPIO_MODER_MODER3_0 | GPIO_MODER_MODER4_0 | GPIO_MODER_MODER5_0;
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

	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR4_0 | GPIO_PUPDR_PUPDR5_0;
	for (volatile int k = 0; k < 1000; k++) {
	}										/* que la pull-up asiente */
	extremo_iniciar();						/* nivel de partida de los KY */
}

/**
 * @brief I2C1 (PB8 SCL, PB9 SDA: AF4) e I2C2 (PB10 SCL AF4, PB3 SDA AF9) a 100 kHz.
 *
 * Open-drain con pull-up interno (los modulos traen las suyas). El reset previo del periferico
 * (i2c_iniciar) evita que quede marcado como ocupado si vio un flanco raro al arrancar.
 */
static void i2c_pines_iniciar(void)
{
	GPIOB->MODER |= GPIO_MODER_MODER3_1 | GPIO_MODER_MODER8_1 | GPIO_MODER_MODER9_1 | GPIO_MODER_MODER10_1;
	GPIOB->OTYPER |= GPIO_OTYPER_OT3 | GPIO_OTYPER_OT8 | GPIO_OTYPER_OT9 | GPIO_OTYPER_OT10;
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR3_0 | GPIO_PUPDR_PUPDR8_0 | GPIO_PUPDR_PUPDR9_0 | GPIO_PUPDR_PUPDR10_0;
	GPIOB->AFR[0] |= (9 << GPIO_AFRL_AFSEL3_Pos);
	GPIOB->AFR[1] |= (4 << GPIO_AFRH_AFSEL8_Pos) | (4 << GPIO_AFRH_AFSEL9_Pos) | (4 << GPIO_AFRH_AFSEL10_Pos);
	i2c_iniciar(I2C1);
	i2c_iniciar(I2C2);
}

/**
 * @brief Finales de hombro (PB2) y codo (PB1) y la INT del PCF8574 (PA15, EXTI15).
 *
 * Finales: entradas con pull-up (la placa trae pull-up a 3,3 V, 1 kOhm en serie y 100 nF).
 * PB2 es BOOT1 y la Black Pill le pone 10 kOhm a GND: por eso el pull-up del hombro (R27) es de
 * 2k2; pulsado queda en ~2,5 V (con 10k quedaba en ~1,6 V, sin leer 1).
 * INT del PCF8574: open-drain con 4k7 a 3,3 V; PA15 arranca como JTDI y se pasa a entrada.
 * EXTI15 por flanco de bajada solo avisa al loop, que lee el PCF8574 por I2C.
 */
static void entradas_iniciar(void)
{
	GPIOB->PUPDR |= GPIO_PUPDR_PUPDR1_0 | GPIO_PUPDR_PUPDR2_0;

	GPIOA->MODER &= ~GPIO_MODER_MODER15;
	GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPDR15) | GPIO_PUPDR_PUPDR15_0;
	SYSCFG->EXTICR[3] &= ~SYSCFG_EXTICR4_EXTI15;	/* EXTI15 = puerto A */
	EXTI->FTSR |= EXTI_FTSR_TR15;
	EXTI->PR = EXTI_PR_PR15;
	EXTI->IMR |= EXTI_IMR_MR15;
	NVIC_SetPriority(EXTI15_10_IRQn, 4);
	NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/**
 * @brief SPI2 para el MCP2515: maestro, modo 0 (CPOL = 0, CPHA = 0), 8 bits, MSB primero,
 *        50 MHz / 32 = 1,56 MHz (el MCP2515 acepta hasta 10 MHz).
 *
 * CS (PA8), SCK (PB13) y MOSI (PB15) open-drain: la placa les pone 1k a 5 V para que el
 * MCP2515 (alimentado con 5 V) vea un alto valido; los pines son tolerantes a 5 V.
 * MISO (PB14) recibe 5 V del MCP2515 (tolerante). INT (PB12) entrada, la mira el loop.
 * NSS por software (SSM = SSI = 1), asi el periferico no se pasa solo a esclavo.
 */
static void spi2_iniciar(void)
{
	GPIOA->BSRR = GPIO_BSRR_BS8;			/* CS suelto */
	GPIOA->OTYPER |= GPIO_OTYPER_OT8;
	GPIOA->MODER |= GPIO_MODER_MODER8_0;
	GPIOB->MODER |= GPIO_MODER_MODER13_1 | GPIO_MODER_MODER14_1 | GPIO_MODER_MODER15_1;
	GPIOB->OTYPER |= GPIO_OTYPER_OT13 | GPIO_OTYPER_OT15;
	GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED13_0 | GPIO_OSPEEDR_OSPEED15_0;
	GPIOB->AFR[1] |= (5 << GPIO_AFRH_AFSEL13_Pos) | (5 << GPIO_AFRH_AFSEL14_Pos) | (5 << GPIO_AFRH_AFSEL15_Pos);
	SPI2->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (4 << SPI_CR1_BR_Pos);	/* BR = 4: /32 */
	SPI2->CR1 |= SPI_CR1_SPE;
}

/**
 * @brief Configura todos los perifericos. Llamarla despues de reloj_100mhz().
 *
 * Orden: relojes -> salidas en estado seguro (LED, motores sueltos, servos sin pulso, DE en
 * bajo) -> buses (USART, I2C, SPI) -> entradas e interrupciones. El SysTick lo arranca main().
 */
void perifericos_iniciar(void)
{
	relojes_iniciar();
	led_iniciar();
	motores_iniciar();
	servos_iniciar();
	usart1_iniciar();
	usart6_iniciar();
	i2c_pines_iniciar();
	spi2_iniciar();
	entradas_iniciar();
}

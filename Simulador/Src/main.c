/**
 * @file    main.c
 * @brief   Firmware del robot SCARA v3 para STM32F411 (Black Pill sobre la PCB nueva).
 *          CMSIS y registros, sin HAL ni libm.
 *
 * Modulos:
 *
 * | Archivo       | Que hace                                                          |
 * |---------------|-------------------------------------------------------------------|
 * | perifericos.c | reloj a 100 MHz e inicializacion de todos los perifericos         |
 * | consola.c     | consola de texto (microrl) por USART1 y tabla de comandos         |
 * | uner.c        | tramas UNER del ESP32 por la misma USART1 (consola remota)        |
 * | modbus.c      | esclavo Modbus RTU por RS-485 (USART6 + MAX485)                   |
 * | registros.c   | mapa de registros 40001..40064 que lee y escribe Modbus           |
 * | can.c         | enlace CAN con el otro robot (MCP2515 por SPI2)                   |
 * | ciclo.c       | maquina de estados general y ciclo automatico de toma y dejado    |
 * | brazo.c       | servos, encoders AS5600, lazos de hombro y codo, recorridos, homing |
 * | cinematica.c  | cinematica directa e inversa                                      |
 * | extremo.c     | motores de la barra del gripper (subir, bajar, girar)             |
 * | tof.c         | sensores de distancia VL53L0X                                     |
 * | seguridad.c   | finales, boton de emergencia (PCF8574), paradas y watchdog        |
 * | config.c      | configuracion guardada en flash                                   |
 * | i2c.c         | driver de I2C1 e I2C2                                             |
 * | sistema.c     | ayudas para leer y escribir numeros                               |
 *
 * Funcionamiento: las interrupciones solo atienden el hardware (bytes de las USART, el
 * milisegundo y el control de los motores del extremo en el SysTick, la INT del PCF8574).
 * Todo lo demas corre en el loop, como tareas que no se bloquean (tareas_fondo): cada una mira
 * si le toca hacer algo y vuelve enseguida.
 */
#include "sistema.h"
#include "perifericos.h"
#include "consola.h"
#include "uner.h"
#include "modbus.h"
#include "registros.h"
#include "can.h"
#include "ciclo.h"
#include "tomar.h"
#include "config.h"
#include "brazo.h"
#include "extremo.h"
#include "tof.h"
#include "seguridad.h"
#include "sim.h"

volatile uint32_t ms = 0;	///< Milisegundos desde el arranque (lo cuenta el SysTick).

/* ===================================================================== INTERRUPCIONES */

/**
 * @brief SysTick (cada 1 ms): cuenta milisegundos y controla el extremo (muestreo de los KY,
 *        finales filtrados y rampa de los motores).
 */
void SysTick_Handler(void)
{
	ms++;
	sim_1ms();		/* SIMULADOR: mueve los N20 del modelo antes de leer los KY */
	ext_vigilar();
}

/**
 * @brief EXTI15 (INT del PCF8574 en PA15): cambio alguna entrada del PCF8574. Solo avisa al
 *        loop, que lo lee por I2C (el I2C no se usa desde interrupciones).
 */
void EXTI15_10_IRQHandler(void)
{
	EXTI->PR = EXTI_PR_PR15;
	pcf_int = 1;
}

/* ============================================================================ TAREAS */

/**
 * @brief Una pasada de todas las tareas de fondo. Ninguna se bloquea: cada una mira si le
 *        toca hacer algo y vuelve.
 *
 * Orden: primero la seguridad (paradas y finales), despues el control (homing, lazos,
 * extremo), los sensores, los buses, la maquina de estados y el mapa de registros. El watchdog
 * se refresca al final: si alguna tarea se cuelga, el micro se reinicia.
 * @return 1 si alguna escribio un aviso en la consola (hay que redibujar el prompt).
 */
int tareas_fondo(void)
{
	int aviso = sim_actualizar();	/* SIMULADOR: brazo, garra, caja y tof del modelo */
	aviso |= parada_revisar();
	aviso |= finales_revisar();
	aviso |= homing_actualizar();
	aviso |= lazo_actualizar();
	aviso |= mot_actualizar();
	tof_actualizar();
	aviso |= can_actualizar();
	aviso |= ciclo_actualizar();
	aviso |= tomar_actualizar();
	regs_actualizar();
	modbus_procesar();
	aviso |= config_revisar();
	led_latir();
	watchdog_refrescar();
	return aviso;
}

/* ============================================================================== MAIN */

/**
 * @brief Arranque: reloj, SysTick, perifericos, configuracion guardada, sensores, CAN, consola
 *        y watchdog. Despues, el loop: consola, lineas del ESP32 y tareas de fondo.
 */
int main(void)
{
	reloj_100mhz();
	SysTick_Config(SystemCoreClock / 1000);	/* una interrupcion por milisegundo */
	NVIC_SetPriority(SysTick_IRQn, 3);
	perifericos_iniciar();
	sim_iniciar();
	config_cargar();

	/* Sensores TOF y CAN: necesitan el SysTick andando. Si alguno no responde, queda
	 * "no responde" y su comando (tof, can) lo vuelve a intentar. */
	tof_iniciar(0);
	tof_iniciar(1);
	can_iniciar();

	consola_iniciar();
	if (watchdog_iniciar()) {
		enviar("AVISO: el reinicio anterior lo provoco el watchdog\r\n");
		consola_redibujar();
	}

	while (1) {
		consola_procesar();
		int aviso = uner_procesar();
		aviso |= tareas_fondo();
		if (aviso) {
			consola_redibujar();
		}
	}
}

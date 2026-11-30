/**
 * @file    seguridad.c
 * @brief   Seguridad: finales de carrera, PCF8574 (boton de emergencia), paradas y watchdog.
 *
 * Organizacion del archivo:
 * - Datos y lectura de los finales y del PCF8574 (finales_revisar, desde el loop).
 * - Atencion de las paradas (parada_revisar) y comando fin.
 * - Emergencia: seguridad_emergencia() la usan el boton, Modbus y CAN.
 * - LEDs de estado en P1..P3 del PCF8574 (leds_actualizar, desde el loop).
 * - Watchdog independiente (IWDG).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "seguridad.h"
#include "sistema.h"
#include "i2c.h"
#include "consola.h"
#include "brazo.h"
#include "extremo.h"
#include "ciclo.h"
#include "can.h"

/* ============================================================================ DATOS */

/* Finales de hombro y codo: PB2 y PB1. Boton de emergencia y finales del extremo: entradas
 * del PCF8574 (I2C1, 0x20), con su INT en PA15. */
#define PCF_DIR		0x20	///< Direccion I2C del PCF8574 (A0..A2 a GND).
#define PCF_PERIODO	5		///< Cada cuanto se leen los finales y el PCF8574 [ms].
#define PCF_FIN_EXT	4		///< Bit del final axial del extremo (P4); el de giro es el siguiente (P5).
#define PCF_EMERG	7		///< Bit del boton de emergencia (P7, pulsador a GND: 0 = apretado).
#define EMERG_LIBERA_MS	2000	///< Pulsado largo del boton que libera la emergencia enclavada [ms].
#define LED_ROJO	2		///< Bit del LED rojo (P2): emergencia.
#define LED_AMARILLO	1		///< Bit del LED amarillo (P1): este robot tiene el interlock.
#define LED_AZUL	3		///< Bit del LED azul (P3): ciclo en marcha (parpadea) o parado sin problemas (fijo).
#define LED_MEDIO_MS	250		///< Medio periodo del parpadeo de los LEDs [ms].
static const uint8_t fin_pin[2] = {2, 1};	///< Finales de hombro y codo en GPIOB (FinHom PB2, FinCod PB1).
volatile uint8_t pcf_ok = 0;		///< 1 si el PCF8574 respondio en la ultima lectura.
volatile uint8_t pcf_int = 0;	///< 1 = el PCF8574 bajo su INT (PA15): leerlo ya.
static uint32_t pcf_revisado = 0;	///< Ultima lectura del PCF8574 [ms].
static uint8_t pcf_salida = 0xFF;	///< Ultimo byte escrito al PCF8574 (LEDs activos en bajo,
									///< entradas siempre en 1).
static uint32_t fin_revisado = 0;	///< Ultima lectura de los finales de hombro y codo [ms].
volatile uint8_t ext_fin_crudo[2] = {1, 1};	///< Finales del extremo tal cual el PCF8574
												///< (1 = pulsado); sin PCF8574, 1. Los filtra ext_vigilar.
uint8_t fin_pulsado[2] = {0, 0};	///< Estado ya filtrado del rebote: 1 = pulsado.
static uint32_t fin_desde[2] = {0, 0};	///< Desde cuando [ms] la lectura coincide con fin_pulsado.
uint8_t fin_alto[2] = {0, 0};		///< Lecturas seguidas con el final en 1 estando libre:
											///< 2 o mas (5 a 10 ms) = el final se esta tocando.
volatile uint8_t parada = 0;	///< Parada de emergencia sin avisar (PARADA_*, seguridad.h).
uint8_t emerg_boton = 0;		///< 1 = emergencia enclavada por el boton (hasta liberarla).
static uint8_t boton_apretado = 0;	///< 1 mientras el pulsador de emergencia esta apretado.
static uint32_t boton_desde = 0;	///< Desde cuando [ms] esta apretado el pulsador.
static uint8_t boton_soltado = 0;	///< 1 si se solto el pulsador despues de enclavar la emergencia.

/**
 * @brief Atiende una lectura buena del PCF8574: si recien aparece pone todos sus pines en 1
 *        (entradas y LEDs de P0..P3 apagados), corta todo con el boton de emergencia (P7) y
 *        deja los finales del extremo (P4, P5) en ext_fin_crudo.
 * @param v Byte leido del PCF8574.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int pcf_atender(uint8_t v)
{
	int aviso = 0;
	if (!pcf_ok) {
		pcf_ok = 1;
		i2c_escribir(I2C1, PCF_DIR, 0xFF, NULL, 0);
		pcf_salida = 0xFF;	/* leds_actualizar los vuelve a prender */
		if (ms > 1000) {
			enviar("\r\nfin: PCF8574 conectado");
			aviso = 1;
		}
	}

	/* Boton de emergencia (pulsador): un toque la enclava (corta servos y motores y avisa).
	 * Se libera soltandolo y volviendo a apretarlo EMERG_LIBERA_MS, o desde la HMI
	 * (inicio_ciclo = 0) o la consola (ciclo off): seguridad_liberar(). Mientras este
	 * enclavada, los servos no se pueden volver a encender. */
	uint8_t apretado = (v & (1 << PCF_EMERG)) == 0;
	if (apretado && !boton_apretado) {
		boton_desde = ms;
		if (!emerg_boton) {
			emerg_boton = 1;
			boton_soltado = 0;
			seguridad_emergencia(PARADA_BOTON);
		}
	}
	if (!apretado && emerg_boton) {
		boton_soltado = 1;
	}
	boton_apretado = apretado;
	if (emerg_boton && apretado && boton_soltado && (uint32_t)(ms - boton_desde) >= EMERG_LIBERA_MS) {
		emerg_boton = 0;			/* pulsado largo: liberada (ciclo pasa a manual y avisa) */
		boton_soltado = 0;
	}
	if (emerg_boton) {
		TIM3->CCER &= ~SERVOS_CCER;
	}

	ext_fin_crudo[0] = (v >> PCF_FIN_EXT) & 1;
	ext_fin_crudo[1] = (v >> (PCF_FIN_EXT + 1)) & 1;
	return aviso;
}

/**
 * @brief Lee el PCF8574 (boton de emergencia y finales del extremo) cuando baja su INT o cada
 *        PCF_PERIODO ms, y los finales de hombro y codo (PB2, PB1) cada PCF_PERIODO ms; corta
 *        los servos si se toca un final y, cuando uno se pulsa en el homing, pone el cero.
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
 * - Finales del extremo (P4 axial, P5 giro): quedan en ext_fin_crudo y los filtra y usa
 *   ext_vigilar desde el SysTick; aca solo se avisa "fin axial: pulsado" al pulsarse.
 *
 * Sin el PCF8574 (no conectado o sin responder) no hay boton de emergencia y los finales del
 * extremo se toman pulsados (no deja subir ni girar antihorario). Hombro y codo andan igual.
 * Se avisa una vez cuando deja de responder y cuando vuelve.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
int finales_revisar(void)
{
	int aviso = 0;
	uint16_t raw;
	const char *iman;
	char resp[112];
	uint8_t v;

	if (pcf_int || (uint32_t)(ms - pcf_revisado) >= PCF_PERIODO) {
		pcf_int = 0;
		pcf_revisado = ms;
		if (!i2c_leer_byte(I2C1, PCF_DIR, &v)) {
			ext_fin_crudo[0] = ext_fin_crudo[1] = 1;
			if (pcf_ok) {
				pcf_ok = 0;
				boton_apretado = 0;		/* una emergencia enclavada sigue: se libera desde la HMI */
				enviar("\r\nfin: el PCF8574 no responde; sin boton de emergencia ni finales del extremo");
				aviso = 1;
			}
		} else {
			aviso |= pcf_atender(v);
		}
	}

	/* Finales del extremo: ext_vigilar los filtra en el SysTick; aca solo se avisa al
	 * pulsarse, como hombro y codo. Sin el PCF8574 quedan en 1 y no se avisa nada. */
	static uint8_t ext_antes[2] = {1, 1};
	static const char *const ext_nombre[2] = {"axial", "giro"};
	for (int j = 0; j < 2; j++) {
		uint8_t e = ext_fin[j];
		if (pcf_ok && e && !ext_antes[j]) {
			snprintf(resp, sizeof(resp), "\r\nfin %s: pulsado", ext_nombre[j]);
			enviar(resp);
			aviso = 1;
		}
		ext_antes[j] = e;
	}

	if ((uint32_t)(ms - fin_revisado) < PCF_PERIODO) {
		return aviso;
	}
	fin_revisado = ms;
	static uint8_t fin_leidos = 0;
	if (!fin_leidos) {
		fin_leidos = 1;
		for (int i = 0; i < 2; i++) {
			fin_pulsado[i] = (GPIOB->IDR >> fin_pin[i]) & 1;	/* estado inicial, sin aviso ni cero */
			fin_desde[i] = ms;
		}
	}

	for (int i = 0; i < 2; i++) {
		uint8_t pin = (GPIOB->IDR >> fin_pin[i]) & 1;	/* 1 = pulsado */

		/* Parada: en homing el final se toca a proposito, no hay parada para ese eje. */
		fin_alto[i] = (!fin_pulsado[i] && pin) ? ((fin_alto[i] < 255) ? fin_alto[i] + 1 : 255) : 0;
		if (fin_alto[i] == 2 && !homing[i] && (TIM3->CCER & SERVOS_CCER)) {
			TIM3->CCER &= ~SERVOS_CCER;
			parada = PARADA_FIN_HOMBRO + i;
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
int parada_revisar(void)
{
	char resp[80];

	if (emerg_remota) {
		TIM3->CCER &= ~SERVOS_CCER;	/* mientras siga pedida, no se puede prender ningun servo */
	}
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
	if (parada == PARADA_BOTON) {
		snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: boton; PWM y motores apagados");
	} else if (parada == PARADA_REMOTA) {
		snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: remota (Modbus); PWM y motores apagados");
	} else {
		snprintf(resp, sizeof(resp), "\r\nPARADA DE EMERGENCIA: final del %s; PWM apagados",
				 pote_nombre[parada - 1]);
	}
	enviar(resp);
	parada = 0;		/* atendida: ya se pueden volver a encender los servos */
	return 1;
}

/**
 * @brief fin: estado de los finales de carrera, ya filtrado del rebote.
 *
 * Responde: hombro=libre codo=pulsado axial=libre giro=libre (hombro y codo en PB2 y PB1;
 * los dos ultimos son los del extremo, P4 y P5 del PCF8574). Sin el PCF8574, los del extremo
 * dicen "sin PCF8574".
 */
void cmd_fin(void)
{
	char resp[112];
	const char *t[2];
	for (int i = 0; i < 2; i++) {
		t[i] = !pcf_ok ? "sin PCF8574" : ext_fin[i] ? "pulsado" : "libre";
	}
	snprintf(resp, sizeof(resp), "%s=%s %s=%s axial=%s giro=%s\r\n",
			 pote_nombre[0], fin_pulsado[0] ? "pulsado" : "libre",
			 pote_nombre[1], fin_pulsado[1] ? "pulsado" : "libre", t[0], t[1]);
	enviar(resp);
}


/* ======================================================================= EMERGENCIA */

volatile uint8_t emerg_remota = 0;	///< 1 = emergencia pedida por Modbus (registro 40013).

/**
 * @brief Parada de emergencia: corta en el acto los PWM de los servos y frena los motores del
 *        extremo. El aviso y el apagado de los lazos los hace despues parada_revisar(), desde
 *        el loop. Se puede llamar desde una interrupcion.
 * @param motivo PARADA_BOTON o PARADA_REMOTA.
 */
void seguridad_emergencia(uint8_t motivo)
{
	__disable_irq();
	TIM3->CCER &= ~SERVOS_CCER;
	mot_cortar(1);
	ext_parada = (motivo == PARADA_BOTON) ? 7 : 8;
	parada = motivo;
	__enable_irq();
}

/**
 * @brief Libera la emergencia enclavada por el boton (la llaman inicio_ciclo = 0 por Modbus y
 *        "ciclo off"). No la libera si el pulsador sigue apretado.
 * @return 1 si habia una emergencia del boton y se libero; 0 si no habia o no se pudo.
 */
int seguridad_liberar(void)
{
	if (!emerg_boton || boton_apretado) {
		return 0;
	}
	emerg_boton = 0;
	boton_soltado = 0;
	return 1;
}

/**
 * @brief Dice si hay una emergencia sostenida: enclavada por el boton o la remota en 1.
 *        Mientras dure, la maquina de estados no sale de EMERGENCIA.
 * @return 1 si hay emergencia.
 */
int seguridad_en_emergencia(void)
{
	return emerg_boton || emerg_remota;
}

/* ============================================================================= LEDS */

/**
 * @brief LEDs de estado en P1 (amarillo), P2 (rojo) y P3 (azul) del PCF8574, activos en bajo
 *        (el pin en 0 los prende). La llama tareas_fondo() en cada pasada.
 *
 * - Azul: parpadea con el ciclo (o una prueba) en marcha; fijo en manual (parado y sin
 *   problemas); apagado en falla o emergencia.
 * - Rojo: parpadea mientras hay emergencia (boton o remota); fijo en falla del ciclo.
 * - Amarillo: parpadea mientras este robot tiene el interlock de la zona.
 * Todos parpadean con la misma fase (el ms del sistema), asi van sincronizados. Solo se
 * escribe el PCF8574 cuando cambia algun LED; las entradas (P0, P4..P7) quedan siempre en 1.
 */
static uint8_t leds_prueba = 0;	///< 0 = LEDs segun el estado; 1..3 = solo parpadea ese pin (P1..P3); 4 = los tres.

void leds_actualizar(void)
{
	if (!pcf_ok) {
		pcf_salida = 0xFF;		/* al volver el PCF8574 se escriben de nuevo */
		return;
	}
	uint8_t fase = ((ms / LED_MEDIO_MS) & 1) == 0;	/* 1 = medio periodo prendido */
	if (leds_prueba) {
		uint8_t m = (leds_prueba == 4) ? ((1 << LED_ROJO) | (1 << LED_AMARILLO) | (1 << LED_AZUL))
									   : (uint8_t)(1 << leds_prueba);
		uint8_t v = fase ? (uint8_t)(0xFF & ~m) : 0xFF;
		if (v != pcf_salida && i2c_escribir(I2C1, PCF_DIR, v, NULL, 0)) {
			pcf_salida = v;
		}
		return;
	}
	uint8_t est = ciclo_estado();
	uint8_t azul = (est == EST_CICLO) ? fase : (est == EST_MANUAL);
	uint8_t rojo = (est == EST_EMERGENCIA || seguridad_en_emergencia()) ? fase : (est == EST_FALLA);
	uint8_t amarillo = can_yo.interlock ? fase : 0;

	uint8_t v = 0xFF;
	if (rojo) {
		v &= ~(1 << LED_ROJO);
	}
	if (amarillo) {
		v &= ~(1 << LED_AMARILLO);
	}
	if (azul) {
		v &= ~(1 << LED_AZUL);
	}
	if (v != pcf_salida && i2c_escribir(I2C1, PCF_DIR, v, NULL, 0)) {
		pcf_salida = v;
	}
}

/**
 * @brief leds [p1|p2|p3|todos|auto]: prueba de los LEDs de estado. p1..p3 hace parpadear solo
 *        ese pin del PCF8574 (para ver que color tiene), todos los tres juntos; auto (o sin
 *        dato) los vuelve a manejar segun el estado.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_leds(int argc, const char *const *argv)
{
	static const char *const nombre[] = {"auto", "p1", "p2", "p3", "todos"};
	if (argc == 2) {
		for (uint8_t i = 0; i < 5; i++) {
			if (strcmp(argv[1], nombre[i]) == 0) {
				leds_prueba = i;
			}
		}
	}
	char resp[48];
	snprintf(resp, sizeof(resp), "leds=%s%s\r\n", nombre[leds_prueba], pcf_ok ? "" : " (sin PCF8574)");
	enviar(resp);
}

/* ========================================================================= WATCHDOG */

/**
 * @brief Arranca el watchdog independiente (IWDG): si el loop deja de refrescarlo por mas de
 *        ~4 s, el micro se reinicia.
 *
 * Reloj LSI de ~32 kHz / 128 = 250 Hz; recarga 1000 = 4 s. Es largo a proposito: borrar el
 * sector de flash de la configuracion frena el micro hasta ~2 s. Con el depurador detenido en
 * un breakpoint, el IWDG tambien se detiene (DBGMCU).
 * Una vez arrancado no se puede apagar (solo con un reset).
 * @return 1 si el reinicio anterior lo provoco el watchdog.
 */
int watchdog_iniciar(void)
{
	int fue_iwdg = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0;
	RCC->CSR |= RCC_CSR_RMVF;					/* borrar las banderas de causa de reset */
	DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
	IWDG->KR = 0xCCCC;							/* arranca (prende el LSI solo) */
	IWDG->KR = 0x5555;							/* habilita escribir PR y RLR */
	IWDG->PR = 5;								/* /128 */
	IWDG->RLR = 1000;
	while (IWDG->SR != 0) {						/* esperar a que tome los valores */
	}
	IWDG->KR = 0xAAAA;
	return fue_iwdg;
}

/**
 * @brief Refresca el watchdog. La llama tareas_fondo() en cada pasada.
 */
void watchdog_refrescar(void)
{
	IWDG->KR = 0xAAAA;
}

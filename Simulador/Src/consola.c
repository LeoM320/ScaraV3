/**
 * @file    consola.c
 * @brief   Consola de texto (microrl) por USART1: PB6 TX, PB7 RX, conector P2, 115200 8N1.
 *
 * La misma linea lleva las tramas UNER del ESP32 (uner.c): la interrupcion le pasa cada byte
 * a uner_recibir(), que separa las tramas y devuelve a la consola lo que no es trama
 * (consola_guardar). Cada linea que termina en Enter se ejecuta con consola_ejecutar().
 *
 * Organizacion del archivo:
 * - Datos: buffer circular de recepcion y respuesta UNER que se esta mandando.
 * - Envio y recepcion: enviar(), consola_guardar() y la interrupcion de USART1.
 * - Comandos: tabla de comandos, help y led.
 * - API: iniciar, procesar los bytes recibidos y redibujar el prompt.
 *
 * Los errores se responden con una linea que empieza con "ERROR:".
 */
#include <string.h>

#include "consola.h"
#include "microrl.h"
#include "sistema.h"
#include "brazo.h"
#include "extremo.h"
#include "tof.h"
#include "i2c.h"
#include "seguridad.h"
#include "uner.h"
#include "modbus.h"
#include "can.h"
#include "ciclo.h"
#include "tomar.h"
#include "sim.h"
#include "config.h"

/* ============================================================================ DATOS */

#define RX_TAM	64	///< Tamano del buffer de recepcion. Potencia de 2 para dar la vuelta con & (RX_TAM - 1).

static volatile uint8_t rx_buf[RX_TAM];		///< Buffer circular: la interrupcion escribe, el loop lee.
static volatile uint8_t rx_escribir = 0;	///< Proxima posicion a escribir (la mueve solo la interrupcion).
static volatile uint8_t rx_leer = 0;		///< Proxima posicion a leer (la mueve solo el loop).
static const volatile uint8_t *tx_trama;	///< Trama UNER que se esta mandando (NULL = ninguna).
static volatile uint8_t tx_n;				///< Bytes de la trama en curso (0 = no se transmite).
static volatile uint8_t tx_i;				///< Proximo byte a mandar.

#define TXT_TAM	1024	///< Buffer del texto que sale por la consola. Potencia de 2.

static volatile uint8_t txt_buf[TXT_TAM];	///< Buffer circular: enviar() escribe, la interrupcion lee.
static volatile uint16_t txt_escribir = 0;	///< Proxima posicion a escribir (la mueve solo enviar()).
static volatile uint16_t txt_leer = 0;		///< Proximo byte a mandar (lo mueve solo la interrupcion).
static microrl_t rl;						///< Estado de la consola: linea en edicion e historial.

/* ============================================================== ENVIO Y RECEPCION */

/**
 * @brief Envia un texto por USART1. microrl la usa para el eco y el prompt; los comandos,
 *        para responder.
 *
 * No espera: copia el texto al buffer circular y la interrupcion (TXE) lo va sacando, despues
 * de la trama UNER que este saliendo (asi el texto no corta una trama al medio). Antes
 * esperaba byte a byte (~87 us por caracter a 115200) y un aviso largo frenaba el loop mas de
 * lo que aguanta el CAN (el maestro da el enlace por caido con ~15 ms sin respuesta). Si el
 * buffer se llena, el resto del texto se pierde: nunca frena el loop.
 * @param texto cadena terminada en '\0'.
 */
void enviar(const char *texto)
{
	uint16_t w = txt_escribir;
	while (*texto != '\0') {
		uint16_t siguiente = (w + 1) & (TXT_TAM - 1);
		if (siguiente == txt_leer) {
			break;			/* lleno: se pierde el resto */
		}
		txt_buf[w] = (uint8_t)*texto++;
		w = siguiente;
	}
	txt_escribir = w;
	__disable_irq();		/* la interrupcion tambien escribe CR1 */
	USART1->CR1 |= USART_CR1_TXEIE;
	__enable_irq();
}

/**
 * @brief Guarda un byte recibido en el buffer de la consola. Se llama desde la interrupcion.
 *        Si el buffer esta lleno, o el byte no es ASCII, se descarta.
 * @param dato byte recibido.
 */
void consola_guardar(uint8_t dato)
{
	if (dato >= 0x80) {
		return;		/* la consola es ASCII: lo demas es ruido de la linea */
	}
	uint8_t siguiente = (rx_escribir + 1) & (RX_TAM - 1);
	if (siguiente != rx_leer) {
		rx_buf[rx_escribir] = dato;
		rx_escribir = siguiente;
	}
}

/**
 * @brief Empieza a mandar una trama UNER desde la interrupcion (TXE). Se llama desde la
 *        interrupcion de recepcion, con la trama ya armada.
 * @param trama bytes a mandar (tienen que seguir validos hasta que termine).
 * @param n cantidad de bytes.
 */
void consola_tx_trama(const volatile uint8_t *trama, uint8_t n)
{
	tx_trama = trama;
	tx_i = 0;
	tx_n = n;
	USART1->CR1 |= USART_CR1_TXEIE;
}

/**
 * @brief Dice si se puede mandar otra trama UNER.
 * @return 1 si no hay ninguna saliendo.
 */
int consola_tx_libre(void)
{
	return tx_n == 0;
}

/**
 * @brief Interrupcion de USART1: cada byte recibido pasa por la maquina UNER, que separa las
 *        tramas y deja el resto en el buffer de la consola; con TXE manda byte a byte la trama
 *        UNER y, cuando no hay ninguna, el texto de enviar().
 *
 * Leer SR y despues DR tambien borra el error de overrun, si lo hubo. Los bytes con error de
 * trama o ruido se descartan (por ejemplo, el ESP32 reiniciandose).
 */
void USART1_IRQHandler(void)
{
	uint32_t sr = USART1->SR;
	uint32_t cr = USART1->CR1;
	if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
		uint8_t dato = USART1->DR;
		if (!(sr & (USART_SR_FE | USART_SR_NE))) {
			uner_recibir(dato);
		}
	}
	if ((cr & USART_CR1_TXEIE) && (sr & USART_SR_TXE)) {
		if (tx_n != 0 && tx_i < tx_n) {
			USART1->DR = tx_trama[tx_i++];		/* primero la trama UNER entera */
		} else {
			tx_n = 0;
			if (txt_leer != txt_escribir) {	/* despues el texto de enviar() */
				USART1->DR = txt_buf[txt_leer];
				txt_leer = (txt_leer + 1) & (TXT_TAM - 1);
			} else {
				USART1->CR1 = cr & ~USART_CR1_TXEIE;
			}
		}
	}
}

/* ========================================================================= COMANDOS */

/**
 * @brief help: lista los comandos.
 */
static void cmd_help(void)
{
	static const char *const ayuda[] = {
		"help                              esta lista\r\n",
		"sim [caja x y largo ancho alto ang | caja off | emergencia on|off | torsion n | eje hombro|codo g]\r\n",
		"led [on|off|latido]               LED fijo o latiendo (de arranque); sin dato, su estado\r\n",
		"--- brazo ---\r\n",
		"servo                             estado de los servos (hombro, codo, gripper)\r\n",
		"servo <nombre> <0..180> | off     angulo en rampa (el gripper va directo) / apaga el PWM\r\n",
		"servo vel <1..90> | acel <1..255> rampa de los servos [grados/s, grados/s2]\r\n",
		"servo <nombre> pulso <min> <max> | invertir | servo hz <50..330>\r\n",
		"pote [live | cero <hombro|codo>]  encoders AS5600\r\n",
		"lazo [<eje> <0..180> | <eje> off | <eje> vel|acel|k|km|p|juego|dither <v> | suave <ms> | log on|off]\r\n",
		"mover <hombro> <codo>             los dos ejes a la vez, llegan juntos\r\n",
		"homing [hombro|codo|off]          busca el final, pone el cero y queda en 5 grados\r\n",
		"pos                               posicion de la punta en mm\r\n",
		"ir <x> <y> | ir libre <x> <y> | ir vel <mm/s> | ir acel <mm/s2> | ir off\r\n",
		"--- extremo ---\r\n",
		"mot                               motores del extremo y finales\r\n",
		"mot homing | sube|baja <mm> | giro <grados> | paso <sentido> [n] | cero | off\r\n",
		"mot igual|opuesto [+|-] [ms] | vel | ajuste | log on|off | live\r\n",
		"--- sensores y seguridad ---\r\n",
		"tof [live]                        distancia de los TOF200C [mm]\r\n",
		"fin                               finales de carrera\r\n",
		"i2c                               diagnostico de los buses I2C\r\n",
		"--- comunicacion y ciclo ---\r\n",
		"uner                              enlace UNER con el ESP32 (consola remota)\r\n",
		"modbus [id <1..247>]              esclavo Modbus RTU (RS-485) y su id (se guarda)\r\n",
		"can [rol maestro|esclavo]         enlace CAN con el otro robot (el rol se guarda)\r\n",
		"ciclo                             estado general y del ciclo automatico\r\n",
		"ciclo on|off                      arranca o detiene el ciclo automatico\r\n",
		"ciclo punto a|b [<x> <y>]         graba donde toma (a) o deja (b); sin x y, la posicion actual\r\n",
		"ciclo garra abre|cierra           prueba el gripper (PWM unos segundos y lo apaga)\r\n",
		"ciclo toma | deja                 prueba la rutina de toma o de dejado aca mismo\r\n",
		"ciclo ajuste <param> <valor>      parametros del ciclo (ver ciclo ajuste)\r\n",
		"tomar <x> <y> | off               va al punto, homing, abre, baja 65 mm, cierra y homing\r\n",
		"tomar avanzado <x> <y>            igual, pero mide alto y orientacion de la caja con tof1\r\n",
		"trasladar <x1> <y1> <x2> <y2>     tomar avanzado en 1, homing, va a 2, deja y se retira\r\n",
		"config [guardar | fabrica]        configuracion guardada en flash\r\n",
	};
	for (unsigned i = 0; i < sizeof(ayuda) / sizeof(ayuda[0]); i++) {
		enviar(ayuda[i]);
	}
}

#define LATIDO_MS		1000	///< Periodo del latido del LED [ms].
#define LATIDO_PULSO_MS	80		///< Duracion de cada destello del latido [ms].
#define LATIDO_SEGUNDO	250		///< Cuando empieza el segundo destello dentro del periodo [ms].

static uint8_t led_latido = 1;	///< 1 = el LED late solo (de arranque); "led on|off" lo fija.

/**
 * @brief Latido del LED de PC13: dos destellos cortos por segundo mientras el loop anda (si el
 *        programa se cuelga, el LED queda fijo). La llama tareas_fondo() en cada pasada.
 */
void led_latir(void)
{
	if (!led_latido) {
		return;
	}
	uint32_t t = ms % LATIDO_MS;
	int prendido = (t < LATIDO_PULSO_MS) || (t >= LATIDO_SEGUNDO && t < LATIDO_SEGUNDO + LATIDO_PULSO_MS);
	GPIOC->BSRR = prendido ? GPIO_BSRR_BR13 : GPIO_BSRR_BS13;	/* activo en bajo */
}

/**
 * @brief led [on|off|latido]: prende o apaga fijo el LED de PC13 (deja de latir) o lo vuelve a
 *        hacer latir, y responde el estado que quedo.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
static void cmd_led(int argc, const char *const *argv)
{
	if (argc == 2 && strcmp(argv[1], "on") == 0) {
		led_latido = 0;
		GPIOC->BSRR = GPIO_BSRR_BR13;	/* LED activo en bajo: pin en 0 = prendido */
	} else if (argc == 2 && strcmp(argv[1], "off") == 0) {
		led_latido = 0;
		GPIOC->BSRR = GPIO_BSRR_BS13;
	} else if (argc == 2 && strcmp(argv[1], "latido") == 0) {
		led_latido = 1;
	} else if (argc != 1) {
		enviar("ERROR: uso: led [on|off|latido]\r\n");
		return;
	}
	if (led_latido) {
		enviar("led=latido\r\n");
	} else {
		enviar((GPIOC->ODR & GPIO_ODR_OD13) ? "led=off\r\n" : "led=on\r\n");
	}
}

/** @brief Un comando de la consola: nombre, funcion y si mueve el robot. */
typedef struct {
	const char *nombre;									///< Primera palabra de la linea.
	void (*fn)(int argc, const char *const *argv);		///< Funcion que lo atiende.
	uint8_t mueve;										///< 1 = mueve algo: no se acepta con el ciclo en marcha.
} comando_t;

/* Adaptadores para los comandos que no usan argumentos. */
static void cmd_help_(int argc, const char *const *argv) { (void)argc; (void)argv; cmd_help(); }
static void cmd_fin_(int argc, const char *const *argv) { (void)argc; (void)argv; cmd_fin(); }
static void cmd_i2c_(int argc, const char *const *argv) { (void)argc; (void)argv; cmd_i2c(); }
static void cmd_pos_(int argc, const char *const *argv) { (void)argc; (void)argv; cmd_pos(); }

/** Tabla de comandos. Los que mueven el robot quedan bloqueados mientras corre el ciclo. */
static const comando_t comandos[] = {
	{"help",   cmd_help_,   0},
	{"led",    cmd_led,     0},
	{"servo",  cmd_servo,   1},
	{"pote",   cmd_pote,    0},
	{"i2c",    cmd_i2c_,    0},
	{"fin",    cmd_fin_,    0},
	{"lazo",   cmd_lazo,    1},
	{"mover",  cmd_mover,   1},
	{"homing", cmd_homing,  1},
	{"pos",    cmd_pos_,    0},
	{"ir",     cmd_ir,      1},
	{"mot",    cmd_mot,     1},
	{"tof",    cmd_tof,     0},
	{"uner",   cmd_uner,    0},
	{"modbus", cmd_modbus,  0},
	{"can",    cmd_can,     0},
	{"ciclo",  cmd_ciclo,   0},
	{"tomar",  cmd_tomar,   1},
	{"sim",    cmd_sim,     0},
	{"trasladar", cmd_trasladar, 1},
	{"config", cmd_config,  0},
};

/**
 * @brief Busca y ejecuta un comando.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 * @param de_afuera 1 si lo escribio una persona (consola o UNER): con el ciclo en marcha no
 *        se aceptan los que mueven algo. 0 si lo manda el propio firmware (ciclo, rutinas).
 */
static void ejecutar(int argc, const char *const *argv, int de_afuera)
{
	for (unsigned i = 0; i < sizeof(comandos) / sizeof(comandos[0]); i++) {
		if (strcmp(argv[0], comandos[i].nombre) == 0) {
			if (de_afuera && comandos[i].mueve && argc > 1 && ciclo_estado() == EST_CICLO) {
				enviar("ERROR: el ciclo automatico esta en marcha (ciclo off para detenerlo)\r\n");
			} else {
				comandos[i].fn(argc, argv);
			}
			return;
		}
	}
	enviar("ERROR: comando desconocido: ");
	enviar(argv[0]);
	enviar("\r\n");
}

/**
 * @brief Ejecuta un comando. microrl la llama al apretar Enter (y uner.c con las lineas que
 *        manda el ESP32), con la linea separada en palabras.
 *
 * Con el ciclo automatico en marcha, los comandos que mueven algo solo se aceptan sin
 * argumentos (que en todos es "mostrar el estado").
 * @param argc cantidad de palabras.
 * @param argv palabras: argv[0] es el comando, argv[1] el primer dato.
 * @return siempre 0 (microrl pide que devuelva int).
 */
int consola_ejecutar(int argc, const char *const *argv)
{
	ejecutar(argc, argv, 1);
	return 0;
}

/**
 * @brief Ejecuta un comando pedido por el propio firmware (el ciclo y las rutinas de tomar y
 *        dejar): igual que la consola, pero sin el bloqueo de los que mueven con el ciclo en
 *        marcha, porque es el ciclo el que los pide.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void consola_interno(int argc, const char *const *argv)
{
	ejecutar(argc, argv, 0);
}

/* ============================================================================== API */

/**
 * @brief Arranca microrl (escribe con enviar() y al Enter llama a consola_ejecutar()) y
 *        muestra el saludo con la fecha de compilacion y el prompt.
 */
void consola_iniciar(void)
{
	microrl_init(&rl, enviar);
	microrl_set_execute_callback(&rl, consola_ejecutar);
	enviar("\r\nSCARA v3 SIMULADO, protoboard (compilado " __DATE__ " " __TIME__ ") - escribi help\r\n");
	microrl_insert_char(&rl, KEY_CR);
}

/**
 * @brief Pasa a microrl todos los bytes que dejo la interrupcion. Llamarla desde el loop.
 */
void consola_procesar(void)
{
	while (rx_leer != rx_escribir) {
		uint8_t dato = rx_buf[rx_leer];
		rx_leer = (rx_leer + 1) & (RX_TAM - 1);
		microrl_insert_char(&rl, dato);
	}
}

/**
 * @brief Redibuja el prompt y lo que se estaba escribiendo, despues de un aviso (Ctrl+R).
 */
void consola_redibujar(void)
{
	microrl_insert_char(&rl, KEY_DC2);
}

/**
 * @brief Dice si llego una tecla. La usan los comandos "live" para saber cuando cortar.
 * @return 1 si hay al menos un byte sin leer.
 */
int consola_hay_tecla(void)
{
	return rx_leer != rx_escribir;
}

/**
 * @brief Descarta la tecla que corto un comando "live".
 */
void consola_descartar_tecla(void)
{
	if (rx_leer != rx_escribir) {
		rx_leer = (rx_leer + 1) & (RX_TAM - 1);
	}
}

/**
 * @file    can.c
 * @brief   Enlace CAN con el otro robot: controlador MCP2515 (modulo de 5 V, cristal de 8 MHz)
 *          por SPI2, 500 kbit/s, ids estandar de 11 bits.
 *
 * Pines: CS PA8, SCK PB13, MISO PB14, MOSI PB15, INT PB12. CS, SCK y MOSI tienen pull-up de 1k
 * a 5 V en la placa: el micro los maneja open-drain (pines tolerantes a 5 V), asi el MCP2515
 * ve 5 V en alto. SPI2 en modo 0 a 50 MHz / 32 = 1,56 MHz.
 *
 * Protocolo "espejo" (SCARA CAN BUS.pdf, acuerdo entre grupos):
 * - El maestro (rol 1) manda cada CAN_PERIODO = 5 ms un id de la tabla con su valor, rotando.
 * - El esclavo (rol 2), al recibir un id, contesta en el acto con el mismo id y su valor.
 * - Cada uno guarda lo del otro en can_otro. El esclavo da el enlace por caido si pasan
 *   CAN_TIMEOUT = 25 ms sin nada del maestro; el maestro, si CAN_FALLOS envios seguidos quedan
 *   sin respuesta. En el ciclo automatico eso es una falla (frena); en manual solo se avisa.
 * El MCP2515 no recibe sus propias tramas, asi que el eco del mismo id no se confunde.
 *
 * Adentro se usan los codigos propios (EST_*, sync 0/2/3, mm x10); empaquetar() y
 * desempaquetar() los traducen a los del PDF:
 *
 * | Id    | Dato        | Maestro manda                          | Esclavo contesta                      |
 * |-------|-------------|----------------------------------------|---------------------------------------|
 * | 0x010 | estado      | 0 espera, 1 listo, 2 inicio ciclo, FF error | 0 espera, 1 listo, 2 ejecutando, 3 fin, FF error |
 * | 0x020 | sync pieza  | 0, 1 tomada (la lleva), 2 disponible   | 0, 1 esperando en I, 3 retirada        |
 * | 0x030 | interlock   | 1 = ocupa la zona intermedia           | idem                                  |
 * | 0x040 | x, y [mm]   | 4 bytes, int16 byte alto primero       | idem                                  |
 * | 0x050 | ETA [ms]    | 2 bytes, byte alto primero             | idem                                  |
 * | 0x060 | vel [%]     | hombro, codo                           | idem                                  |
 *
 * Todo corre en el loop (can_actualizar): la recepcion se mira con el pin INT, sin interrupcion,
 * asi el SPI nunca se usa desde dos lugares a la vez.
 */
#include <stdio.h>
#include <string.h>

#include "can.h"
#include "sistema.h"
#include "consola.h"
#include "config.h"
#include "registros.h"
#include "ciclo.h"

/* Registros y comandos del MCP2515 (hoja de datos DS20001801). */
#define MCP_RESET		0xC0
#define MCP_LEER		0x03
#define MCP_ESCRIBIR	0x02
#define MCP_CARGAR_TX0	0x40	///< LOAD TX BUFFER desde TXB0SIDH.
#define MCP_RTS_TX0		0x81	///< Pedido de envio del buffer 0.
#define MCP_LEER_RX0	0x90	///< READ RX BUFFER desde RXB0SIDH (borra RX0IF al soltar CS).
#define MCP_LEER_RX1	0x94
#define CANSTAT			0x0E
#define CANCTRL			0x0F
#define TEC				0x1C
#define REC				0x1D
#define CNF3			0x28
#define CNF2			0x29
#define CNF1			0x2A
#define CANINTE			0x2B
#define CANINTF			0x2C
#define EFLG			0x2D
#define TXB0CTRL		0x30
#define RXB0CTRL		0x60
#define RXB1CTRL		0x70

#define CAN_PERIODO		5		///< El maestro manda un id cada CAN_PERIODO ms (PDF: 5 ms).
#define CAN_TIMEOUT		25		///< Esclavo: sin nada del maestro en este tiempo, enlace caido [ms].
#define CAN_FALLOS		3		///< Maestro: envios seguidos sin respuesta para dar el enlace por caido.
#define CAN_REINICIO_MS	1000	///< Si el MCP2515 no respondio, cada cuanto se lo vuelve a iniciar [ms].
#define CAN_RX_MAX		8		///< Tramas que se leen como mucho por pasada del loop (29/11/2026: con el SPI
								///< devolviendo basura el simulador quedo leyendo para siempre y se colgo).

/* Codigos del PDF para 0x010 y 0x020. */
#define PDF_ESPERA		0x00
#define PDF_LISTO		0x01
#define PDF_CICLO		0x02	///< Maestro: inicio de ciclo; esclavo: ejecutando.
#define PDF_FIN			0x03	///< Solo el esclavo: fin de ciclo.
#define PDF_ERROR		0xFF
#define PDF_SYNC_1		1		///< Maestro: pieza tomada (la lleva); esclavo: esperando en la zona I.
#define CAN_IDS			6		///< Cantidad de ids de la tabla.

/* ============================================================================ DATOS */

static const uint16_t can_id[CAN_IDS] = {0x010, 0x020, 0x030, 0x040, 0x050, 0x060};	///< Tabla de ids.
can_datos_t can_yo;				///< Lo de este robot (lo llenan el ciclo y can_actualizar).
can_datos_t can_otro;			///< Lo ultimo que llego del otro robot.
uint8_t can_ok;					///< 1 si el MCP2515 respondio y quedo en modo normal.
static uint32_t can_visto;		///< Ultima trama recibida del otro robot [ms].
static uint8_t can_alguna;		///< 1 si alguna vez llego una trama.
static uint8_t can_siguiente;	///< Proximo id que manda el maestro.
static uint32_t can_enviado;	///< Ultimo envio del maestro [ms].
static uint8_t enlace_antes;	///< Estado del enlace en la pasada anterior (para avisar los cambios).
static uint8_t sin_respuesta;	///< Maestro: envios seguidos sin respuesta del esclavo.
static uint8_t esperando;		///< Maestro: 1 si el ultimo envio todavia no tuvo respuesta.
static uint16_t hueco_max;		///< Mayor tiempo entre dos recepciones con enlace [ms] (diagnostico).
static uint16_t cuenta_tx, cuenta_rx;	///< Tramas mandadas y recibidas.

/**
 * @brief Diagnostico del MCP2515 (se refresca cada CAN_DIAG_MS en can_actualizar; se puede
 *        leer por SWD sin consola). Los registros de valor conocido muestran si el SPI lee bien.
 */
typedef struct {
	uint8_t cnf2;		///< Debe dar 0x90.
	uint8_t rxb0;		///< RXB0CTRL: 0x64 mas los bits de estado (0x6x).
	uint8_t rxb1;		///< RXB1CTRL: 0x60 mas los bits de estado.
	uint8_t canstat;	///< Modo normal: bits 7..5 en 0.
	uint8_t canintf;	///< Bits 0 y 1 = hay trama en RXB0 / RXB1.
	uint8_t tec, rec, eflg;	///< Contadores de error y flags.
	uint8_t int_pin;	///< Estado de PB12 (0 = el MCP2515 avisa que hay algo).
	uint16_t leidas;	///< Tramas sacadas de los buffers, coincidan o no con la tabla.
	uint16_t ultimo_id;	///< Id de la ultima trama sacada.
	uint32_t vuelta;	///< Veces que se refresco (para ver que el loop anda).
} can_diag_t;
can_diag_t can_diag;			///< Ultimo diagnostico.
#define CAN_DIAG_MS		500		///< Cada cuanto se refresca can_diag [ms].

/* ======================================================================= SPI Y MCP */

/**
 * @brief Manda un byte por SPI2 y devuelve el que llego al mismo tiempo.
 * @param b byte a mandar.
 * @return byte recibido.
 */
static uint8_t spi(uint8_t b)
{
	while (!(SPI2->SR & SPI_SR_TXE)) {
	}
	SPI2->DR = b;
	while (!(SPI2->SR & SPI_SR_RXNE)) {
	}
	return SPI2->DR;
}

/**
 * @brief Baja (selecciona) o suelta CS. Antes de soltarlo espera a que termine el ultimo byte.
 *
 * CS es open-drain y lo sube la resistencia a 5 V: tarda en llegar a alto. Al soltarlo se
 * espera a que el pin lea 1 y un poco mas, porque el MCP2515 necesita CS en alto un tiempo
 * minimo entre dos comandos (si no, el pedido de envio que sigue a la carga del buffer se
 * toma como un dato mas y la trama nunca sale).
 * @param activo 1 = CS en bajo.
 */
static void cs(int activo)
{
	if (activo) {
		GPIOA->BSRR = GPIO_BSRR_BR8;
	} else {
		while (SPI2->SR & SPI_SR_BSY) {
		}
		GPIOA->BSRR = GPIO_BSRR_BS8;
		for (int i = 0; i < 1000 && !(GPIOA->IDR & GPIO_IDR_ID8); i++) {
		}
		for (volatile int i = 0; i < 50; i++) {	/* ~1 us mas en alto */
		}
	}
}

/**
 * @brief Escribe un registro del MCP2515.
 * @param reg direccion.
 * @param v valor.
 */
static void mcp_escribir(uint8_t reg, uint8_t v)
{
	cs(1);
	spi(MCP_ESCRIBIR);
	spi(reg);
	spi(v);
	cs(0);
}

/**
 * @brief Lee un registro del MCP2515.
 * @param reg direccion.
 * @return valor.
 */
static uint8_t mcp_leer(uint8_t reg)
{
	cs(1);
	spi(MCP_LEER);
	spi(reg);
	uint8_t v = spi(0);
	cs(0);
	return v;
}

/**
 * @brief Manda una trama estandar por el buffer 0, si esta libre.
 * @param id identificador de 11 bits.
 * @param b datos.
 * @param n cantidad de bytes (0..8).
 * @return 1 si la cargo; 0 si el buffer todavia tiene la anterior.
 */
static int can_enviar(uint16_t id, const uint8_t *b, uint8_t n)
{
	if (mcp_leer(TXB0CTRL) & 0x08) {	/* TXREQ: la anterior no salio (nadie la confirmo) */
		return 0;
	}
	cs(1);
	spi(MCP_CARGAR_TX0);
	spi(id >> 3);				/* SIDH: bits 10..3 */
	spi((id & 7) << 5);			/* SIDL: bits 2..0, estandar */
	spi(0);
	spi(0);
	spi(n);						/* DLC */
	for (uint8_t i = 0; i < n; i++) {
		spi(b[i]);
	}
	cs(0);
	cs(1);
	spi(MCP_RTS_TX0);
	cs(0);
	cuenta_tx++;
	return 1;
}

/**
 * @brief Saca una trama recibida de alguno de los dos buffers.
 * @param id donde deja el identificador.
 * @param b donde deja los datos (8 bytes).
 * @return cantidad de bytes de datos; -1 si no habia ninguna.
 */
static int can_recibir(uint16_t *id, uint8_t *b)
{
	uint8_t f = mcp_leer(CANINTF);
	if (f == 0xFF) {
		return -1;				/* MISO en alto: el MCP2515 no contesta (todas las banderas a la vez no pasa) */
	}
	uint8_t cmd = (f & 0x01) ? MCP_LEER_RX0 : (f & 0x02) ? MCP_LEER_RX1 : 0;
	if (cmd == 0) {
		return -1;
	}
	cs(1);
	spi(cmd);
	uint8_t sidh = spi(0);
	uint8_t sidl = spi(0);
	spi(0);
	spi(0);
	uint8_t n = spi(0) & 0x0F;
	if (n > 8) {
		n = 8;
	}
	for (uint8_t i = 0; i < n; i++) {
		b[i] = spi(0);
	}
	cs(0);						/* al soltar CS se borra RXnIF */
	*id = (sidh << 3) | (sidl >> 5);
	return n;
}

/* ========================================================================== DATOS CAN */

/**
 * @brief Arma los bytes de un dato de la tabla.
 * @param k indice en can_id.
 * @param d datos de donde se toma.
 * @param b donde se dejan los bytes.
 * @return cantidad de bytes.
 */
static uint8_t empaquetar(int k, const can_datos_t *d, uint8_t *b)
{
	int16_t x = d->x / 10, y = d->y / 10;		/* el PDF va en mm enteros */
	uint8_t s = d->sync;

	switch (k) {
	case 0:
		b[0] = (d->estado == EST_CICLO) ? PDF_CICLO
			 : (d->estado == EST_FALLA || d->estado == EST_EMERGENCIA) ? PDF_ERROR
			 : ciclo_listo() ? PDF_LISTO : PDF_ESPERA;
		return 1;
	case 1:
		b[0] = (d == &can_yo) ? can_sync_bus() : s;
		return 1;
	case 2: b[0] = d->interlock; return 1;
	case 3: b[0] = x >> 8; b[1] = x; b[2] = y >> 8; b[3] = y; return 4;
	case 4: b[0] = d->eta >> 8; b[1] = d->eta; return 2;
	default: b[0] = d->vel[0]; b[1] = d->vel[1]; return 2;
	}
}

/**
 * @brief Guarda en d el dato que llego. Si el largo no es el esperado, no toca nada.
 * @param k indice en can_id.
 * @param b bytes.
 * @param n cantidad de bytes.
 * @param d donde se guarda.
 */
static void desempaquetar(int k, const uint8_t *b, int n, can_datos_t *d)
{
	static const uint8_t largo[CAN_IDS] = {1, 1, 1, 4, 2, 2};
	if (n != largo[k]) {
		return;
	}
	switch (k) {
	case 0:
		d->estado = (b[0] == PDF_ERROR) ? EST_FALLA : (b[0] == PDF_CICLO) ? EST_CICLO : EST_MANUAL;
		break;
	case 1: d->sync = b[0]; break;		/* 1 no coincide con nada de la logica: no molesta */
	case 2: d->interlock = b[0] ? 1 : 0; break;
	case 3:
		d->x = (int16_t)((b[0] << 8) | b[1]) * 10;
		d->y = (int16_t)((b[2] << 8) | b[3]) * 10;
		break;
	case 4: d->eta = (b[0] << 8) | b[1]; break;
	default: d->vel[0] = b[0]; d->vel[1] = b[1]; break;
	}
}

/* ============================================================================== API */

/**
 * @brief Byte de pieza que este robot manda en el id 0x020 (tambien va en el registro 40005).
 *        Es can_yo.sync, salvo el 1 del acuerdo, que la logica propia no usa: se manda solo
 *        como informacion (maestro: lleva una pieza; esclavo: esperando en la zona I).
 * @return 0, 1, 2 disponible o 3 retirada.
 */
uint8_t can_sync_bus(void)
{
	uint8_t s = can_yo.sync;
	if (s == 0 && ciclo_estado() == EST_CICLO) {
		if ((cfg.rol == 1 && ciclo_pieza) || (cfg.rol == 2 && !ciclo_pieza && ciclo_paso() == P_ESPERA)) {
			s = PDF_SYNC_1;
		}
	}
	return s;
}

/**
 * @brief Resetea el MCP2515, lo configura a 500 kbit/s y lo pasa a modo normal.
 *
 * Tiempo de bit con cristal de 8 MHz: TQ = 2 x (BRP + 1) / 8 MHz = 250 ns (BRP = 0).
 * 500 kbit/s = 2 us = 8 TQ = sync 1 + propagacion 1 + fase 1 3 + fase 2 3; muestreo al 62,5 %,
 * SJW = 1 TQ. CNF1 = 0x00, CNF2 = 0x90 (BTLMODE, PHSEG1 = 2, PRSEG = 0), CNF3 = 0x02 (PHSEG2 = 2).
 * Los dos buffers reciben cualquier trama (sin filtros); el 0 pasa al 1 si esta lleno.
 * Necesita el SysTick andando (espera unos ms).
 */
void can_iniciar(void)
{
	cs(0);
	cs(1);
	spi(MCP_RESET);
	cs(0);
	uint32_t t = ms;
	while ((uint32_t)(ms - t) < 3) {	/* el oscilador arranca en ~128 ciclos; sobra */
	}
	can_ok = (mcp_leer(CANSTAT) & 0xE0) == 0x80;	/* despues del reset: modo configuracion */
	if (!can_ok) {
		return;
	}
	mcp_escribir(CNF1, 0x00);
	mcp_escribir(CNF2, 0x90);
	mcp_escribir(CNF3, 0x02);
	mcp_escribir(RXB0CTRL, 0x64);		/* RXM = 11 (todo), BUKT = 1 */
	mcp_escribir(RXB1CTRL, 0x60);
	mcp_escribir(CANINTE, 0x03);		/* INT con RX0IF y RX1IF */
	mcp_escribir(CANCTRL, 0x00);		/* modo normal */
	t = ms;
	while ((mcp_leer(CANSTAT) & 0xE0) != 0 && (uint32_t)(ms - t) < 10) {
	}
	can_ok = (mcp_leer(CANSTAT) & 0xE0) == 0;
}

/**
 * @brief Dice si hay enlace con el otro robot: hay rol, el MCP2515 anda y llego algo. Esclavo:
 *        hace menos de CAN_TIMEOUT ms. Maestro: menos de CAN_FALLOS envios seguidos sin respuesta.
 * @return 1 si hay enlace.
 */
int can_enlace(void)
{
	if (!can_ok || cfg.rol == 0 || !can_alguna) {
		return 0;
	}
	if (cfg.rol == 1) {
		return sin_respuesta < CAN_FALLOS;
	}
	return (uint32_t)(ms - can_visto) < CAN_TIMEOUT;
}

/**
 * @brief Desde el loop: recibe lo que llego (el esclavo contesta cada id en el acto), el
 *        maestro manda el id que sigue cada CAN_PERIODO ms y avisa si el enlace cambio.
 * @return 1 si escribio un aviso en la consola.
 */
int can_actualizar(void)
{
	uint8_t b[8];
	uint16_t id;
	int n;

	if (cfg.rol == 0) {
		return 0;
	}
	if (!can_ok) {
		/* El modulo puede arrancar despues que el micro (o quedarse sin tension un rato): se
		 * lo reintenta solo, sin esperar al comando "can". */
		static uint32_t reinicio_t;
		if ((uint32_t)(ms - reinicio_t) < CAN_REINICIO_MS) {
			return 0;
		}
		reinicio_t = ms;
		can_iniciar();
		if (!can_ok) {
			return 0;
		}
		enviar("\r\ncan: el MCP2515 respondio, CAN iniciado");
		return 1;
	}

	/* Lo propio que no maneja el ciclo. */
	can_yo.estado = ciclo_estado();
	can_yo.x = (int16_t)regs[REG_X];
	can_yo.y = (int16_t)regs[REG_Y];
	can_yo.vel[0] = regs[REG_VEL_HOMBRO];
	can_yo.vel[1] = regs[REG_VEL_CODO];

	/* Recepcion: INT (PB12) en bajo mientras haya algo en los buffers. */
	for (int leidas = 0; leidas < CAN_RX_MAX && !(GPIOB->IDR & GPIO_IDR_ID12)
			&& (n = can_recibir(&id, b)) >= 0; leidas++) {
		can_diag.leidas++;
		can_diag.ultimo_id = id;
		for (int k = 0; k < CAN_IDS; k++) {
			if (id != can_id[k]) {
				continue;
			}
			desempaquetar(k, b, n, &can_otro);
			if (can_alguna && can_enlace() && (uint32_t)(ms - can_visto) > hueco_max) {
				hueco_max = ms - can_visto;
			}
			can_visto = ms;
			can_alguna = 1;
			esperando = 0;
			sin_respuesta = 0;
			cuenta_rx++;
			if (cfg.rol == 2) {
				can_enviar(id, b, empaquetar(k, &can_yo, b));	/* espejo: mismo id, mi valor */
			}
		}
	}

	/* Maestro: un id por periodo, rotando la tabla. */
	if (cfg.rol == 1 && (uint32_t)(ms - can_enviado) >= CAN_PERIODO) {
		can_enviado = ms;
		if (esperando && sin_respuesta < 255) {
			sin_respuesta++;		/* el envio anterior no tuvo respuesta */
		}
		esperando = 1;
		if (can_enviar(can_id[can_siguiente], b, empaquetar(can_siguiente, &can_yo, b))) {
			can_siguiente = (can_siguiente + 1) % CAN_IDS;
		}
	}

	static uint32_t diag_t;
	if ((uint32_t)(ms - diag_t) >= CAN_DIAG_MS) {
		diag_t = ms;
		can_diag.cnf2 = mcp_leer(CNF2);
		can_diag.rxb0 = mcp_leer(RXB0CTRL);
		can_diag.rxb1 = mcp_leer(RXB1CTRL);
		can_diag.canstat = mcp_leer(CANSTAT);
		can_diag.canintf = mcp_leer(CANINTF);
		can_diag.tec = mcp_leer(TEC);
		can_diag.rec = mcp_leer(REC);
		can_diag.eflg = mcp_leer(EFLG);
		can_diag.int_pin = (GPIOB->IDR & GPIO_IDR_ID12) ? 1 : 0;
		can_diag.vuelta++;
		/* El MCP2515 se puede reiniciar solo (bajon de tension o falso contacto en el SPI): queda
		 * en modo configuracion con CNF2 en 0 y deja de contestar en el bus. Se lo vuelve a iniciar
		 * (29/11/2026: le paso al simulado y el maestro quedo sin enlace). */
		static uint8_t desconfigurado;	/* lecturas seguidas mal: una sola puede ser ruido del SPI */
		desconfigurado = (can_diag.cnf2 != 0x90 || (can_diag.canstat & 0xE0) != 0) ? desconfigurado + 1 : 0;
		if (desconfigurado >= 2) {
			desconfigurado = 0;
			can_ok = 0;
			enviar("\r\ncan: el MCP2515 perdio la configuracion; lo vuelvo a iniciar");
			return 1;
		}
	}

	int e = can_enlace();
	if (e != enlace_antes) {
		enlace_antes = e;
		enviar(e ? "\r\ncan: enlace con el otro robot" : "\r\ncan: se perdio el enlace con el otro robot");
		return 1;
	}
	return 0;
}

/**
 * @brief can [rol solo|maestro|esclavo]: estado del enlace o cambio del rol (se guarda).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_can(int argc, const char *const *argv)
{
	static const char *const rol[3] = {"solo", "maestro", "esclavo"};
	char resp[200];

	if (argc == 3 && strcmp(argv[1], "rol") == 0) {
		int r;
		for (r = 0; r < 3 && strcmp(argv[2], rol[r]) != 0; r++) {
		}
		if (r == 3) {
			enviar("ERROR: uso: can rol solo|maestro|esclavo\r\n");
			return;
		}
		cfg.rol = r;
		can_alguna = 0;
		sin_respuesta = 0;
		esperando = 0;
		hueco_max = 0;
		const char *error = config_guardar();
		if (error != NULL) {
			snprintf(resp, sizeof(resp), "can: rol %s hasta reiniciar (no se grabo: %s)\r\n", rol[r], error);
			enviar(resp);
		}
	} else if (argc != 1) {
		enviar("ERROR: uso: can [rol solo|maestro|esclavo]\r\n");
		return;
	}
	if (!can_ok) {
		can_iniciar();		/* reintenta: puede que el modulo no estuviera conectado al arrancar */
	}
	if (!can_ok) {
		enviar("can: el MCP2515 no responde (SPI2: CS PA8, SCK PB13, MISO PB14, MOSI PB15)\r\n");
		return;
	}
	snprintf(resp, sizeof(resp), "can: rol %s, enlace %s; tx %u rx %u; TEC %u REC %u EFLG 0x%02X; "
			 "otro: estado %u sync %u interlock %u (%d, %d)\r\n",
			 rol[cfg.rol < 3 ? cfg.rol : 0], can_enlace() ? "si" : "no", cuenta_tx, cuenta_rx,
			 mcp_leer(TEC), mcp_leer(REC), mcp_leer(EFLG),
			 can_otro.estado, can_otro.sync, can_otro.interlock, can_otro.x, can_otro.y);
	enviar(resp);
	snprintf(resp, sizeof(resp), "can diag: CNF2 0x%02X (0x90) RXB0CTRL 0x%02X (0x6x) RXB1CTRL 0x%02X (0x6x) "
			 "CANSTAT 0x%02X CANINTF 0x%02X INT %u; leidas %u, ultimo id 0x%03X; hueco max %u ms\r\n",
			 mcp_leer(CNF2), mcp_leer(RXB0CTRL), mcp_leer(RXB1CTRL), mcp_leer(CANSTAT), mcp_leer(CANINTF),
			 (GPIOB->IDR & GPIO_IDR_ID12) ? 1u : 0u, can_diag.leidas, can_diag.ultimo_id, hueco_max);
	enviar(resp);
}

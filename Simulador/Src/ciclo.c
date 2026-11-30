/**
 * @file    ciclo.c
 * @brief   Maquina de estados general y ciclo automatico de toma y dejado de piezas,
 *          coordinado con el otro robot por CAN.
 *
 * Estados generales (EST_*):
 *
 *            inicio_ciclo = 1                 error
 *   MANUAL --------------------> CICLO ------------------> FALLA
 *     ^  <--------------------    |                          |
 *     |     inicio_ciclo = 0      |                          | inicio_ciclo = 0
 *     +---------------------------+--------------------------+
 *     ^
 *     | se libera                      desde cualquier estado: boton o emergencia remota
 *   EMERGENCIA <-------------------------------------------------------------------------
 *
 * Sistema de referencia: todo en los ejes de este robot (origen en el eje del hombro), tambien
 * por Modbus. El punto de intercambio es el B del maestro y el A del esclavo (cfg.punto); la
 * HMI/SCADA es la que sabe donde esta cada base y los ubica en el sistema comun.
 *
 * Ciclo (28/11/2026): cada robot toma en su punto A y deja en su punto B, una y otra vez. El
 * maestro deja en el punto de intercambio (su B) y el esclavo toma ahi (su A).
 * - Maestro (rol 1): toma en A -> (pieza anterior ya retirada) -> deja en el intercambio ->
 *   sync "pieza disponible" (2) -> vuelve a A.
 * - Esclavo (rol 2): espera "pieza disponible" -> toma en el intercambio -> sync "tomada" (3)
 *   -> deja en B.
 * - Solo (rol 0, sin CAN): toma en A y deja en B, sin esperas. Sirve para probar.
 *
 * Interlock radial: la zona es el circulo de radio ciclo_radio_mm() alrededor del punto de
 * intercambio. Antes de un recorrido que entra al circulo (se revisan ZONA_MUESTRAS puntos
 * del camino de "ir libre", que interpola los dos ejes a la vez) se pide el interlock: hay que
 * esperar que el otro no lo tenga, tomarlo y confirmarlo CONFIRMA_MS. Se suelta apenas la
 * punta sale del circulo (con ZONA_HISTERESIS) yendo a un punto de afuera, o al terminar un
 * recorrido que solo lo rozo. Lo tiene uno o el otro: nadie lo cede, el que lo toma lo suelta
 * solo al salir de la zona (30/11/2026, a pedido). Si la zona esta
 * ocupada (el otro tiene el interlock) o la pieza todavia no lo permite, no espera donde
 * esta: va por el mismo camino hasta ZONA_ACERCA_MM afuera del circulo (paso P_ACERCA) y
 * espera ahi, asi entra apenas se libera.
 *
 * Arranque del esclavo sin pieza: despues del homing va primero a B (fuera de la zona y del
 * camino del maestro) y espera ahi (P_ESTACIONADO) hasta "pieza disponible"; recien entonces
 * sale a tomar al intercambio (30/11/2026, a pedido).
 *
 * Toma y dejado: las rutinas de tomar.c (las de "tomar avanzado" y "trasladar"): mot homing,
 * dos barridos con tof1, orienta, baja, cierra y se retira con mot homing; para dejar baja a
 * la misma profundidad, abre, se retira con mot homing y cierra la garra. Toda retirada
 * vertical es con mot homing, y el brazo viaja con la barra a la altura del homing. Si en el
 * punto de toma no hay caja (tof1 ve solo el piso), no es una falla: queda ahi y la vuelve a
 * buscar cada CAJA_REINTENTO_MS (paso P_CAJA).
 *
 * Organizacion: datos, ayudas (garra, falla, zona), maquina de estados (ciclo_actualizar),
 * API para registros y consola.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ciclo.h"
#include "sistema.h"
#include "consola.h"
#include "config.h"
#include "brazo.h"
#include "cinematica.h"
#include "extremo.h"
#include "seguridad.h"
#include "can.h"
#include "tomar.h"
#include "tof.h"

#define GARRA_MS		1500	///< Tiempo con PWM en la garra al abrir o cerrar ("ciclo garra") [ms].
#define PASO_MAX_MS		30000	///< Tiempo maximo de un recorrido del brazo [ms].
#define HOMING_MAX_MS	60000	///< Tiempo maximo del mot homing del arranque [ms].
#define CAJA_REINTENTO_MS	5000	///< Sin caja en el punto de toma: cada cuanto la vuelve a buscar [ms].
#define CONFIRMA_MS		150		///< Espera para confirmar el interlock (mas de dos vueltas de la tabla CAN) [ms].
#define ENLACE_GRACIA_MS	2000	///< Corte del CAN que se aguanta con el ciclo en pausa antes de la falla [ms]
								///< (30/11/2026: el MCP2515 del simulado se reinicia con los N20 del maestro).
#define RADIO_MM		150		///< Radio de la zona de interlock de fabrica [mm] (cfg.libre en cm; 0 = este).
#define ZONA_MUESTRAS	24		///< Puntos del camino que se revisan para saber si entra a la zona.
#define ZONA_HISTERESIS	10		///< Para soltar el interlock la punta tiene que estar este tanto afuera [mm].
#define ZONA_LECTURA_MS	50		///< Cada cuanto se mide la punta mientras se tiene el interlock [ms].
#define ZONA_ACERCA_MM	20		///< Con la zona ocupada espera esto afuera del circulo [mm].
#define ACERCA_MIN_MM	5		///< Si el punto de espera esta mas cerca que esto, espera donde esta [mm].

enum { TOMAR = 0, DEJAR = 1 };	///< Tarea en curso (indice del punto: A toma, B deja).

/* ============================================================================ DATOS */

static uint8_t estado = EST_MANUAL;	///< Estado general (EST_*).
static uint8_t paso;				///< Paso del ciclo (P_*).
static uint32_t paso_ms;			///< Cuando empezo el paso [ms].
static uint8_t tarea;				///< TOMAR o DEJAR.
static uint8_t prueba;				///< 1 = solo una toma o un dejado ("ciclo toma|deja"), despues MANUAL.
static uint8_t brazo_usado;			///< 1 cuando el ciclo ya prendio los lazos (desde ahi tienen que seguir activos).
static uint32_t sin_enlace_ms;	///< Desde cuando no hay enlace CAN (0 = hay enlace).
static int8_t enlace = 1;		///< Enlace de esta vuelta: 1 hay, 0 cortado hace poco (pausa), -1 caido.
static uint8_t estacionar;			///< Esclavo sin pieza al arrancar: va primero a B y espera ahi la pieza.
static uint8_t zona_pide;			///< 1 si el recorrido que sigue entra a la zona (necesita el interlock).
static uint8_t zona_destino;		///< 1 si el punto de destino del recorrido esta dentro de la zona.
static uint8_t zona_estuvo;			///< 1 si en este recorrido la punta ya estuvo dentro de la zona.
static uint32_t zona_leida_ms;		///< Ultima medida de la punta para el interlock [ms].
static uint8_t acerca_ok;			///< 1 si hay un punto de espera en el borde de la zona (zona_planear).
static float acerca_x, acerca_y;	///< Punto de espera: el ultimo del camino antes de la zona [mm].
static int32_t z_toma;				///< Profundidad a la que se tomo la ultima pieza [decimas de mm] (0 = ninguna).
static int32_t orientacion;			///< Giro con que se tomo la ultima pieza [grados].
static uint8_t garra_on;			///< 1 mientras la garra tiene PWM ("ciclo garra").
static uint32_t garra_ms;			///< Cuando se movio la garra [ms].
static const char *motivo;			///< Por que fallo el ultimo ciclo.
uint8_t ciclo_pieza;				///< 1 con una pieza en la garra (registro 40003).
uint16_t ciclo_piezas;				///< Piezas dejadas desde el arranque (registro 40006).
uint16_t ciclo_vuelta_ds;			///< Tiempo entre las dos ultimas piezas dejadas [decimas de s] (40017).
static uint32_t dejada_ms;			///< Cuando se dejo la ultima pieza [ms] (0 = ninguna).
static uint8_t mover_prep;			///< "Mover" de Modbus: 0 nada, 1 esperando el homing del brazo, 2 el mot homing.
static int16_t mover_x, mover_y;	///< Destino del "mover" pendiente [mm x10, ejes del robot].

/* =========================================================================== AYUDAS */

/**
 * @brief Abre o cierra la garra con el pulso del extremo del servo ("ciclo garra");
 *        ciclo_actualizar() le apaga el PWM despues de GARRA_MS. Las rutinas del ciclo usan el
 *        comando "servo gripper", como "tomar".
 * @param abrir 1 abre, 0 cierra.
 */
static void garra(int abrir)
{
	servos[SERVO_GRIPPER].decimas = (abrir ? cfg.garra_abre : 180 - cfg.garra_abre) * 10;
	servo_aplicar(&servos[SERVO_GRIPPER]);
	garra_on = 1;
	garra_ms = ms;
}

/**
 * @brief Dice si el brazo ya hizo el homing en este arranque (los dos ejes con su cero nuevo).
 * @return 1 si lo hizo y no hay uno en curso.
 */
static int brazo_con_homing(void)
{
	return homing_cero[0] && homing_cero[1] && !homing_en_curso();
}

/**
 * @brief Lanza el homing del brazo (los dos ejes) como el comando de consola.
 */
static void lanzar_homing_brazo(void)
{
	static const char *const linea[] = {"homing"};
	consola_interno(1, linea);
}

/**
 * @brief Lanza el mot homing del extremo como el comando de consola.
 * @return 1 si arranco.
 */
static int lanzar_mot_homing(void)
{
	static const char *const linea[] = {"mot", "homing"};
	consola_interno(2, linea);
	return mot_homing != 0;
}

/**
 * @brief "Mover" pedido por Modbus (accion 1), fuera del ciclo: primero el homing del brazo si
 *        falta y el mot homing (retirada vertical), despues el recorrido.
 * @return 1 si escribio un aviso en la consola.
 */
static int mover_actualizar(void)
{
	if (mover_prep == 1 && !homing_en_curso()) {
		if (!brazo_con_homing()) {
			mover_prep = 0;
			enviar("\r\nmover: fallo el homing del brazo");
			return 1;
		}
		mover_prep = lanzar_mot_homing() ? 2 : 0;
	} else if (mover_prep == 2 && !mot_homing) {
		mover_prep = 0;
		if (!mot_homing_ok) {
			enviar("\r\nmover: fallo el mot homing");
			return 1;
		}
		const char *error = brazo_ir_libre(mover_x / 10.0f, mover_y / 10.0f);
		if (error != NULL) {
			enviar("\r\nmover: ");
			enviar(error);
			return 1;
		}
	}
	return 0;
}

/**
 * @brief Pasa a otro paso del ciclo y anota cuando.
 * @param p paso (P_*).
 */
static void ir_paso(uint8_t p)
{
	paso = p;
	paso_ms = ms;
}

/**
 * @brief Corta todo movimiento: brazo quieto donde esta (lazos activos), motores del extremo
 *        frenados y la rutina de toma o dejado cortada. La garra queda como esta (puede tener
 *        una caja).
 */
static void parar(void)
{
	mover_prep = 0;
	if (homing_en_curso()) {
		homing_cortar();	/* el homing del arranque tambien se corta */
	}
	rutina_cortar();
	brazo_detener();
	__disable_irq();
	mot_cortar(1);
	__enable_irq();
	/* El mot homing tambien: mot_cortar no lo avisa, y sin esto quedaba "en curso" para
	 * siempre y el ciclo no volvia a arrancar ("hay un homing en curso", 29/11/2026). */
	mot_homing = 0;
}

/**
 * @brief Corta el ciclo por un error: para todo, pasa a FALLA y avisa. El interlock queda como
 *        esta: si el brazo quedo en la zona, el otro robot no entra.
 * @param por motivo, para la consola y "ciclo".
 * @return 1 (escribio un aviso).
 */
static int falla(const char *por)
{
	parar();
	estado = EST_FALLA;
	ir_paso(P_NADA);
	motivo = por;
	enviar("\r\nciclo: FALLA: ");
	enviar(por);
	enviar(" (inicio_ciclo = 0 o \"ciclo off\" para rearmar)");
	return 1;
}

/**
 * @brief Esclavo: el ciclo lo manda el maestro por el id 0x010 del CAN (acuerdo: el maestro
 *        manda "inicio de ciclo", "espera" o "error"). Cuando el maestro pasa a ciclo, el
 *        esclavo arranca; cuando vuelve a espera, el esclavo se detiene (y se rearma si estaba
 *        en falla). Si el maestro esta en error, la falla la toma ciclo_actualizar().
 * @return 1 si escribio un aviso en la consola.
 */
static int seguir_maestro(void)
{
	static uint8_t antes;			/* estado del maestro en la vuelta anterior */
	if (enlace == 0) {
		return 0;					/* corte corto: sigue como estaba hasta que vuelva */
	}
	uint8_t m = (enlace > 0) ? can_otro.estado : EST_MANUAL;
	uint8_t cambio = (m != antes);
	antes = m;

	if (cfg.rol != 2 || !cambio) {
		return 0;
	}
	if (m == EST_CICLO && estado == EST_MANUAL) {
		const char *error = ciclo_arrancar();
		if (error != NULL) {
			return falla(error);	/* el maestro la ve como error en 0x010 y frena */
		}
		enviar("\r\nciclo: arranca (lo mando el maestro)");
		return 1;
	}
	if (m == EST_MANUAL && (estado == EST_CICLO || estado == EST_FALLA)) {
		ciclo_detener();
		enviar("\r\nciclo: detenido (lo mando el maestro)");
		return 1;
	}
	return 0;
}

/**
 * @brief Dice si la tarea en curso lleva al punto de intercambio: el maestro deja ahi y el
 *        esclavo toma ahi. Solo no lo usa. Define las esperas de la pieza (sync).
 * @return 1 si el punto de la tarea es el de intercambio.
 */
static int tarea_en_zona(void)
{
	return (cfg.rol == 1 && tarea == DEJAR) || (cfg.rol == 2 && tarea == TOMAR);
}

/**
 * @brief Distancia de un punto al punto de intercambio: el B del maestro o el A del esclavo
 *        (centro del interlock).
 * @param x punto [mm, ejes del robot].
 * @param y punto [mm, ejes del robot].
 * @return distancia [mm].
 */
static float dist_intercambio(float x, float y)
{
	const int16_t *i = cfg.punto[(cfg.rol == 1) ? DEJAR : TOMAR];
	float dx = x - i[0] / 10.0f, dy = y - i[1] / 10.0f;
	return raiz(dx * dx + dy * dy);
}

/**
 * @brief Revisa el enlace CAN con un margen: un corte de menos de ENLACE_GRACIA_MS (un reinicio
 *        del MCP2515, un ruido) no corta el ciclo; mientras dura, el ciclo no avanza ni decide
 *        nada con los datos viejos del otro robot. Deja el resultado en enlace.
 */
static void enlace_revisar(void)
{
	if (cfg.rol == 0 || can_enlace()) {
		sin_enlace_ms = 0;
		enlace = 1;
		return;
	}
	if (sin_enlace_ms == 0) {
		sin_enlace_ms = ms ? ms : 1;
	}
	enlace = ((uint32_t)(ms - sin_enlace_ms) < ENLACE_GRACIA_MS) ? 0 : -1;
}

/**
 * @brief Arranca la rutina de toma en el punto A: busca el centro de la caja alrededor de A
 *        (buscar.c, radio de 40014) sin entrar a la zona de interlock si no se la tiene
 *        tomada (la del destino del recorrido; el esclavo toma adentro y la tiene).
 * @return 1 si arranco; 0 si no (rutina_motivo()).
 */
static int tomar_aca(void)
{
	const int16_t *a = cfg.punto[TOMAR];
	const int16_t *z = cfg.punto[(cfg.rol == 1) ? DEJAR : TOMAR];
	buscar_zona_t evitar = {z[0] / 10.0f, z[1] / 10.0f, 0};
	if (cfg.rol != 0 && !prueba && !zona_destino) {
		evitar.r = (float)(ciclo_radio_mm() + ZONA_HISTERESIS);
	}
	return rutina_tomar(1, a[0] / 10.0f, a[1] / 10.0f, &evitar);
}

/**
 * @brief Angulos actuales de los ejes: la referencia del lazo, o el encoder si esta apagado.
 * @param q donde se dejan [centesimas de grado del lazo].
 * @return 1 si los tiene.
 */
static int ejes_actuales(int32_t q[2])
{
	if (lazos[0].activo && lazos[1].activo) {
		q[0] = lazos[0].ref;
		q[1] = lazos[1].ref;
		return 1;
	}
	return brazo_medir(q);
}

/**
 * @brief Revisa el recorrido de "ir libre" al punto de la tarea: si entra a la zona y si el
 *        destino esta adentro. Deja zona_pide y zona_destino, y el punto de espera en el
 *        borde (acerca_ok, acerca_x, acerca_y): el ultimo punto revisado antes de entrar que
 *        queda al menos ZONA_ACERCA_MM afuera del circulo. Como "ir libre" interpola los dos
 *        ejes, ir ahi es recorrer el principio del mismo camino, sin entrar a la zona.
 * @return NULL si el punto se alcanza; si no, el motivo.
 */
static const char *zona_planear(void)
{
	float xd = cfg.punto[tarea][0] / 10.0f, yd = cfg.punto[tarea][1] / 10.0f;
	int32_t q0[2], q1[2];
	float r = (float)ciclo_radio_mm();

	if (!ejes_actuales(q0)) {
		return "los encoders no responden";
	}
	/* El mismo lado del codo que elige brazo_ir_libre (el actual, si no el otro). */
	int lado = (cin_angulo(1, q0[1]) >= 0) ? 1 : -1;
	if (!cin_inversa(xd, yd, lado, &q1[0], &q1[1]) && !cin_inversa(xd, yd, -lado, &q1[0], &q1[1])) {
		return "el punto esta fuera de alcance o de los limites de los ejes";
	}
	zona_destino = (dist_intercambio(xd, yd) < r);
	int adentro = 0, hay_borde = 0;
	float x0 = 0.0f, y0 = 0.0f;
	for (int k = 0; k <= ZONA_MUESTRAS && !adentro; k++) {
		float x, y;
		cin_directa(q0[0] + (q1[0] - q0[0]) * k / ZONA_MUESTRAS, q0[1] + (q1[1] - q0[1]) * k / ZONA_MUESTRAS, &x, &y);
		if (k == 0) {
			x0 = x;
			y0 = y;
		}
		float d = dist_intercambio(x, y);
		if (d < r) {
			adentro = 1;
		} else if (d >= r + ZONA_ACERCA_MM) {
			acerca_x = x;			/* el ultimo de afuera, con margen, antes de entrar */
			acerca_y = y;
			hay_borde = 1;
		}
	}
	zona_pide = zona_destino || adentro;
	float dx = acerca_x - x0, dy = acerca_y - y0;
	acerca_ok = zona_pide && hay_borde && (dx * dx + dy * dy > (float)(ACERCA_MIN_MM * ACERCA_MIN_MM));
	zona_estuvo = 0;
	return NULL;
}

/**
 * @brief Mientras se tiene el interlock en un recorrido: lo suelta cuando la punta salio de la
 *        zona yendo a un punto de afuera.
 */
static void zona_vigilar(void)
{
	int32_t q[2];
	float x, y;

	if (!can_yo.interlock || zona_destino || (uint32_t)(ms - zona_leida_ms) < ZONA_LECTURA_MS) {
		return;
	}
	zona_leida_ms = ms;
	if (!brazo_medir(q)) {
		return;
	}
	cin_directa(q[0], q[1], &x, &y);
	float d = dist_intercambio(x, y);
	if (d < (float)ciclo_radio_mm()) {
		zona_estuvo = 1;
	} else if (zona_estuvo && d > (float)(ciclo_radio_mm() + ZONA_HISTERESIS)) {
		can_yo.interlock = 0;			/* ya salio de la zona */
		enviar("\r\nciclo: fuera de la zona; suelto el interlock");
	}
}

/**
 * @brief Dice si la pieza permite ir ahora al punto de la tarea: el maestro deja en el
 *        intercambio cuando el esclavo ya retiro la anterior; el esclavo toma cuando el
 *        maestro la dejo.
 * @return 1 si se puede.
 */
static int pieza_permite(void)
{
	if (!tarea_en_zona() || prueba) {
		return 1;
	}
	return (cfg.rol == 1) ? (can_yo.sync == 0) : (can_otro.sync == 2);
}

/**
 * @brief Arranca el recorrido del brazo al punto de la tarea.
 * @return NULL si arranco; si no, el motivo.
 */
static const char *arrancar_recorrido(void)
{
	const char *error = brazo_ir_libre(cfg.punto[tarea][0] / 10.0f, cfg.punto[tarea][1] / 10.0f);
	if (error != NULL) {
		return error;
	}
	brazo_usado = 1;
	zona_leida_ms = ms;
	ir_paso(P_IR);
	return NULL;
}

/**
 * @brief Prepara el recorrido al punto de la tarea: si entra a la zona y no se tiene el
 *        interlock, o si la pieza todavia no lo permite, espera; si no, arranca. Si la espera
 *        es porque la zona esta ocupada o por la pieza, primero se acerca al borde de la zona
 *        (P_ACERCA). Con la zona libre no frena en el borde: pide el interlock y entra.
 * @return 1 si escribio un aviso en la consola.
 */
static int siguiente_recorrido(void)
{
	const char *error = zona_planear();
	if (error != NULL) {
		return falla(error);
	}
	if ((zona_pide && !can_yo.interlock && cfg.rol != 0 && !prueba) || !pieza_permite()) {
		if (acerca_ok && cfg.rol != 0 && !prueba && (can_otro.interlock || !pieza_permite())) {
			if ((error = brazo_ir_libre(acerca_x, acerca_y)) != NULL) {
				return falla(error);
			}
			brazo_usado = 1;
			ir_paso(P_ACERCA);
			enviar("\r\nciclo: la zona esta ocupada; me acerco al borde y espero ahi");
			return 1;
		}
		ir_paso(P_ESPERA);
		return 0;
	}
	if ((error = arrancar_recorrido()) != NULL) {
		return falla(error);
	}
	return 0;
}

/**
 * @brief Tiempo minimo que el robot se queda en un punto dentro de la zona antes de tomar o
 *        dejar, con el interlock tomado. Solo para probar la espera del otro robot con la zona
 *        ocupada: en el robot es 0; el simulador la redefine en sim.c (esta es weak).
 * @return tiempo [ms].
 */
__attribute__((weak)) uint32_t ciclo_demora_zona_ms(void)
{
	return 0;
}

/* ================================================================ MAQUINA DE ESTADOS */

/**
 * @brief Un paso de la maquina: emergencia, enlace CAN, sync de pieza, interlock y el paso del
 *        ciclo. La llama tareas_fondo() en cada pasada.
 * @return 1 si escribio un aviso en la consola.
 */
int ciclo_actualizar(void)
{
	char resp[120];
	int r;

	enlace_revisar();

	/* Garra de "ciclo garra": el PWM se apaga solo despues de GARRA_MS. */
	if (garra_on && (uint32_t)(ms - garra_ms) >= GARRA_MS) {
		servo_apagar(SERVO_GRIPPER);
		garra_on = 0;
	}

	/* Emergencia: tiene prioridad sobre todo. */
	if (seguridad_en_emergencia()) {
		if (estado != EST_EMERGENCIA) {
			parar();
			estado = EST_EMERGENCIA;
			ir_paso(P_NADA);
		}
		mover_prep = 0;
		return 0;
	}
	if (estado == EST_EMERGENCIA) {
		estado = EST_MANUAL;
		enviar("\r\nciclo: emergencia liberada, en manual");
		return 1;
	}

	/* Esclavo: arranca y para con el maestro. */
	if (seguir_maestro()) {
		return 1;
	}

	/* Sync de pieza: cada uno baja su aviso cuando ve que el otro ya respondio. */
	if (can_enlace()) {
		if (cfg.rol == 1 && can_yo.sync == 2 && can_otro.sync == 3) {
			can_yo.sync = 0;
		} else if (cfg.rol == 2 && can_yo.sync == 3 && can_otro.sync != 2) {
			can_yo.sync = 0;
		}
	}

	if (estado != EST_CICLO) {
		return (estado == EST_MANUAL) ? mover_actualizar() : 0;
	}

	/* Fallas que valen en cualquier paso. */
	if (cfg.rol != 0 && !prueba) {
		if (enlace < 0) {
			return falla("se perdio el enlace CAN con el otro robot");
		}
		if (enlace == 0) {
			return 0;			/* corte corto: en pausa (lo que ya se mueve sigue) */
		}
		if (can_otro.estado == EST_FALLA || can_otro.estado == EST_EMERGENCIA) {
			return falla("el otro robot esta en falla o emergencia");
		}
	}
	if (brazo_usado && (!lazos[0].activo || !lazos[1].activo)) {
		return falla("se apagaron los lazos del brazo (parada de emergencia o final de carrera)");
	}
	if ((paso == P_IR || paso == P_ACERCA) && (uint32_t)(ms - paso_ms) > PASO_MAX_MS + ciclo_demora_zona_ms()) {
		return falla("un recorrido del brazo tardo demasiado");
	}
	if ((paso == P_SUBIR || paso == P_HOMING) && (uint32_t)(ms - paso_ms) > HOMING_MAX_MS) {
		return falla("el mot homing del arranque tardo demasiado");
	}

	switch (paso) {
	case P_HOMING:				/* homing del brazo del arranque */
		if (homing_en_curso()) {
			break;
		}
		if (!brazo_con_homing()) {
			return falla("fallo el homing del brazo del arranque");
		}
		if (!lanzar_mot_homing()) {
			return falla("no arranco el mot homing");
		}
		ir_paso(P_SUBIR);
		break;

	case P_SUBIR:				/* mot homing del arranque: retirada vertical y referencia */
		if (mot_homing) {
			break;
		}
		if (!mot_homing_ok) {
			return falla("fallo el mot homing del arranque");
		}
		return siguiente_recorrido();

	case P_ESPERA:
		if (!pieza_permite()) {
			break;
		}
		if (zona_pide && !can_yo.interlock && cfg.rol != 0) {
			if (can_otro.interlock) {
				break;					/* el otro esta en la zona */
			}
			can_yo.interlock = 1;
			ir_paso(P_CONFIRMA);
			break;
		}
		{
			const char *error = arrancar_recorrido();
			if (error != NULL) {
				return falla(error);
			}
		}
		break;

	case P_CONFIRMA:
		/* Lo tiene este robot: nadie lo cede; solo espera que el otro vea el flag por CAN. */
		if ((uint32_t)(ms - paso_ms) >= CONFIRMA_MS) {
			const char *error = arrancar_recorrido();
			if (error != NULL) {
				return falla(error);
			}
			enviar("\r\nciclo: interlock tomado; entro a la zona");
			return 1;
		}
		break;

	case P_IR:
		zona_vigilar();
		if (!brazo_quieto()) {
			break;
		}
		if (zona_destino && (uint32_t)(ms - paso_ms) < ciclo_demora_zona_ms()) {
			break;						/* prueba del interlock: se queda en la zona (0 en el robot) */
		}
		if (!zona_destino && can_yo.interlock) {
			can_yo.interlock = 0;		/* termino afuera (el camino solo rozo la zona) */
		}
		if (estacionar) {
			estacionar = 0;				/* en B sin pieza: espera ahi "pieza disponible" */
			tarea = TOMAR;
			ir_paso(P_ESTACIONADO);
			enviar("\r\nciclo: esclavo en B; espero que el maestro deje la pieza");
			return 1;
		}
		if (tarea == TOMAR) {
			if (!tomar_aca()) {
				return falla(rutina_motivo());
			}
			ir_paso(P_T_RUTINA);
		} else {
			if (!rutina_dejar()) {
				return falla(rutina_motivo());
			}
			ir_paso(P_D_RUTINA);
		}
		break;

	case P_T_RUTINA:
		if ((r = rutina_resultado()) < 0) {
			if (rutina_sin_caja() && !prueba) {
				/* Sin caja no es una falla: queda en el punto y vuelve a buscar cada tanto. */
				snprintf(resp, sizeof(resp), "\r\nciclo: no hay caja; vuelvo a buscar en %u s",
						 (unsigned)(CAJA_REINTENTO_MS / 1000));
				enviar(resp);
				ir_paso(P_CAJA);
				return 1;
			}
			return falla(rutina_motivo());
		}
		if (r == 0) {
			break;
		}
		ciclo_pieza = 1;
		z_toma = tomar_bajada_mm() * 10;
		orientacion = tomar_orientacion();
		if (cfg.rol == 2 && !prueba) {
			can_yo.sync = 3;			/* avisa al maestro que ya la tomo */
		}
		tarea = DEJAR;
		goto terminada;

	case P_ACERCA:				/* yendo al borde de la zona ocupada; ahi espera como en P_ESPERA */
		if (!brazo_quieto()) {
			break;
		}
		{
			const char *error = zona_planear();	/* el resto del camino, desde el borde */
			if (error != NULL) {
				return falla(error);
			}
		}
		ir_paso(P_ESPERA);
		break;

	case P_ESTACIONADO:			/* esclavo en B: sale al intercambio recien con la pieza disponible */
		if (!pieza_permite()) {
			break;
		}
		return siguiente_recorrido();

	case P_CAJA:				/* sin caja en el punto: la vuelve a buscar (desde el mot homing) */
		if ((uint32_t)(ms - paso_ms) < CAJA_REINTENTO_MS) {
			break;
		}
		if (!tomar_aca()) {
			return falla(rutina_motivo());
		}
		ir_paso(P_T_RUTINA);
		break;

	case P_D_RUTINA:
		if ((r = rutina_resultado()) < 0) {
			return falla(rutina_motivo());
		}
		if (r == 0) {
			break;
		}
		ciclo_pieza = 0;
		ciclo_piezas++;
		if (dejada_ms != 0) {
			uint32_t t = (ms - dejada_ms) / 100;
			ciclo_vuelta_ds = (t > 65535) ? 65535 : t;
		}
		dejada_ms = ms ? ms : 1;
		if (cfg.rol == 1 && !prueba) {
			can_yo.sync = 2;			/* pieza disponible en el intercambio */
		}
		tarea = TOMAR;
		goto terminada;

	default:
		break;
	}
	return 0;

terminada:
	if (prueba) {
		estado = EST_MANUAL;
		ir_paso(P_NADA);
		snprintf(resp, sizeof(resp), "\r\nciclo: prueba de %s terminada", (tarea == DEJAR) ? "toma" : "dejado");
		enviar(resp);
		return 1;
	}
	return siguiente_recorrido();
}

/* ============================================================================== API */

/**
 * @brief Estado general.
 * @return EST_*.
 */
uint8_t ciclo_estado(void)
{
	return estado;
}

/**
 * @brief Paso del ciclo.
 * @return P_*.
 */
uint8_t ciclo_paso(void)
{
	return paso;
}

/**
 * @brief Radio de la zona de interlock alrededor del punto de intercambio.
 * @return radio [mm] (cfg.radio_cm; 0 = RADIO_MM).
 */
uint16_t ciclo_radio_mm(void)
{
	return cfg.radio_cm ? cfg.radio_cm * 10 : RADIO_MM;
}

/**
 * @brief Cambia el radio de la zona de interlock (se graba con config_guardar_luego()).
 * @param mm radio [mm], de 50 a 2550, en centimetros enteros (se redondea).
 * @return 1 si se acepto.
 */
int ciclo_poner_radio(uint16_t mm)
{
	if (mm < 50 || mm > 2550) {
		return 0;
	}
	cfg.radio_cm = (uint8_t)((mm + 5) / 10);
	return 1;
}

/**
 * @brief Revisa lo comun a arrancar el ciclo o una prueba: sin emergencia, sin otro ciclo ni
 *        homing andando, con tof1 y sin "tomar" o "trasladar" en curso.
 * @return NULL si se puede; si no, el motivo.
 */
static const char *se_puede_arrancar(void)
{
	if (estado == EST_EMERGENCIA) {
		return "hay una emergencia";
	}
	if (estado == EST_CICLO) {
		return "el ciclo ya esta en marcha";
	}
	if (homing_en_curso() || mot_homing) {
		return "hay un homing en curso";
	}
	if (tomar_activo()) {
		return "hay un tomar o trasladar en curso";
	}
	if (!tof_ok[0]) {
		return "tof1 no esta andando";
	}
	return NULL;
}

/**
 * @brief Dice si el robot esta listo para arrancar el ciclo (para el estado "listo" del CAN).
 * @return 1 si se puede arrancar.
 */
uint8_t ciclo_listo(void)
{
	return se_puede_arrancar() == NULL;
}

/**
 * @brief Pone el ciclo en marcha con un mot homing (retirada vertical y referencia de altura);
 *        el paso P_SUBIR sigue cuando termina.
 * @return NULL si arranco; si no, el motivo.
 */
static const char *empezar(void)
{
	brazo_usado = 0;
	mover_prep = 0;
	if (!brazo_con_homing()) {
		lanzar_homing_brazo();
		if (!homing_en_curso()) {
			return "no arranco el homing del brazo";
		}
		estado = EST_CICLO;
		motivo = NULL;
		ir_paso(P_HOMING);
		return NULL;
	}
	if (!lanzar_mot_homing()) {
		return "no arranco el mot homing";
	}
	estado = EST_CICLO;
	motivo = NULL;
	ir_paso(P_SUBIR);
	return NULL;
}

/**
 * @brief Arranca el ciclo automatico (desde MANUAL o FALLA): mot homing y empieza por la tarea
 *        que corresponde (dejar si ya tiene una pieza, tomar si no).
 * @return NULL si arranco; si no, el motivo.
 */
const char *ciclo_arrancar(void)
{
	/* La emergencia del pulsador se levanta solo con iniciar ciclo. */
	if (estado == EST_EMERGENCIA && seguridad_liberar() && !seguridad_en_emergencia()) {
		estado = EST_MANUAL;
		enviar("\r\nciclo: emergencia levantada con iniciar ciclo");
	}
	const char *error = se_puede_arrancar();
	if (error != NULL) {
		return error;
	}
	if (cfg.rol != 0 && !can_enlace()) {
		return "no hay enlace CAN con el otro robot (o can rol solo)";
	}
	if (ciclo_pieza && tomar_bajada_mm() <= 0) {
		return "tiene una pieza pero no se sabe a que profundidad se tomo";
	}
	prueba = 0;
	tarea = ciclo_pieza ? DEJAR : TOMAR;
	/* Esclavo sin pieza: despues del homing va a B a esperar, fuera del camino del maestro. */
	estacionar = (cfg.rol == 2 && !ciclo_pieza);
	if (estacionar) {
		tarea = DEJAR;					/* el recorrido a B se planea como el de dejar */
	}
	can_yo.interlock = 0;
	can_yo.sync = 0;
	return empezar();
}

/**
 * @brief Detiene el ciclo (o lo rearma despues de una falla): para todo y pasa a MANUAL.
 *        Suelta el interlock: desde aca el robot lo maneja el operador.
 */
void ciclo_detener(void)
{
	if (estado == EST_CICLO) {
		parar();
	}
	if (estado == EST_CICLO || estado == EST_FALLA) {
		estado = EST_MANUAL;
	}
	ir_paso(P_NADA);
	can_yo.interlock = 0;
}

/**
 * @brief CMD_ACCION del acuerdo (registro 40009), solo en MANUAL.
 *
 * 1 mover a (x, y): antes hace el homing del brazo si falta y el mot homing (retirada
 * vertical), ver mover_actualizar(); 2 grabar (x, y) como punto A (donde toma); 3 como punto B
 * (donde deja). Los puntos se graban en flash.
 * @param accion codigo.
 * @param x coordenada [mm x10, ejes del robot].
 * @param y coordenada [mm x10, ejes del robot].
 * @return 0 si se aplico; 0x03 si la accion no existe o el punto no se alcanza; 0x04 si ahora
 *         no se puede.
 */
uint8_t ciclo_accion(uint16_t accion, int16_t x, int16_t y)
{
	int32_t q1, q2;

	if (accion < 1 || accion > 3) {
		return 0x03;
	}
	if (estado != EST_MANUAL || mover_prep || homing_en_curso() || mot_homing) {
		return 0x04;
	}
	if (!cin_inversa(x / 10.0f, y / 10.0f, 1, &q1, &q2) && !cin_inversa(x / 10.0f, y / 10.0f, -1, &q1, &q2)) {
		return 0x03;
	}
	if (accion == 1) {
		mover_x = x;
		mover_y = y;
		if (!brazo_con_homing()) {
			lanzar_homing_brazo();
			mover_prep = 1;
		} else {
			mover_prep = lanzar_mot_homing() ? 2 : 0;
		}
		return mover_prep ? 0 : 0x04;
	}
	cfg.punto[accion - 2][0] = x;
	cfg.punto[accion - 2][1] = y;
	config_guardar_luego();	/* graba despues de contestar (borrar la flash tarda ~2 s) */
	return 0;
}

/**
 * @brief ciclo: estado general y del ciclo, y pruebas de la garra y de las rutinas.
 *
 * - ciclo                      -> estado, paso, pieza, zona, interlock y la ultima toma.
 * - ciclo on | off             -> arranca o detiene el ciclo automatico.
 * - ciclo punto a|b [<x> <y>]  -> graba el punto (mm, ejes del robot); sin x y, la punta.
 * - ciclo garra abre|cierra    -> mueve la garra (PWM GARRA_MS y lo apaga).
 * - ciclo toma | deja          -> una sola vuelta: va al punto A (o B) y hace la rutina, sin
 *                                 esperar al otro robot ni pedir el interlock.
 * - ciclo radio [<mm>]         -> radio de la zona de interlock (50 a 2550 mm, en cm enteros).
 * - ciclo busqueda [<mm>|puntual|rastreo] -> busqueda de la caja alrededor de A: radio (20 a 150;
 *                                0 pasa a puntual) o modo (puntual toma en A, rastreo recorre el radio).
 * - ciclo ajuste garra <0|180> -> angulo del servo que abre la garra.
 * - ciclo ajuste offset <-90..90> -> se suma a la orientacion medida.
 * Los ajustes y puntos se graban con "config guardar" (puntos y radio se graban solos si se puede).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_ciclo(int argc, const char *const *argv)
{
	static const char *const nombre_est[] = {"?", "manual", "ciclo", "FALLA", "EMERGENCIA"};
	char resp[240];
	const char *error = NULL;
	int v, x, y;

	if (argc == 2 && strcmp(argv[1], "on") == 0) {
		error = ciclo_arrancar();
	} else if (argc == 2 && strcmp(argv[1], "off") == 0) {
		ciclo_detener();
	} else if ((argc == 3 || argc == 5) && strcmp(argv[1], "punto") == 0
			   && (strcmp(argv[2], "a") == 0 || strcmp(argv[2], "b") == 0)) {
		int k = (argv[2][0] == 'b');
		if (argc == 5) {
			if (!leer_entero(argv[3], -450, 450, &x) || !leer_entero(argv[4], -450, 450, &y)) {
				enviar("ERROR: uso: ciclo punto a|b [<x> <y>] (mm)\r\n");
				return;
			}
			cfg.punto[k][0] = x * 10;
			cfg.punto[k][1] = y * 10;
		} else {
			int32_t q[2];
			float fx, fy;
			if (!brazo_medir(q)) {
				enviar("ERROR: los encoders no responden\r\n");
				return;
			}
			cin_directa(q[0], q[1], &fx, &fy);
			cfg.punto[k][0] = (int16_t)(fx * 10.0f);
			cfg.punto[k][1] = (int16_t)(fy * 10.0f);
		}
		error = config_guardar();
		if (error != NULL) {
			enviar("ciclo: punto cambiado, sin grabar (config guardar con el robot quieto)\r\n");
			error = NULL;
		}
	} else if ((argc == 2 || argc == 3) && strcmp(argv[1], "busqueda") == 0) {
		if (argc == 3) {
			int ok;
			if (strcmp(argv[2], "puntual") == 0 || strcmp(argv[2], "rastreo") == 0) {
				ok = buscar_poner_modo(argv[2][0] == 'r');
			} else {
				ok = leer_entero(argv[2], 0, 150, &v) && buscar_poner_radio((uint16_t)v);
			}
			if (!ok) {
				error = "uso: ciclo busqueda puntual|rastreo|<radio: 20 a 150 mm>";
			} else {
				config_guardar_luego();
			}
		}
		if (error == NULL) {
			snprintf(resp, sizeof(resp), "ciclo: busqueda %s, radio %u mm alrededor de A%s\r\n",
					 buscar_radio_mm() ? "rastreo" : "puntual", buscar_radio_cfg(),
					 buscar_radio_mm() ? "" : " (toma en el punto)");
			enviar(resp);
			return;
		}
	} else if ((argc == 2 || argc == 3) && strcmp(argv[1], "radio") == 0) {
		if (argc == 3) {
			if (!leer_entero(argv[2], 50, 2550, &v) || !ciclo_poner_radio((uint16_t)v)) {
				error = "el radio va de 50 a 2550 mm";
			} else {
				config_guardar_luego();
			}
		}
		if (error == NULL) {
			snprintf(resp, sizeof(resp), "ciclo: radio de la zona de interlock %u mm alrededor del punto de intercambio\r\n", ciclo_radio_mm());
			enviar(resp);
			return;
		}
	} else if (argc == 3 && strcmp(argv[1], "garra") == 0
			   && (strcmp(argv[2], "abre") == 0 || strcmp(argv[2], "cierra") == 0)) {
		if (estado != EST_MANUAL) {
			error = "solo en manual";
		} else {
			garra(argv[2][0] == 'a');
		}
	} else if (argc == 2 && (strcmp(argv[1], "toma") == 0 || strcmp(argv[1], "deja") == 0)) {
		error = se_puede_arrancar();
		if (error == NULL && argv[1][0] == 'd' && tomar_bajada_mm() <= 0) {
			error = "primero una toma (no se sabe a que profundidad dejar)";
		}
		if (error == NULL) {
			prueba = 1;
			estacionar = 0;
			tarea = (argv[1][0] == 't') ? TOMAR : DEJAR;
			error = empezar();
		}
	} else if (argc == 4 && strcmp(argv[1], "ajuste") == 0 && strcmp(argv[2], "garra") == 0) {
		if (!leer_entero(argv[3], 0, 180, &v) || (v != 0 && v != 180)) {
			error = "la garra abre en 0 o en 180";
		} else {
			cfg.garra_abre = v;
		}
	} else if (argc == 4 && strcmp(argv[1], "ajuste") == 0 && strcmp(argv[2], "offset") == 0) {
		if (!leer_entero(argv[3], -90, 90, &v)) {
			error = "el offset va de -90 a 90 grados";
		} else {
			cfg.giro_offset = v;
		}
	} else if (argc != 1) {
		enviar("ERROR: uso: ciclo [on|off | punto a|b [x y] | radio [mm] | busqueda [mm] | garra abre|cierra | toma | deja | ajuste garra|offset <v>]\r\n");
		return;
	}
	if (error != NULL) {
		snprintf(resp, sizeof(resp), "ERROR: ciclo: %s\r\n", error);
		enviar(resp);
		return;
	}
	snprintf(resp, sizeof(resp), "ciclo: %s%s, paso %u, tarea %s, pieza %u, piezas %u; zona %u mm, interlock yo %u otro %u; ultima toma: %ld grados, bajada %ld mm",
			 nombre_est[estado], prueba ? " (prueba)" : "", paso, (tarea == TOMAR) ? "tomar" : "dejar",
			 ciclo_pieza, ciclo_piezas, ciclo_radio_mm(), can_yo.interlock, can_otro.interlock,
			 (long)orientacion, (long)(z_toma / 10));
	enviar(resp);
	if (estado == EST_FALLA && motivo != NULL) {
		enviar("; falla: ");
		enviar(motivo);
	}
	enviar("\r\n");
}

/**
 * @file    ciclo.c
 * @brief   Maquina de estados general y ciclo automatico de toma y dejado de piezas.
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
 * Ciclo: cada robot toma en su punto A y deja en su punto B, una y otra vez. La zona
 * intermedia (I) es donde se pasan la pieza: para el maestro es su B y para el esclavo su A.
 * - Maestro (rol 1): toma en A -> espera la zona libre y que la pieza anterior ya se haya
 *   tomado -> interlock -> deja en B (= I) -> sync "pieza disponible" (2) -> vuelve a A (al
 *   llegar suelta el interlock).
 * - Esclavo (rol 2): espera "pieza disponible" y la zona libre -> interlock -> toma en A (= I)
 *   -> sync "tomada" (3) -> deja en B (al llegar a B suelta el interlock).
 * - Solo (rol 0, sin CAN): toma en A y deja en B, sin esperas. Sirve para probar.
 * Si los dos piden el interlock a la vez, gana el maestro (el esclavo lo suelta y espera).
 *
 * Toma (con la punta sobre la pieza), segun lo pedido para el gripper y tof1 (20 mm a la
 * izquierda del centro de la garra):
 * 1. Cierra la garra (PWM GARRA_MS y lo apaga) y baja la barra a ALT_BARRIDO (30 mm).
 * 2. Gira a BARRIDO_INI y da una vuelta entera horaria midiendo con tof1: el piso es la
 *    lectura mas lejana; la pieza, las que estan al menos CAJA_MM mas cerca.
 * 3. Orientacion = 1/2 atan2(suma sen 2g, suma cos 2g) de los giros g que vieron la pieza (eje
 *    largo de la pieza, cada 180 grados) + cfg.giro_offset. Bajada = distancia a la cara de
 *    arriba + 10 mm.
 * 4. Abre la garra, gira a la orientacion, baja, cierra la garra y vuelve a la altura de viaje.
 * Dejado: baja a la misma altura de la toma, abre la garra y sube.
 *
 * Organizacion: datos, ayudas (garra, falla, pasos), maquina de estados (ciclo_actualizar),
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
#include "tof.h"
#include "can.h"

#define GARRA_MS		1500	///< Tiempo con PWM en la garra al abrir o cerrar; despues se apaga [ms].
#define ALT_VIAJE		50		///< Altura de la barra para mover el brazo [decimas de mm bajo el final axial].
#define ALT_BARRIDO		300		///< Altura del barrido con tof1 [decimas de mm]: 30 mm.
#define ALT_MAX			800		///< Bajada maxima permitida para tomar [decimas de mm] (recorrido ~84 mm).
#define BARRIDO_INI		(-162)	///< Giro donde empieza el barrido [grados]: el final de giro esta en -168.
#define CAJA_MM			15		///< Diferencia minima con el piso para tomar una lectura como pieza [mm].
#define MUESTRAS		128		///< Lecturas que entran en un barrido.
#define PASO_MAX_MS		30000	///< Tiempo maximo de un paso con movimiento [ms].
#define CONFIRMA_MS		150		///< Espera para confirmar el interlock (mas de dos vueltas de la tabla CAN) [ms].

enum { TOMAR = 0, DEJAR = 1 };	///< Tarea en curso (indice del punto: A toma, B deja).

/* ============================================================================ DATOS */

static uint8_t estado = EST_MANUAL;	///< Estado general (EST_*).
static uint8_t paso;				///< Paso del ciclo (P_*).
static uint32_t paso_ms;			///< Cuando empezo el paso [ms].
static uint8_t tarea;				///< TOMAR o DEJAR.
static uint8_t prueba;				///< 1 = solo una toma o un dejado ("ciclo toma|deja"), despues MANUAL.
static uint8_t brazo_usado;			///< 1 cuando el ciclo ya prendio los lazos (desde ahi tienen que seguir activos).
static int32_t z_toma;				///< Bajada a la que se tomo la ultima pieza [decimas de mm] (0 = ninguna).
static int32_t orientacion;			///< Giro con que se tomo la ultima pieza [grados].
static int16_t m_giro[MUESTRAS];	///< Barrido: giro de cada lectura [grados].
static uint16_t m_mm[MUESTRAS];		///< Barrido: distancia de cada lectura [mm].
static uint8_t m_n;					///< Lecturas del barrido.
static uint32_t m_tof_ms;			///< Instante de la ultima lectura usada de tof1.
static uint8_t garra_on;			///< 1 mientras la garra tiene PWM.
static uint32_t garra_ms;			///< Cuando se movio la garra [ms].
static const char *motivo;			///< Por que fallo el ultimo ciclo.
uint8_t ciclo_pieza;				///< 1 con una pieza en la garra (registro 40003).
uint16_t ciclo_piezas;				///< Piezas dejadas desde el arranque (registro 40006).
uint16_t ciclo_vuelta_ds;			///< Tiempo entre las dos ultimas piezas dejadas [decimas de s] (40017).
static uint32_t dejada_ms;			///< Cuando se dejo la ultima pieza [ms] (0 = ninguna).

/* =========================================================================== AYUDAS */

/**
 * @brief Abre o cierra la garra con el pulso del extremo del servo; ciclo_actualizar() le
 *        apaga el PWM despues de GARRA_MS (para que el servo no caliente).
 *
 * Sin rampa, a pedido: el gripper va directo a su extremo. cfg.garra_abre dice cual de los
 * dos extremos (0 o 180 grados) abre.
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
 *        frenados y garra sin PWM.
 */
static void parar(void)
{
	brazo_detener();
	__disable_irq();
	mot_cortar(1);
	__enable_irq();
	servo_apagar(SERVO_GRIPPER);
	garra_on = 0;
}

/**
 * @brief Corta el ciclo por un error: para todo, pasa a FALLA y avisa. El interlock queda como
 *        esta: si el brazo quedo en la zona intermedia, el otro robot no entra.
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
 * @brief Como va el movimiento del extremo pedido en el paso.
 * @return 1 llego; 0 todavia se mueve; -1 se paro o fallo.
 */
static int ext_llego(void)
{
	if (ext_resultado == EXT_ERROR) {
		return -1;
	}
	return (ext_resultado == EXT_LISTO && !ext_moviendo()) ? 1 : 0;
}

/**
 * @brief Dice si la tarea en curso lleva a la zona intermedia: el maestro deja ahi y el
 *        esclavo toma ahi. Solo no usa la zona.
 * @return 1 si el punto de la tarea es la zona intermedia.
 */
static int tarea_en_zona(void)
{
	return (cfg.rol == 1 && tarea == DEJAR) || (cfg.rol == 2 && tarea == TOMAR);
}

/**
 * @brief Analiza el barrido de tof1: separa piso y pieza, calcula la orientacion y la bajada.
 * @return NULL si encontro la pieza (deja orientacion y z_toma); si no, el motivo.
 */
static const char *analizar_barrido(void)
{
	uint16_t piso = 0;
	for (uint8_t i = 0; i < m_n; i++) {
		if (m_mm[i] > piso) {
			piso = m_mm[i];
		}
	}
	float s = 0, c = 0;
	uint32_t suma = 0;
	uint8_t n = 0;
	for (uint8_t i = 0; i < m_n; i++) {
		if (m_mm[i] + CAJA_MM <= piso) {
			float g = 2.0f * m_giro[i] * PI_F / 180.0f;
			s += seno(g);
			c += coseno(g);
			suma += m_mm[i];
			n++;
		}
	}
	if (n < 3) {
		return "tof1 no ve ninguna pieza";
	}
	int32_t o = (int32_t)(arco_tg2(s, c) * 90.0f / PI_F) + cfg.giro_offset;	/* 1/2 atan2, en grados */
	while (o > 90) {
		o -= 180;
	}
	while (o <= -90) {
		o += 180;
	}
	int32_t z = ALT_BARRIDO + ((int32_t)(suma / n) + 10) * 10;
	if (z > ALT_MAX) {
		return "la pieza esta demasiado abajo para el recorrido de la barra";
	}
	orientacion = o;
	z_toma = z;
	return NULL;
}

/* ================================================================ MAQUINA DE ESTADOS */

/**
 * @brief Un paso de la maquina: emergencia, enlace CAN, sync de pieza y el paso del ciclo.
 *        La llama tareas_fondo() en cada pasada.
 * @return 1 si escribio un aviso en la consola.
 */
int ciclo_actualizar(void)
{
	char resp[96];
	int r;

	/* Garra: el PWM se apaga solo despues de GARRA_MS, en cualquier estado. */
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
		return 0;
	}
	if (estado == EST_EMERGENCIA) {
		estado = EST_MANUAL;
		enviar("\r\nciclo: emergencia liberada, en manual");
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
		return 0;
	}

	/* Fallas que valen en cualquier paso. */
	if (cfg.rol != 0 && !prueba) {
		if (!can_enlace()) {
			return falla("se perdio el enlace CAN con el otro robot");
		}
		if (can_otro.estado == EST_FALLA || can_otro.estado == EST_EMERGENCIA) {
			return falla("el otro robot esta en falla o emergencia");
		}
	}
	if (brazo_usado && (!lazos[0].activo || !lazos[1].activo)) {
		return falla("se apagaron los lazos del brazo (parada de emergencia o final de carrera)");
	}
	if (paso != P_ESPERA && paso != P_CONFIRMA && (uint32_t)(ms - paso_ms) > PASO_MAX_MS) {
		return falla("un movimiento tardo demasiado");
	}

	switch (paso) {
	case P_SUBIR:
		if ((r = ext_llego()) < 0) {
			return falla("el extremo no pudo subir");
		}
		if (r) {
			ir_paso((tarea_en_zona() && !prueba) ? P_ESPERA : P_IR);
			if (paso == P_IR) {
				goto ir;
			}
		}
		break;

	case P_ESPERA:
		/* Maestro: la zona libre y la pieza anterior ya tomada. Esclavo: pieza disponible. */
		if (can_otro.interlock == 0 && ((cfg.rol == 1 && can_yo.sync == 0) || (cfg.rol == 2 && can_otro.sync == 2))) {
			can_yo.interlock = 1;
			ir_paso(P_CONFIRMA);
		}
		break;

	case P_CONFIRMA:
		if (cfg.rol == 2 && can_otro.interlock) {
			can_yo.interlock = 0;			/* los dos a la vez: gana el maestro */
			ir_paso(P_ESPERA);
		} else if ((uint32_t)(ms - paso_ms) >= CONFIRMA_MS) {
			ir_paso(P_IR);
			goto ir;
		}
		break;

	ir:
	{
		const char *error = brazo_ir_libre(cfg.punto[tarea][0] / 10.0f, cfg.punto[tarea][1] / 10.0f);
		if (error != NULL) {
			return falla(error);
		}
		brazo_usado = 1;
		break;
	}

	case P_IR:
		if (!brazo_quieto()) {
			break;
		}
		if (!tarea_en_zona()) {
			can_yo.interlock = 0;			/* llego fuera de la zona intermedia: la libera */
		}
		if (tarea == TOMAR) {
			garra(0);
			ir_paso(P_T_CERRAR);
		} else {
			if (!ext_ir_altura(z_toma)) {
				return falla("el extremo no arranco");
			}
			ir_paso(P_D_BAJAR);
		}
		break;

	/* ------------------------------------------------------------------ toma */
	case P_T_CERRAR:
		if (!garra_on) {
			if (!ext_ir_altura(ALT_BARRIDO)) {
				return falla("el extremo no arranco");
			}
			ir_paso(P_T_BAJAR);
		}
		break;

	case P_T_BAJAR:
	case P_T_GIRO_INI:
		if ((r = ext_llego()) < 0) {
			return falla("el extremo se paro antes del barrido");
		}
		if (r) {
			int32_t giro = (paso == P_T_BAJAR) ? BARRIDO_INI : BARRIDO_INI + 360;
			if (!ext_ir_giro(giro)) {
				return falla("el extremo no arranco");
			}
			m_n = 0;
			m_tof_ms = tof_ms[0];
			ir_paso(paso + 1);
		}
		break;

	case P_T_BARRIDO:
		if (tof_ms[0] != m_tof_ms) {		/* medida nueva de tof1 */
			m_tof_ms = tof_ms[0];
			if (tof_mm[0] < TOF_FUERA && m_n < MUESTRAS) {
				m_giro[m_n] = ext_giro_grados();
				m_mm[m_n++] = tof_mm[0];
			}
		}
		if ((r = ext_llego()) < 0) {
			return falla("el extremo se paro durante el barrido");
		}
		if (r) {
			const char *error = analizar_barrido();
			if (error != NULL) {
				return falla(error);
			}
			snprintf(resp, sizeof(resp), "\r\nciclo: pieza a %ld grados, bajada %ld mm (%u lecturas)",
					 orientacion, z_toma / 10, m_n);
			enviar(resp);
			garra(1);
			ir_paso(P_T_ABRIR);
			return 1;
		}
		break;

	case P_T_ABRIR:
		if (!garra_on) {
			if (!ext_ir_giro(orientacion)) {
				return falla("el extremo no arranco");
			}
			ir_paso(P_T_ORIENTAR);
		}
		break;

	case P_T_ORIENTAR:
		if ((r = ext_llego()) < 0) {
			return falla("el extremo no pudo orientar la garra");
		}
		if (r) {
			if (!ext_ir_altura(z_toma)) {
				return falla("el extremo no arranco");
			}
			ir_paso(P_T_BAJAR_PIEZA);
		}
		break;

	case P_T_BAJAR_PIEZA:
		if ((r = ext_llego()) < 0) {
			return falla("el extremo no pudo bajar a la pieza");
		}
		if (r) {
			garra(0);
			ir_paso(P_T_TOMAR);
		}
		break;

	case P_T_TOMAR:
		if (!garra_on) {
			ciclo_pieza = 1;
			if (cfg.rol == 2 && !prueba) {
				can_yo.sync = 3;			/* avisa al maestro que ya la tomo */
			}
			tarea = DEJAR;
			goto subir;
		}
		break;

	/* ---------------------------------------------------------------- dejado */
	case P_D_BAJAR:
		if ((r = ext_llego()) < 0) {
			return falla("el extremo no pudo bajar a dejar la pieza");
		}
		if (r) {
			garra(1);
			ir_paso(P_D_SOLTAR);
		}
		break;

	case P_D_SOLTAR:
		if (!garra_on) {
			ciclo_pieza = 0;
			ciclo_piezas++;
			if (dejada_ms != 0) {
				uint32_t t = (ms - dejada_ms) / 100;
				ciclo_vuelta_ds = (t > 65535) ? 65535 : t;
			}
			dejada_ms = ms ? ms : 1;
			if (cfg.rol == 1 && !prueba) {
				can_yo.sync = 2;			/* pieza disponible en la zona intermedia */
			}
			tarea = TOMAR;
			goto subir;
		}
		break;

	default:
		break;
	}
	return 0;

subir:
	if (!ext_ir_altura(ALT_VIAJE)) {
		return falla("el extremo no arranco");
	}
	if (prueba) {
		estado = EST_MANUAL;
		ir_paso(P_NADA);
		enviar(tarea == DEJAR ? "\r\nciclo: prueba de toma terminada (sube la barra)"
							  : "\r\nciclo: prueba de dejado terminada (sube la barra)");
		return 1;
	}
	ir_paso(P_SUBIR);
	return 0;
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
 * @brief Revisa lo comun a arrancar el ciclo o una prueba: sin emergencia, con homing del
 *        extremo y sin otro ciclo andando.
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
	if (!mot_tope_ok) {
		return "falta mot homing (referencia de altura del extremo)";
	}
	if (homing[0] || homing[1] || mot_homing) {
		return "hay un homing en curso";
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
 * @brief Arranca el ciclo automatico (desde MANUAL o FALLA): sube la barra y empieza por la
 *        tarea que corresponde (dejar si ya tiene una pieza, tomar si no).
 * @return NULL si arranco; si no, el motivo.
 */
const char *ciclo_arrancar(void)
{
	const char *error = se_puede_arrancar();
	if (error != NULL) {
		return error;
	}
	if (cfg.rol != 0 && !can_enlace()) {
		return "no hay enlace CAN con el otro robot (o can rol solo)";
	}
	if (ciclo_pieza && z_toma == 0) {
		return "tiene una pieza pero no se sabe a que altura se tomo";
	}
	prueba = 0;
	brazo_usado = 0;
	tarea = ciclo_pieza ? DEJAR : TOMAR;
	can_yo.interlock = 0;
	can_yo.sync = 0;
	if (!ext_ir_altura(ALT_VIAJE)) {
		return "el extremo no arranco";
	}
	estado = EST_CICLO;
	ir_paso(P_SUBIR);
	return NULL;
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
 * @brief Accion pedida por Modbus (registro 40009), solo en MANUAL.
 *
 * 1 ir a (x, y); 2 guardar (x, y) como punto A; 3 como punto B; 4 homing del brazo;
 * 5 homing del extremo (mot homing). Los homing salen como comandos de consola (se ven en el
 * registro de la consola).
 * @param accion codigo.
 * @param x coordenada [mm x10].
 * @param y coordenada [mm x10].
 * @return 0 si se aplico; 0x03 si la accion no existe; 0x04 si ahora no se puede.
 */
uint8_t ciclo_accion(uint16_t accion, int16_t x, int16_t y)
{
	static const char *const homing_brazo[] = {"homing"};
	static const char *const homing_ext[] = {"mot", "homing"};

	if (accion < 1 || accion > 5) {
		return 0x03;
	}
	if (estado != EST_MANUAL) {
		return 0x04;
	}
	switch (accion) {
	case 1:
		return (brazo_ir_libre(x / 10.0f, y / 10.0f) == NULL) ? 0 : 0x04;
	case 2:
	case 3:
		cfg.punto[accion - 2][0] = x;
		cfg.punto[accion - 2][1] = y;
		config_guardar_luego();	/* graba despues de contestar (borrar la flash tarda ~2 s) */
		return 0;
	case 4:
		consola_ejecutar(1, homing_brazo);
		return 0;
	default:
		consola_ejecutar(2, homing_ext);
		return 0;
	}
}

/**
 * @brief ciclo: estado general y del ciclo, y pruebas de la garra y de las rutinas.
 *
 * - ciclo                      -> estado, paso, pieza, puntos y datos de la ultima toma.
 * - ciclo on | off             -> arranca o detiene el ciclo automatico.
 * - ciclo punto a|b [<x> <y>]  -> graba el punto (mm); sin x y, la posicion actual de la punta.
 * - ciclo garra abre|cierra    -> mueve la garra (PWM GARRA_MS y lo apaga).
 * - ciclo toma | deja          -> solo la rutina de toma o de dejado, aca mismo.
 * - ciclo ajuste garra <0|180> -> angulo del servo que abre la garra.
 * - ciclo ajuste offset <-90..90> -> se suma a la orientacion medida.
 * Los ajustes y puntos se graban con "config guardar" (los puntos se graban solos si se puede).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_ciclo(int argc, const char *const *argv)
{
	static const char *const nombre_est[] = {"?", "manual", "ciclo", "FALLA", "EMERGENCIA"};
	char resp[200];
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
	} else if (argc == 3 && strcmp(argv[1], "garra") == 0
			   && (strcmp(argv[2], "abre") == 0 || strcmp(argv[2], "cierra") == 0)) {
		if (estado != EST_MANUAL) {
			error = "solo en manual";
		} else {
			garra(argv[2][0] == 'a');
		}
	} else if (argc == 2 && (strcmp(argv[1], "toma") == 0 || strcmp(argv[1], "deja") == 0)) {
		error = se_puede_arrancar();
		if (error == NULL && argv[1][0] == 'd' && z_toma == 0) {
			error = "primero una toma (no se sabe a que altura dejar)";
		}
		if (error == NULL) {
			prueba = 1;
			brazo_usado = 0;
			estado = EST_CICLO;
			if (argv[1][0] == 't') {
				tarea = TOMAR;
				garra(0);
				ir_paso(P_T_CERRAR);
			} else if (!ext_ir_altura(z_toma)) {
				estado = EST_MANUAL;
				error = "el extremo no arranco";
			} else {
				tarea = DEJAR;
				ir_paso(P_D_BAJAR);
			}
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
		enviar("ERROR: uso: ciclo [on|off | punto a|b [x y] | garra abre|cierra | toma | deja | ajuste garra|offset <v>]\r\n");
		return;
	}
	if (error != NULL) {
		snprintf(resp, sizeof(resp), "ERROR: ciclo: %s\r\n", error);
		enviar(resp);
		return;
	}
	snprintf(resp, sizeof(resp), "ciclo: %s%s, paso %u, tarea %s, pieza %u, piezas %u; ultima toma: %ld grados, bajada %ld mm",
			 nombre_est[estado], prueba ? " (prueba)" : "", paso, (tarea == TOMAR) ? "tomar" : "dejar",
			 ciclo_pieza, ciclo_piezas, orientacion, z_toma / 10);
	enviar(resp);
	if (estado == EST_FALLA && motivo != NULL) {
		enviar("; falla: ");
		enviar(motivo);
	}
	enviar("\r\n");
}

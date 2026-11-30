/**
 * @file    tomar.c
 * @brief   Comandos "tomar <x> <y>" y "tomar avanzado <x> <y>": toman una caja (28/11/2026, a pedido).
 *
 * tomar <x> <y>, secuencia fija, cada paso cuando termina el anterior:
 * 1. Va al punto con "ir libre" (brazo_ir_libre: cada eje a su angulo).
 * 2. "mot homing": referencia de altura y garra de frente.
 * 3. Abre el gripper como "servo gripper 0" (abierto).
 * 4. Baja TOMAR_BAJA (65 mm) desde donde dejo el homing (5 mm bajo el final axial).
 * 5. Cierra el gripper como "servo gripper 180".
 * 6. "mot homing" otra vez: sube con la caja y reorienta la garra, que al bajar queda torcida.
 *
 * tomar avanzado <x> <y>: mide la caja con tof1 antes de bajar. Geometria (dada por el
 * usuario): tof1 esta a -20 mm en x y 0 en y del centro del gripper, asi que al girar la garra
 * mira un circulo de 20 mm de radio alrededor del punto. Con una superficie plana tocando el
 * borde de abajo de la lija marca ~TOF_BORDE_MM (72 mm); la lija sube LIJA_MM (40 mm) desde
 * ahi. Desde la altura del homing la barra baja como mucho FONDO_MM (70 mm, "mot baja 70").
 * Todas las profundidades de abajo son del borde de la lija, en mm bajo la altura del homing:
 * una lectura d a la bajada b vale d - TOF_BORDE_MM + b.
 * 1-2. Punto y "mot homing", como el simple.
 * 3. Pone el gripper a GRIPPER_MEDIR (80 grados: medio abierto, a pedido) para la busqueda y los barridos y promedia unas lecturas con
 *    la garra de frente: si la cara de arriba esta a menos de MED1_MM + APROX_MM, no baja.
 * 4. Baja MED1_MM (10 mm: lejos del final de giro, que solo se alcanza pegado arriba) y barre
 *    de -BARRIDO a +BARRIDO grados. Piso = la lectura mas lejana; caja = las que estan al menos
 *    CAJA_MM mas cerca. Saca la profundidad de la cara de arriba (promedio de la caja) y del
 *    piso; si no vio piso (la caja tapa todo el cono de tof1, que a ~13 cm mide ~6 cm), toma el
 *    piso en FONDO_MM.
 * 5. Baja hasta que el borde de la lija quede APROX_MM (10 mm) sobre la caja y barre otra vez,
 *    de +BARRIDO a -BARRIDO y de vuelta a +BARRIDO: cerca de la caja el cono es mas chico y
 *    los bordes salen mas nitidos, y con los dos sentidos se cancela lo que corre la lectura
 *    segun hacia donde gira (tof1 llega tarde, juego). Orientacion = 1/2 atan2(suma sen 2g, suma cos 2g) de los giros g que vieron caja
 *    (eje largo, cada 180 grados; los -20 mm de tof1 son 180 grados y no cambian nada) +
 *    GIRO_DEDOS (90: los planos de agarre son paralelos al eje y) + cfg.giro_offset. Hace falta ver caja y piso: si tof1 ve caja en todo el circulo no hay
 *    orientacion y corta.
 * 6. Gira a orientacion + GIRO_BAJADA + PASADA y vuelve a orientacion + GIRO_BAJADA (lo que
 *    tuerce la bajada final; +5: 5 grados antihorario para que la garra no quede pasada): termina girando antihorario, siempre
 *    del mismo lado del juego del giro.
 * 7. Abre el gripper y baja a min(arriba + AGARRE_MM, piso - PISO_MARGEN_MM, FONDO_MM).
 * 8. Cierra el gripper y "mot homing" (sube y reorienta).
 *
 * trasladar <x1> <y1> <x2> <y2>: "tomar avanzado" en (x1, y1), "mot homing" con la caja y, recien
 * cuando termina, el brazo va a (x2, y2) (no se mueve durante el homing). Al llegar baja a la misma profundidad con que agarro (supone el mismo piso), abre el gripper y
 * se retira con "mot homing": siempre que se retira en vertical lo hace con "mot homing". Ya
 * arriba cierra la garra ("servo gripper 180").
 *
 * El gripper queda con PWM (como con el comando servo) para no soltar la caja.
 * "tomar off" corta todo; un error o una emergencia tambien.
 */
#include <stdio.h>
#include <string.h>

#include "tomar.h"
#include "sistema.h"
#include "consola.h"
#include "config.h"
#include "brazo.h"
#include "cinematica.h"
#include "extremo.h"
#include "seguridad.h"
#include "ciclo.h"
#include "buscar.h"
#include "tof.h"

#define TOMAR_BAJA		650		///< Bajada desde la altura del homing [decimas de mm]: 65 mm.
#define GRIPPER_MEDIR	"80"	///< Gripper mientras se escanea con tof1 [grados; 0 abre]. Era 90; 10 mas abierto a pedido (30/11/2026).
#define TOMAR_SERVO_MS	1000	///< Espera para que el gripper llegue a su extremo [ms].
#define TOMAR_PASO_MS	30000	///< Tiempo maximo de un paso de brazo o de bajada [ms].
#define TOMAR_BUSCAR_MS	300000	///< Tiempo maximo de la busqueda del centro (buscar.c corta antes) [ms].
#define TOMAR_HOMING_MS	60000	///< Tiempo maximo de un homing del extremo (sube y empuja hasta 20 s) [ms].

/* Tomar avanzado: geometria del gripper y de tof1 (28/11/2026, dada por el usuario). */
#define TOF_BORDE_MM	72		///< tof1 con una superficie plana en el borde de abajo de la lija [mm].
#define LIJA_MM			40		///< Alto de la lija desde su borde de abajo [mm].
#define FONDO_MM		70		///< Bajada maxima desde la altura del homing ("mot baja 70") [mm].
#define MED1_MM			10		///< Bajada del primer barrido desde la altura del homing [mm].
#define APROX_MM		10		///< Distancia del borde de la lija a la caja en el segundo barrido [mm].
#define AGARRE_MM		35		///< Cuanto de la caja entra en la lija al agarrar (deja 5 mm arriba) [mm].
#define PISO_MARGEN_MM	3		///< Margen del borde de la lija sobre el piso al agarrar [mm].
#define AGARRE_MIN_MM	5		///< Minimo de caja dentro de la lija para intentar agarrarla [mm].
#define GIRO_DEDOS		90		///< Del eje largo de la caja (lo que mide el barrido) al giro de la garra [grados]:
								///< tof1 esta sobre el eje x del gripper (-20 mm) y los planos de agarre son
								///< paralelos al eje y (+ al frente): el eje y va a lo largo de la caja (28/11/2026).
#define CAJA_MM			15		///< Diferencia minima con el piso para tomar una lectura como caja [mm].
#define BARRIDO			162		///< Barrido de -BARRIDO a +BARRIDO [grados]: nunca mas de 180 desde el frente.
#define PASADA			20		///< Se pasa de la orientacion y vuelve, para llegar girando antihorario [grados].
#define GIRO_BAJADA		5		///< Giro de mas antes de la bajada final [grados]; visto en el robot (30/11/2026):
								///< + gira la garra antihorario. Era 15 con mot_torsion 25 (28/11/2026); con la
								///< torsion recalibrada (9) 0. +5 a pedido: al acomodarse en la caja la garra
								///< quedaba pasada (con -5 del 29/11 el giro salia horario, al reves).
#define LECTURAS_FRENTE	5		///< Lecturas que promedia con la garra de frente antes de bajar.
#define MUESTRAS		160		///< Lecturas que entran en un barrido.

/** Pasos de la secuencia. */
enum {
	T_NADA = 0,		///< Sin secuencia.
	T_IR,			///< Brazo yendo al punto.
	T_HOMING,		///< Primer homing del extremo.
	T_ABRIR,		///< Simple: gripper abriendo.
	T_BAJAR,		///< Simple: barra bajando a la caja.
	T_CERRAR,		///< Gripper cerrando sobre la caja (los dos).
	T_SUBIR,		///< Homing final: sube y reorienta (los dos).
	A_CERRAR,		///< Avanzado: gripper a GRIPPER_MEDIR para medir.
	A_BUSCAR,		///< Avanzado con busqueda: barre con tof1 alrededor del punto (buscar.c).
	A_CENTRAR,		///< Avanzado con busqueda: la punta va al centro de la caja.
	A_FRENTE,		///< Avanzado: lecturas con la garra de frente, antes de bajar.
	A_BAJAR1,		///< Avanzado: baja MED1_MM.
	A_GIRO_INI,		///< Avanzado: gira a -BARRIDO.
	A_BARRIDO1,		///< Avanzado: primer barrido, a +BARRIDO.
	A_APROX,		///< Avanzado: baja a APROX_MM de la caja.
	A_BARRIDO2,		///< Avanzado: segundo barrido, a -BARRIDO (antihorario).
	A_BARRIDO3,		///< Avanzado: tercer barrido, de vuelta a +BARRIDO (horario), a la misma altura.
	A_PASADA,		///< Avanzado: gira a orientacion + PASADA.
	A_ORIENTAR,		///< Avanzado: vuelve a la orientacion.
	A_ABRIR,		///< Avanzado: abre el gripper.
	A_BAJAR,		///< Avanzado: baja a agarrar.
	R_SUBIR,		///< Trasladar: homing con la caja; despues el brazo va al destino.
	R_BAJAR,		///< Trasladar: baja a dejar la caja.
	R_SOLTAR,		///< Trasladar: abre el gripper.
	R_RETIRO,		///< Trasladar: homing para retirarse; al terminar cierra la garra.
};

static uint8_t t_paso = T_NADA;		///< Paso actual (T_* o A_*).
static uint32_t t_paso_ms;			///< Cuando empezo el paso [ms].
static uint8_t t_avanzado;			///< 1 = "tomar avanzado".
static uint8_t t_trasladar;			///< 1 = "trasladar": despues de agarrar lleva la caja a r_x, r_y.
static uint8_t t_buscar;			///< 1 = antes de medir busca el centro de la caja (buscar.c).
static float t_bx, t_by;			///< Centro de la busqueda [mm].
static buscar_zona_t t_evitar;		///< Lo que la busqueda no pisa.
static int16_t r_x, r_y;			///< Trasladar: destino [mm].
static uint8_t r_brazo;				///< Trasladar: 1 cuando el brazo ya arranco al destino.
static int8_t t_resultado;			///< Como termino la ultima secuencia: 0 en curso o nada, 1 bien, -1 error.
static const char *t_motivo = "";	///< Motivo del ultimo error.
/** Motivo de "no hay caja": el ciclo lo reconoce (rutina_sin_caja) y vuelve a buscar. */
static const char SIN_CAJA[] = "tof1 solo ve el piso: no hay caja al alcance";

/* Tomar avanzado. */
static int32_t a_h0;				///< Altura que dejo el homing [decimas de mm bajo el final axial].
static int32_t a_arriba;			///< Profundidad de la cara de arriba de la caja [mm bajo a_h0].
static int32_t a_piso;				///< Profundidad del piso [mm bajo a_h0], como mucho FONDO_MM.
static int32_t a_piso_corte;		///< Piso medido sin tope, para separar caja y piso [mm bajo a_h0].
static int32_t a_frente;			///< Lo que vio tof1 de frente antes de bajar [mm bajo a_h0].
static uint8_t a_piso_visto;		///< 1 si el primer barrido vio piso (si no, a_piso = FONDO_MM).
static int32_t a_aprox;				///< Bajada del segundo barrido [mm bajo a_h0].
static int32_t a_orientacion;		///< Giro para agarrar [grados].
static int32_t a_final;				///< Bajada para agarrar [mm bajo a_h0].
static int16_t m_giro[MUESTRAS];	///< Barrido: giro de cada lectura [grados].
static uint16_t m_mm[MUESTRAS];		///< Barrido: lectura de tof1 [mm].
static uint8_t m_n;					///< Lecturas del barrido.
static uint32_t m_tof_ms;			///< Instante de la ultima lectura usada de tof1.

/* =========================================================================== AYUDAS */

/**
 * @brief Pasa a otro paso y anota cuando.
 * @param p paso (T_* o A_*).
 */
static void ir_paso(uint8_t p)
{
	t_paso = p;
	t_paso_ms = ms;
}

/**
 * @brief Manda una linea de consola armada con palabras (como si la escribiera el operador).
 * @param argc cantidad de palabras.
 * @param argv palabras.
 */
static void comando(int argc, const char *const *argv)
{
	consola_interno(argc, argv);
}

/**
 * @brief Corta la secuencia por un error: para el brazo y el extremo y avisa.
 * @param por motivo.
 * @return 1 (escribio un aviso).
 */
static int cortar(const char *por)
{
	buscar_cortar();
	brazo_detener();
	__disable_irq();
	mot_cortar(1);
	__enable_irq();
	ir_paso(T_NADA);
	t_resultado = -1;
	t_motivo = por;
	enviar("\r\ntomar: ERROR: ");
	enviar(por);
	return 1;
}

/**
 * @brief Arranca "mot homing" como el comando de consola.
 */
static void homing_extremo(void)
{
	static const char *const linea[] = {"mot", "homing"};
	comando(2, linea);
}

/**
 * @brief Mueve el gripper como "servo gripper <angulo>".
 * @param angulo "0" abre, "180" cierra.
 */
static void gripper(const char *angulo)
{
	const char *const linea[] = {"servo", "gripper", angulo};
	comando(3, linea);
}

/**
 * @brief Como termino un homing del extremo arrancado en el paso.
 * @return 1 termino bien; 0 sigue; -1 fallo.
 */
static int homing_listo(void)
{
	if (mot_homing) {
		return 0;
	}
	return mot_homing_ok ? 1 : -1;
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
 * @brief Lleva la barra a una profundidad bajo la altura del homing.
 * @param mm profundidad [mm bajo a_h0].
 * @return 1 si arranco.
 */
static int bajar_a(int32_t mm)
{
	return ext_ir_altura(a_h0 + mm * 10);
}

/**
 * @brief Empieza a juntar lecturas de tof1 (desde la proxima medida nueva).
 */
static void muestras_empezar(void)
{
	m_n = 0;
	m_tof_ms = tof_ms[0];
}

/**
 * @brief Guarda la ultima lectura de tof1 si es nueva y esta en rango.
 */
static void muestras_juntar(void)
{
	if (tof_ms[0] != m_tof_ms) {
		m_tof_ms = tof_ms[0];
		if (tof_mm[0] < TOF_FUERA && m_n < MUESTRAS) {
			m_giro[m_n] = (int16_t)ext_giro_grados();
			m_mm[m_n++] = tof_mm[0];
		}
	}
}

/**
 * @brief Pasa una lectura de tof1 a profundidad del borde de la lija bajo la altura del homing.
 * @param d lectura [mm].
 * @param bajada bajada de la barra cuando se leyo [mm bajo a_h0].
 * @return profundidad [mm].
 */
static int32_t profundidad(uint16_t d, int32_t bajada)
{
	return (int32_t)d - TOF_BORDE_MM + bajada;
}

/**
 * @brief Promedio de una punta de las lecturas del barrido ordenadas.
 * @param orden lecturas ordenadas de menor a mayor.
 * @param n cantidad.
 * @param lejos 0 = el cuarto mas cercano; 1 = el cuarto mas lejano.
 * @return promedio [mm].
 */
static uint16_t punta(const uint16_t *orden, uint8_t n, int lejos)
{
	uint8_t k = n / 4;
	if (k < 3) {
		k = 3;
	}
	uint32_t suma = 0;
	for (uint8_t i = 0; i < k; i++) {
		suma += orden[lejos ? n - 1 - i : i];
	}
	return (uint16_t)(suma / k);
}

/**
 * @brief Primer barrido: profundidad de la cara de arriba y del piso.
 *
 * La cara de arriba sale del cuarto de lecturas mas cercanas y el piso del cuarto mas lejano.
 * Antes la cara era el promedio de todo lo que estaba CAJA_MM mas cerca que el piso: con el
 * cono ancho de tof1 entraban lecturas a mitad de camino entre caja y piso y la cara salia
 * 15 mm mas abajo (28/11/2026: de frente 40 mm, barrido 55, y el segundo barrido chocaba la
 * caja). Por eso tambien se queda con la mas alta entre la del barrido y la de frente.
 * @return NULL si vio la caja (deja a_arriba, a_piso, a_piso_corte, a_piso_visto); si no, el motivo.
 */
static const char *analizar_alto(void)
{
	static uint16_t orden[MUESTRAS];

	if (m_n < 12) {
		return "tof1 casi no dio lecturas en el primer barrido";
	}
	for (uint8_t i = 0; i < m_n; i++) {		/* insercion: son pocas */
		uint16_t v = m_mm[i];
		int j = i;
		while (j > 0 && orden[j - 1] > v) {
			orden[j] = orden[j - 1];
			j--;
		}
		orden[j] = v;
	}
	int32_t cerca = profundidad(punta(orden, m_n, 0), MED1_MM);
	int32_t lejos = profundidad(punta(orden, m_n, 1), MED1_MM);
	if (lejos - cerca >= CAJA_MM) {
		a_arriba = cerca;
		a_piso = lejos;
		a_piso_visto = 1;
	} else {
		/* Todo parecido: es solo piso o la caja tapa todo el cono de tof1. */
		if (cerca >= FONDO_MM - AGARRE_MIN_MM) {
			return SIN_CAJA;
		}
		a_arriba = cerca;
		a_piso = FONDO_MM;
		a_piso_visto = 0;
	}
	if (a_frente < a_arriba) {
		a_arriba = a_frente;			/* de frente vio la caja mas arriba: vale esa */
	}
	a_piso_corte = a_piso;				/* el corte caja/piso usa el piso medido, sin tope */
	if (a_piso > FONDO_MM) {
		a_piso = FONDO_MM;
	}
	if (a_arriba < MED1_MM + APROX_MM) {
		return "la caja esta demasiado alta (casi toca la garra)";
	}
	return NULL;
}

static float g_s, g_c;	///< Suma de sen 2g y cos 2g de la caja en los barridos cerca de ella.

/**
 * @brief Un barrido cerca de la caja (segundo o tercero): suma sus lecturas de caja a g_s y
 *        g_c y saca la orientacion del eje largo con todo lo sumado. El segundo barrido gira
 *        antihorario y el tercero horario: lo que se corre segun el sentido (la lectura de tof1
 *        llega un poco despues de medir, el juego del giro) corre la caja +d en uno y -d en el
 *        otro, y al sumar los dos se cancela (29/11/2026: con uno solo la garra quedaba ~20
 *        grados corrida).
 * @param nc lecturas de este barrido que vieron caja (salida).
 * @param np lecturas de este barrido que vieron piso (salida).
 * @return NULL si saco la orientacion (deja a_orientacion); si no, el motivo.
 */
static const char *analizar_giro(uint8_t *nc, uint8_t *np)
{
	/* Corte entre caja y piso: a mitad de camino si se vio el piso; si no, CAJA_MM bajo la cara. */
	int32_t corte = a_piso_visto ? (a_arriba + a_piso_corte) / 2 : a_arriba + CAJA_MM;
	float s = g_s, c = g_c;
	*nc = 0;
	*np = 0;
	for (uint8_t i = 0; i < m_n; i++) {
		if (profundidad(m_mm[i], a_aprox) < corte) {
			float g = 2.0f * m_giro[i] * PI_F / 180.0f;
			s += seno(g);
			c += coseno(g);
			(*nc)++;
		} else {
			(*np)++;
		}
	}
	if (*nc < 3) {
		return "en el segundo barrido tof1 no vio la caja";
	}
	if (*np < 3) {
		return "la caja tapa todo el circulo de tof1: no puedo sacar la orientacion";
	}
	g_s = s;
	g_c = c;
	int32_t o = (int32_t)(arco_tg2(s, c) * 90.0f / PI_F) + GIRO_DEDOS + cfg.giro_offset;	/* 1/2 atan2, en grados */
	while (o > 90) {
		o -= 180;
	}
	while (o <= -90) {
		o += 180;
	}
	a_orientacion = o;
	return NULL;
}

/**
 * @brief Arranca un movimiento del extremo y pasa de paso, o corta si no arranco.
 * @param arranco resultado de ext_ir_altura() / ext_ir_giro() / bajar_a().
 * @param p paso siguiente.
 * @return 0 si arranco; 1 si corto (escribio un aviso).
 */
static int seguir(int arranco, uint8_t p)
{
	if (!arranco) {
		return cortar("el extremo no arranco");
	}
	ir_paso(p);
	return 0;
}

/* ================================================================ MAQUINA DE ESTADOS */

/**
 * @brief Pasos del tomar avanzado despues del primer homing.
 * @return 1 si escribio un aviso en la consola.
 */
static int avanzado_actualizar(void)
{
	char resp[120];
	int r;

	switch (t_paso) {
	case A_CERRAR:
		if ((uint32_t)(ms - t_paso_ms) >= TOMAR_SERVO_MS) {
			if (t_buscar) {
				const char *error = buscar_empezar(t_bx, t_by, &t_evitar);
				if (error != NULL) {
					return cortar(error);
				}
				ir_paso(A_BUSCAR);
				return 1;
			}
			muestras_empezar();
			ir_paso(A_FRENTE);
		}
		break;

	case A_BUSCAR:
		r = buscar_actualizar();
		if (buscar_resultado() < 0) {
			/* Sin caja cuenta como el "no hay caja" de siempre: el ciclo vuelve a buscar. */
			return cortar(buscar_sin_caja() ? SIN_CAJA : buscar_motivo());
		}
		if (buscar_resultado() > 0) {
			float x, y;
			buscar_centro(&x, &y);
			const char *error = brazo_ir_libre(x, y);
			if (error != NULL) {
				return cortar(error);
			}
			enviar("\r\ntomar: voy al centro de la caja y la mido");
			ir_paso(A_CENTRAR);
			return 1;
		}
		return r;

	case A_CENTRAR:
		if (brazo_quieto()) {
			muestras_empezar();
			ir_paso(A_FRENTE);
		}
		break;

	case A_FRENTE:
		muestras_juntar();
		if (m_n >= LECTURAS_FRENTE) {
			uint32_t suma = 0;
			for (uint8_t i = 0; i < m_n; i++) {
				suma += m_mm[i];
			}
			int32_t p = profundidad((uint16_t)(suma / m_n), 0);
			a_frente = p;
			if (p < MED1_MM + APROX_MM) {
				return cortar("algo esta a menos de 20 mm bajo la garra: no bajo a barrer");
			}
			snprintf(resp, sizeof(resp), "\r\ntomar: de frente tof1 ve %ld mm bajo la lija; bajo %d mm y barro",
					 (long)p, MED1_MM);
			enviar(resp);
			return seguir(bajar_a(MED1_MM), A_BAJAR1) | 1;
		}
		if ((uint32_t)(ms - t_paso_ms) > 2000) {
			return cortar("tof1 no da lecturas (tof)");
		}
		break;

	case A_BAJAR1:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo bajar a barrer");
		}
		if (r) {
			return seguir(ext_ir_giro(-BARRIDO), A_GIRO_INI);
		}
		break;

	case A_GIRO_INI:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo girar al inicio del barrido");
		}
		if (r) {
			muestras_empezar();
			return seguir(ext_ir_giro(BARRIDO), A_BARRIDO1);
		}
		break;

	case A_BARRIDO1:
		muestras_juntar();
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo se paro en el primer barrido");
		}
		if (r) {
			const char *error = analizar_alto();
			if (error != NULL) {
				return cortar(error);
			}
			a_aprox = a_arriba - APROX_MM;
			a_final = a_arriba + AGARRE_MM;
			if (a_final > a_piso - PISO_MARGEN_MM) {
				a_final = a_piso - PISO_MARGEN_MM;
			}
			if (a_final > FONDO_MM) {
				a_final = FONDO_MM;
			}
			if (a_final < a_arriba + AGARRE_MIN_MM) {
				return cortar("la caja es muy baja o esta muy abajo para agarrarla");
			}
			if (a_piso_visto) {
				snprintf(resp, sizeof(resp), "\r\ntomar: caja a %ld mm, piso a %ld mm (alto %ld mm, %u lecturas); bajo a %ld",
						 (long)a_arriba, (long)a_piso, (long)(a_piso - a_arriba), m_n, (long)a_aprox);
			} else {
				snprintf(resp, sizeof(resp), "\r\ntomar: caja a %ld mm, sin ver piso (%u lecturas); bajo a %ld",
						 (long)a_arriba, m_n, (long)a_aprox);
			}
			enviar(resp);
			return seguir(bajar_a(a_aprox), A_APROX) | 1;
		}
		break;

	case A_APROX:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo acercarse a la caja");
		}
		if (r) {
			g_s = 0.0f;
			g_c = 0.0f;
			muestras_empezar();
			return seguir(ext_ir_giro(-BARRIDO), A_BARRIDO2);
		}
		break;

	case A_BARRIDO2:			/* antihorario */
		muestras_juntar();
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo se paro en el segundo barrido");
		}
		if (r) {
			uint8_t nc, np;
			const char *error = analizar_giro(&nc, &np);
			if (error != NULL) {
				return cortar(error);
			}
			snprintf(resp, sizeof(resp), "\r\ntomar: girando antihorario la caja da %+ld grados; barro de vuelta",
					 (long)a_orientacion);
			enviar(resp);
			muestras_empezar();
			return seguir(ext_ir_giro(BARRIDO), A_BARRIDO3) | 1;
		}
		break;

	case A_BARRIDO3:			/* horario, a la misma altura: con el segundo se cancela el corrimiento */
		muestras_juntar();
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo se paro en el tercer barrido");
		}
		if (r) {
			uint8_t nc, np;
			const char *error = analizar_giro(&nc, &np);
			if (error != NULL) {
				return cortar(error);
			}
			snprintf(resp, sizeof(resp), "\r\ntomar: orientacion %+ld grados con los dos sentidos (%u caja, %u piso); bajo a %ld mm",
					 (long)a_orientacion, nc, np, (long)a_final);
			enviar(resp);
			return seguir(ext_ir_giro(a_orientacion + GIRO_BAJADA + PASADA), A_PASADA) | 1;
		}
		break;

	case A_PASADA:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo girar");
		}
		if (r) {
			return seguir(ext_ir_giro(a_orientacion + GIRO_BAJADA), A_ORIENTAR);
		}
		break;

	case A_ORIENTAR:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo orientar la garra");
		}
		if (r) {
			gripper("0");
			ir_paso(A_ABRIR);
		}
		break;

	case A_ABRIR:
		if ((uint32_t)(ms - t_paso_ms) >= TOMAR_SERVO_MS) {
			return seguir(bajar_a(a_final), A_BAJAR);
		}
		break;

	case A_BAJAR:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo bajar a la caja");
		}
		if (r) {
			enviar("\r\ntomar: cierro el gripper");
			gripper("180");
			ir_paso(T_CERRAR);
			return 1;
		}
		break;

	default:
		break;
	}
	return 0;
}

/**
 * @brief Sigue la secuencia. La llama tareas_fondo() en cada pasada.
 * @return 1 si escribio un aviso en la consola.
 */
int tomar_actualizar(void)
{
	int r;

	if (t_paso == T_NADA) {
		return 0;
	}
	if (seguridad_en_emergencia()) {
		return cortar("emergencia");
	}
	uint32_t limite = (t_paso == T_HOMING || t_paso == T_SUBIR || t_paso == R_SUBIR || t_paso == R_RETIRO)
					  ? TOMAR_HOMING_MS : (t_paso == A_BUSCAR) ? TOMAR_BUSCAR_MS : TOMAR_PASO_MS;
	if ((uint32_t)(ms - t_paso_ms) > limite) {
		return cortar("un paso tardo demasiado");
	}
	if (t_paso >= A_CERRAR && t_paso <= A_BAJAR) {
		return avanzado_actualizar();
	}

	switch (t_paso) {
	case T_IR:
		if (!lazos[0].activo || !lazos[1].activo) {
			return cortar("se apagaron los lazos del brazo");
		}
		if (brazo_quieto()) {
			enviar("\r\ntomar: en el punto; homing del extremo");
			homing_extremo();
			ir_paso(T_HOMING);
			return 1;
		}
		break;

	case T_HOMING:
		if ((r = homing_listo()) < 0) {
			return cortar("fallo el homing del extremo");
		}
		if (r) {
			if (!t_avanzado) {
				enviar("\r\ntomar: abro el gripper");
				gripper("0");
				ir_paso(T_ABRIR);
			} else {
				a_h0 = ext_bajada_mm10();
				if (!tof_ok[0]) {
					return cortar("tof1 no esta andando");
				}
				enviar("\r\ntomar: gripper a " GRIPPER_MEDIR " grados y miro con tof1");
				gripper(GRIPPER_MEDIR);
				ir_paso(A_CERRAR);
			}
			return 1;
		}
		break;

	case T_ABRIR:
		if ((uint32_t)(ms - t_paso_ms) >= TOMAR_SERVO_MS) {
			if (!ext_ir_altura(ext_bajada_mm10() + TOMAR_BAJA)) {
				return cortar("el extremo no arranco a bajar");
			}
			enviar("\r\ntomar: bajando 65 mm");
			ir_paso(T_BAJAR);
			return 1;
		}
		break;

	case T_BAJAR:
		if (ext_resultado == EXT_ERROR) {
			return cortar("el extremo no pudo bajar");
		}
		if (ext_resultado == EXT_LISTO && !ext_moviendo()) {
			enviar("\r\ntomar: cierro el gripper");
			gripper("180");
			ir_paso(T_CERRAR);
			return 1;
		}
		break;

	case T_CERRAR:
		if ((uint32_t)(ms - t_paso_ms) >= TOMAR_SERVO_MS) {
			homing_extremo();
			if (t_trasladar) {
				enviar("\r\ntrasladar: homing con la caja; el brazo sale al destino cuando termine");
				r_brazo = 0;
				ir_paso(R_SUBIR);
			} else {
				enviar("\r\ntomar: homing del extremo para subir y reorientar");
				ir_paso(T_SUBIR);
			}
			return 1;
		}
		break;

	/* ------------------------------------------------------------ trasladar */
	case R_SUBIR:
		if ((r = homing_listo()) < 0) {
			return cortar("fallo el homing con la caja (la caja sigue en el gripper)");
		}
		if (!r_brazo) {
			/* El brazo no se mueve hasta que termina el homing con la caja (28/11/2026, a pedido). */
			if (r) {
				const char *error = brazo_ir_libre((float)r_x, (float)r_y);
				if (error != NULL) {
					return cortar(error);
				}
				r_brazo = 1;
				ir_paso(R_SUBIR);		/* el tiempo maximo vuelve a contar para el viaje */
				enviar("\r\ntrasladar: caja arriba; yendo al destino");
				return 1;
			}
			break;
		}
		if (!lazos[0].activo || !lazos[1].activo) {
			return cortar("se apagaron los lazos del brazo (la caja sigue en el gripper)");
		}
		if (r && brazo_quieto()) {
			a_h0 = ext_bajada_mm10();
			if (!bajar_a(a_final)) {
				return cortar("el extremo no arranco a bajar");
			}
			enviar("\r\ntrasladar: en el destino; bajo a dejar la caja");
			ir_paso(R_BAJAR);
			return 1;
		}
		break;

	case R_BAJAR:
		if ((r = ext_llego()) < 0) {
			return cortar("el extremo no pudo bajar a dejar la caja");
		}
		if (r) {
			gripper("0");
			ir_paso(R_SOLTAR);
		}
		break;

	case R_SOLTAR:
		if ((uint32_t)(ms - t_paso_ms) >= TOMAR_SERVO_MS) {
			enviar("\r\ntrasladar: caja dejada; homing para retirarse");
			homing_extremo();
			ir_paso(R_RETIRO);
			return 1;
		}
		break;

	case R_RETIRO:
		if ((r = homing_listo()) < 0) {
			return cortar("fallo el homing al retirarse (la caja ya se dejo)");
		}
		if (r) {
			gripper("180");				/* ya arriba: cierra la garra para terminar */
			ir_paso(T_NADA);
			t_resultado = 1;
			enviar("\r\ntrasladar: listo, garra cerrada");
			return 1;
		}
		break;

	case T_SUBIR:
		if ((r = homing_listo()) < 0) {
			return cortar("fallo el homing final (la caja sigue en el gripper)");
		}
		if (r) {
			ir_paso(T_NADA);
			t_resultado = 1;
			enviar("\r\ntomar: listo, caja tomada");
			return 1;
		}
		break;

	default:
		break;
	}
	return 0;
}

/* ============================================================================== API */

/**
 * @brief Dice si hay una toma en curso.
 * @return 1 si la secuencia esta andando.
 */
int tomar_activo(void)
{
	return t_paso != T_NADA;
}

/**
 * @brief Revisa que se pueda y arranca una toma: el brazo va al punto.
 * @param x punto [mm].
 * @param y punto [mm].
 * @param avanzado 1 = mide con tof1.
 * @param trasladar 1 = despues lleva la caja a r_x, r_y.
 * @param buscar 1 = antes de medir busca el centro de la caja alrededor del punto.
 * @return 1 si arranco; 0 si no (ya respondio el error).
 */
static int arrancar(int x, int y, int avanzado, int trasladar, int buscar)
{
	char resp[160];		/* los errores de lazo_iniciar() pasan de 90 caracteres */

	if (t_paso != T_NADA) {
		enviar("ERROR: ya hay una toma en curso (tomar off para cortarla)\r\n");
		return 0;
	}
	if (ciclo_estado() != EST_MANUAL) {
		enviar("ERROR: solo en manual\r\n");
		return 0;
	}
	if (homing_en_curso() || mot_homing) {
		enviar("ERROR: hay un homing en curso\r\n");
		return 0;
	}
	if (avanzado && !tof_ok[0]) {
		enviar("ERROR: tof1 no esta andando\r\n");
		return 0;
	}
	const char *error = brazo_ir_libre((float)x, (float)y);
	if (error != NULL) {
		snprintf(resp, sizeof(resp), "ERROR: tomar: %s\r\n", error);
		enviar(resp);
		return 0;
	}
	t_avanzado = (uint8_t)avanzado;
	t_trasladar = (uint8_t)trasladar;
	t_buscar = (uint8_t)(buscar && buscar_radio_mm() > 0);
	t_bx = (float)x;
	t_by = (float)y;
	t_evitar.r = 0;
	t_resultado = 0;
	ir_paso(T_IR);
	return 1;
}

/* ================================================================ RUTINAS DEL CICLO */

/**
 * @brief Rutina de toma del ciclo, con el brazo ya en el punto: la de "tomar avanzado" desde
 *        el "mot homing" (mide con tof1, orienta, baja, cierra y se retira con "mot homing").
 *        Como termina lo dice rutina_resultado().
 * Con buscar, antes de medir barre con tof1 buscar_radio_mm() alrededor de (x, y) y la punta
 * va al centro de la caja (buscar.c); con el radio en 0 mide en el punto como antes.
 * @param buscar 1 = busca el centro de la caja alrededor de (x, y).
 * @param x punto de toma [mm].
 * @param y punto de toma [mm].
 * @param evitar circulo que la busqueda no pisa (NULL: ninguno).
 * @return 1 si arranco; 0 si no (rutina_motivo() dice por que).
 */
int rutina_tomar(int buscar, float x, float y, const buscar_zona_t *evitar)
{
	if (t_paso != T_NADA) {
		t_motivo = "ya hay una toma en curso";
		return 0;
	}
	if (!tof_ok[0]) {
		t_motivo = "tof1 no esta andando";
		return 0;
	}
	t_avanzado = 1;
	t_trasladar = 0;
	t_resultado = 0;
	t_buscar = (uint8_t)(buscar && buscar_radio_mm() > 0);
	t_bx = x;
	t_by = y;
	t_evitar.x = evitar ? evitar->x : 0;
	t_evitar.y = evitar ? evitar->y : 0;
	t_evitar.r = evitar ? evitar->r : 0;
	enviar("\r\ntomar: homing del extremo y mido la caja");
	homing_extremo();
	ir_paso(T_HOMING);
	return 1;
}

/**
 * @brief Rutina de dejado del ciclo, con el brazo ya en el punto y el extremo a la altura del
 *        "mot homing": baja a la misma profundidad con que se tomo, abre, se retira con
 *        "mot homing" y cierra la garra (como "trasladar").
 * @return 1 si arranco; 0 si no (rutina_motivo() dice por que).
 */
int rutina_dejar(void)
{
	if (t_paso != T_NADA) {
		t_motivo = "ya hay una toma en curso";
		return 0;
	}
	if (a_final <= 0) {
		t_motivo = "no se sabe a que profundidad se tomo la caja";
		return 0;
	}
	t_trasladar = 1;
	t_resultado = 0;
	a_h0 = ext_bajada_mm10();
	if (!bajar_a(a_final)) {
		t_motivo = "el extremo no arranco a bajar";
		return 0;
	}
	enviar("\r\ndejar: bajo a dejar la caja");
	ir_paso(R_BAJAR);
	return 1;
}

/**
 * @brief Como termino la ultima rutina o comando de toma.
 * @return 0 en curso (o ninguna), 1 bien, -1 error (rutina_motivo()).
 */
int rutina_resultado(void)
{
	return (t_paso != T_NADA) ? 0 : t_resultado;
}

/**
 * @brief Motivo del ultimo error de una rutina.
 * @return texto.
 */
const char *rutina_motivo(void)
{
	return t_motivo;
}

/**
 * @brief Dice si la ultima rutina termino con error solo porque no habia caja (tof1 vio solo
 *        el piso en el primer barrido). El extremo quedo arriba, a la altura del mot homing.
 * @return 1 si fue por eso.
 */
int rutina_sin_caja(void)
{
	return t_paso == T_NADA && t_resultado < 0 && t_motivo == SIN_CAJA;
}

/**
 * @brief Corta la rutina en curso, si hay una (sin avisar como error).
 */
void rutina_cortar(void)
{
	buscar_cortar();
	if (t_paso != T_NADA) {
		ir_paso(T_NADA);
		t_resultado = -1;
		t_motivo = "cortada";
	}
}

/**
 * @brief Giro con que se agarro la ultima caja.
 * @return giro [grados].
 */
int32_t tomar_orientacion(void)
{
	return a_orientacion;
}

/**
 * @brief Profundidad a la que se agarro la ultima caja, desde la altura del homing.
 * @return bajada [mm] (0 si no se agarro ninguna).
 */
int32_t tomar_bajada_mm(void)
{
	return a_final;
}

/**
 * @brief tomar: toma una caja en un punto.
 *
 * - tomar <x> <y>           -> va a (x, y) [mm] y corre la secuencia simple (ver arriba).
 * - tomar avanzado <x> <y>  -> igual, pero mide la caja con tof1 antes de bajar (ver arriba).
 * - tomar buscar <x> <y>    -> avanzado, pero antes busca el centro de la caja en el radio de
 *                              busqueda alrededor de (x, y) (buscar.c).
 * - tomar off               -> corta la secuencia, el brazo y el extremo.
 * - tomar                   -> en que paso va.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_tomar(int argc, const char *const *argv)
{
	static const char *const nombre[] = {
		"nada", "yendo al punto", "homing", "abriendo", "bajando", "cerrando", "subiendo",
		"gripper a 90 para medir", "buscando la caja", "yendo al centro de la caja", "midiendo de frente", "bajando a barrer", "girando al inicio",
		"primer barrido", "acercandose a la caja", "segundo barrido", "girando", "orientando",
		"abriendo", "bajando a agarrar", "subiendo y yendo al destino", "bajando a dejar",
		"soltando", "retirandose",
	};
	char resp[80];
	int x, y;
	int buscar = (argc >= 2 && strcmp(argv[1], "buscar") == 0);
	int avanzado = buscar || (argc >= 2 && strcmp(argv[1], "avanzado") == 0);

	if (argc == 1) {
		snprintf(resp, sizeof(resp), "tomar: %s\r\n", nombre[t_paso]);
		enviar(resp);
		return;
	}
	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		if (t_paso != T_NADA) {
			cortar("cortado por el operador");
			enviar("\r\n");
		} else {
			enviar("tomar: no habia nada en curso\r\n");
		}
		return;
	}
	if (argc != 3 + avanzado || !leer_entero(argv[1 + avanzado], -450, 450, &x)
			|| !leer_entero(argv[2 + avanzado], -450, 450, &y)) {
		enviar("ERROR: uso: tomar [avanzado|buscar] <x> <y> (mm) | tomar off\r\n");
		return;
	}
	if (arrancar(x, y, avanzado, 0, buscar)) {
		snprintf(resp, sizeof(resp), "tomar%s: yendo a (%d, %d) mm\r\n", buscar ? " buscar" : avanzado ? " avanzado" : "", x, y);
		enviar(resp);
	}
}

/**
 * @brief trasladar: lleva una caja de un punto a otro.
 *
 * - trasladar <x1> <y1> <x2> <y2> -> "tomar avanzado" en (x1, y1); terminado el homing con la
 *   caja el brazo va a (x2, y2); al llegar baja a la misma
 *   profundidad con que la agarro (mismo piso), la suelta y se retira con "mot homing".
 * - "tomar off" lo corta y "tomar" dice en que paso va.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_trasladar(int argc, const char *const *argv)
{
	char resp[80];
	int v[4];
	int32_t q1, q2;

	if (argc != 5 || !leer_entero(argv[1], -450, 450, &v[0]) || !leer_entero(argv[2], -450, 450, &v[1])
			|| !leer_entero(argv[3], -450, 450, &v[2]) || !leer_entero(argv[4], -450, 450, &v[3])) {
		enviar("ERROR: uso: trasladar <x1> <y1> <x2> <y2> (mm)\r\n");
		return;
	}
	if (!cin_inversa((float)v[2], (float)v[3], 1, &q1, &q2) && !cin_inversa((float)v[2], (float)v[3], -1, &q1, &q2)) {
		enviar("ERROR: trasladar: el destino esta fuera de alcance o de los limites de los ejes\r\n");
		return;
	}
	if (arrancar(v[0], v[1], 1, 1, 0)) {
		r_x = (int16_t)v[2];
		r_y = (int16_t)v[3];
		snprintf(resp, sizeof(resp), "trasladar: de (%d, %d) a (%d, %d) mm; yendo a tomar\r\n", v[0], v[1], v[2], v[3]);
		enviar(resp);
	}
}

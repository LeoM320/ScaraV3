/**
 * @file    buscar.c
 * @brief   Busqueda del centro de la caja con tof1 alrededor del punto de toma (29/11/2026, a pedido).
 *
 * La caja puede estar corrida del punto A. Antes de los barridos de orientacion de "tomar
 * avanzado" (que miran un circulo de 20 mm alrededor de la punta), con el extremo a la altura
 * del "mot homing", la garra de frente y el gripper a 90 grados, el brazo barre con tof1 el
 * circulo de buscar_radio_mm() (configurable desde la HMI: modo puntual/rastreo en 40015 y radio
 * en 40014; por consola con "ciclo busqueda") alrededor
 * del punto:
 * 1. Primera pasada: filas rectas ("ir", brazo_ir_recta) paralelas al eje x, cada LINEA_MM,
 *    sobre las cuerdas del circulo, alternando el sentido (lo que llega tarde tof1 se cancela).
 *    Cada fila se recorta al tramo alcanzable mas largo con el codo del lado de ahora y sin
 *    entrar al circulo a evitar (la zona de interlock, si no se la tiene tomada).
 * 2. Cada lectura nueva de tof1 se ubica donde estaba el sensor: punta medida por los encoders
 *    (lazos[].anterior) mas los -TOF_X_MM en x del gripper, girado como la garra, y se suma
 *    a una grilla de CELDA_MM.
 * 3. Piso = la mediana de las celdas (la caja ocupa poco del circulo); caja = las celdas al
 *    menos CAJA_MM mas cerca. Se toma la mancha de caja mas grande (las filas van cada dos
 *    celdas: se unen celdas hasta dos filas de distancia) y su centroide es el centro. El cono
 *    de tof1 agranda la mancha parejo para todos lados, asi que no corre el centroide.
 * 4. Segunda pasada: filas intercaladas con las de la primera en un cuadrado de +-REFINA_MM
 *    alrededor de ese centro, que cubre la caja entera aunque asome del circulo. Con las dos
 *    juntas se saca el centro final.
 * Sin mancha (o con el centro a mas de FUERA_MM afuera del radio) es "no hay caja": el ciclo
 * vuelve a buscar mas tarde. La busqueda la lleva tomar.c (paso A_BUSCAR) y, cuando termina,
 * el brazo va al centro con "ir libre".
 */
#include <stdio.h>
#include <string.h>

#include "buscar.h"
#include "sistema.h"
#include "consola.h"
#include "config.h"
#include "brazo.h"
#include "cinematica.h"
#include "extremo.h"
#include "tof.h"

/* ====================================================================== PARAMETROS */

#define BUSCA_FAB_MM	100		///< Radio de busqueda de fabrica [mm].
#define BUSCA_MIN_MM	20		///< Radio minimo [mm].
#define BUSCA_MAX_MM	150		///< Radio maximo [mm] (la grilla esta hecha para este).
#define BUSCA_VIEJO_NO	1		///< cfg.busca_mm "apagada" del primer formato (29/11): cuenta como puntual.
#define BUSCA_PUNTUAL	0x8000	///< Bit de cfg.busca_mm: modo puntual (toma en A sin buscar).
#define BUSCA_RADIO		0x7FFF	///< Bits del radio en cfg.busca_mm (0 = de fabrica).
#define CELDA_MM		10		///< Lado de una celda de la grilla [mm].
#define MARGEN_MM		60		///< La grilla pasa el radio maximo esto (segunda pasada) [mm].
#define LADO			(2 * (BUSCA_MAX_MM + MARGEN_MM) / CELDA_MM)	///< Celdas por lado de la grilla.
#define LINEA_MM		20		///< Distancia entre filas de una pasada [mm] (la caja tiene 30 de ancho).
#define REVISA_MM		5		///< Paso con que se revisa si una fila es alcanzable [mm].
#define LINEA_MIN_MM	10		///< Fila mas corta que vale la pena recorrer [mm].
#define REFINA_MM		55		///< Medio lado del cuadrado de la segunda pasada [mm].
#define VEL_MM_S		40		///< Velocidad de la punta en las filas [mm/s].
#define ACEL_MM_S2		80		///< Aceleracion y frenado en las filas [mm/s2].
#define TOF_X_MM		20.0f	///< tof1 esta a -20 mm en x del centro del gripper [mm].
#define CAJA_MM			15		///< Diferencia minima con el piso para que una celda sea caja [mm].
#define CELDAS_MIN		3		///< Celdas minimas de la mancha para creer que es una caja.
#define FUERA_MM		20		///< El centro puede quedar esto afuera del radio [mm].
#define BUSCA_MAX_MS	240000	///< Tiempo maximo de toda la busqueda [ms].
#define CELDA_LECT_MAX	60		///< Lecturas maximas por celda (c_suma no desborda con 1000 mm).

/* =========================================================================== DATOS */

enum { B_NADA = 0, B_A_FILA, B_FILA };	///< Pasos: yendo al inicio de una fila; recorriendola.

static uint8_t b_paso = B_NADA;			///< Paso actual.
static int8_t b_resultado;				///< 0 en curso o nada, 1 encontro, -1 no.
static uint8_t b_sin_caja;				///< 1 si termino porque no vio caja.
static const char *b_motivo = "";		///< Por que no encontro.
static uint32_t b_ms;					///< Cuando arranco [ms].
static float b_cx, b_cy, b_r;			///< Centro y radio de la busqueda [mm].
static buscar_zona_t b_evitar;			///< Circulo que no se pisa.
static int b_lado;						///< Lado del codo de toda la busqueda.
static uint8_t b_pasada;				///< 1 o 2.
static int b_k, b_k_fin, b_dk;			///< Proxima fila, ultima y sentido en que se recorren.
static float b_y0;						///< y de la fila 0 de la pasada [mm].
static float b_x_min, b_x_max;			///< Segunda pasada: x de las filas [mm].
static int8_t b_sentido = 1;			///< Sentido de la ultima fila (se alterna).
static float b_ini, b_fin, b_fila_y;	///< Fila armada: x de inicio y de fin, y su y [mm].
static uint8_t b_libre;					///< 1 si fue al inicio con "ir libre" (no con recta).
static float b_res_x, b_res_y;			///< Centro encontrado [mm].
static uint32_t b_tof_ms;				///< Ultima lectura de tof1 usada.
static float b_gx0, b_gy0;				///< Esquina de la grilla [mm].
static uint16_t c_suma[LADO * LADO];	///< Suma de lecturas de cada celda [mm].
static uint8_t c_n[LADO * LADO];		///< Lecturas de cada celda.
static uint8_t c_marca[LADO * LADO];	///< Analisis: 0 nada, 1 caja, 2 caja ya contada.
static uint16_t c_cola[LADO * LADO];	///< Analisis: cola para recorrer una mancha.

/* ========================================================================== CONFIG */

/*
 * cfg.busca_mm guarda el radio (bits 0..14; 0 = BUSCA_FAB_MM) y el modo (bit 15: BUSCA_PUNTUAL).
 * El modo va aparte del radio: pasar a puntual y volver a rastreo conserva el radio (30/11/2026,
 * a pedido: opcion "puntual" o "rastreo" en la HMI).
 */

/**
 * @brief Radio de busqueda configurado, aunque el modo sea puntual.
 * @return radio [mm], de BUSCA_MIN_MM a BUSCA_MAX_MM.
 */
uint16_t buscar_radio_cfg(void)
{
	uint16_t r = cfg.busca_mm & BUSCA_RADIO;
	if (r < BUSCA_MIN_MM || r > BUSCA_MAX_MM) {
		return BUSCA_FAB_MM;		/* 0 (de fabrica), el viejo "apagada" o un valor viejo de la flash */
	}
	return r;
}

/**
 * @brief Modo de la busqueda configurado.
 * @return 1 rastreo (recorre el radio alrededor de A); 0 puntual (toma en A).
 */
int buscar_rastreo(void)
{
	return !(cfg.busca_mm & BUSCA_PUNTUAL) && cfg.busca_mm != BUSCA_VIEJO_NO;
}

/**
 * @brief Radio con que se busca en la proxima toma.
 * Es weak: el simulador la reemplaza por 0 (sin busqueda, toma en A como antes).
 * @return radio [mm]; 0 = modo puntual (toma en el punto).
 */
__attribute__((weak)) uint16_t buscar_radio_mm(void)
{
	return buscar_rastreo() ? buscar_radio_cfg() : 0;
}

/**
 * @brief Cambia el radio de la busqueda (se graba con config_guardar_luego()). No toca el modo.
 * @param mm radio [mm]: 0 pasa a modo puntual (como antes); si no, de BUSCA_MIN_MM a BUSCA_MAX_MM.
 * @return 1 si se acepto.
 */
int buscar_poner_radio(uint16_t mm)
{
	if (mm == 0) {
		return buscar_poner_modo(0);
	}
	if (mm < BUSCA_MIN_MM || mm > BUSCA_MAX_MM) {
		return 0;
	}
	cfg.busca_mm = (uint16_t)((buscar_rastreo() ? 0 : BUSCA_PUNTUAL) | mm);
	return 1;
}

/**
 * @brief Cambia el modo de la busqueda (se graba con config_guardar_luego()). Conserva el radio.
 * @param rastreo 1 rastreo (recorre el radio alrededor de A); 0 puntual (toma en A).
 * @return 1 si se acepto.
 */
int buscar_poner_modo(int rastreo)
{
	if (rastreo != 0 && rastreo != 1) {
		return 0;
	}
	cfg.busca_mm = (uint16_t)((rastreo ? 0 : BUSCA_PUNTUAL) | buscar_radio_cfg());
	return 1;
}

/* =========================================================================== AYUDAS */

/**
 * @brief Parte entera hacia abajo (tambien con negativos).
 * @param v valor.
 * @return el entero mas grande que no pasa de v.
 */
static int entero_abajo(float v)
{
	int i = (int)v;
	return ((float)i > v) ? i - 1 : i;
}

/**
 * @brief Corta la busqueda sin caja o con un error.
 * @param motivo por que.
 * @param sin_caja 1 si es "no hay caja".
 * @return 0.
 */
static int terminar_mal(const char *motivo, int sin_caja)
{
	brazo_detener();
	b_paso = B_NADA;
	b_resultado = -1;
	b_motivo = motivo;
	b_sin_caja = (uint8_t)sin_caja;
	return 0;
}

/**
 * @brief Dice si la punta puede pasar por un punto: al alcance con el codo de la busqueda y
 *        afuera del circulo a evitar.
 * @param x punto [mm].
 * @param y punto [mm].
 * @return 1 si puede.
 */
static int punto_ok(float x, float y)
{
	int32_t q1, q2;
	if (!cin_inversa(x, y, b_lado, &q1, &q2)) {
		return 0;
	}
	if (b_evitar.r > 0) {
		float dx = x - b_evitar.x, dy = y - b_evitar.y;
		if (dx * dx + dy * dy < b_evitar.r * b_evitar.r) {
			return 0;
		}
	}
	return 1;
}

/**
 * @brief Arma la fila k de la pasada: el tramo alcanzable mas largo, en el sentido contrario
 *        al de la fila anterior.
 * @param k fila.
 * @return 1 si hay tramo para recorrer.
 */
static int fila_armar(int k)
{
	float y = b_y0 + (float)k * LINEA_MM;
	float xa, xb;
	if (b_pasada == 1) {
		float dy = y - b_cy;
		float h2 = b_r * b_r - dy * dy;
		if (h2 <= 0) {
			return 0;
		}
		float h = raiz(h2);
		xa = b_cx - h;
		xb = b_cx + h;
	} else {
		xa = b_x_min;
		xb = b_x_max;
	}

	float mejor = -1, mejor_a = 0, mejor_b = 0, tramo_a = 0, antes = xa;
	int en_tramo = 0;
	int n = (int)((xb - xa) / REVISA_MM);
	for (int i = 0; i <= n + 1; i++) {
		float x = (i > n) ? xb : xa + (float)i * REVISA_MM;
		int ok = punto_ok(x, y);
		if (ok && !en_tramo) {
			en_tramo = 1;
			tramo_a = x;
		}
		float tramo_b = ok ? x : antes;
		if (en_tramo && (!ok || i > n)) {
			en_tramo = 0;
			if (tramo_b - tramo_a > mejor) {
				mejor = tramo_b - tramo_a;
				mejor_a = tramo_a;
				mejor_b = tramo_b;
			}
		}
		antes = x;
	}
	if (mejor < LINEA_MIN_MM) {
		return 0;
	}
	b_sentido = (int8_t)-b_sentido;
	b_ini = (b_sentido > 0) ? mejor_a : mejor_b;
	b_fin = (b_sentido > 0) ? mejor_b : mejor_a;
	b_fila_y = y;
	return 1;
}

/**
 * @brief Busca la proxima fila de la pasada que tenga tramo.
 * @return 1 si hay una (queda armada); 0 si se termino la pasada.
 */
static int fila_siguiente(void)
{
	while ((b_dk > 0) ? (b_k <= b_k_fin) : (b_k >= b_k_fin)) {
		int k = b_k;
		b_k += b_dk;
		if (fila_armar(k)) {
			return 1;
		}
	}
	return 0;
}

/**
 * @brief Lleva la punta al inicio de la fila armada: en recta si se puede; si no, "ir libre".
 * @return NULL si arranco; si no, el motivo.
 */
static const char *ir_inicio(void)
{
	b_libre = 0;
	if (brazo_ir_recta(b_ini, b_fila_y, VEL_MM_S, ACEL_MM_S2) == NULL) {
		return NULL;
	}
	b_libre = 1;
	return brazo_ir_libre(b_ini, b_fila_y);
}

/**
 * @brief Dice si termino el movimiento en curso (la recta, o el "ir libre" al inicio).
 * @return 1 si termino.
 */
static int movimiento_listo(void)
{
	return b_libre ? brazo_quieto() : !tray.activo;
}

/**
 * @brief Suma la lectura nueva de tof1 (si hay) a la celda donde estaba el sensor.
 */
static void muestrear(void)
{
	if (tof_ms[0] == b_tof_ms) {
		return;
	}
	b_tof_ms = tof_ms[0];
	uint16_t d = tof_mm[0];
	if (d < 30 || d > 1000) {
		return;					/* fuera de rango (TOF_FUERA) o pegado */
	}
	int32_t q0 = lazos[0].anterior, q1 = lazos[1].anterior;
	float x, y;
	cin_directa(q0, q1, &x, &y);
	/* Eje x del gripper: el antebrazo (t1 + t2) menos el giro de la garra (+ horario), - 90. */
	float gx = cin_angulo(0, q0) + cin_angulo(1, q1) - ext_giro_grados() * PI_F / 180.0f - PI_F / 2;
	float tx = x - TOF_X_MM * coseno(gx) - b_gx0;
	float ty = y - TOF_X_MM * seno(gx) - b_gy0;
	if (tx < 0 || ty < 0) {
		return;
	}
	int ix = (int)(tx / CELDA_MM), iy = (int)(ty / CELDA_MM);
	if (ix >= LADO || iy >= LADO) {
		return;
	}
	int i = iy * LADO + ix;
	if (c_n[i] < CELDA_LECT_MAX) {
		c_suma[i] += d;
		c_n[i]++;
	}
}

/**
 * @brief Busca la caja en la grilla: piso, celdas de caja y la mancha mas grande.
 * @param celdas donde deja las celdas de la mancha.
 * @param piso donde deja la lectura del piso [mm].
 * @param caja donde deja la lectura promedio de la mancha [mm].
 * @return 1 si hay caja (b_res_x, b_res_y quedan en su centro); 0 si no (b_motivo).
 */
static int analizar(int *celdas, int32_t *piso, int32_t *caja)
{
	uint16_t hist[256];
	int total = 0;

	/* Piso: la mediana de las celdas, de a 4 mm. */
	memset(hist, 0, sizeof(hist));
	for (int i = 0; i < LADO * LADO; i++) {
		if (c_n[i]) {
			int b = (c_suma[i] / c_n[i]) / 4;
			hist[(b > 255) ? 255 : b]++;
			total++;
		}
	}
	*celdas = 0;
	*piso = 0;
	*caja = 0;
	if (total < 10) {
		b_motivo = "tof1 casi no dio lecturas en la busqueda";
		return 0;
	}
	int acum = 0, b = 0;
	while (b < 255 && (acum += hist[b]) < total / 2) {
		b++;
	}
	*piso = b * 4 + 2;

	/* Celdas de caja y mancha mas grande (las filas de una pasada van cada dos celdas). */
	for (int i = 0; i < LADO * LADO; i++) {
		c_marca[i] = (c_n[i] && (int32_t)(c_suma[i] / c_n[i]) + CAJA_MM <= *piso) ? 1 : 0;
	}
	int mejor = 0;
	float mejor_x = 0, mejor_y = 0;
	uint32_t mejor_mm = 0;
	for (int i = 0; i < LADO * LADO; i++) {
		if (c_marca[i] != 1) {
			continue;
		}
		int cab = 0, fin = 0, n = 0;
		uint32_t sx = 0, sy = 0, smm = 0;
		c_marca[i] = 2;
		c_cola[fin++] = (uint16_t)i;
		while (cab < fin) {
			int j = c_cola[cab++];
			int jx = j % LADO, jy = j / LADO;
			n++;
			sx += jx;
			sy += jy;
			smm += c_suma[j] / c_n[j];
			for (int dy = -2; dy <= 2; dy++) {
				for (int dx = -1; dx <= 1; dx++) {
					int vx = jx + dx, vy = jy + dy;
					if (vx < 0 || vy < 0 || vx >= LADO || vy >= LADO) {
						continue;
					}
					int v = vy * LADO + vx;
					if (c_marca[v] == 1) {
						c_marca[v] = 2;
						c_cola[fin++] = (uint16_t)v;
					}
				}
			}
		}
		if (n > mejor) {
			mejor = n;
			mejor_x = (float)sx / n;
			mejor_y = (float)sy / n;
			mejor_mm = smm / n;
		}
	}
	*celdas = mejor;
	*caja = (int32_t)mejor_mm;
	if (mejor < CELDAS_MIN) {
		b_motivo = "tof1 solo ve el piso alrededor del punto: no hay caja";
		return 0;
	}
	b_res_x = b_gx0 + (mejor_x + 0.5f) * CELDA_MM;
	b_res_y = b_gy0 + (mejor_y + 0.5f) * CELDA_MM;
	return 1;
}

/**
 * @brief Termino una pasada: analiza y arranca la segunda o da el resultado.
 * @return 1 (escribe en la consola).
 */
static int fin_pasada(void)
{
	char resp[160];
	int celdas;
	int32_t piso, caja;

	if (!analizar(&celdas, &piso, &caja)) {
		terminar_mal(b_motivo, celdas < CELDAS_MIN && piso != 0);
		return 1;
	}
	float dx = b_res_x - b_cx, dy = b_res_y - b_cy;
	int dist = (int)raiz(dx * dx + dy * dy);

	if (b_pasada == 1) {
		snprintf(resp, sizeof(resp), "\r\nbuscar: pasada 1: caja cerca de (%d, %d) mm, a %d mm del punto (%d celdas, piso %ld mm, caja %ld mm); la repaso",
				 (int)b_res_x, (int)b_res_y, dist, celdas, (long)piso, (long)caja);
		enviar(resp);
		/* Segunda pasada: filas intercaladas con las de la primera, alrededor de la mancha. */
		b_pasada = 2;
		b_y0 = b_cy + LINEA_MM / 2.0f;
		b_x_min = b_res_x - REFINA_MM;
		b_x_max = b_res_x + REFINA_MM;
		int k_a = -entero_abajo(-(b_res_y - REFINA_MM - b_y0) / LINEA_MM);	/* hacia arriba */
		int k_b = entero_abajo((b_res_y + REFINA_MM - b_y0) / LINEA_MM);
		float y_ahora = b_fila_y;
		if (y_ahora > b_res_y) {		/* empieza por la punta mas cerca de donde quedo */
			b_k = k_b;
			b_k_fin = k_a;
			b_dk = -1;
		} else {
			b_k = k_a;
			b_k_fin = k_b;
			b_dk = 1;
		}
		if (fila_siguiente()) {
			const char *error = ir_inicio();
			if (error != NULL) {
				terminar_mal(error, 0);
				return 1;
			}
			b_paso = B_A_FILA;
			return 1;
		}
		/* No hay filas para repasar: queda la primera. */
	}

	if (dist > (int)b_r + FUERA_MM) {
		snprintf(resp, sizeof(resp), "\r\nbuscar: la caja esta en (%d, %d) mm, a %d mm del punto: fuera del radio de %d mm",
				 (int)b_res_x, (int)b_res_y, dist, (int)b_r);
		enviar(resp);
		terminar_mal("la caja esta fuera del radio de busqueda", 1);
		return 1;
	}
	b_paso = B_NADA;
	b_resultado = 1;
	snprintf(resp, sizeof(resp), "\r\nbuscar: centro de la caja en (%d, %d) mm, a %d mm del punto (%d celdas, piso %ld mm, caja %ld mm, %lu s)",
			 (int)b_res_x, (int)b_res_y, dist, celdas, (long)piso, (long)caja, (unsigned long)((ms - b_ms) / 1000));
	enviar(resp);
	return 1;
}

/* ============================================================================== API */

/**
 * @brief Arranca la busqueda alrededor de un punto. Necesita los lazos del brazo encendidos,
 *        el extremo a la altura del "mot homing" y el gripper sin tapar a tof1.
 * @param x centro [mm].
 * @param y centro [mm].
 * @param evitar circulo que no se pisa (NULL o r = 0: ninguno).
 * @return NULL si arranco; si no, el motivo.
 */
const char *buscar_empezar(float x, float y, const buscar_zona_t *evitar)
{
	char resp[120];

	b_paso = B_NADA;
	b_resultado = 0;
	b_sin_caja = 0;
	if (!tof_ok[0]) {
		return "tof1 no esta andando";
	}
	if (!lazos[0].activo || !lazos[1].activo) {
		return "los lazos del brazo estan apagados";
	}
	b_r = (float)buscar_radio_mm();
	if (b_r <= 0) {
		return "la busqueda esta apagada (radio 0)";
	}
	b_cx = x;
	b_cy = y;
	b_evitar.x = evitar ? evitar->x : 0;
	b_evitar.y = evitar ? evitar->y : 0;
	b_evitar.r = evitar ? evitar->r : 0;
	b_lado = (cin_angulo(1, lazos[1].ref) >= 0) ? 1 : -1;
	b_gx0 = x - (BUSCA_MAX_MM + MARGEN_MM);
	b_gy0 = y - (BUSCA_MAX_MM + MARGEN_MM);
	memset(c_suma, 0, sizeof(c_suma));
	memset(c_n, 0, sizeof(c_n));

	/* Primera pasada: filas sobre las cuerdas del circulo, de abajo hacia arriba. */
	b_pasada = 1;
	b_y0 = y;
	int k = (int)((b_r - 1) / LINEA_MM);
	b_k = -k;
	b_k_fin = k;
	b_dk = 1;
	b_sentido = -1;
	if (!fila_siguiente()) {
		return "no hay por donde barrer alrededor del punto";
	}
	const char *error = ir_inicio();
	if (error != NULL) {
		return error;
	}
	b_tof_ms = tof_ms[0];
	b_ms = ms;
	b_paso = B_A_FILA;
	snprintf(resp, sizeof(resp), "\r\nbuscar: barro con tof1 %d mm alrededor de (%d, %d) mm, filas cada %d mm",
			 (int)b_r, (int)x, (int)y, LINEA_MM);
	enviar(resp);
	return NULL;
}

/**
 * @brief Avanza la busqueda. La llama tomar.c en cada pasada mientras esta en A_BUSCAR.
 * @return 1 si escribio en la consola.
 */
int buscar_actualizar(void)
{
	if (b_paso == B_NADA) {
		return 0;
	}
	muestrear();
	if ((uint32_t)(ms - b_ms) > BUSCA_MAX_MS) {
		return terminar_mal("la busqueda tardo demasiado", 0);
	}
	if (!lazos[0].activo || !lazos[1].activo) {
		return terminar_mal("se apagaron los lazos del brazo", 0);
	}
	if (!movimiento_listo()) {
		return 0;
	}
	if (b_paso == B_A_FILA) {
		const char *error = brazo_ir_recta(b_fin, b_fila_y, VEL_MM_S, ACEL_MM_S2);
		if (error != NULL) {
			return terminar_mal(error, 0);
		}
		b_libre = 0;
		b_paso = B_FILA;
		return 0;
	}
	/* Termino la fila: la que sigue o el fin de la pasada. */
	if (fila_siguiente()) {
		const char *error = ir_inicio();
		if (error != NULL) {
			return terminar_mal(error, 0);
		}
		b_paso = B_A_FILA;
		return 0;
	}
	return fin_pasada();
}

/**
 * @brief Como termino la busqueda.
 * @return 0 en curso (o sin busqueda); 1 encontro la caja; -1 no (buscar_motivo()).
 */
int buscar_resultado(void)
{
	return b_resultado;
}

/**
 * @brief Dice si la ultima busqueda termino porque no hay caja (no por un error).
 * @return 1 si no habia caja.
 */
int buscar_sin_caja(void)
{
	return b_resultado < 0 && b_sin_caja;
}

/**
 * @brief Por que no encontro la caja.
 * @return texto.
 */
const char *buscar_motivo(void)
{
	return b_motivo;
}

/**
 * @brief Centro de la caja de la ultima busqueda que la encontro.
 * @param x donde se deja [mm].
 * @param y donde se deja [mm].
 */
void buscar_centro(float *x, float *y)
{
	*x = b_res_x;
	*y = b_res_y;
}

/**
 * @brief Corta la busqueda (sin tocar el brazo: lo frena quien la corta).
 */
void buscar_cortar(void)
{
	if (b_paso != B_NADA) {
		b_paso = B_NADA;
		b_resultado = -1;
		b_motivo = "cortada";
	}
}

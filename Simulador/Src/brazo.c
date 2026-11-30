/**
 * @file    brazo.c
 * @brief   Brazo: servos, encoders AS5600, lazos de hombro y codo, recorridos y homing.
 *
 * Servos en TIM3 (50 Hz, 1 us por cuenta): hombro PA6 (CH1), codo PA7 (CH2), gripper PB0 (CH3).
 * Encoders: AS5600 del hombro en I2C1 y del codo en I2C2.
 *
 * Organizacion: datos, servos, encoders, modelo del lazo, recta ("ir"), lazos, homing,
 * recorridos (API que usa el ciclo) y comandos de la consola.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "brazo.h"
#include "sim.h"
#include "sistema.h"
#include "i2c.h"
#include "consola.h"
#include "cinematica.h"
#include "seguridad.h"

/* Articulaciones con encoder y final de carrera: [0] hombro, [1] codo. */
I2C_TypeDef *const pote_bus[2] = {I2C1, I2C2};			///< I2C de cada encoder AS5600.
const char *const pote_nombre[2] = {"hombro", "codo"};	///< Nombre en los comandos.
/**
 * @brief Lectura cruda (0..4095) que se toma como 0 grados: el final de carrera.
 *
 * Medidos con homing el 10/11/2026, despues de reacomodar los motores y girar el iman del
 * hombro: hombro 3865 a 3871, codo 2146 a 2150 (1 cuenta = 0,09 grados). El hombro queda
 * cerca de la vuelta del sensor:
 * al alejarse del final pasa por 4095 -> 0, y pote_decimas() lo resuelve. Si se desarma un
 * eje, hacer homing y copiar aca lo que avisa "fin <nombre>: cero en raw=...".
 */
/* 19/11/2026: ceros en los switches nuevos (PCF8574), con "pote cero" y el brazo apoyado
 * en cada final. Antes: 550 y 3940 (servos en 0, 16/11); 2777 y 2573 el 15/11. */
uint16_t pote_cero[2] = {670, 4064};
uint8_t pote_con_cero[2] = {1, 1};	///< 1 si el cero vale (0 solo mientras el homing lo busca).

/**
 * @brief Signo de la lectura de cada encoder, para que el angulo crezca positivo al
 *        alejarse del final de carrera.
 *
 * El hombro sale de su final girando antihorario y el sensor ya lo lee positivo (+1).
 * El codo sale de su final girando horario y el sensor lo lee negativo: se invierte (-1).
 */
static const int8_t pote_signo[2] = {1, -1};

#define HOMING_SALIDA	500	///< Angulo donde queda el eje al terminar el homing [centesimas de grado].
#define HOMING_SALIDA_MAX 2000	///< Hasta donde sube buscando que el final se suelte [centesimas de grado].

#define TRAY_EJE_MAX 3000	///< Velocidad maxima de cada eje durante "ir" [centesimas de grado/s].
#define TRAY_PUNTOS	100		///< Puntos en que se revisa la recta antes de arrancar.

#define HOMING_TOLERANCIA 100	///< Distancia maxima [decimas de grado] entre el cero nuevo y el guardado.
/** Tope de la correccion lenta (integ) [centesimas de grado]. Era 300: con el hombro
 *  levantando el brazo a ~28 grados el servo cede y hacen falta ~6 grados por encima del
 *  modelo; con +-3 quedaba 1,2 grados corto. */
#define LAZO_INTEG_MAX 800
/** Ciclos de 20 ms que la correccion lenta sigue sumando despues de llegar (100 = 2 s). Con
 *  1 s el hombro seguia acomodandose despues y quedaba 1,5 a 2 grados corrido. */
#define LAZO_ASENTAR 100

/* Modo simple de posicionamiento (lazo_simple = 1): en marcha el servo sigue la rampa solo
 * con el modelo; al llegar se mide y se corrige de a pasos hasta quedar en el objetivo. */
#define APROX_TOL 30		///< Error aceptado al llegar [centesimas de grado]: 0,3 grados.
#define APROX_PASO_MAX 50	///< Correccion maxima por paso [centesimas de grado]: 0,5 grados.
#define APROX_ESPERA 5		///< Ciclos de 20 ms entre pasos, para que el servo llegue (100 ms).
#define APROX_PASOS_MAX 30	///< Pasos maximos; despues se queda donde esta (3 s).
#define APROX_REARME 60		///< Ya listo, si el error pasa esto vuelve a corregir [centesimas de grado]: 0,6
							///< grados (el doble de APROX_TOL: el rozamiento no lo hace oscilar).
static uint8_t lazo_simple = 1;	///< 1 = modo simple; 0 = el lazo con correccion en marcha (el anterior).

/**
 * @brief Estado del homing de cada eje: 0 sin homing, 1 buscando el final (el servo baja a
 *        5 grados/s), 2 tocado (espera el cero), 3 saliendo con el lazo hasta 5 grados (o
 *        mas, hasta que se suelte el final), 4 abriendose (arranco con el final pulsado: el
 *        servo sube hasta soltarlo y HOMING_ABRE mas, y despues busca como en 1).
 *
 * Mientras no es 0, el SysTick no hace parada de emergencia con el final de ese eje.
 */
volatile uint8_t homing[2] = {0, 0};
static uint16_t homing_cuenta[2] = {0, 0};	///< Ciclos de 20 ms en el estado actual (para los plazos).
#define HOMING_ABRE 30		///< Cuanto sigue subiendo el servo despues de soltar el final [decimas de grado].
#define HOMING_ABRE_MAX 300	///< Cuanto puede subir el servo sin que se suelte el final [decimas de grado].
#define HOMING_PASO_RAPIDO 4	///< Paso de la busqueda rapida [decimas de grado cada 20 ms]: 20 grados/s.
/** 1 = busqueda rapida: al tocar el final no pone el cero, se abre y lo busca a 5 grados/s. */
uint8_t homing_rapido[2] = {0, 0};
uint8_t homing_cero[2] = {0, 0};		///< 1 cuando el homing ya acepto el cero nuevo.
static uint8_t homing_hombro_despues = 0;	///< 1 = "homing" de los dos: el hombro arranca cuando el codo termina (bien o con error).
static uint32_t homing_ultimo = 0;		///< Instante [ms] del ultimo ciclo del homing.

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
 * - Hombro desde 350 us: con los motores reacomodados, con 400 us el final quedaba en servo
 *   0,1 bajando (sin margen). Con 350 queda en 4,2.
 * - Codo hasta 2650 us (invertido: 0 grados = us_max): con 2560 el final quedaba en servo
 *   -3,0, fuera de alcance. Con 2650 queda en 4,7. (19/11/2026: con 2700 el codo no bajaba
 *   mas que con 2650, frenado por un tope: se dejo 2650.)
 * La relacion de cada lazo (b, g) se midio con 400-2500 y 500-2560 us y se paso a estos
 * pulsos (el cambio es lineal: mismo pulso, otro angulo). Si se cambian, hay que pasarla de
 * nuevo o medirla.
 */
#define SERVOS_CCER (TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E)	///< Los tres servos (TIM3 CH1..CH3).

servo_t servos[3] = {
	{"hombro",  TIM3, &TIM3->CCR1, TIM_CCER_CC1E, 350, 2500, 0, 0, 0},
	{"codo",    TIM3, &TIM3->CCR2, TIM_CCER_CC2E, 500, 2650, 0, 0, 1},
	{"gripper", TIM3, &TIM3->CCR3, TIM_CCER_CC3E, 500, 2500, 0, 0, 0},
};

/**
 * @brief Lazos del hombro [0] y del codo [1], apagados al arrancar. Velocidad de fabrica
 *        10 grados/s: con eslabones de 20 cm, la punta va a unos 7 cm/s por eje.
 *
 * El servo sale de la tabla lazo_tabla (ver lazo_modelo); b y g son la recta que mejor la
 * aproxima y se usan solo para pasar grados de servo a grados de articulacion al arrancar.
 * Medido el 16/11/2026 a la tarde, dos barridos por eje (a la manana el codo daba b = -0,39:
 * se corrio despues de una oscilacion fuerte):
 * - hombro: servo = 0,902 x angulo + 0,03; juego (bajando - subiendo) de 2 a 6 grados de
 *   articulacion, promedio 4: juego = 1,8 grados de servo para cada lado.
 * - codo:   servo = 0,895 x angulo + 7,3; juego de 1 a 3,5, promedio 2,5: juego = 1,1.
 *   En servo 0 (pulso 2650 us, invertido) el codo no repite la posicion: no mandarlo debajo
 *   de ~5 grados.
 * (Anteriores: 15/11 hombro 0,9528 / -0,98, codo 0,8901 / 6,72; 10/11 hombro 0,9701 / 7,93,
 * codo 0,9096 / 6,85.)
 * El 16/11 a la noche, con la tabla de 0 a 160 de servo: hombro servo = 0,9158 x angulo
 * - 3,35; codo servo = 0,9094 x angulo + 4,11.
 * Maximos: 180 en los dos (el encoder lee de -90 a 270, ver pote_decimas). La tabla llega
 * a servo 160 (hombro 178, codo 172 grados); mas arriba sigue con la pendiente del ultimo
 * tramo. Sin finales de carrera nada corta si el brazo pega contra un tope: lo cuida el
 * operador.
 * Juego: el del barrido incluye el atraso del brazo moviendose a 10 grados/s y al llegar lo
 * sobrecompensa. Ver README (ajuste de juego, p y k).
 * Dither apagado (1 grado casi no cambio nada).
 * Ajuste del 16/11/2026 para ir rapido (vel 50) con "mover": 5 movimientos de 20 a 70
 * grados con los dos ejes juntos, cada valor dos o mas veces.
 * - km = 0 en los dos (sin correccion lenta en marcha): en el hombro, con km = 5 se pasaba
 *   de 5 a 14 grados y a veces quedaba oscilando +-7; con km = 0, de 1,5 a 3,4 y nunca
 *   oscilo. En el codo bajo el sobrepaso de 2,5 a 0,9 grados.
 * - Hombro p = 3: con 5 y 8 a veces oscilaba; con 2 llega mas atrasado.
 * - Hombro acel 60: con 100 se pasa de 4 a 19 grados (el brazo entero tiene mucha inercia).
 * - Codo p = 15, k = 10, acel 100.
 * Resultado: hombro llega con 1,5 a 3 grados de sobrepaso y 3,5 grados rms de atraso en
 * marcha; codo con ~1 grado de sobrepaso y 1,3 rms.
 * Despues, con la tabla, se priorizo ir recto y despacio ("ir" a 15 mm/s por un
 * cuadrilatero de (271,204) (374,114) (121,372) (-12,339), dos vueltas por valor):
 * - km = 1 en los dos: punta a 5,0-5,2 mm rms y 15-16 mm de maximo; con km = 0, 7,3-7,7
 *   rms y 19-20 de maximo. Con km = 5 o 10 oscilaba 30-40 grados: no subirlo de 2.
 * - Hombro k = 5 (con 10 a veces quedaba oscilando al llegar), juego 1,8; codo juego 1,1.
 * - vel 30 (el usuario prefiere lento); los maximos de la punta salen al arrancar cada lado,
 *   cuando el hombro cambia de sentido y se atrasa por el juego (1,5 a 3 grados).
 * (Ajuste anterior, 11/11, con "ir" a 30 mm/s: hombro p 5, codo p 15, k 10 en los dos.)
 */
lazo_t lazos[2] = {
	{.activo = 0, .b = 396, .g = 9593, .max = 15000, .vel = 30, .acel = 60, .escala = 1, .k = 5, .km = 1, .p = 3,
	 .juego = 180, .dither = 0},
	{.activo = 0, .b = 380, .g = 9374, .max = 16500, .vel = 30, .acel = 100, .escala = 1, .k = 10, .km = 1, .p = 15,
	 .juego = 110, .dither = 0},
};
static uint32_t lazo_ultimo = 0;	///< Instante [ms] del ultimo ciclo de los lazos.
static uint16_t lazo_suave = 150;	///< Constante de tiempo de cada etapa del suavizado en S [ms]; 0 = sin suavizar.
static uint8_t lazo_log = 0;		///< 1 = cada ciclo de un lazo activo imprime una linea "L,..." para analizar.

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
void servo_aplicar(servo_t *s)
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

/*
 * Rampa del comando "servo <nombre> <angulo>": en vez de saltar al angulo, el servo va con
 * perfil trapezoidal (acelera, va a servo_vel y frena) para no dar golpes al brazo.
 */
/* Con 10 grados/s el servo avanza como mucho 0,2 grados por pulso (cada 20 ms); al arrancar
 * y al frenar, de a 0,008 grados mas por pulso. */
static uint8_t servo_vel = 10;		///< Velocidad maxima de la rampa [grados/s].
static uint8_t servo_acel = 20;		///< Aceleracion y frenado de la rampa [grados/s2].
static uint8_t srv_rampa[3];		///< 1 mientras el servo va hacia srv_obj.
static uint16_t srv_obj[3];			///< Angulo pedido [decimas de grado].
static float srv_pos[3];			///< Angulo actual de la rampa [decimas de grado].
static float srv_v[3];				///< Velocidad actual de la rampa [decimas por ciclo de 20 ms].
#define SERVO_CORTE_MS 3000			///< Con "servo <nombre> <angulo>", el PWM se apaga este tiempo despues de llegar [ms].
#define GRIPPER_CORTE_MS 1500		///< Lo mismo para el gripper [ms]: llega en menos de 1 s, y trabado contra la
									///< caja o un tope se calentaba con 3 s (29/11/2026). La caja se sostiene sin PWM.
static uint8_t srv_corte[3];		///< 1 = lo movio el comando servo: se apaga solo al llegar + SERVO_CORTE_MS.
static uint32_t srv_llego[3];		///< Instante [ms] en que termino su rampa (el gripper: en que se movio).

/**
 * @brief Un ciclo (20 ms) de la rampa de los servos movidos con "servo <nombre> <angulo>".
 *
 * Misma rampa que la del lazo: si la distancia para frenar (v^2 / 2a) ya alcanza lo que
 * falta, frena; si no, acelera hasta servo_vel. En decimas por ciclo de 20 ms:
 * vel grados/s -> 0,2 x vel;  acel grados/s2 -> 10 x 0,02 x 0,02 x acel = 0,004 x acel.
 * Se corta sola si el servo se apago (servo off, parada) o si lo tomo el lazo o el homing.
 * La llama lazo_actualizar(), que corre cada 20 ms en el loop y en los comandos "live".
 */
static void servo_rampa_ciclo(void)
{
	for (int i = 0; i < 3; i++) {
		if (!srv_rampa[i]) {
			continue;
		}
		if (!servos[i].activo || (i < 2 && (lazos[i].activo || homing[i]))) {
			srv_rampa[i] = 0;
			continue;
		}
		float paso = 0.2f * servo_vel;
		float a = 0.004f * servo_acel;
		float falta = (float)srv_obj[i] - srv_pos[i];
		float s = (falta > 0) ? 1.0f : -1.0f;
		float falta_abs = falta * s;
		float v_abs = (srv_v[i] < 0) ? -srv_v[i] : srv_v[i];
		if (falta_abs < 0.5f && v_abs <= a) {
			srv_pos[i] = srv_obj[i];		/* llego */
			srv_v[i] = 0;
			srv_rampa[i] = 0;
		} else {
			if (srv_v[i] * s < 0 || srv_v[i] * srv_v[i] / (2 * a) < falta_abs) {
				srv_v[i] += s * a;			/* acelerar hacia el objetivo (o frenar si iba al reves) */
				if (srv_v[i] > paso) {
					srv_v[i] = paso;
				} else if (srv_v[i] < -paso) {
					srv_v[i] = -paso;
				}
			} else {
				srv_v[i] -= s * a;			/* frenar para llegar justo */
				if (srv_v[i] * s < a) {
					srv_v[i] = s * a;		/* no frenar del todo antes de llegar */
				}
			}
			srv_pos[i] += srv_v[i];
			if ((srv_obj[i] - srv_pos[i]) * s < 0) {
				srv_pos[i] = srv_obj[i];	/* se paso por redondeo */
				srv_v[i] = 0;
				srv_rampa[i] = 0;
			}
		}
		servos[i].decimas = (uint16_t)(srv_pos[i] + 0.5f);
		servo_aplicar(&servos[i]);
	}
}

/**
 * @brief Apaga el PWM de los servos movidos con "servo <nombre> <angulo>" cuando pasaron
 *        SERVO_CORTE_MS desde que llegaron, para que no queden haciendo fuerza.
 *
 * Mientras siguen en rampa el tiempo no corre. Si el servo se apago por otro lado, lo tomo
 * el lazo o el homing, o alguien le cambio el angulo, no se toca: deja de ser del comando
 * servo.
 * La llama lazo_actualizar() cada 20 ms.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int servo_corte_revisar(void)
{
	char resp[48];
	int aviso = 0;
	for (int i = 0; i < 3; i++) {
		if (!srv_corte[i]) {
			continue;
		}
		if (!servos[i].activo || (i < 2 && (lazos[i].activo || homing[i]))) {
			srv_corte[i] = 0;
			continue;
		}
		if (srv_rampa[i]) {
			srv_llego[i] = ms;
			continue;
		}
		if (servos[i].decimas != srv_obj[i]) {
			srv_corte[i] = 0;		/* lo movio otro (por ejemplo, la garra del ciclo) */
			continue;
		}
		if ((uint32_t)(ms - srv_llego[i]) >= ((i == SERVO_GRIPPER) ? GRIPPER_CORTE_MS : SERVO_CORTE_MS)) {
			servo_apagar(i);
			srv_corte[i] = 0;
			snprintf(resp, sizeof(resp), "\r\nservo %s: PWM apagado", servos[i].nombre);
			enviar(resp);
			aviso = 1;
		}
	}
	return aviso;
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
int as5600_leer(I2C_TypeDef *bus, uint16_t *raw, const char **iman)
{
	/* SIMULADOR: el encoder es el del modelo (sim.c). */
	return sim_as5600((bus == pote_bus[0]) ? 0 : 1, raw, iman);
#if 0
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
#endif
}

/**
 * @brief Angulo de un encoder respecto de su cero, en decimas de grado.
 *
 * La diferencia con el cero se lleva a una vuelta, de -90.0 a +270.0 grados (ya con
 * pote_signo, positivo al alejarse del final de carrera). Los ejes van de 0 a 180: asi la
 * vuelta del encoder cae del lado del final, lejos del recorrido. (Con -180..180, cerca de
 * 180 el lazo podia leer -180 y el servo saltar.)
 * @param i encoder: 0 = hombro, 1 = codo.
 * @param raw lectura cruda del sensor (0..4095).
 * @return angulo relativo en decimas de grado.
 */
int32_t pote_decimas(int i, uint16_t raw)
{
	int32_t cuentas = (int32_t)raw - pote_cero[i];
	if (cuentas >= 2048) {
		cuentas -= 4096;
	} else if (cuentas < -2048) {
		cuentas += 4096;
	}
	int32_t d = pote_signo[i] * cuentas * 3600 / 4096;
	if (d < -900) {
		d += 3600;
	}
	return d;
}

/**
 * @brief Angulo de la articulacion [centesimas] con el servo en 0, 10, 20 ... 160 grados,
 *        a mitad de camino entre subiendo y bajando (el juego lo agrega comp).
 *
 * Medido el 16/11/2026 a la noche, un barrido de ida y vuelta por eje de 0 a 160 grados de
 * servo (antes llegaba a 120 y arriba se extrapolaba: ahi el brazo se iba). La recta
 * b + g x angulo deja 2 a 3 grados rms: el servo no es lineal.
 * Juego (bajando - subiendo): hombro de 2,5 a 6 grados hasta servo 110 y unos 10 de 120 a
 * 150; codo de 2,5 a 4. En 0 y 160 hay un solo sentido medido: se les sumo o resto la
 * mitad del juego de al lado.
 */
const int16_t lazo_tabla[2][17] = {	/* sin static: la usa sim.c */
	/* 19/11/2026, con los switches nuevos y servo vel/acel 30, de 20 a 160 de servo y vuelta.
	 * 0 y 10 extrapolados (el final se toca cerca de servo 10). Hombro barrido con el codo en
	 * 90: se traba en 152,8 (150 y 160 extrapolados); con el codo plegado (servo 20) choca en
	 * ~128. Codo barrido con el hombro en 5. */
	{-150, 850, 1855, 2720, 3830, 4780, 5880, 6910, 7800, 8815, 9850, 10915, 11945, 13020, 14220, 15420,
	 16620},	/* hombro */
	/* 28/11/2026: codo corrido -530 (5,3 grados) en todo el recorrido: con el servo en 20 y 50 el
	 * encoder marco 11,2/12,1 y 44,8 en vez de 16,9 y 50,4 (el servo patino respecto del brazo; el
	 * cero del final se repetia). Antes: -100, 750, 1690, ... 16670. */
	{-630, 220, 1160, 2050, 3300, 4510, 5780, 6810, 7655, 8530, 9570, 10650, 11855, 12985, 14065,
	 15075, 16140},	/* codo */
};

/**
 * @brief Servo que corresponde a un angulo de la articulacion, sin juego.
 *
 * Interpola en lazo_tabla (un tramo cada 10 grados de servo). Fuera de la tabla sigue con
 * la pendiente del ultimo tramo.
 * @param l lazo del eje.
 * @param q angulo de la articulacion [centesimas de grado].
 * @return angulo del servo [centesimas de grado].
 */
static int32_t lazo_modelo(const lazo_t *l, int32_t q)
{
	const int16_t *t = lazo_tabla[l - lazos];
	int k = 0;
	while (k < 15 && q >= t[k + 1]) {
		k++;
	}
	return k * 1000 + (q - t[k]) * 1000 / (t[k + 1] - t[k]);
}

/**
 * @brief Enciende el servo de un eje apagado en el angulo que da el modelo para donde esta
 *        el brazo, sin juego.
 *
 * El brazo no se mueve: el servo queda en el medio de su juego (como mucho recorre el juego,
 * ~3 grados, sin arrastrar el eje), mas el error del modelo (~1 grado rms).
 * Solo vale si el angulo medido esta dentro del recorrido (de -10 a max + 10 grados): fuera
 * de ahi el cero no corresponde o el brazo esta donde el modelo no se midio, y el servo
 * podria saltar. En ese caso no enciende nada.
 * @param i eje: 0 hombro, 1 codo.
 * @param medido angulo de la articulacion [centesimas de grado].
 * @return NULL si lo encendio; si no, el texto del error (sin "ERROR: ").
 */
static const char *servo_encender(int i, int32_t medido)
{
	if (medido < -1000 || medido > lazos[i].max + 1000) {
		return "el encoder marca fuera del recorrido (cero corrido o brazo fuera de lugar): no se enciende";
	}
	int32_t s = lazo_modelo(&lazos[i], medido);
	if (s < 0 && s >= -300) {
		s = 0;		/* hasta 3 grados bajo 0: es el error del modelo cerca del extremo del servo */
	}
	if (s < 0 || s > 18000) {
		return "el modelo da un servo fuera de 0..180: no se enciende";
	}
	servos[i].decimas = s / 10;
	servo_aplicar(&servos[i]);
	if (!servos[i].activo) {
		return "hay una parada de emergencia sin atender";
	}
	return NULL;
}

/**
 * @brief Recorrido en linea recta en curso ("ir").
 *
 * La punta va de (x0, y0) a (x0 + largo dx, y0 + largo dy) con perfil trapezoidal sobre la
 * distancia recorrida s. Cada 20 ms se calcula el punto de la recta, la cinematica inversa
 * da los angulos y se le pasan a los dos lazos como referencia: cada lazo sigue cerrando
 * con su encoder, asi la punta sigue la recta aunque los ejes no sean lineales.
 */
tray_t tray = {0};	///< Recta en curso.
static uint8_t tray_vel = 15;	///< Velocidad de "ir" [mm/s] (la baja si algun eje pasaria de TRAY_EJE_MAX).
static uint8_t tray_acel = 30;	///< Aceleracion y frenado de "ir" [mm/s2].

/**
 * @brief Un ciclo del recorrido en linea recta: avanza s con la rampa y pone la referencia
 *        de los dos lazos en el punto que corresponde.
 *
 * Se llama desde lazo_actualizar() antes de mover los lazos. La referencia se escribe en
 * objetivo y ref_f a la vez: la rampa de cada eje ve que ya llego y no agrega nada; el
 * avance de ref sigue alimentando la compensacion de juego.
 * Si algun lazo se apago (parada, lazo off, servo off), el recorrido se corta.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
static int tray_avanzar(void)
{
	char resp[96];
	char t1[12], t2[12];
	int32_t q[2];

	if (!tray.activo) {
		return 0;
	}
	if (!lazos[0].activo || !lazos[1].activo) {
		tray.activo = 0;
		enviar("\r\nir: cortado (se apago un lazo)");
		return 1;
	}

	/* Rampa trapezoidal sobre s, igual que la de los ejes. */
	float falta = tray.largo - tray.s;
	if (tray.v * tray.v / (2 * tray.a) >= falta) {
		tray.v -= tray.a;
		if (tray.v < tray.a) {
			tray.v = tray.a;		/* no frenar del todo antes de llegar */
		}
	} else if (tray.v < tray.vmax) {
		tray.v += tray.a;
		if (tray.v > tray.vmax) {
			tray.v = tray.vmax;
		}
	}
	tray.s += tray.v;
	int llego = (tray.s >= tray.largo);
	if (llego) {
		tray.s = tray.largo;
	}

	float x = tray.x0 + tray.s * tray.dx;
	float y = tray.y0 + tray.s * tray.dy;
	if (!cin_inversa(x, y, tray.lado, &q[0], &q[1])) {
		tray.activo = 0;		/* no pasa: se verifico al arrancar */
		enviar("\r\nir: ERROR: punto fuera de alcance, cortado");
		return 1;
	}
	for (int i = 0; i < 2; i++) {
		lazos[i].objetivo = q[i];
		lazos[i].ref_f = q[i];
		lazos[i].v = 0;
	}
	if (!llego) {
		return 0;
	}
	tray.activo = 0;
	texto_decimas(t1, (int32_t)(x * 10));
	texto_decimas(t2, (int32_t)(y * 10));
	snprintf(resp, sizeof(resp), "\r\nir: llego a x=%s y=%s mm (los lazos siguen activos)", t1, t2);
	enviar(resp);
	return 1;
}

/**
 * @brief Modo simple: acerca la articulacion al objetivo cuando la rampa ya llego.
 *
 * En marcha no corrige nada (el servo sigue la rampa con el modelo) y deja todo listo
 * para empezar al llegar. Quieto en el objetivo, cada APROX_ESPERA ciclos mira el error:
 * si es mayor que APROX_TOL corre el servo ese error (como mucho APROX_PASO_MAX) y espera
 * que llegue; si ya esta dentro, o se hicieron APROX_PASOS_MAX pasos, queda listo. Listo,
 * solo vuelve a corregir si el error pasa APROX_REARME (el doble de la tolerancia, asi el
 * rozamiento no lo hace oscilar) y la vez anterior habia llegado dentro de los pasos.
 * La correccion se guarda en integ: queda para el movimiento siguiente y el arranque del
 * lazo sin saltos (lazo_iniciar) sigue igual.
 * @param l lazo del eje.
 * @param error objetivo - medido [centesimas de grado] (con la rampa quieta, ref = objetivo).
 * @param quieto 1 si la rampa ya llego al objetivo.
 */
static void lazo_aproximar(lazo_t *l, int32_t error, int quieto)
{
	if (!quieto) {
		l->aprox_listo = 0;
		l->aprox_pasos = 0;
		l->aprox_espera = APROX_ESPERA;
		return;
	}
	if (l->aprox_listo) {
		if (labs(error) <= APROX_REARME || l->aprox_pasos >= APROX_PASOS_MAX) {
			return;		/* en el objetivo, o la ultima vez no pudo llegar: no insiste */
		}
		/* Se corrio quieto (la toma vibra y cambia la carga, el servo cede): vuelve a
		 * corregir hasta APROX_TOL. 29/11/2026: el hombro quedaba 1 a 2,4 grados corrido en A1. */
		l->aprox_listo = 0;
		l->aprox_pasos = 0;
		l->aprox_espera = 0;
	}
	if (l->aprox_espera > 0) {
		l->aprox_espera--;
		return;
	}
	if (labs(error) <= APROX_TOL || l->aprox_pasos >= APROX_PASOS_MAX) {
		l->aprox_listo = 1;
		return;
	}
	int32_t paso = (error > APROX_PASO_MAX) ? APROX_PASO_MAX : (error < -APROX_PASO_MAX) ? -APROX_PASO_MAX : error;
	l->integ += paso;
	if (l->integ > LAZO_INTEG_MAX) {
		l->integ = LAZO_INTEG_MAX;
	} else if (l->integ < -LAZO_INTEG_MAX) {
		l->integ = -LAZO_INTEG_MAX;
	}
	l->aprox_pasos++;
	l->aprox_espera = APROX_ESPERA;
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
 * Si hay un recorrido en linea recta ("ir"), antes pone la referencia de los dos ejes
 * (tray_avanzar).
 * @return 1 si escribio un aviso en la consola (fin del recorrido); 0 si no.
 */
int lazo_actualizar(void)
{
	uint16_t raw;
	const char *iman;

	if ((uint32_t)(ms - lazo_ultimo) < 20) {
		return 0;
	}
	lazo_ultimo = ms;	/* si el loop estuvo trabado, sigue de a un ciclo: no recupera de golpe */
	servo_rampa_ciclo();
	int aviso = servo_corte_revisar();
	aviso |= tray_avanzar();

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

		/* 2. Lectura falsa: mas de 15 grados en 20 ms (750 grados/s) no lo hace ningun eje.
		 *    Se vio en el codo una lectura de -133,8 con el brazo en 80,8: cargaba la correccion
		 *    lenta al tope y el eje se pasaba 7 grados. Se descartan hasta 3 seguidas; si sigue,
		 *    es real (por ejemplo, alguien movio el brazo con la mano) y se acepta. */
		if (labs(medido - l->anterior) > 1500 && l->saltos < 3) {
			l->saltos++;
			continue;
		}
		l->saltos = 0;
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
		/* 3b. Suavizado en S: dos filtros de primer orden en cascada sobre la salida de la
		 *     rampa. La rampa sola cambia la aceleracion de golpe (de 0 a acel al arrancar y
		 *     al frenar): el brazo pegaba un tiron y seguia por inercia. Filtrada, la
		 *     aceleracion sube y baja de a poco y no hay sobrepaso (las dos etapas no
		 *     oscilan). Llega unos 2 x lazo_suave mas tarde. Cerca del final se clava en el
		 *     objetivo para no tardar en recorrer los ultimos decimos de grado. */
		float al = (lazo_suave == 0) ? 1.0f : 20.0f / (lazo_suave + 20.0f);
		l->f1 += al * (l->ref_f - l->f1);
		l->f2 += al * (l->f1 - l->f2);
		float d1 = l->f1 - l->objetivo;
		float d2 = l->f2 - l->objetivo;
		if (l->ref_f == l->objetivo && l->v == 0 && d1 < 20.0f && d1 > -20.0f && d2 < 20.0f && d2 > -20.0f) {
			l->f1 = l->objetivo;
			l->f2 = l->objetivo;
		}
		int32_t nueva = (int32_t)(l->f2 + ((l->f2 < 0) ? -0.5f : 0.5f));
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

		/* 4b. Correccion lenta, con zona muerta de 0,3 grados y limitada a +-LAZO_INTEG_MAX.
		 *     Solo mientras la referencia se mueve: quieto en el objetivo queda congelada con
		 *     lo que junto (lo que hace falta para sostener el peso). Si seguia acumulando, el
		 *     eje pegado por rozamiento se soltaba de golpe y se pasaba del otro lado: el
		 *     hombro oscilaba ~2,4 grados cada ~3 s en el destino.
		 *     Excepcion: el primer segundo despues de llegar (asentar) sigue sumando. Lo que junto
		 *     en marcha incluye lo que hacia falta para empujar la inercia; al llegar rapido
		 *     (vel 50) sobraba y el eje quedaba 2 a 4 grados corrido. Un segundo alcanza para
		 *     sacarlo y es poco para que arranque la oscilacion por rozamiento.
		 *     En marcha usa km y al llegar k: en el hombro a vel 50, lo que se junta en marcha
		 *     es el atraso por inercia y al frenar sobra (sin lazo se pasaba 2 a 4 grados; con
		 *     km = k = 5, de 5 a 14 y a veces quedaba oscilando). */
		int32_t error = l->ref - medido;
		int quieto = (avance == 0 && l->ref == l->objetivo);
		int32_t prop = 0;
		if (lazo_simple) {
			/* Modo simple: en marcha solo el modelo; al llegar, correccion de a pasos. */
			lazo_aproximar(l, error, quieto);
		} else {
			if (!quieto) {
				l->asentar = LAZO_ASENTAR;
			} else if (l->asentar > 0) {
				l->asentar--;
			}
			if ((!quieto || l->asentar > 0) && labs(error) > 30) {
				l->integ += error * (quieto ? l->k : l->km) / 100;
				if (l->integ > LAZO_INTEG_MAX) {
					l->integ = LAZO_INTEG_MAX;
				} else if (l->integ < -LAZO_INTEG_MAX) {
					l->integ = -LAZO_INTEG_MAX;
				}
			}

			/* 4c. Proporcional: el servo se adelanta p/10 grados por grado de error, +-3 grados. */
			prop = error * l->p / 10;
			if (prop > 300) {
				prop = 300;
			} else if (prop < -300) {
				prop = -300;
			}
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
	return aviso;
}

/**
 * @brief Le da un objetivo al lazo de un eje y, si estaba apagado, lo arranca sin saltos.
 *
 * Al arrancar, la rampa sale de donde esta el brazo (ref = medido) y comp e integ se sacan
 * del servo actual, para que el primer comando sea el mismo servo y no haya salto:
 * - x = servo - (b + g x medido): cuanto se aparta el servo del modelo.
 * - comp = x, limitado a +-juego (de que lado del juego esta el servo); sentido, su signo.
 * - integ = lo que sobra, pasado a grados de articulacion, limitado a +-LAZO_INTEG_MAX.
 * Si el servo esta apagado, primero lo enciende segun el modelo (servo_encender): x = 0.
 * Asi da lo mismo como se dejo el lazo (apagado, parada, servo movido a mano por consola).
 * Hace falta el cero: el guardado en el codigo, o el del homing cuando termina.
 * La escala vuelve a 1 (velocidad y aceleracion completas).
 * @param i eje: 0 hombro, 1 codo.
 * @param objetivo angulo pedido [centesimas de grado], de 0 a max.
 * @return NULL si arranco; si no, el texto del error (sin "ERROR: ").
 */
const char *lazo_iniciar(int i, int32_t objetivo)
{
	lazo_t *l = &lazos[i];
	uint16_t raw;
	const char *iman;

	if (objetivo > l->max) {
		return "pasa del maximo del eje (lazos[].max, 180 grados)";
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
			const char *error = servo_encender(i, medido);
			if (error != NULL) {
				return error;
			}
		}
		int32_t x = servos[i].decimas * 10 - lazo_modelo(l, medido);
		int32_t comp = (x > l->juego) ? l->juego : (x < -l->juego) ? -l->juego : x;
		int32_t integ = (x - comp) * 10000 / l->g;
		if (integ > LAZO_INTEG_MAX) {
			integ = LAZO_INTEG_MAX;
		} else if (integ < -LAZO_INTEG_MAX) {
			integ = -LAZO_INTEG_MAX;
		}
		/* Si comp e integ no alcanzan para explicar donde esta el servo, el primer comando
		 * del lazo lo haria saltar: no se arranca. Pasa si el cero no corresponde (por ejemplo,
		 * un final que se leyo pulsado lejos de 0) o si el servo se puso a mano lejos del brazo. */
		if (labs(lazo_modelo(l, medido + integ) + comp - servos[i].decimas * 10) > 100) {
			return "el servo esta lejos de donde lo pondria el lazo (cero corrido?): no se arranca para no saltar";
		}
		l->comp = comp;
		l->integ = integ;
		l->sentido = (l->comp > 0) ? 1 : (l->comp < 0) ? -1 : 0;
		l->anterior = medido;
		l->saltos = 0;
		l->asentar = 0;
		l->aprox_listo = 0;
		l->aprox_pasos = 0;
		l->aprox_espera = APROX_ESPERA;
		l->ref = medido;
		l->servo = servos[i].decimas * 10;
		l->ref_f = l->ref;
		l->f1 = l->ref;
		l->f2 = l->ref;
		l->v = 0;
		lazo_ultimo = ms;
		l->activo = 1;
	}
	l->objetivo = objetivo;
	l->escala = 1.0f;
	return NULL;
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
float rampa_tiempo(float d, float v, float a)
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
 * El cero nuevo solo se acepta si queda a menos de HOMING_TOLERANCIA del guardado: un final
 * que se lee pulsado lejos de 0 es un falso contacto (paso con el hombro entre 40 y 55
 * grados) y tomarlo como cero hacia saltar el brazo al salir. Si de verdad cambio el cero
 * (se desarmo un eje), ponerlo a mano con "pote cero <nombre>" con el brazo en el final.
 * @param i eje: 0 hombro, 1 codo.
 * @return NULL si arranco; si no, el texto del error (sin "ERROR: ").
 */
static const char *homing_iniciar(int i)
{
	uint16_t raw;
	const char *iman;
	const char *error;

	if (!as5600_leer(pote_bus[i], &raw, &iman)) {
		return "el encoder no responde";
	}
	int32_t medido = pote_decimas(i, raw);	/* decimas, con el cero guardado */
	if (fin_pulsado[i] && pote_con_cero[i] && labs(medido) > HOMING_TOLERANCIA) {
		return "el final se lee pulsado lejos del cero guardado (falso contacto?): no se mueve nada";
	}
	if (!servos[i].activo) {
		if (!pote_con_cero[i]) {
			return "sin cero no se sabe donde esta el brazo: primero servo <nombre> <angulo>, cerca de donde esta";
		}
		error = servo_encender(i, medido * 10);
		if (error != NULL) {
			return error;
		}
	}
	lazos[i].activo = 0;
	homing_cuenta[i] = 0;
	homing_cero[i] = 0;		/* lo pone el final al tocarlo (finales_revisar) */
	/* Con el final ya pulsado, primero se abre hasta soltarlo y despues lo vuelve a buscar:
	 * el cero sale siempre de una pulsacion llegando desde el mismo lado. */
	homing[i] = fin_pulsado[i] ? 4 : 1;
	homing_rapido[i] = !fin_pulsado[i];	/* libre: primero lo busca rapido */
	return NULL;
}

/**
 * @brief Arranca el homing de un eje y arma el aviso para la consola.
 * @param i eje: 0 hombro, 1 codo.
 * @param resp donde se escribe el aviso (sin salto de linea al final).
 * @param tam tamano de resp.
 * @return 1 si arranco; 0 si dio error.
 */
static int homing_arrancar(int i, char *resp, int tam)
{
	const char *error = homing_iniciar(i);
	if (error != NULL) {
		snprintf(resp, tam, "homing %s: ERROR: %s", pote_nombre[i], error);
		return 0;
	}
	if (homing[i] == 1) {
		snprintf(resp, tam, "homing %s: buscando el final rapido (%d grados/s)", pote_nombre[i],
				 HOMING_PASO_RAPIDO * 5);
	} else {
		snprintf(resp, tam, "homing %s: final pulsado; abriendo hasta soltarlo y vuelve a buscarlo", pote_nombre[i]);
	}
	return 1;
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
 * 3. Saliendo: el lazo lleva el eje a 5 grados en rampa. Si al llegar el final sigue
 *    pulsado, sigue subiendo de a 1 grado hasta que se suelta y se queda ahi; si no se suelta
 *    hasta HOMING_SALIDA_MAX (20 grados), error. El cero es el de la primera pulsacion.
 * Con "homing" de los dos, cuando el codo termina bien arranca el hombro. Si el codo se
 * corta (error, homing off, parada), el hombro no arranca.
 * @return 1 si escribio un aviso en la consola; 0 si no.
 */
int homing_actualizar(void)
{
	char resp[160];
	const char *error;
	int aviso = 0;

	if ((uint32_t)(ms - homing_ultimo) < 20) {
		return 0;
	}
	homing_ultimo = ms;

	/* "homing" de los dos: termino el codo (bien o con error): arranca el hombro igual. Solo
	 * "homing off" (que borra homing_hombro_despues) lo evita. */
	if (homing_hombro_despues && homing[1] == 0) {
		homing_hombro_despues = 0;
		resp[0] = '\r';
		resp[1] = '\n';
		homing_arrancar(0, resp + 2, sizeof(resp) - 2);
		enviar(resp);
		aviso = 1;
	}

	for (int i = 0; i < 2; i++) {
		resp[0] = '\0';
		switch (homing[i]) {
		case 4:
			/* Abriendose: sube 0,1 grado por ciclo mientras el final siga pulsado; ya suelto,
			 * HOMING_ABRE mas y pasa a buscarlo. homing_cuenta cuenta las decimas subidas. */
			if (!fin_pulsado[i] && fin_alto[i] == 0) {
				if (homing_cuenta[i] < HOMING_ABRE_MAX) {
					homing_cuenta[i] = HOMING_ABRE_MAX;		/* desde aca cuenta lo de despues de soltar */
				}
				if (homing_cuenta[i] >= HOMING_ABRE_MAX + HOMING_ABRE) {
					homing[i] = 1;
					homing_cuenta[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: final suelto; buscandolo despacio a 5 grados/s",
							 pote_nombre[i]);
					break;
				}
			} else if (homing_cuenta[i] >= HOMING_ABRE_MAX) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el final no se solto subiendo %d grados",
						 pote_nombre[i], HOMING_ABRE_MAX / 10);
				break;
			}
			if (servos[i].decimas >= 1800) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el servo llego a 180 abriendose", pote_nombre[i]);
				break;
			}
			servos[i].decimas++;
			servo_aplicar(&servos[i]);
			homing_cuenta[i]++;
			break;

		case 1:
			/* fin_pulsado tambien: si el antirrebote ya lo confirmo, fin_alto volvio a 0. */
			if (fin_alto[i] >= 2 || fin_pulsado[i]) {
				if (homing_rapido[i]) {
					/* Tocado en la busqueda rapida: no da el cero. Se abre y lo busca despacio. */
					homing_rapido[i] = 0;
					homing[i] = 4;
					homing_cuenta[i] = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: tocado rapido; abriendo para buscarlo despacio",
							 pote_nombre[i]);
				} else {
					homing[i] = 2;
					homing_cuenta[i] = 0;
				}
			} else if (servos[i].decimas == 0) {
				homing[i] = 0;
				snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el servo llego a 0 sin tocar el final",
						 pote_nombre[i]);
			} else {
				int paso = homing_rapido[i] ? HOMING_PASO_RAPIDO : 1;
				servos[i].decimas = (servos[i].decimas > paso) ? servos[i].decimas - paso : 0;
				servo_aplicar(&servos[i]);
			}
			break;

		case 2:
			if (fin_pulsado[i] && homing_cero[i]) {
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
			} else if (fin_pulsado[i]) {
				/* Todavia pulsado: si ya llego al objetivo, se corre 1 grado mas, hasta que se
				 * suelte (como mucho HOMING_SALIDA_MAX). El cero no cambia: es el de la
				 * primera pulsacion. */
				if (lazos[i].ref != lazos[i].objetivo) {
					break;
				}
				if (lazos[i].objetivo + 100 <= HOMING_SALIDA_MAX) {
					lazos[i].objetivo += 100;
				} else {
					homing[i] = 0;
					lazos[i].activo = 0;
					snprintf(resp, sizeof(resp), "\r\nhoming %s: ERROR: el final no se solto hasta %d grados",
							 pote_nombre[i], HOMING_SALIDA_MAX / 100);
				}
			} else if (lazos[i].objetivo > HOMING_SALIDA || lazos[i].ref == lazos[i].objetivo) {
				/* Suelto: en 5 grados, o donde se solto si hizo falta pasar de 5. */
				if (lazos[i].objetivo > HOMING_SALIDA) {
					lazos[i].objetivo = lazos[i].ref;
					lazos[i].ref_f = lazos[i].ref;
					lazos[i].f1 = lazos[i].ref;
					lazos[i].f2 = lazos[i].ref;
					lazos[i].v = 0;
				}
				homing[i] = 0;
				char t[12];
				texto_decimas(t, lazos[i].ref / 10);
				snprintf(resp, sizeof(resp), "\r\nhoming %s: listo, en %s grados con el lazo activo",
						 pote_nombre[i], t);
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

/* ======================================================================= RECORRIDOS */

static float mover_t;		///< Cuanto tarda el ultimo recorrido de mover_ejes() [s].
uint8_t brazo_vel_pct = 100;	///< Velocidad de los recorridos [% de vel y acel de cada lazo] (registro 40014).
static uint8_t ir_invertido;	///< 1 si el ultimo brazo_ir_libre() tuvo que invertir el codo.

/**
 * @brief Lleva los dos ejes a la vez a sus angulos, con sus lazos, y hace que lleguen juntos.
 *        Lo usan "mover", "ir libre" y el ciclo automatico. No escribe en la consola.
 *
 * Cada eje usa su rampa (vel y acel). El que tardaria menos se hace mas lento: si se
 * multiplican vel y acel por s, la rampa recorre s veces la distancia en el mismo tiempo.
 * Entonces se busca la distancia D que el eje rapido recorreria, con su vel y acel
 * completas, en el tiempo T del lento, y s = d / D:
 * - si T >= 2 v / a (llega a vel): D = v (T - v / a);
 * - si no (triangulo):             D = a T^2 / 4.
 * Despues los dos se escalan por brazo_vel_pct (velocidad general, registro 40014).
 * Los lazos que estaban apagados arrancan como con "lazo" (encienden su servo si hace falta).
 * @param ang angulo de cada eje [centesimas de grado del lazo].
 * @return NULL si arranco; si no, el motivo (y no se mueve ningun eje).
 */
static const char *mover_ejes(const int32_t ang[2])
{
	float d[2], t[2];

	/* Revisar los dos antes de arrancar ninguno, para no mover uno solo. */
	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			return "hay un eje haciendo homing";
		}
		if (ang[i] > lazos[i].max || ang[i] < 0) {
			return "angulo fuera del recorrido del eje";
		}
		if (!lazos[i].activo && !pote_con_cero[i]) {
			return "eje sin cero (falta homing)";
		}
	}
	tray.activo = 0;
	for (int i = 0; i < 2; i++) {
		const char *error = lazo_iniciar(i, ang[i]);
		if (error != NULL) {
			lazos[0].activo = 0;	/* que no quede uno solo andando */
			lazos[1].activo = 0;
			return error;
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

	/* Velocidad general: escala vel y acel de los dos por igual (siguen llegando juntos). */
	float s = brazo_vel_pct / 100.0f;
	lazos[0].escala *= s;
	lazos[1].escala *= s;
	mover_t = rampa_tiempo(d[lento], lazos[lento].vel * s, lazos[lento].acel * s);
	return NULL;
}

/**
 * @brief Responde en la consola el resultado de mover_ejes():
 *        "mover: hombro 30.0 -> 60.0, codo 30.0 -> 90.0, llegan en 4.6 s" o el error.
 * @param quien nombre del comando ("mover", "ir libre", ...).
 * @param error lo que devolvio mover_ejes() (NULL = arranco).
 */
static void mover_informar(const char *quien, const char *error)
{
	char resp[112];
	char t1[12], t2[12], o1[12], o2[12];

	if (error != NULL) {
		snprintf(resp, sizeof(resp), "ERROR: %s: %s\r\n", quien, error);
	} else {
		texto_decimas(t1, lazos[0].ref / 10);
		texto_decimas(t2, lazos[1].ref / 10);
		texto_decimas(o1, lazos[0].objetivo / 10);
		texto_decimas(o2, lazos[1].objetivo / 10);
		snprintf(resp, sizeof(resp), "%s: hombro %s -> %s, codo %s -> %s, llegan en %d.%d s\r\n",
				 quien, t1, o1, t2, o2, (int)(mover_t * 10) / 10, (int)(mover_t * 10) % 10);
	}
	enviar(resp);
}

/**
 * @brief Lleva la punta a (x, y) sin recta: cinematica inversa del destino y los dos ejes
 *        giran a la vez (mover_ejes). Usa el codo del lado de ahora; si de ese lado no llega,
 *        lo invierte (el codo pasa por el brazo estirado en el camino).
 * @param x destino [mm].
 * @param y destino [mm].
 * @return NULL si arranco; si no, el motivo.
 */
const char *brazo_ir_libre(float x, float y)
{
	int32_t q[2];
	int32_t qc = lazos[1].ref;

	if (!lazos[1].activo) {
		if (!brazo_medir(q)) {
			return "los encoders no responden";
		}
		qc = q[1];
	}
	int lado = (cin_angulo(1, qc) >= 0) ? 1 : -1;
	ir_invertido = 0;
	if (!cin_inversa(x, y, lado, &q[0], &q[1])) {
		if (!cin_inversa(x, y, -lado, &q[0], &q[1])) {
			return "fuera de alcance o de los limites de los ejes";
		}
		ir_invertido = 1;
	}
	return mover_ejes(q);
}

/**
 * @brief Dice si hay un homing del brazo en curso, contando el hueco entre el codo y el hombro
 *        del "homing" de los dos (el codo ya termino y el hombro arranca en la vuelta siguiente).
 * @return 1 si hay uno en curso.
 */
int homing_en_curso(void)
{
	return homing[0] || homing[1] || homing_hombro_despues;
}

/**
 * @brief Corta el homing de los dos ejes, como "homing off": los servos quedan donde estan.
 */
void homing_cortar(void)
{
	homing_hombro_despues = 0;
	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			homing[i] = 0;
			lazos[i].activo = 0;
		}
	}
}

/**
 * @brief Corta cualquier recorrido: los ejes se quedan donde estan, con sus lazos activos.
 */
void brazo_detener(void)
{
	tray.activo = 0;
	for (int i = 0; i < 2; i++) {
		lazos[i].objetivo = lazos[i].ref;
		lazos[i].ref_f = lazos[i].ref;
		lazos[i].f1 = lazos[i].ref;
		lazos[i].f2 = lazos[i].ref;
		lazos[i].v = 0;
	}
}

/**
 * @brief Dice si el brazo termino de moverse: sin recta ni homing, y cada lazo activo con la
 *        referencia ya en el objetivo.
 * @return 1 si esta quieto.
 */
int brazo_quieto(void)
{
	if (tray.activo || homing[0] || homing[1]) {
		return 0;
	}
	for (int i = 0; i < 2; i++) {
		if (lazos[i].activo && (lazos[i].ref != lazos[i].objetivo || lazos[i].v != 0.0f)) {
			return 0;
		}
		if (lazos[i].activo && lazo_simple && !lazos[i].aprox_listo) {
			return 0;		/* modo simple: todavia se esta acomodando */
		}
	}
	return 1;
}

/**
 * @brief Lee los dos encoders y da el angulo de cada eje.
 * @param q donde se deja el angulo de hombro y codo [centesimas de grado del lazo].
 * @return 1 si los dos respondieron; 0 si no.
 */
int brazo_medir(int32_t q[2])
{
	uint16_t raw;
	const char *iman;

	for (int i = 0; i < 2; i++) {
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			return 0;
		}
		q[i] = pote_decimas(i, raw) * 10;
	}
	return 1;
}

/**
 * @brief Apaga el PWM de un servo (el servo queda suelto).
 * @param i servo: 0 hombro, 1 codo, 2 gripper.
 */
void servo_apagar(int i)
{
	servos[i].tim->CCER &= ~servos[i].habilitar;
	servos[i].activo = 0;
}

/* ========================================================================= COMANDOS */

/**
 * @brief servo: mueve, apaga o configura un servo, o lista los tres.
 *
 * - servo                           -> una linea por servo con su estado y su pulso.
 * - servo <nombre> <0..180>         -> va al angulo en rampa trapezoidal (servo_vel,
 *                                      servo_acel): "codo: 60.0 -> 90 a 10 grados/s, llega
 *                                      en 3.5 s". Hombro y codo apagados se encienden donde
 *                                      esta el brazo segun el encoder; el gripper apagado
 *                                      va directo (no tiene encoder). SERVO_CORTE_MS
 *                                      despues de llegar se apaga su PWM solo.
 * - servo vel <1..90> / acel <1..255> -> rampa de los tres servos.
 * - servo <nombre> off              -> nombre=off
 * - servo <nombre> pulso <min> <max> -> nombre: pulso min-max us. Si el servo estaba
 *                                      activo, se reaplica su angulo con el pulso nuevo.
 * - servo <nombre> invertir          -> da vuelta el sentido del servo (solo con el servo
 *                                      apagado, para que no salte al angulo espejo).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_servo(int argc, const char *const *argv)
{
	char resp[112];
	servo_t *s = NULL;
	int angulo, us_min, us_max;

	/* servo: listar los tres */
	if (argc == 1) {
		for (int i = 0; i < 3; i++) {
			const char *sentido = servos[i].invertido ? "invertido" : "directo";
			if (servos[i].activo && srv_rampa[i]) {
				snprintf(resp, sizeof(resp), "%s=%d.%d yendo a %d.%d (pulso %d-%d us, %s)\r\n", servos[i].nombre,
						 servos[i].decimas / 10, servos[i].decimas % 10, srv_obj[i] / 10, srv_obj[i] % 10,
						 servos[i].us_min, servos[i].us_max, sentido);
			} else if (servos[i].activo) {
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
		snprintf(resp, sizeof(resp), "PWM de los servos: %d Hz (periodo %lu us)\r\n", angulo, TIM3->ARR + 1);
		enviar(resp);
		return;
	}

	/* servo vel <1..90> | servo acel <1..255>: rampa de "servo <nombre> <angulo>", los tres. */
	if (argc == 3 && (strcmp(argv[1], "vel") == 0 || strcmp(argv[1], "acel") == 0)) {
		int vel = (argv[1][0] == 'v');
		if (!leer_entero(argv[2], 1, vel ? 90 : 255, &angulo)) {
			enviar(vel ? "ERROR: la velocidad va de 1 a 90 grados/s\r\n" : "ERROR: la aceleracion va de 1 a 255 grados/s2\r\n");
			return;
		}
		if (vel) {
			servo_vel = angulo;
		} else {
			servo_acel = angulo;
		}
		snprintf(resp, sizeof(resp), "servo: vel=%d grados/s acel=%d grados/s2\r\n", servo_vel, servo_acel);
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

	/* servo <nombre> <0..180>: con rampa (servo_rampa_ciclo), sin saltar. */
	if (argc == 3 && strcmp(argv[2], "invertir") != 0) {
		if (con_lazo || (idx < 2 && homing[idx])) {
			enviar("ERROR: ese servo lo maneja el lazo o el homing; apagalo con lazo <nombre> off\r\n");
			return;
		}
		if (!leer_entero(argv[2], 0, 180, &angulo)) {
			enviar("ERROR: el angulo va de 0 a 180\r\n");
			return;
		}
		/* Gripper: sin rampa, el pulso cambia al instante (pedido del usuario). */
		if (idx == 2) {
			srv_rampa[idx] = 0;
			s->decimas = angulo * 10;
			srv_obj[idx] = s->decimas;
			servo_aplicar(s);
			srv_corte[idx] = 1;
			srv_llego[idx] = ms;
			snprintf(resp, sizeof(resp), "%s: %d (directo, PWM %d ms)\r\n", s->nombre, angulo,
					 (idx == SERVO_GRIPPER) ? GRIPPER_CORTE_MS : SERVO_CORTE_MS);
			enviar(resp);
			return;
		}
		/* Punto de partida de la rampa: donde esta el servo. Si esta apagado, hombro y codo
		 * se encienden donde esta el brazo segun su encoder (servo_encender). */
		if (!s->activo) {
			uint16_t raw;
			const char *iman;
			if (!as5600_leer(pote_bus[idx], &raw, &iman)) {
				enviar("ERROR: el encoder no responde: no se enciende para no saltar\r\n");
				return;
			}
			const char *error = servo_encender(idx, pote_decimas(idx, raw) * 10);
			if (error != NULL) {
				snprintf(resp, sizeof(resp), "ERROR: %s\r\n", error);
				enviar(resp);
				return;
			}
		}
		if (!srv_rampa[idx]) {
			srv_pos[idx] = s->decimas;		/* si ya iba en rampa, sigue con su velocidad */
			srv_v[idx] = 0;
		}
		srv_obj[idx] = angulo * 10;
		srv_rampa[idx] = 1;
		srv_corte[idx] = 1;
		srv_llego[idx] = ms;
		servo_aplicar(s);
		char t[12], tt[12];
		texto_decimas(t, (int32_t)(srv_pos[idx] + 0.5f));
		float d = srv_obj[idx] - srv_pos[idx];
		texto_decimas(tt, (int32_t)(10.0f * rampa_tiempo(((d < 0) ? -d : d) / 10.0f, servo_vel, servo_acel) + 0.5f));
		snprintf(resp, sizeof(resp), "%s: %s -> %d a %d grados/s, llega en %s s\r\n", s->nombre, t, angulo,
				 servo_vel, tt);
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
		if (!leer_entero(argv[3], 300, 2700, &us_min) || !leer_entero(argv[4], 300, 2700, &us_max)
				|| us_min >= us_max) {
			enviar("ERROR: pulso entre 300 y 2700 us, con min < max\r\n");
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
void cmd_pote(int argc, const char *const *argv)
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
		while (!consola_hay_tecla()) {
			/* Los finales de carrera y los lazos se siguen atendiendo mientras se imprime. */
			int aviso = tareas_fondo();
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
		consola_descartar_tecla();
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
 * - lazo modo simple|actual    -> simple (de fabrica): en marcha solo el modelo y al llegar
 *                                 corrige de a pasos hasta 0,3 grados (lazo_aproximar).
 *                                 actual: correccion lenta y proporcional en marcha (k, km, p).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_lazo(int argc, const char *const *argv)
{
	char resp[96];
	char t1[12], t2[12], t3[12], t4[12];
	int i, valor;

	/* lazo: estado de los dos */
	if (argc == 1) {
		enviar(lazo_simple ? "modo simple\r\n" : "modo actual\r\n");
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
			snprintf(resp, sizeof(resp), " vel=%d acel=%d k=%d km=%d p=%d juego=%d dither=%d\r\n",
					 l->vel, l->acel, l->k, l->km, l->p, l->juego / 10, l->dither / 10);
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

	/* lazo modo simple|actual: como se acerca al objetivo (ver lazo_aproximar). */
	if (argc == 3 && strcmp(argv[1], "modo") == 0) {
		if (strcmp(argv[2], "simple") == 0) {
			lazo_simple = 1;
		} else if (strcmp(argv[2], "actual") == 0) {
			lazo_simple = 0;
		} else {
			enviar("ERROR: uso: lazo modo simple|actual\r\n");
			return;
		}
		for (i = 0; i < 2; i++) {
			lazos[i].aprox_listo = 0;		/* que se acomode de nuevo con el modo nuevo */
			lazos[i].aprox_pasos = 0;
			lazos[i].aprox_espera = APROX_ESPERA;
		}
		enviar(lazo_simple ? "lazo: modo simple\r\n" : "lazo: modo actual\r\n");
		return;
	}

	/* lazo suave <0..500>: suavizado en S de la referencia, para los dos ejes. */
	if (argc == 3 && strcmp(argv[1], "suave") == 0) {
		if (!leer_entero(argv[2], 0, 500, &valor)) {
			enviar("ERROR: uso: lazo suave <0..500> (ms; 0 = sin suavizar)\r\n");
			return;
		}
		lazo_suave = valor;
		snprintf(resp, sizeof(resp), "lazo: suave=%d ms\r\n", lazo_suave);
		enviar(resp);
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
		tray.activo = 0;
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
		} else if (strcmp(argv[2], "km") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->km = valor;
		} else if (strcmp(argv[2], "p") == 0 && leer_entero(argv[3], 0, 30, &valor)) {
			l->p = valor;
		} else if (strcmp(argv[2], "juego") == 0 && leer_entero(argv[3], 0, 50, &valor)) {
			l->juego = valor * 10;		/* decimas -> centesimas */
		} else if (strcmp(argv[2], "dither") == 0 && leer_entero(argv[3], 0, 20, &valor)) {
			l->dither = valor * 10;
		} else {
			enviar("ERROR: vel 1..60 grados/s | acel 1..200 grados/s2 | k 0..20 % | km 0..20 % | p 0..30 | juego 0..50 decimas | dither 0..20 decimas\r\n");
			return;
		}
		snprintf(resp, sizeof(resp), "%s: vel=%d acel=%d k=%d km=%d p=%d juego=%d dither=%d (decimas)\r\n",
				 pote_nombre[i], l->vel, l->acel, l->k, l->km, l->p, l->juego / 10, l->dither / 10);
		enviar(resp);
		return;
	}

	/* lazo <nombre> <0..180> */
	if (argc == 3) {
		if (!leer_entero(argv[2], 0, 180, &valor)) {
			enviar("ERROR: el angulo va de 0 a 180\r\n");
			return;
		}
		if (homing[i]) {
			enviar("ERROR: ese eje esta haciendo homing (homing off para cortarlo)\r\n");
			return;
		}
		tray.activo = 0;	/* un eje solo corta el recorrido en linea recta */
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
void cmd_mover(int argc, const char *const *argv)
{
	int ang[2];

	if (argc != 3 || !leer_entero(argv[1], 0, 180, &ang[0]) || !leer_entero(argv[2], 0, 180, &ang[1])) {
		enviar("ERROR: uso: mover <hombro 0..180> <codo 0..180>\r\n");
		return;
	}
	int32_t q[2] = {ang[0] * 100, ang[1] * 100};
	mover_informar("mover", mover_ejes(q));
}

/**
 * @brief homing [hombro|codo|off]: busca el final de carrera, pone el cero y deja el eje en
 *        5 grados con el lazo activo.
 *
 * - homing          -> los dos ejes: primero el codo y, cuando termina bien, el hombro (asi
 *                      el codo ya esta recogido cuando se mueve el hombro).
 * - homing <nombre> -> solo ese eje.
 * - homing off      -> corta el homing de los dos; los servos quedan donde estan.
 * Corre en segundo plano (desde el loop): la consola sigue andando y avisa al terminar.
 * Los servos apagados se encienden segun el modelo (ver homing_iniciar).
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_homing(int argc, const char *const *argv)
{
	char resp[128];
	int eje;

	homing_hombro_despues = 0;
	tray.activo = 0;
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
		for (eje = 0; eje < 2 && strcmp(argv[1], pote_nombre[eje]) != 0; eje++) {
		}
		if (eje == 2) {
			enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
			return;
		}
	} else if (argc == 1) {
		eje = 1;	/* los dos: primero el codo */
	} else {
		enviar("ERROR: uso: homing [hombro|codo|off]\r\n");
		return;
	}

	if (homing_arrancar(eje, resp, sizeof(resp) - 2) && argc == 1) {
		homing_hombro_despues = 1;
		strcat(resp, " (despues el hombro)");
	}
	strcat(resp, "\r\n");
	enviar(resp);
}

/**
 * @brief pos: posicion de la punta segun los encoders (cinematica directa).
 *
 * Responde: pos: x=200.0 y=200.0 mm (hombro 0.0, codo 90.0 grados)
 * Los angulos son los de la cinematica: hombro respecto de la horizontal, codo respecto del
 * eslabon del hombro (0 = estirado).
 */
void cmd_pos(void)
{
	uint16_t raw;
	const char *iman;
	int32_t q[2];
	char resp[96];
	char tx[12], ty[12], t1[12], t2[12];

	for (int i = 0; i < 2; i++) {
		if (!as5600_leer(pote_bus[i], &raw, &iman)) {
			snprintf(resp, sizeof(resp), "ERROR: %s: el encoder no responde\r\n", pote_nombre[i]);
			enviar(resp);
			return;
		}
		q[i] = pote_decimas(i, raw) * 10;
	}
	float x, y;
	cin_directa(q[0], q[1], &x, &y);
	texto_decimas(tx, (int32_t)(x * 10));
	texto_decimas(ty, (int32_t)(y * 10));
	texto_decimas(t1, (int32_t)(cin_angulo(0, q[0]) * 1800.0f / PI_F));
	texto_decimas(t2, (int32_t)(cin_angulo(1, q[1]) * 1800.0f / PI_F));
	snprintf(resp, sizeof(resp), "pos: x=%s y=%s mm (hombro %s, codo %s grados)\r\n", tx, ty, t1, t2);
	enviar(resp);
}

/**
 * @brief ir: lleva la punta en linea recta hasta una coordenada en mm.
 *
 * - ir <x> <y>         -> recta desde donde esta la referencia de los lazos hasta (x, y).
 * - ir libre <x> <y>   -> sin recta: cinematica inversa del destino y los dos ejes giran
 *                         a la vez como con "mover" (la punta hace un arco). Usa vel y
 *                         acel de cada lazo, no las de "ir". Usa el codo del lado de
 *                         ahora; si de ese lado no llega, lo invierte.
 * - ir vel <5..100>    -> velocidad de la punta [mm/s] (de fabrica 30).
 * - ir acel <10..255>  -> aceleracion y frenado [mm/s2] (de fabrica 60).
 * - ir off             -> corta el recorrido; los ejes se quedan donde estan.
 * Antes de arrancar revisa TRAY_PUNTOS puntos de la recta con la cinematica inversa: todos
 * tienen que estar al alcance, con el codo del mismo lado que ahora y dentro de los limites
 * de cada eje. Ahi mismo mide cuanto gira cada eje por mm y, si a la velocidad pedida algun
 * eje pasaria de TRAY_EJE_MAX, baja la velocidad (cerca del brazo estirado los ejes giran
 * mucho por mm).
 * Los lazos apagados se encienden como con "lazo" (sin saltos).
 * Responde: ir: (200.0, 200.0) -> (250, 100) mm, 111.8 mm a 30 mm/s
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_ir(int argc, const char *const *argv)
{
	char resp[128];
	char t1[12], t2[12];
	int x, y, valor;

	if (argc == 2 && strcmp(argv[1], "off") == 0) {
		brazo_detener();
		enviar("ir off\r\n");
		return;
	}
	if (argc == 3 && strcmp(argv[1], "vel") == 0) {
		if (!leer_entero(argv[2], 5, 100, &valor)) {
			enviar("ERROR: la velocidad va de 5 a 100 mm/s\r\n");
			return;
		}
		tray_vel = valor;
		snprintf(resp, sizeof(resp), "ir: vel=%d mm/s acel=%d mm/s2\r\n", tray_vel, tray_acel);
		enviar(resp);
		return;
	}
	if (argc == 3 && strcmp(argv[1], "acel") == 0) {
		if (!leer_entero(argv[2], 10, 255, &valor)) {
			enviar("ERROR: la aceleracion va de 10 a 255 mm/s2\r\n");
			return;
		}
		tray_acel = valor;
		snprintf(resp, sizeof(resp), "ir: vel=%d mm/s acel=%d mm/s2\r\n", tray_vel, tray_acel);
		enviar(resp);
		return;
	}
	/* ir libre <x> <y>: cada eje gira derecho a su angulo (la punta hace un arco). */
	if (argc == 4 && strcmp(argv[1], "libre") == 0) {
		if (!leer_entero(argv[2], -450, 450, &x) || !leer_entero(argv[3], -450, 450, &y)) {
			enviar("ERROR: uso: ir libre <x> <y> (mm)\r\n");
			return;
		}
		const char *error = brazo_ir_libre(x, y);
		mover_informar(ir_invertido ? "ir libre (invierte el codo)" : "ir libre", error);
		return;
	}
	if (argc != 3 || !leer_entero(argv[1], -450, 450, &x) || !leer_entero(argv[2], -450, 450, &y)) {
		enviar("ERROR: uso: ir <x> <y> (mm) | ir libre <x> <y> | ir vel <mm/s> | ir acel <mm/s2> | ir off\r\n");
		return;
	}
	const char *error = brazo_ir_recta(x, y, tray_vel, tray_acel);
	if (error != NULL) {
		snprintf(resp, sizeof(resp), "ERROR: %s\r\n", error);
		enviar(resp);
		return;
	}
	if (!tray.activo) {
		enviar("ir: ya esta ahi\r\n");
		return;
	}

	char t3[12], t4[12];
	texto_decimas(t1, (int32_t)(tray.x0 * 10));
	texto_decimas(t2, (int32_t)(tray.y0 * 10));
	texto_decimas(t3, (int32_t)(tray.largo * 10));
	texto_decimas(t4, (int32_t)(tray.vmax / 0.02f * 10));
	snprintf(resp, sizeof(resp), "ir: (%s, %s) -> (%d, %d) mm, %s mm a %s mm/s\r\n", t1, t2, x, y, t3, t4);
	enviar(resp);
}

/**
 * @brief Arranca un recorrido en linea recta de la punta hasta (x, y), como "ir <x> <y>"
 *        (29/11/2026: sale de cmd_ir para que lo use tambien la busqueda de la caja).
 *
 * Enciende los lazos apagados como "lazo" (sin saltos) y deja los dos quietos donde estan.
 * La recta sale de la referencia actual. Revisa TRAY_PUNTOS puntos con la cinematica inversa
 * (todos al alcance, con el codo del mismo lado que ahora y dentro de los limites de cada
 * eje), mide cuanto gira cada eje por mm y, si a la velocidad pedida algun eje pasaria de
 * TRAY_EJE_MAX, la baja. El recorrido lo hace tray_avanzar() desde lazo_actualizar().
 * @param x destino [mm].
 * @param y destino [mm].
 * @param vel velocidad maxima de la punta [mm/s].
 * @param acel aceleracion y frenado [mm/s2].
 * @return NULL si arranco o si ya estaba ahi (tray.activo queda en 0); si no, el motivo.
 */
const char *brazo_ir_recta(float x, float y, float vel, float acel)
{
	static char motivo[96];
	char t1[12], t2[12];
	int32_t q[2], qa[2];

	for (int i = 0; i < 2; i++) {
		if (homing[i]) {
			return "hay un eje haciendo homing";
		}
	}

	/* Encender los lazos que esten apagados y dejar los dos quietos donde estan. */
	tray.activo = 0;
	for (int i = 0; i < 2; i++) {
		const char *error = lazo_iniciar(i, lazos[i].activo ? lazos[i].ref : 300);
		if (error != NULL) {
			lazos[0].activo = 0;
			lazos[1].activo = 0;
			snprintf(motivo, sizeof(motivo), "%s: %s", pote_nombre[i], error);
			return motivo;
		}
		lazos[i].objetivo = lazos[i].ref;
		lazos[i].ref_f = lazos[i].ref;
		lazos[i].f1 = lazos[i].ref;
		lazos[i].f2 = lazos[i].ref;
		lazos[i].v = 0;
	}

	/* Recta desde la referencia actual. */
	float x0, y0;
	cin_directa(lazos[0].ref, lazos[1].ref, &x0, &y0);
	float dx = x - x0;
	float dy = y - y0;
	float largo = raiz(dx * dx + dy * dy);
	int lado = (cin_angulo(1, lazos[1].ref) >= 0) ? 1 : -1;
	if (largo < 0.5f) {
		return NULL;
	}

	/* Revisar la recta y medir cuanto gira cada eje por mm. */
	float giro = 0;		/* maximo de centesimas de grado por mm, de los dos ejes */
	qa[0] = lazos[0].ref;
	qa[1] = lazos[1].ref;
	for (int k = 1; k <= TRAY_PUNTOS; k++) {
		float f = (float)k / TRAY_PUNTOS;
		if (!cin_inversa(x0 + f * dx, y0 + f * dy, lado, &q[0], &q[1])) {
			texto_decimas(t1, (int32_t)((x0 + f * dx) * 10));
			texto_decimas(t2, (int32_t)((y0 + f * dy) * 10));
			snprintf(motivo, sizeof(motivo), "(%s, %s) mm fuera de alcance o de los limites de los ejes (codo de este lado)",
					 t1, t2);
			return motivo;
		}
		for (int i = 0; i < 2; i++) {
			float g = labs(q[i] - qa[i]) / (largo / TRAY_PUNTOS);
			if (g > giro) {
				giro = g;
			}
			qa[i] = q[i];
		}
	}

	if (giro * vel > TRAY_EJE_MAX) {
		vel = TRAY_EJE_MAX / giro;
	}
	tray.x0 = x0;
	tray.y0 = y0;
	tray.dx = dx / largo;
	tray.dy = dy / largo;
	tray.largo = largo;
	tray.s = 0;
	tray.v = 0;
	tray.vmax = vel * 0.02f;
	tray.a = acel * 0.02f * 0.02f;
	tray.lado = lado;
	tray.activo = 1;
	return NULL;
}

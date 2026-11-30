/**
 * @file    tof.c
 * @brief   SIMULADOR: tof1 sale del modelo (sim_tof(), sim.c); tof2 no esta. Misma API que el
 *          tof.c de la PCB (tof_ok, tof_mm, tof_ms, tof_iniciar, tof_actualizar, cmd_tof).
 */
#include <stdio.h>
#include <string.h>
#include "tof.h"
#include "sistema.h"
#include "consola.h"
#include "sim.h"

static const char *const tof_nombre[2] = {"tof1", "tof2"};
uint8_t tof_ok[2];			///< 1 = midiendo (tof1 siempre; tof2 nunca).
uint16_t tof_mm[2] = {TOF_FUERA, TOF_FUERA};	///< Ultima distancia [mm].
uint32_t tof_ms[2];			///< Instante de la ultima medida [ms].

/**
 * @brief "Inicia" un sensor: tof1 simulado anda, tof2 no responde.
 * @param i sensor (0 = tof1, 1 = tof2).
 * @return 1 si quedo andando.
 */
int tof_iniciar(int i)
{
	tof_ok[i] = (i == 0);
	return tof_ok[i];
}

/**
 * @brief Toma la ultima medida del modelo cuando hay una nueva (cada ~33 ms, como el real).
 */
void tof_actualizar(void)
{
	static uint32_t revisado;
	if ((uint32_t)(ms - revisado) < 33) {
		return;
	}
	revisado = ms;
	tof_mm[0] = sim_tof();
	tof_ms[0] = ms;
}

/**
 * @brief Texto de un sensor.
 * @param txt donde se deja.
 * @param n tamano.
 * @param i sensor.
 */
static void tof_texto(char *txt, size_t n, int i)
{
	if (!tof_ok[i]) {
		snprintf(txt, n, "%s=no responde", tof_nombre[i]);
	} else if (tof_mm[i] >= TOF_FUERA) {
		snprintf(txt, n, "%s=fuera de rango", tof_nombre[i]);
	} else {
		snprintf(txt, n, "%s=%u mm", tof_nombre[i], tof_mm[i]);
	}
}

/**
 * @brief tof [live]: ultima medida de los dos sensores (simulados), o una linea cada 100 ms
 *        hasta que llega una tecla.
 * @param argc cantidad de palabras.
 * @param argv palabras de la linea.
 */
void cmd_tof(int argc, const char *const *argv)
{
	char t[2][40];
	char resp[96];
	int live = (argc == 2 && strcmp(argv[1], "live") == 0);

	if (argc > 2 || (argc == 2 && !live)) {
		enviar("ERROR: uso: tof [live]\r\n");
		return;
	}
	if (!live) {
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s (simulado)\r\n", t[0], t[1]);
		enviar(resp);
		return;
	}
	enviar("tof live: cualquier tecla para salir\r\n");
	uint32_t tl = ms;
	while (!consola_hay_tecla()) {
		if (tareas_fondo()) {
			enviar("\r\n");
		}
		if ((uint32_t)(ms - tl) < 100) {
			continue;
		}
		tl += 100;
		tof_texto(t[0], sizeof(t[0]), 0);
		tof_texto(t[1], sizeof(t[1]), 1);
		snprintf(resp, sizeof(resp), "%s   %s\r\n", t[0], t[1]);
		enviar(resp);
	}
	consola_descartar_tecla();
}

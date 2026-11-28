/**
 * @file    sistema.c
 * @brief   Ayudas que comparten los modulos: leer y escribir numeros de la consola y raiz cuadrada.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sistema.h"

/**
 * @brief Convierte un texto a entero y verifica que este en [min, max].
 *
 * atoi("hola") devuelve 0 sin avisar; strtol dice hasta donde pudo leer: si no llego al
 * final del texto, habia algo que no era numero.
 * @param texto texto a convertir.
 * @param min valor minimo aceptado.
 * @param max valor maximo aceptado.
 * @param valor donde se deja el numero si es valido.
 * @return 1 si es un entero dentro del rango; 0 si no.
 */
int leer_entero(const char *texto, int min, int max, int *valor)
{
	char *fin;
	long v = strtol(texto, &fin, 10);
	if (fin == texto || *fin != '\0' || v < min || v > max) {
		return 0;
	}
	*valor = (int)v;
	return 1;
}

/**
 * @brief Escribe un angulo en decimas de grado como texto con un decimal: -123 -> "-12.3".
 * @param txt donde se escribe (al menos 12 caracteres).
 * @param d angulo en decimas de grado.
 */
void texto_decimas(char *txt, int32_t d)
{
	snprintf(txt, 12, "%s%ld.%ld", (d < 0) ? "-" : "", labs(d) / 10, labs(d) % 10);
}

/**
 * @brief Raiz cuadrada por Newton (sin libm). Para los tiempos de la rampa sobra.
 * @param x numero >= 0.
 * @return raiz de x.
 */
float raiz(float x)
{
	float r = (x > 1.0f) ? x : 1.0f;
	if (x <= 0.0f) {
		return 0.0f;
	}
	for (int k = 0; k < 20; k++) {
		r = 0.5f * (r + x / r);
	}
	return r;
}

/**
 * @brief Lee un numero positivo con hasta un decimal ("12", "3.5" o "3,5") en decimas.
 * @param texto lo que escribio el usuario.
 * @param max maximo [decimas].
 * @param valor donde deja el resultado [decimas].
 * @return 1 si es valido y esta entre 1 y max; 0 si no.
 */
int leer_decimas(const char *texto, int32_t max, int32_t *valor)
{
	int32_t d = 0;
	int dig = 0, dec = -1;
	for (const char *p = texto; *p; p++) {
		if (*p >= '0' && *p <= '9' && dec < 1) {
			d = d * 10 + (*p - '0');
			dig++;
			if (dec >= 0) {
				dec++;
			}
			if (d > 100000) {
				return 0;
			}
		} else if ((*p == '.' || *p == ',') && dec < 0) {
			dec = 0;
		} else {
			return 0;
		}
	}
	if (dig == 0) {
		return 0;
	}
	if (dec <= 0) {
		d *= 10;	/* sin decimal (o "3."): pasar a decimas */
	}
	if (d < 1 || d > max) {
		return 0;
	}
	*valor = d;
	return 1;
}

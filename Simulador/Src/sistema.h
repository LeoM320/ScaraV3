/**
 * @file    sistema.h
 * @brief   Lo que comparten todos los modulos: el reloj de milisegundos, las tareas de
 *          fondo y algunas ayudas para leer y escribir numeros en la consola.
 */
#ifndef SISTEMA_H
#define SISTEMA_H

#include <stdint.h>
#include <stddef.h>

#include "stm32f4xx.h"

/** Milisegundos desde el arranque. Lo incrementa el SysTick (main.c). */
extern volatile uint32_t ms;

/**
 * @brief Una pasada de todas las tareas de fondo (finales, lazos, extremo, sensores, buses,
 *        maquina de estados y watchdog). La llama el loop principal y tambien los comandos
 *        "live", que se quedan imprimiendo hasta que llega una tecla.
 * @return 1 si alguna tarea escribio un aviso en la consola (hay que redibujar el prompt).
 */
int tareas_fondo(void);

int leer_entero(const char *texto, int min, int max, int *valor);
int leer_decimas(const char *texto, int32_t max, int32_t *valor);
void texto_decimas(char *txt, int32_t d);
float raiz(float x);

#endif

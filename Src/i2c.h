/**
 * @file    i2c.h
 * @brief   Driver de I2C1 e I2C2 en modo maestro a 100 kHz, por espera activa (sin
 *          interrupciones). Solo se usa desde el loop principal.
 */
#ifndef I2C_H
#define I2C_H

#include <stdint.h>

#include "stm32f4xx.h"

void i2c_iniciar(I2C_TypeDef *i2c);
int i2c_probar(I2C_TypeDef *i2c, uint8_t dir);
int i2c_leer(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, uint8_t *datos, uint8_t n);
int i2c_leer_byte(I2C_TypeDef *i2c, uint8_t dir, uint8_t *dato);
int i2c_escribir(I2C_TypeDef *i2c, uint8_t dir, uint8_t reg, const uint8_t *datos, uint8_t n);

void cmd_i2c(void);

#endif

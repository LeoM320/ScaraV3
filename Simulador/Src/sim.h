/**
 * @file    sim.h
 * @brief   Simulador del robot para la protoboard: reemplaza los encoders, los finales, el
 *          PCF8574, los sensores KY, el tof1 y la caja por un modelo, y deja reales la consola
 *          (UNER con el ESP32), el Modbus (MAX485), el CAN (MCP2515) y los PWM.
 */
#ifndef SIM_H
#define SIM_H

#include <stdint.h>

void sim_iniciar(void);
void sim_1ms(void);
int sim_actualizar(void);

int sim_as5600(int i, uint16_t *raw, const char **iman);
uint8_t sim_fin(int i);
uint8_t sim_ky(int i);
uint8_t sim_pcf(void);
uint16_t sim_tof(void);

void cmd_sim(int argc, const char *const *argv);

#endif

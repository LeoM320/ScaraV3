/**
 * @file    modbus.h
 * @brief   Esclavo Modbus RTU por RS-485 (USART6 + MAX485), 115200 8E1.
 */
#ifndef MODBUS_H
#define MODBUS_H

#include <stdint.h>

extern uint16_t modbus_ok;
extern uint16_t modbus_crc_mal;

void modbus_procesar(void);
void cmd_modbus(int argc, const char *const *argv);

#endif

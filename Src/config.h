/**
 * @file    config.h
 * @brief   Configuracion que sobrevive a un reinicio, guardada en el sector 7 de la flash.
 */
#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/** @brief Lo que se guarda en flash. Los puntos van en las coordenadas de este robot. */
typedef struct {
	uint32_t marca;			///< CONFIG_MARCA: dice que el sector tiene una configuracion valida.
	uint8_t modbus_id;		///< Direccion Modbus de este robot (1..247).
	uint8_t rol;			///< Rol en el CAN: 0 solo (sin CAN), 1 maestro, 2 esclavo.
	uint8_t garra_abre;		///< Angulo del servo con la garra abierta [grados]: 0 o 180 (cerrada = el otro).
	uint8_t libre;			///< Relleno (alinea lo que sigue).
	int16_t punto[2][2];	///< Puntos A (toma) y B (deja): [punto][x, y] [decimas de mm].
	int16_t giro_offset;	///< Se suma a la orientacion medida de la pieza [grados].
	int16_t base[3];		///< Base del robot en el sistema comun del acuerdo (origen en el centro
							///< de la zona I): x, y [decimas de mm] y giro de sus ejes [decimas de grado].
	uint16_t suma;			///< Suma de control de todo lo anterior.
} config_t;

extern config_t cfg;

void config_cargar(void);
const char *config_guardar(void);
void config_guardar_luego(void);
int config_revisar(void);
void cmd_config(int argc, const char *const *argv);

#endif

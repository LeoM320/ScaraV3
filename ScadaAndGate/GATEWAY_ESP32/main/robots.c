/**
 * @file robots.c
 * @brief Maestro Modbus RTU por RS-485 hacia los dos robots (direcciones 1 y 2).
 *
 * Linea: UART GW_MB_UART en GPIO GW_MB_TX / GW_MB_RX, 115200 8E1. La UART del ESP32 en modo
 * RS-485 half duplex maneja sola el pin DE/RE (GW_MB_DE, como RTS): lo sube mientras transmite.
 *
 * Una sola tarea (task_bus) es duena del bus:
 * 1. Si hay un pedido de escritura en la cola, lo manda (funcion 06) y avisa a quien lo pidio.
 * 2. Lee los 64 registros del robot (funcion 03). Si responde excepcion (un robot que solo tiene
 *    los 24 del acuerdo), lee esos 24 y deja el resto en 0.
 * 3. Pausa GW_MB_PAUSA_MS y sigue con el otro robot.
 * Un robot con GW_MB_FALLOS_OFFLINE fallos seguidos pasa a offline y se pregunta solo cada
 * GW_MB_REINTENTO_OFFLINE_MS, asi no frena al otro con su timeout en cada vuelta.
 *
 * Trama RTU: direccion, funcion, datos, CRC16 (byte bajo primero). Los registros van con el
 * byte alto primero.
 */

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "robots.h"

#define MB_BUF			512			///< Buffer de recepcion de la UART (bytes).
#define MB_ESPERA_MS	1000		///< Tiempo maximo que espera quien pide una escritura.
#define MB_RX_MAX		(5 + 2 * ROBOT_REGS + 32)	///< Bytes que se juntan como maximo esperando una respuesta.
#define MB_REPRUEBA_US	(10 * 1000000LL)	///< Con un robot leido de a 24, cada cuanto se prueba de nuevo con 64.

/** Resultado de una transaccion. */
typedef enum {
	MB_OK,			///< Respuesta valida.
	MB_EXCEPCION,	///< El esclavo respondio una excepcion Modbus.
	MB_FALLO,		///< Timeout, largo, direccion o CRC incorrectos.
} mb_res_t;

/** Pedido de escritura que viaja por la cola hacia task_bus. */
typedef struct {
	uint8_t robot;			///< 1 o 2.
	uint16_t reg;			///< Offset del registro (numero menos 40001).
	uint16_t valor;			///< Valor.
	TaskHandle_t quien;		///< Tarea a la que se avisa el resultado.
} escritura_t;

static const char *TAG = "robots";				///< Etiqueta para ESP_LOG.
static robot_t robots[ROBOTS];					///< Ultima lectura de cada robot.
static SemaphoreHandle_t accesoDatos = NULL;	///< Mutex de robots[].
static QueueHandle_t colaEscritura = NULL;		///< Pedidos de escritura hacia task_bus.

/* ============================================================================== RTU */

/**
 * @brief CRC-16 de Modbus (polinomio 0xA001 reflejado, inicio 0xFFFF).
 * @param d datos.
 * @param n cantidad de bytes.
 * @return CRC (en la trama va el byte bajo primero).
 */
static uint16_t crc16(const uint8_t *d, int n){
	uint16_t crc = 0xFFFF;			// acumulado
	for(int i = 0; i < n; i++){
		crc ^= d[i];
		for(int b = 0; b < 8; b++){
			crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
		}
	}
	return crc;
}

/**
 * @brief Busca en lo recibido una respuesta completa del esclavo: direccion y funcion del
 *        pedido, largo (excepcion = 5 bytes, normal = esperado) y CRC correcto.
 * @param b bytes recibidos.
 * @param n cantidad.
 * @param pedido pedido (direccion y funcion).
 * @param esperado largo de una respuesta normal, con CRC.
 * @return posicion de la trama en b, o -1 si todavia no hay una valida.
 */
static int buscar_trama(const uint8_t *b, int n, const uint8_t *pedido, int esperado){
	for(int o = 0; o + 5 <= n; o++){
		if(b[o] != pedido[0] || (b[o + 1] & 0x7F) != pedido[1]){
			continue;
		}
		int total = (b[o + 1] & 0x80) ? 5 : esperado;	// largo de esta trama
		if(o + total <= n && crc16(b + o, total - 2) == (b[o + total - 2] | (b[o + total - 1] << 8))){
			return o;
		}
	}
	return -1;
}

/**
 * @brief Manda un pedido (le agrega el CRC) y espera la respuesta.
 *
 * Junta todo lo que llega hasta GW_MB_TIMEOUT_MS despues de transmitir y lo va decodificando:
 * la respuesta es la primera trama con la direccion y la funcion del pedido y el CRC bien
 * (ver buscar_trama). Asi no importa lo que entre antes o despues: por ejemplo el 0x00 que
 * mete el divisor de RO cuando el MAX485 apaga su receptor mientras el ESP transmite.
 * @param pedido direccion, funcion y datos (sin CRC).
 * @param n bytes del pedido.
 * @param resp donde se deja la respuesta.
 * @param esperado largo de una respuesta normal, con CRC.
 * @return MB_OK, MB_EXCEPCION (resp[2] = codigo) o MB_FALLO.
 */
static mb_res_t transaccion(const uint8_t *pedido, int n, uint8_t *resp, int esperado){
	uint8_t t[16];					// pedido con CRC
	uint8_t b[MB_RX_MAX];			// bytes recibidos
	uint16_t crc = crc16(pedido, n);	// CRC del pedido
	int k = 0;						// bytes recibidos
	int o = -1;						// posicion de la respuesta en b
	int64_t limite;					// fin de la espera [us]
	memcpy(t, pedido, n);
	t[n] = crc & 0xFF;
	t[n + 1] = crc >> 8;
	uart_flush_input(CONFIG_GW_MB_UART);
	uart_write_bytes(CONFIG_GW_MB_UART, t, n + 2);
	uart_wait_tx_done(CONFIG_GW_MB_UART, pdMS_TO_TICKS(20));
	limite = esp_timer_get_time() + CONFIG_GW_MB_TIMEOUT_MS * 1000LL;
	while(o < 0 && k < MB_RX_MAX && esp_timer_get_time() < limite){
		int m = uart_read_bytes(CONFIG_GW_MB_UART, b + k, MB_RX_MAX - k, 1);	// bytes nuevos (espera 1 tick como mucho)
		if(m > 0){
			k += m;
			o = buscar_trama(b, k, pedido, esperado);
		}
	}
	if(o < 0){
		return MB_FALLO;
	}
	memcpy(resp, b + o, (b[o + 1] & 0x80) ? 5 : esperado);
	return (resp[1] & 0x80) ? MB_EXCEPCION : MB_OK;
}

/**
 * @brief Funcion 03: lee cantidad registros desde inicio.
 * @param id direccion del esclavo.
 * @param inicio offset del primer registro.
 * @param cantidad cantidad (1..ROBOT_REGS).
 * @param regs donde se guardan.
 * @return MB_OK, MB_EXCEPCION o MB_FALLO.
 */
static mb_res_t leer(int id, int inicio, int cantidad, uint16_t *regs){
	uint8_t pedido[6] = {id, 3, inicio >> 8, inicio, cantidad >> 8, cantidad};	// pedido
	uint8_t resp[5 + 2 * ROBOT_REGS];	// respuesta
	mb_res_t r = transaccion(pedido, 6, resp, 5 + 2 * cantidad);	// resultado
	if(r == MB_OK && resp[2] != 2 * cantidad){
		return MB_FALLO;
	}
	if(r == MB_OK){
		for(int i = 0; i < cantidad; i++){
			regs[i] = (resp[3 + 2 * i] << 8) | resp[4 + 2 * i];
		}
	}
	return r;
}

/**
 * @brief Funcion 06: escribe un registro y verifica el eco.
 * @param id direccion del esclavo.
 * @param reg offset del registro.
 * @param valor valor.
 * @return true si respondio el eco exacto.
 */
static bool escribir(int id, uint16_t reg, uint16_t valor){
	uint8_t pedido[6] = {id, 6, reg >> 8, reg, valor >> 8, valor};	// pedido
	uint8_t resp[8];				// respuesta (eco)
	return transaccion(pedido, 6, resp, 8) == MB_OK && memcmp(pedido, resp, 6) == 0;
}

/* ============================================================================= TAREA */

/**
 * @brief Tarea duena del bus: escrituras pendientes, lectura de R1, pausa, R2, pausa...
 * @param pvParam no se usa.
 */
static void task_bus(void *pvParam){
	uint16_t regs[ROBOT_REGS];			// lectura nueva
	uint8_t fallos[ROBOTS] = {0};		// consultas fallidas seguidas
	uint8_t cantidad[ROBOTS] = {ROBOT_REGS, ROBOT_REGS};	// registros que se le leen a cada uno
	int64_t reprueba[ROBOTS] = {0};		// ultima vez que se probo con el mapa completo (us)
	int64_t ultima[ROBOTS] = {0};		// ultima consulta (us)
	escritura_t e;						// pedido de escritura
	mb_res_t r;							// resultado de la lectura
	while(1){
		for(int i = 0; i < ROBOTS; i++){
			if(xQueueReceive(colaEscritura, &e, 0) == pdTRUE){
				bool ok = escribir(e.robot, e.reg, e.valor);	// resultado
				ESP_LOGI(TAG, "R%d: %d = %u %s", e.robot, e.reg + 40001, e.valor, ok ? "ok" : "sin confirmar");
				xTaskNotify(e.quien, ok ? 2 : 1, eSetValueWithOverwrite);
				vTaskDelay(pdMS_TO_TICKS(CONFIG_GW_MB_PAUSA_MS));
			}
			int64_t ahora = esp_timer_get_time();	// instante actual (us)
			if(fallos[i] >= CONFIG_GW_MB_FALLOS_OFFLINE && ahora - ultima[i] < CONFIG_GW_MB_REINTENTO_OFFLINE_MS * 1000LL){
				continue;
			}
			ultima[i] = ahora;
			memset(regs, 0, sizeof(regs));
			if(cantidad[i] == ROBOT_REGS_MIN && ahora - reprueba[i] >= MB_REPRUEBA_US){
				// Puede ser uno nuestro que fallo un rato (ruido, reinicio): se prueba con 64.
				reprueba[i] = ahora;
				if(leer(i + 1, 0, ROBOT_REGS, regs) == MB_OK){
					cantidad[i] = ROBOT_REGS;
					ESP_LOGI(TAG, "Robot %d: mapa completo (40001..40064)", i + 1);
				}
				memset(regs, 0, sizeof(regs));
			}
			r = leer(i + 1, 0, cantidad[i], regs);
			if(r != MB_OK && cantidad[i] == ROBOT_REGS){
				// Robot que solo tiene el acuerdo (HoldingRegisters[32]): puede contestar con
				// excepcion o no contestar a un pedido de 64. Se prueba con 24 y se recuerda.
				r = leer(i + 1, 0, ROBOT_REGS_MIN, regs);
				if(r == MB_OK){
					cantidad[i] = ROBOT_REGS_MIN;
					ESP_LOGI(TAG, "Robot %d: solo registros del acuerdo (40001..40024)", i + 1);
				}
			}
			xSemaphoreTake(accesoDatos, portMAX_DELAY);
			if(r == MB_OK){
				if(!robots[i].online){
					ESP_LOGI(TAG, "Robot %d en linea", i + 1);
				}
				memcpy(robots[i].reg, regs, sizeof(regs));
				robots[i].online = true;
				robots[i].n = cantidad[i];
				fallos[i] = 0;
			}else if(fallos[i] < 255 && ++fallos[i] == CONFIG_GW_MB_FALLOS_OFFLINE){
				robots[i].online = false;
				cantidad[i] = ROBOT_REGS;	// al volver se prueba de nuevo con el mapa completo
				ESP_LOGW(TAG, "Robot %d sin respuesta", i + 1);
			}
			xSemaphoreGive(accesoDatos);
			vTaskDelay(pdMS_TO_TICKS(CONFIG_GW_MB_PAUSA_MS));
		}
		vTaskDelay(1);					// cede la CPU aunque los dos esten offline
	}
}

/* =============================================================================== API */

void robots_iniciar(void){
	uart_config_t cfg = {
		.baud_rate = CONFIG_GW_MB_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_EVEN,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};
	accesoDatos = xSemaphoreCreateMutex();
	colaEscritura = xQueueCreate(2, sizeof(escritura_t));
	ESP_ERROR_CHECK(uart_driver_install(CONFIG_GW_MB_UART, MB_BUF, 0, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(CONFIG_GW_MB_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(CONFIG_GW_MB_UART, CONFIG_GW_MB_TX, CONFIG_GW_MB_RX, CONFIG_GW_MB_DE, UART_PIN_NO_CHANGE));
	ESP_ERROR_CHECK(uart_set_mode(CONFIG_GW_MB_UART, UART_MODE_RS485_HALF_DUPLEX));
	xTaskCreate(task_bus, "bus", 4096, NULL, 5, NULL);
	ESP_LOGI(TAG, "Modbus RTU en UART%d: TX%d RX%d DE%d, %d 8E1", CONFIG_GW_MB_UART,
			 CONFIG_GW_MB_TX, CONFIG_GW_MB_RX, CONFIG_GW_MB_DE, CONFIG_GW_MB_BAUD);
}

bool robots_leer(int robot, robot_t *destino){
	if(robot < 1 || robot > ROBOTS){
		return false;
	}
	xSemaphoreTake(accesoDatos, portMAX_DELAY);
	*destino = robots[robot - 1];
	xSemaphoreGive(accesoDatos);
	return true;
}

bool robots_escribir(int robot, int reg, uint16_t valor){
	escritura_t e = {.robot = robot, .reg = reg - 40001, .valor = valor, .quien = xTaskGetCurrentTaskHandle()};	// pedido
	if(robot < 1 || robot > ROBOTS || reg < 40001 || reg >= 40001 + ROBOT_REGS){
		return false;
	}
	ulTaskNotifyTake(pdTRUE, 0);		// descarta un aviso viejo de una espera vencida
	if(xQueueSend(colaEscritura, &e, pdMS_TO_TICKS(MB_ESPERA_MS)) != pdTRUE){
		return false;
	}
	return ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(MB_ESPERA_MS)) == 2;
}

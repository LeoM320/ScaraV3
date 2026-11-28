/**
 * @file consola.c
 * @brief Consola de nuestro STM32 por la UART GW_CON_UART (GPIO GW_CON_TX / GW_CON_RX), 115200 8N1.
 *
 * Por la misma linea viajan dos cosas:
 * - Texto de la consola (microrl): lo que imprime el STM32. Se guarda en un log circular sin
 *   '\r' ni secuencias de escape, que la web lee con /api/log.
 * - Tramas UNER: 'U' 'N' 'E' 'R' LEN ':' CMD payload CHK (CHK = XOR de lo anterior).
 *   | CMD  | Pedido           | Respuesta                                 |
 *   |------|------------------|-------------------------------------------|
 *   | 0x42 | CONSOLA [texto]  | [1 aceptada / 0 todavia corre la anterior]|
 *   | 0xFF | -                | ERROR [cmd, codigo]                       |
 *
 * task_consola lee la UART sin parar: separa las tramas del texto con la misma maquina de
 * estados que el STM32 (uner.c). Cuando llega una respuesta la deja en respuesta y libera
 * el semaforo llego, que es lo que espera consola_ejecutar.
 */

#include <string.h>
#include "esp_log.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "consola.h"

#define CON_BAUD		115200		///< Baudrate de la consola.
#define CON_BUF			1024		///< Buffer de recepcion de la UART.
#define CON_ESPERA_MS	300			///< Tiempo maximo de respuesta del STM32.
#define LOG_TAM			4096		///< Texto que se guarda (bytes).
#define UNER_CONSOLA	0x42		///< Ejecuta una linea.
#define UNER_ERROR		0xFF		///< Respuesta de error.
#define UNER_MAX		(CONSOLA_LINEA + 1)	///< Carga maxima (CMD + payload).

static const char *TAG = "consola";			///< Etiqueta para ESP_LOG.
static char logBuf[LOG_TAM];				///< Log circular.
static uint32_t logTotal = 0;				///< Bytes que entraron al log desde el arranque.
static SemaphoreHandle_t accesoLog = NULL;	///< Mutex de logBuf y logTotal.
static SemaphoreHandle_t accesoTx = NULL;	///< Mutex: un pedido a la vez.
static SemaphoreHandle_t llego = NULL;		///< Binario: llego una respuesta.
static uint8_t respuesta[3];				///< Carga de la ultima respuesta (CMD, a, b).

/* ============================================================================== LOG */

/**
 * @brief Agrega texto al log. Saca '\r', los caracteres de control y las secuencias de
 *        escape ANSI (microrl las usa para redibujar el prompt).
 * @param d bytes.
 * @param n cantidad.
 */
static void log_agregar(const uint8_t *d, int n){
	static bool escape = false;		// dentro de una secuencia ESC [ ... letra
	xSemaphoreTake(accesoLog, portMAX_DELAY);
	for(int i = 0; i < n; i++){
		if(escape){
			escape = !((d[i] >= 'A' && d[i] <= 'Z') || (d[i] >= 'a' && d[i] <= 'z'));
		}else if(d[i] == 0x1B){
			escape = true;
		}else if(d[i] >= 0x20 || d[i] == '\n'){
			logBuf[logTotal % LOG_TAM] = d[i];
			logTotal++;
		}
	}
	xSemaphoreGive(accesoLog);
}

/* ============================================================================ TAREA */

/**
 * @brief Lee la UART: los bytes que forman una trama UNER valida van a respuesta; el resto
 *        al log.
 * @param pvParam no se usa.
 */
static void task_consola(void *pvParam){
	uint8_t t[UNER_MAX + 7];		// trama que se va juntando
	uint8_t buf[64];				// bloque leido
	int pos = 0;					// bytes de t que ya encajaron
	while(1){
		int n = uart_read_bytes(CONFIG_GW_CON_UART, buf, sizeof(buf), pdMS_TO_TICKS(20));	// bytes leidos
		for(int i = 0; i < n; i++){
			uint8_t d = buf[i];		// byte
			t[pos++] = d;
			if((pos <= 4 && d != "UNER"[pos - 1]) || (pos == 5 && (d < 2 || d > UNER_MAX + 1)) || (pos == 6 && d != ':')){
				log_agregar(t, pos - 1);	// no era trama: es texto
				pos = 0;
				if(d == 'U'){
					t[pos++] = 'U';
				}else{
					log_agregar(&d, 1);
				}
			}else if(pos > 6 && pos == 6 + t[4]){
				uint8_t chk = 0;	// XOR
				for(int j = 0; j < pos - 1; j++){
					chk ^= t[j];
				}
				if(chk == t[pos - 1]){
					memset(respuesta, 0, sizeof(respuesta));
					memcpy(respuesta, &t[6], t[4] - 1 > 3 ? 3 : t[4] - 1);
					xSemaphoreGive(llego);
				}
				pos = 0;
			}
		}
	}
}

/* ============================================================================== API */

void consola_iniciar(void){
	uart_config_t cfg = {
		.baud_rate = CON_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_DEFAULT,
	};
	accesoLog = xSemaphoreCreateMutex();
	accesoTx = xSemaphoreCreateMutex();
	llego = xSemaphoreCreateBinary();
	ESP_ERROR_CHECK(uart_driver_install(CONFIG_GW_CON_UART, CON_BUF, 0, 0, NULL, 0));
	ESP_ERROR_CHECK(uart_param_config(CONFIG_GW_CON_UART, &cfg));
	ESP_ERROR_CHECK(uart_set_pin(CONFIG_GW_CON_UART, CONFIG_GW_CON_TX, CONFIG_GW_CON_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
	xTaskCreate(task_consola, "consola", 3072, NULL, 5, NULL);
	ESP_LOGI(TAG, "Consola del STM32 en UART%d: TX%d RX%d", CONFIG_GW_CON_UART, CONFIG_GW_CON_TX, CONFIG_GW_CON_RX);
}

int consola_ejecutar(const char *texto){
	uint8_t t[UNER_MAX + 7];		// trama
	uint8_t chk = 0;				// XOR
	int n = strlen(texto);			// largo
	int res = CONSOLA_SIN_RESPUESTA;	// resultado
	if(n < 1 || n > CONSOLA_LINEA){
		return CONSOLA_INVALIDA;
	}
	for(int i = 0; i < n; i++){
		if(texto[i] < ' ' || texto[i] > '~'){
			return CONSOLA_INVALIDA;
		}
	}
	memcpy(t, "UNER", 4);
	t[4] = n + 2;
	t[5] = ':';
	t[6] = UNER_CONSOLA;
	memcpy(&t[7], texto, n);
	for(int i = 0; i < 7 + n; i++){
		chk ^= t[i];
	}
	t[7 + n] = chk;
	xSemaphoreTake(accesoTx, portMAX_DELAY);
	xSemaphoreTake(llego, 0);		// descarta una respuesta vieja
	uart_write_bytes(CONFIG_GW_CON_UART, t, 8 + n);
	if(xSemaphoreTake(llego, pdMS_TO_TICKS(CON_ESPERA_MS)) == pdTRUE){
		if(respuesta[0] == UNER_CONSOLA){
			res = respuesta[1] ? CONSOLA_OK : CONSOLA_OCUPADO;
		}else{
			res = CONSOLA_INVALIDA;	// ERROR del STM32 (texto que no le gusto)
		}
	}
	xSemaphoreGive(accesoTx);
	return res;
}

int consola_log(uint32_t desde, char *dst, int n, uint32_t *total){
	int k = 0;						// bytes copiados
	xSemaphoreTake(accesoLog, portMAX_DELAY);
	if(desde > logTotal || logTotal - desde > LOG_TAM){
		desde = (logTotal > LOG_TAM) ? logTotal - LOG_TAM : 0;	// lo mas viejo que queda
	}
	while(desde < logTotal && k < n){
		dst[k++] = logBuf[desde % LOG_TAM];
		desde++;
	}
	*total = desde;
	xSemaphoreGive(accesoLog);
	return k;
}

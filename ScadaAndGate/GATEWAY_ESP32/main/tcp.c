/**
 * @file tcp.c
 * @brief Servidor TCP UNER para el SCADA.
 *
 * Trama: 'U' 'N' 'E' 'R' LEN ':' CMD payload CHK
 *        LEN = bytes de (CMD + payload) + 1, CHK = XOR de todo lo anterior. Numeros little endian.
 *
 * | CMD  | Nombre    | Pedido                  | Respuesta                                  |
 * |------|-----------|-------------------------|--------------------------------------------|
 * | 0x20 | GET_ROBOT | [robot 1..2]            | [robot, online, 64 x u16] (40001..40064)   |
 * | 0x23 | GET_LOG   | [desde u32]             | [total u32, texto de la consola del STM32] |
 * | 0x24 | GET_WIFI  | -                       | JSON de la red                             |
 * | 0x25 | GET_REDES | -                       | JSON de las redes que ve (~2 s)            |
 * | 0x30 | ESCRIBIR  | [robot, reg u16, val u16] | [robot, 1 confirmo / 0 no]               |
 * | 0x33 | CONSOLA   | [texto]                 | [resultado CONSOLA_*]                      |
 * | 0x34 | SET_WIFI  | [ssid 0 clave 0 ip]     | [1 guardada / 0 invalida], despues reconecta |
 * | 0xFF | ERROR     | -                       | [cmd, codigo] 1 desconocido, 2 largo, 3 checksum, 4 parametro |
 *
 * Los registros van crudos (el SCADA los decodifica igual que la pagina). Al aceptar un
 * cliente se activan SO_KEEPALIVE y un timeout de recepcion: si el SCADA desaparece sin
 * cerrar, recv() falla, se cierra y se vuelve a accept().
 */

#include <string.h>
#include "esp_log.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robots.h"
#include "consola.h"
#include "wifi.h"
#include "tcp.h"

#define UNER_MAX_CARGA		250		///< Carga maxima (CMD + payload).

#define CMD_GET_ROBOT		0x20	///< Registros de un robot.
#define CMD_GET_LOG			0x23	///< Salida de la consola del STM32.
#define CMD_GET_WIFI		0x24	///< Estado WiFi.
#define CMD_GET_REDES		0x25	///< Redes visibles.
#define CMD_ESCRIBIR		0x30	///< Escribe un registro de un robot.
#define CMD_CONSOLA			0x33	///< Linea de consola a nuestro robot.
#define CMD_SET_WIFI		0x34	///< Cambia la red de la STA.
#define CMD_ERROR			0xFF	///< Respuesta de error.

#define ERR_CMD				0x01	///< CMD desconocido.
#define ERR_LARGO			0x02	///< Largo invalido.
#define ERR_CHECKSUM		0x03	///< Checksum incorrecto.
#define ERR_PARAMETRO		0x04	///< Parametro fuera de rango.

static const char *TAG = "tcp";		///< Etiqueta para ESP_LOG.
static uint8_t resp[UNER_MAX_CARGA];	///< Respuesta (CMD + payload); un cliente a la vez.

/* ========================================================================== TRAMAS */

/**
 * @brief Arma la trama con resp[0..n-1] y la manda.
 * @param sock socket del cliente.
 * @param n bytes de carga.
 */
static void enviar(int sock, int n){
	uint8_t t[UNER_MAX_CARGA + 7];	// trama
	uint8_t chk = 0;				// XOR
	memcpy(t, "UNER", 4);
	t[4] = n + 1;
	t[5] = ':';
	memcpy(&t[6], resp, n);
	for(int i = 0; i < 6 + n; i++){
		chk ^= t[i];
	}
	t[6 + n] = chk;
	send(sock, t, 7 + n, 0);
}

/**
 * @brief Responde ERROR [cmd, codigo].
 * @param sock socket.
 * @param cmd comando que lo provoco.
 * @param codigo ERR_*.
 */
static void enviar_error(int sock, uint8_t cmd, uint8_t codigo){
	resp[0] = CMD_ERROR;
	resp[1] = cmd;
	resp[2] = codigo;
	enviar(sock, 3);
}

/* ======================================================================== COMANDOS */

/**
 * @brief Atiende una trama valida. Arma la respuesta en resp y devuelve su largo, o un
 *        codigo de error negativo.
 * @param c CMD + payload.
 * @param n bytes de carga.
 * @return largo de la respuesta (> 0) o -ERR_*.
 */
static int atender(const uint8_t *c, int n){
	robot_t r;						// lectura de un robot
	char texto[UNER_MAX_CARGA];		// payload como texto
	uint32_t desde;					// posicion del log
	uint32_t total;					// posicion siguiente
	int k;							// largo
	resp[0] = c[0];
	switch(c[0]){
	case CMD_GET_ROBOT:
		if(n != 2){
			return -ERR_LARGO;
		}
		if(!robots_leer(c[1], &r)){
			return -ERR_PARAMETRO;
		}
		resp[1] = c[1];
		resp[2] = !r.online ? 0 : (r.n == ROBOT_REGS_MIN) ? 2 : 1;	// 2: solo el acuerdo
		for(int i = 0; i < ROBOT_REGS; i++){
			resp[3 + 2 * i] = r.reg[i] & 0xFF;
			resp[4 + 2 * i] = r.reg[i] >> 8;
		}
		return 3 + 2 * ROBOT_REGS;
	case CMD_GET_LOG:
		if(n != 5){
			return -ERR_LARGO;
		}
		desde = c[1] | (c[2] << 8) | (c[3] << 16) | ((uint32_t)c[4] << 24);
		k = consola_log(desde, (char *)&resp[5], UNER_MAX_CARGA - 5, &total);
		memcpy(&resp[1], &total, 4);	// el ESP32 es little endian
		return 5 + k;
	case CMD_GET_WIFI:
	case CMD_GET_REDES:
		if(n != 1){
			return -ERR_LARGO;
		}
		k = (c[0] == CMD_GET_WIFI) ? wifi_json(texto, sizeof(texto)) : wifi_redes_json(texto, sizeof(texto) - 1);
		k = k > UNER_MAX_CARGA - 1 ? UNER_MAX_CARGA - 1 : k;
		memcpy(&resp[1], texto, k);
		return 1 + k;
	case CMD_ESCRIBIR:
		if(n != 6){
			return -ERR_LARGO;
		}
		if(c[1] < 1 || c[1] > ROBOTS){
			return -ERR_PARAMETRO;
		}
		resp[1] = c[1];
		resp[2] = robots_escribir(c[1], c[2] | (c[3] << 8), c[4] | (c[5] << 8));
		return 3;
	case CMD_CONSOLA:
		if(n < 2 || n - 1 > CONSOLA_LINEA){
			return -ERR_LARGO;
		}
		memcpy(texto, &c[1], n - 1);
		texto[n - 1] = '\0';
		resp[1] = consola_ejecutar(texto);
		return 2;
	case CMD_SET_WIFI:{
		char *clave;				// segundo texto
		char *ip;					// tercero
		memcpy(texto, &c[1], n - 1);
		texto[n - 1] = '\0';
		clave = memchr(texto, '\0', n - 1);
		ip = clave ? memchr(clave + 1, '\0', texto + n - 1 - clave) : NULL;
		if(!ip || ip >= texto + n - 1){
			return -ERR_PARAMETRO;
		}
		resp[1] = wifi_cambiar(texto, clave + 1, ip + 1);
		return 2;
	}
	default:
		return -ERR_CMD;
	}
}

/**
 * @brief Maquina de estados de recepcion, un byte por llamada. pos dice cuantos bytes ya
 *        encajaron ('U' 'N' 'E' 'R', LEN valido, ':'); si uno no encaja se busca otra 'U'.
 * @param sock socket (para responder).
 * @param d byte recibido.
 * @param t trama que se va juntando.
 * @param pos bytes aceptados; se actualiza.
 */
static void recibir(int sock, uint8_t d, uint8_t *t, int *pos){
	t[(*pos)++] = d;
	if((*pos <= 4 && d != "UNER"[*pos - 1]) || (*pos == 5 && (d < 2 || d > UNER_MAX_CARGA + 1)) || (*pos == 6 && d != ':')){
		*pos = 0;
		if(d == 'U'){
			t[(*pos)++] = 'U';
		}
		return;
	}
	if(*pos > 6 && *pos == 6 + t[4]){
		int n = t[4] - 1;			// bytes de carga
		uint8_t chk = 0;			// XOR
		int k;						// largo de la respuesta o -error
		*pos = 0;
		for(int i = 0; i < 6 + n; i++){
			chk ^= t[i];
		}
		if(chk != t[6 + n]){
			enviar_error(sock, t[6], ERR_CHECKSUM);
			return;
		}
		k = atender(&t[6], n);
		if(k > 0){
			enviar(sock, k);
		}else{
			enviar_error(sock, t[6], -k);
		}
	}
}

/* ============================================================================ TAREA */

/**
 * @brief Servidor: escucha en todas las interfaces (STA y AP) y atiende un cliente a la vez.
 * @param pvParam no se usa.
 */
static void task_tcp(void *pvParam){
	struct sockaddr_in dir = {
		.sin_family = AF_INET,
		.sin_port = htons(CONFIG_GW_TCP_PUERTO),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};
	struct timeval tv = {.tv_sec = CONFIG_GW_TCP_RX_TIMEOUT_S};	// timeout de recv
	int si = 1;						// opcion activada
	int idle = 5;					// s sin trafico antes del primer sondeo keepalive
	int intvl = 2;					// s entre sondeos
	int cnt = 3;					// sondeos sin respuesta antes de cortar
	uint8_t buf[64];				// bloque recibido
	uint8_t t[UNER_MAX_CARGA + 7];	// trama
	int srv = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);	// socket que escucha
	setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &si, sizeof(si));
	bind(srv, (struct sockaddr *)&dir, sizeof(dir));
	listen(srv, 1);
	while(1){
		int cli = accept(srv, NULL, NULL);	// cliente
		int n;						// bytes recibidos
		int pos = 0;				// estado de la recepcion
		if(cli < 0){
			continue;
		}
		setsockopt(cli, SOL_SOCKET, SO_KEEPALIVE, &si, sizeof(si));
		setsockopt(cli, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
		setsockopt(cli, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
		setsockopt(cli, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
		setsockopt(cli, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
		setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &si, sizeof(si));
		ESP_LOGI(TAG, "SCADA conectado");
		while((n = recv(cli, buf, sizeof(buf), 0)) > 0){
			for(int i = 0; i < n; i++){
				recibir(cli, buf[i], t, &pos);
			}
		}
		ESP_LOGI(TAG, "SCADA desconectado");
		close(cli);
	}
}

/* ============================================================================== API */

void tcp_iniciar(void){
	xTaskCreate(task_tcp, "tcp", 6144, NULL, 5, NULL);
}

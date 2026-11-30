/**
 * @file hmi.c
 * @brief Servidor HTTP con la pagina y la API REST.
 *
 * La pagina es la misma para la HMI (entrando por el AP, con control) y para el SCADA (solo
 * visualizacion). El gateway no interpreta los registros: los manda crudos y la pagina los
 * decodifica, asi el mapa de registros esta en un solo lugar del lado web.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_http_server.h"
#include "nvs.h"
#include "robots.h"
#include "wifi.h"
#include "hmi.h"

#define HMI_SOCKETS		6			///< Conexiones HTTP abiertas a la vez.
#define HMI_NVS			"hmi"		///< Espacio de NVS de la pagina.
#define HMI_VISTA_MAX	1024		///< Tamano maximo del JSON de la vista (con NUL).

extern const char paginaInicio[] asm("_binary_index_html_start");	///< HTML embebido (con NUL final).
extern const char paginaFin[] asm("_binary_index_html_end");		///< Fin del HTML.

static const char *TAG = "hmi";		///< Etiqueta para ESP_LOG.

/* ======================================================================= AUXILIARES */

/**
 * @brief Responde un JSON (o texto) con Cache-Control: no-store.
 * @param req pedido.
 * @param tipo tipo MIME.
 * @param buf cuerpo.
 * @param n largo (HTTPD_RESP_USE_STRLEN si es texto con NUL).
 * @return resultado de httpd_resp_send.
 */
static esp_err_t responder(httpd_req_t *req, const char *tipo, const char *buf, int n){
	httpd_resp_set_type(req, tipo);
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_send(req, buf, n);
}

/**
 * @brief Lee el cuerpo completo del pedido.
 * @param req pedido.
 * @param buf destino (queda con NUL).
 * @param tam tamano.
 * @return true si entro entero.
 */
static bool leer_cuerpo(httpd_req_t *req, char *buf, int tam){
	int n = 0;						// bytes leidos
	if(req->content_len >= (size_t)tam){
		return false;
	}
	while(n < (int)req->content_len){
		int r = httpd_req_recv(req, buf + n, req->content_len - n);	// resultado
		if(r <= 0){
			return false;
		}
		n += r;
	}
	buf[n] = '\0';
	return true;
}

/**
 * @brief Saca un valor de un texto urlencoded (key=valor&...) y lo decodifica ('+' es
 *        espacio, %XX es un byte).
 * @param txt texto.
 * @param clave nombre.
 * @param val destino.
 * @param tam tamano.
 * @return false si no esta.
 */
static bool valor(const char *txt, const char *clave, char *val, int tam){
	char *d = val;					// destino
	char hex[3] = {0};				// dos digitos de %XX
	if(httpd_query_key_value(txt, clave, val, tam) != ESP_OK){
		return false;
	}
	for(char *s = val; *s; s++){
		if(*s == '+'){
			*d++ = ' ';
		}else if(*s == '%' && s[1] && s[2]){
			hex[0] = s[1];
			hex[1] = s[2];
			*d++ = (char)strtol(hex, NULL, 16);
			s += 2;
		}else{
			*d++ = *s;
		}
	}
	*d = '\0';
	return true;
}

/* =========================================================================== RUTAS */

/**
 * @brief GET /: la pagina.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t get_pagina(httpd_req_t *req){
	httpd_resp_set_type(req, "text/html");
	return httpd_resp_send(req, paginaInicio, paginaFin - paginaInicio - 1);	// sin el NUL
}

/**
 * @brief GET /api/estado: registros crudos de los dos robots.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t get_estado(httpd_req_t *req){
	char buf[40 + ROBOTS * (30 + 6 * ROBOT_REGS)];	// JSON (cada registro ocupa hasta 6 caracteres)
	robot_t r;						// lectura
	int k = snprintf(buf, sizeof(buf), "{\"fuente\":\"gateway\",\"r\":[");	// largo
	for(int i = 1; i <= ROBOTS; i++){
		robots_leer(i, &r);
		k += snprintf(buf + k, sizeof(buf) - k, "%s{\"online\":%d,\"n\":%u,\"reg\":", i > 1 ? "," : "", r.online, r.n);
		for(int j = 0; j < ROBOT_REGS; j++){
			k += snprintf(buf + k, sizeof(buf) - k, "%c%u", j ? ',' : '[', r.reg[j]);
		}
		k += snprintf(buf + k, sizeof(buf) - k, "]}");
	}
	k += snprintf(buf + k, sizeof(buf) - k, "]}");
	return responder(req, "application/json", buf, k);
}

/**
 * @brief POST /api/escribir?r=1&reg=40006&v=1: 200 {"ok":1}; 502 si el robot no confirmo;
 *        400 si faltan datos.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t post_escribir(httpd_req_t *req){
	char q[64];						// query
	char r[4], reg[8], v[8];		// valores
	if(httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK || !valor(q, "r", r, sizeof(r)) ||
	   !valor(q, "reg", reg, sizeof(reg)) || !valor(q, "v", v, sizeof(v))){
		return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "faltan r, reg o v");
	}
	if(!robots_escribir(atoi(r), atoi(reg), (uint16_t)atoi(v))){
		httpd_resp_set_status(req, "502 Bad Gateway");
		return httpd_resp_send(req, "el robot no confirmo", HTTPD_RESP_USE_STRLEN);
	}
	return responder(req, "application/json", "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief GET /api/wifi: estado de la red.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t get_wifi(httpd_req_t *req){
	char buf[320];					// JSON
	return responder(req, "application/json", buf, wifi_json(buf, sizeof(buf)));
}

/**
 * @brief GET /api/wifi/redes: escanea (~2 s).
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t get_redes(httpd_req_t *req){
	static char buf[2400];			// JSON
	return responder(req, "application/json", buf, wifi_redes_json(buf, sizeof(buf)));
}

/**
 * @brief POST /api/wifi con cuerpo ssid=&pass=&ip= (ip vacia = DHCP): guarda y reconecta.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t post_wifi(httpd_req_t *req){
	char cuerpo[300];				// cuerpo
	char ssid[100], pass[200], ip[50];	// valores
	if(!leer_cuerpo(req, cuerpo, sizeof(cuerpo)) || !valor(cuerpo, "ssid", ssid, sizeof(ssid))){
		return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "falta ssid");
	}
	if(!valor(cuerpo, "pass", pass, sizeof(pass))){
		pass[0] = '\0';
	}
	if(!valor(cuerpo, "ip", ip, sizeof(ip))){
		ip[0] = '\0';
	}
	if(!wifi_cambiar(ssid, pass, ip)){
		return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid 1..32, clave vacia o 8..63, ip vacia o x.x.x.x");
	}
	return responder(req, "application/json", "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief GET /api/vista: configuracion de los gemelos digitales (JSON que arma la pagina:
 *        area, base, ejes y eslabones de cada robot). "{}" si nunca se guardo.
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t get_vista(httpd_req_t *req){
	char buf[HMI_VISTA_MAX];		// JSON guardado
	size_t n = sizeof(buf);			// largo
	nvs_handle_t h;					// espacio HMI_NVS
	bool ok = false;				// se leyo
	if(nvs_open(HMI_NVS, NVS_READONLY, &h) == ESP_OK){
		ok = nvs_get_str(h, "vista", buf, &n) == ESP_OK;
		nvs_close(h);
	}
	return responder(req, "application/json", ok ? buf : "{}", HTTPD_RESP_USE_STRLEN);
}

/**
 * @brief POST /api/vista con el JSON de la vista en el cuerpo: lo guarda en NVS para que lo
 *        vean todos los conectados (la pagina lo vuelve a pedir cada pocos segundos).
 * @param req pedido.
 * @return resultado del envio.
 */
static esp_err_t post_vista(httpd_req_t *req){
	char buf[HMI_VISTA_MAX];		// JSON
	nvs_handle_t h;					// espacio HMI_NVS
	esp_err_t err;					// resultado
	if(!leer_cuerpo(req, buf, sizeof(buf)) || buf[0] != '{'){
		return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "se espera un JSON de hasta 1 kB");
	}
	err = nvs_open(HMI_NVS, NVS_READWRITE, &h);
	if(err == ESP_OK){
		err = nvs_set_str(h, "vista", buf);
		if(err == ESP_OK){
			err = nvs_commit(h);
		}
		nvs_close(h);
	}
	if(err != ESP_OK){
		ESP_LOGE(TAG, "No se pudo guardar la vista: %s", esp_err_to_name(err));
		return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no se pudo guardar en el ESP32");
	}
	return responder(req, "application/json", "{\"ok\":1}", HTTPD_RESP_USE_STRLEN);
}

/* ============================================================================== API */

void hmi_iniciar(void){
	static const httpd_uri_t rutas[] = {
		{.uri = "/", .method = HTTP_GET, .handler = get_pagina},
		{.uri = "/api/estado", .method = HTTP_GET, .handler = get_estado},
		{.uri = "/api/escribir", .method = HTTP_POST, .handler = post_escribir},
		{.uri = "/api/wifi", .method = HTTP_GET, .handler = get_wifi},
		{.uri = "/api/wifi", .method = HTTP_POST, .handler = post_wifi},
		{.uri = "/api/wifi/redes", .method = HTTP_GET, .handler = get_redes},
		{.uri = "/api/vista", .method = HTTP_GET, .handler = get_vista},
		{.uri = "/api/vista", .method = HTTP_POST, .handler = post_vista},
	};
	httpd_handle_t srv = NULL;		// servidor
	httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
	cfg.max_open_sockets = HMI_SOCKETS;
	cfg.max_uri_handlers = sizeof(rutas) / sizeof(rutas[0]);
	cfg.lru_purge_enable = true;
	cfg.stack_size = 8192;			// /api/estado arma ~800 bytes de JSON en la pila
	if(httpd_start(&srv, &cfg) != ESP_OK){
		ESP_LOGE(TAG, "No se pudo iniciar el servidor HTTP");
		return;
	}
	for(int i = 0; i < cfg.max_uri_handlers; i++){
		httpd_register_uri_handler(srv, &rutas[i]);
	}
	ESP_LOGI(TAG, "HMI HTTP en el puerto %d", cfg.server_port);
}

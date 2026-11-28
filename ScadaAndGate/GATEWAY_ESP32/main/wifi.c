/**
 * @file wifi.c
 * @brief WiFi APSTA del gateway.
 *
 * - AP WIFI_AP_SSID en 192.168.4.1: el celular se conecta ahi y abre la HMI.
 * - STA: se conecta a la red guardada en NVS (desde la web o el SCADA) o, si no hay, a
 *   WIFI_SSID con la IP fija GW_STA_IP (vacia = DHCP). El SCADA la busca en esa IP.
 * Si la STA se cae, wifi_eventos reintenta cada 500 ms las primeras REINTENTOS_RAPIDOS veces;
 * despues un timer periodico reintenta cada REINTENTO_LENTO_MS mientras no haya IP: cada intento
 * recorre todos los canales y la radio deja de atender al AP, asi que reintentar seguido contra
 * una red que no esta esconde a Red1.
 * Mientras se escanea o se cambia de red los reintentos se cortan (sinReintentos), porque
 * ESP-IDF no deja hacer las dos cosas.
 */

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lwip/inet.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"
#include "wifi.h"

#define WIFI_SSID		""						///< Red por defecto (si no hay una guardada): se carga desde la HMI (AP).
#define WIFI_PASS		""						///< Clave de la red por defecto (no se sube al repositorio).
#define WIFI_NVS		"gw_wifi"				///< Espacio NVS de la red guardada (ssid, pass, ip).
#define AP_CANAL		1						///< Canal del AP (al conectar la STA toma el del router).
#define AP_CLIENTES		4						///< Clientes simultaneos en el AP.
#define REDES_MAX		20						///< Redes que se guardan al escanear.
#define REINTENTOS_RAPIDOS	3					///< Reintentos de la STA cada 500 ms antes de espaciarlos.
#define REINTENTO_LENTO_MS	10000				///< Despues, un reintento cada este tiempo.

static const char *TAG = "wifi";				///< Etiqueta para ESP_LOG.
static char ssid[33];							///< Red de la STA.
static char clave[65];							///< Clave de esa red.
static char ipFija[16];							///< IP fija en esa red (vacia = DHCP).
static char ipLocal[16] = "sin conexion";		///< IP obtenida.
static uint8_t motivo = 0;						///< Motivo de la ultima desconexion (0 = ninguna).
static volatile bool conectado = false;			///< La STA tiene IP.
static volatile bool sinReintentos = false;		///< true mientras se escanea o se cambia de red.
static SemaphoreHandle_t acceso = NULL;			///< Mutex de ssid, clave, ipFija, ipLocal y motivo.
static esp_netif_t *netifSta = NULL;			///< Interfaz STA (para la IP fija).
static uint8_t fallos = 0;						///< Intentos seguidos de la STA sin conectar.
static TimerHandle_t reintento = NULL;			///< Reintento lento de la STA (periodico).

/* ========================================================================= INTERNAS */

/**
 * @brief Reintento lento (cada REINTENTO_LENTO_MS): si la STA ya gasto los reintentos rapidos,
 *        sigue sin IP y nadie esta escaneando, vuelve a conectar. Es periodico para que un
 *        intento que no llega a dar DISCONNECTED no deje la STA sin reintentar nunca mas.
 * @param t no se usa.
 */
static void wifi_reintentar(TimerHandle_t t){
	if(!conectado && !sinReintentos && fallos >= REINTENTOS_RAPIDOS){
		esp_wifi_connect();
	}
}

/**
 * @brief Handler de eventos: STA_START conecta; DISCONNECTED guarda el motivo y reintenta;
 *        GOT_IP guarda la IP.
 * @param arg no se usa.
 * @param base WIFI_EVENT o IP_EVENT.
 * @param id evento.
 * @param data datos del evento.
 */
static void wifi_eventos(void *arg, esp_event_base_t base, int32_t id, void *data){
	if(base == WIFI_EVENT && id == WIFI_EVENT_STA_START){
		esp_wifi_connect();
	}else if(base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED){
		wifi_event_sta_disconnected_t *ev = data;	// motivo
		conectado = false;
		xSemaphoreTake(acceso, portMAX_DELAY);
		strcpy(ipLocal, "sin conexion");
		motivo = ev->reason;
		xSemaphoreGive(acceso);
		if(!sinReintentos){
			if(fallos < REINTENTOS_RAPIDOS){
				fallos++;
				ESP_LOGW(TAG, "Desconectado (motivo %u), reintentando...", ev->reason);
				vTaskDelay(pdMS_TO_TICKS(500));	// sin esto reintenta sin parar y molesta al router
				esp_wifi_connect();
			}else{
				ESP_LOGW(TAG, "Sin red (motivo %u), reintenta cada %d s", ev->reason, REINTENTO_LENTO_MS / 1000);
			}
		}
	}else if(base == IP_EVENT && id == IP_EVENT_STA_GOT_IP){
		ip_event_got_ip_t *ev = data;		// IP obtenida
		xSemaphoreTake(acceso, portMAX_DELAY);
		snprintf(ipLocal, sizeof(ipLocal), IPSTR, IP2STR(&ev->ip_info.ip));
		motivo = 0;
		xSemaphoreGive(acceso);
		fallos = 0;
		conectado = true;
		ESP_LOGI(TAG, "Conectado a \"%s\", IP " IPSTR, ssid, IP2STR(&ev->ip_info.ip));
	}
}

/**
 * @brief Carga la red guardada en NVS; si no hay, usa la red por defecto.
 */
static void wifi_cargar(void){
	nvs_handle_t h;						// espacio WIFI_NVS
	size_t n;							// largo de cada texto
	bool ok = false;					// hay red guardada
	if(nvs_open(WIFI_NVS, NVS_READONLY, &h) == ESP_OK){
		n = sizeof(ssid);
		ok = nvs_get_str(h, "ssid", ssid, &n) == ESP_OK;
		n = sizeof(clave);
		ok = ok && nvs_get_str(h, "pass", clave, &n) == ESP_OK;
		n = sizeof(ipFija);
		ok = ok && nvs_get_str(h, "ip", ipFija, &n) == ESP_OK;
		nvs_close(h);
	}
	if(!ok){
		strlcpy(ssid, WIFI_SSID, sizeof(ssid));
		strlcpy(clave, WIFI_PASS, sizeof(clave));
		strlcpy(ipFija, CONFIG_GW_STA_IP, sizeof(ipFija));
	}
	ESP_LOGI(TAG, "Red %s\"%s\", %s %s", ok ? "guardada " : "por defecto ", ssid, ipFija[0] ? "IP fija" : "DHCP", ipFija);
}

/**
 * @brief Pasa la red actual a la STA: IP fija (puerta x.x.x.1) o DHCP y la configuracion.
 * @return ESP_ERR_WIFI_STATE si la STA todavia esta conectando.
 */
static esp_err_t wifi_aplicar(void){
	wifi_config_t cfg = {0};			// configuracion de la STA
	if(ipFija[0]){
		esp_netif_ip_info_t ip = {0};	// IP fija
		esp_netif_dhcpc_stop(netifSta);	// si ya estaba parado da error: no importa
		ip.ip.addr = esp_ip4addr_aton(ipFija);
		ip.netmask.addr = esp_ip4addr_aton(CONFIG_GW_STA_NETMASK);
		ip.gw.addr = (ip.ip.addr & ip.netmask.addr) | htonl(1);
		esp_netif_set_ip_info(netifSta, &ip);
	}else{
		esp_netif_dhcpc_start(netifSta);
	}
	strlcpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid));
	strlcpy((char *)cfg.sta.password, clave, sizeof(cfg.sta.password));
	cfg.sta.threshold.authmode = clave[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
	cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
	cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
	cfg.sta.pmf_cfg.capable = true;		// hotspots WPA3 de celulares
	cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
	return esp_wifi_set_config(WIFI_IF_STA, &cfg);
}

/**
 * @brief Tarea de un solo uso: espera que salga la respuesta HTTP/TCP y reconecta la STA a
 *        la red nueva. Insiste hasta 5 s porque mientras conecta ESP-IDF rechaza la config.
 * @param pvParam no se usa.
 */
static void task_reconectar(void *pvParam){
	esp_err_t err = ESP_FAIL;			// resultado de aplicar la red
	vTaskDelay(pdMS_TO_TICKS(300));
	sinReintentos = true;
	esp_wifi_disconnect();
	for(int i = 0; i < 50 && err != ESP_OK; i++){
		xSemaphoreTake(acceso, portMAX_DELAY);
		err = wifi_aplicar();
		motivo = 0;
		xSemaphoreGive(acceso);
		if(err == ESP_ERR_WIFI_STATE){
			if(i % 10 == 0){
				esp_wifi_disconnect();
			}
			vTaskDelay(pdMS_TO_TICKS(100));
		}else if(err != ESP_OK){
			break;
		}
	}
	if(err != ESP_OK){
		ESP_LOGE(TAG, "No se pudo aplicar la red nueva: %s (queda para el proximo arranque)", esp_err_to_name(err));
	}
	fallos = 0;							// red nueva: vuelve a probar rapido
	sinReintentos = false;
	esp_wifi_connect();
	vTaskDelete(NULL);
}

/* ============================================================================== API */

void wifi_iniciar(void){
	esp_err_t err = nvs_flash_init();	// el WiFi guarda su calibracion en NVS
	wifi_init_config_t initCfg = WIFI_INIT_CONFIG_DEFAULT();
	wifi_config_t apCfg = {0};			// configuracion del AP
	if(err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND){
		ESP_ERROR_CHECK(nvs_flash_erase());
		err = nvs_flash_init();
	}
	ESP_ERROR_CHECK(err);
	acceso = xSemaphoreCreateMutex();
	reintento = xTimerCreate("wifi_reint", pdMS_TO_TICKS(REINTENTO_LENTO_MS), pdTRUE, NULL, wifi_reintentar);
	xTimerStart(reintento, 0);
	ESP_ERROR_CHECK(esp_netif_init());
	ESP_ERROR_CHECK(esp_event_loop_create_default());
	netifSta = esp_netif_create_default_wifi_sta();
	esp_netif_create_default_wifi_ap();
	wifi_cargar();
	ESP_ERROR_CHECK(esp_wifi_init(&initCfg));
	ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_eventos, NULL));
	ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_eventos, NULL));

	strlcpy((char *)apCfg.ap.ssid, WIFI_AP_SSID, sizeof(apCfg.ap.ssid));
	apCfg.ap.ssid_len = strlen(WIFI_AP_SSID);
	apCfg.ap.channel = AP_CANAL;
	apCfg.ap.max_connection = AP_CLIENTES;
	apCfg.ap.authmode = strlen(WIFI_AP_PASS) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
	strlcpy((char *)apCfg.ap.password, WIFI_AP_PASS, sizeof(apCfg.ap.password));

	ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
	ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &apCfg));
	wifi_aplicar();
	ESP_ERROR_CHECK(esp_wifi_start());
	ESP_LOGI(TAG, "AP \"%s\" en 192.168.4.1", WIFI_AP_SSID);
}

int json_texto(char *dst, int n, const char *t){
	int k = 0;							// largo escrito
	dst[k++] = '"';
	for(; *t && k < n - 3; t++){
		if(*t == '"' || *t == '\\'){
			dst[k++] = '\\';
		}
		dst[k++] = ((unsigned char)*t < 0x20) ? ' ' : *t;
	}
	dst[k++] = '"';
	dst[k] = '\0';
	return k;
}

int wifi_json(char *buf, int n){
	char red[70];						// ssid escapado
	int k;								// largo escrito
	xSemaphoreTake(acceso, portMAX_DELAY);
	json_texto(red, sizeof(red), ssid);
	k = snprintf(buf, n, "{\"ssid\":%s,\"ip_fija\":\"%s\",\"ip\":\"%s\",\"conectado\":%d,\"motivo\":%u,"
		"\"ap\":\"" WIFI_AP_SSID "\",\"ap_ip\":\"192.168.4.1\",\"puerto\":%d}",
		red, ipFija, ipLocal, conectado ? 1 : 0, motivo, CONFIG_GW_TCP_PUERTO);
	xSemaphoreGive(acceso);
	return k;
}

int wifi_redes_json(char *buf, int tam){
	static wifi_ap_record_t ap[REDES_MAX];	// redes (una llamada a la vez: ~2 s cada una)
	static SemaphoreHandle_t escaneo = NULL;	// HTTP y TCP no escanean a la vez
	wifi_scan_config_t sc = {0};		// todos los canales
	uint16_t cant = REDES_MAX;			// redes encontradas
	bool estaba = conectado;			// conectado: escanea sin cortar
	char una[140];						// JSON de una red
	int k = 0;							// largo escrito
	esp_err_t err;						// resultado del escaneo
	if(escaneo == NULL){
		escaneo = xSemaphoreCreateMutex();	// primer uso: antes no hay concurrencia
	}
	xSemaphoreTake(escaneo, portMAX_DELAY);
	if(!estaba){
		sinReintentos = true;			// los reintentos no dejan escanear
		esp_wifi_disconnect();
		vTaskDelay(pdMS_TO_TICKS(200));
	}
	err = esp_wifi_scan_start(&sc, true);
	for(int i = 0; i < 30 && err == ESP_ERR_WIFI_STATE; i++){
		vTaskDelay(pdMS_TO_TICKS(100));	// todavia conectando: esperar
		err = esp_wifi_scan_start(&sc, true);
	}
	if(err == ESP_OK){
		esp_wifi_scan_get_ap_records(&cant, ap);
	}else{
		cant = 0;
		ESP_LOGW(TAG, "No se pudo escanear: %s", esp_err_to_name(err));
	}
	if(!estaba){
		sinReintentos = false;
		esp_wifi_connect();
	}
	buf[k++] = '[';
	for(int i = 0; i < cant; i++){
		int m = snprintf(una, sizeof(una), "%s{\"ssid\":", k > 1 ? "," : "");	// largo de una red
		m += json_texto(una + m, sizeof(una) - m, (const char *)ap[i].ssid);
		m += snprintf(una + m, sizeof(una) - m, ",\"rssi\":%d,\"canal\":%u,\"seg\":%d}",
			ap[i].rssi, ap[i].primary, (int)ap[i].authmode);
		if(k + m >= tam - 1){
			break;						// no entra: quedan las de mejor senal
		}
		memcpy(buf + k, una, m);
		k += m;
	}
	buf[k++] = ']';
	xSemaphoreGive(escaneo);
	return k;
}

bool wifi_cambiar(const char *nuevoSsid, const char *nuevaClave, const char *nuevaIp){
	nvs_handle_t h;						// espacio WIFI_NVS
	esp_err_t err;						// resultado de NVS
	int lc = strlen(nuevaClave);		// largo de la clave
	int ls = strlen(nuevoSsid);			// largo del ssid
	if(ls < 1 || ls > 32 || (lc > 0 && lc < 8) || lc > 63 || strlen(nuevaIp) > 15 ||
	   (nuevaIp[0] && esp_ip4addr_aton(nuevaIp) == 0)){
		return false;
	}
	if(nvs_open(WIFI_NVS, NVS_READWRITE, &h) != ESP_OK){
		return false;
	}
	err = nvs_set_str(h, "ssid", nuevoSsid);
	if(err == ESP_OK){
		err = nvs_set_str(h, "pass", nuevaClave);
	}
	if(err == ESP_OK){
		err = nvs_set_str(h, "ip", nuevaIp);
	}
	if(err == ESP_OK){
		err = nvs_commit(h);
	}
	nvs_close(h);
	if(err != ESP_OK){
		return false;
	}
	xSemaphoreTake(acceso, portMAX_DELAY);
	strlcpy(ssid, nuevoSsid, sizeof(ssid));
	strlcpy(clave, nuevaClave, sizeof(clave));
	strlcpy(ipFija, nuevaIp, sizeof(ipFija));
	xSemaphoreGive(acceso);
	ESP_LOGI(TAG, "Red nueva: \"%s\" %s %s", nuevoSsid, nuevaIp[0] ? "IP fija" : "DHCP", nuevaIp);
	xTaskCreate(task_reconectar, "reconectar", 3072, NULL, 4, NULL);
	return true;
}

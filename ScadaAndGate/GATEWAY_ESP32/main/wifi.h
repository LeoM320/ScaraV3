/**
 * @file wifi.h
 * @brief WiFi del gateway en modo APSTA: AP propio para la HMI y STA hacia la red del SCADA.
 */

#ifndef WIFI_H
#define WIFI_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_wifi.h"

#define WIFI_AP_SSID	"Red1"			///< Red propia del ESP32 (HMI en 192.168.4.1).
#define WIFI_AP_PASS	"12345678"		///< Clave del AP (vacia = abierta, si no 8..63 caracteres).

/**
 * @brief Inicia NVS, netif y el WiFi APSTA. La STA se conecta a la red guardada desde la web
 *        o, si no hay, a la red por defecto.
 */
void wifi_iniciar(void);

/**
 * @brief Arma el JSON del estado WiFi: {"ssid","ip_fija","ip","conectado","motivo","ap",
 *        "ap_ip","puerto"}. La clave no se devuelve.
 * @param buf destino.
 * @param n tamano (alcanza con 320).
 * @return largo escrito.
 */
int wifi_json(char *buf, int n);

/**
 * @brief Escanea (bloquea ~2 s) y arma [{"ssid","rssi","canal","seg"}]; si no entran todas,
 *        quedan las de mejor senal.
 * @param buf destino.
 * @param tam tamano.
 * @return largo escrito.
 */
int wifi_redes_json(char *buf, int tam);

/**
 * @brief Guarda la red en NVS y reconecta la STA a ella. Si el cliente entro por la red
 *        vieja, pierde la conexion (el AP sigue andando).
 * @param ssid red, 1..32 caracteres.
 * @param pass clave: vacia (red abierta) o 8..63 caracteres.
 * @param ipFija IP fija (mascara GW_STA_NETMASK, puerta x.x.x.1) o vacia = DHCP.
 * @return false si algun dato es invalido o no se pudo grabar (no cambia nada).
 */
bool wifi_cambiar(const char *ssid, const char *pass, const char *ipFija);

/**
 * @brief Escribe un texto entre comillas para JSON (escapa " y \\; los caracteres de control
 *        pasan como espacio). La usan wifi.c y hmi.c.
 * @param dst destino.
 * @param n tamano (alcanza con 2 * strlen + 3).
 * @param t texto.
 * @return caracteres escritos.
 */
int json_texto(char *dst, int n, const char *t);

#endif /* WIFI_H */

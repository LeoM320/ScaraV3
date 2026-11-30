"""
Sirve la HMI del repositorio (ScadaAndGate/GATEWAY_ESP32/main/index.html) en http://127.0.0.1:8765
y reenvia /api/* al gateway real. Sirve para probar cambios de la HMI sin grabar el ESP32.

  proxy_hmi.py [--esp IP] [--puerto N]

OJO: los botones de la HMI escriben de verdad en los robots a traves del gateway.
"""
import http.server
import os
import sys
import urllib.error
import urllib.request

import comun

HTML = os.path.join(comun.RAIZ, "ScadaAndGate", "GATEWAY_ESP32", "main", "index.html")


def main():
    a = sys.argv[1:]
    esp, puerto = "192.168.1.10", 8765
    if "--esp" in a:
        esp = a[a.index("--esp") + 1]
    if "--puerto" in a:
        puerto = int(a[a.index("--puerto") + 1])
    gw = "http://" + esp

    class H(http.server.BaseHTTPRequestHandler):
        def _api(self, body=None):
            req = urllib.request.Request(gw + self.path, data=body, method=self.command)
            if self.headers.get("Content-Type"):
                req.add_header("Content-Type", self.headers.get("Content-Type"))
            try:
                with urllib.request.urlopen(req, timeout=5) as r:
                    data, code, typ = r.read(), r.status, r.headers.get("Content-Type", "application/json")
            except urllib.error.HTTPError as e:
                data, code, typ = e.read(), e.code, "text/plain"
            except Exception as e:
                data, code, typ = str(e).encode(), 502, "text/plain"
            self.send_response(code)
            self.send_header("Content-Type", typ)
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path.startswith("/api"):
                return self._api()
            with open(HTML, "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            self._api(self.rfile.read(int(self.headers.get("Content-Length", 0))))

        def log_message(self, *args):
            pass

    print(f"HMI de prueba en http://127.0.0.1:{puerto} (gateway {gw})")
    http.server.ThreadingHTTPServer(("127.0.0.1", puerto), H).serve_forever()


if __name__ == "__main__":
    main()

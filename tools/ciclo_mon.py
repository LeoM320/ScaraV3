"""
Monitorea el ciclo por la API del gateway (los mismos registros que ve la HMI) y, si un robot
informa error (40002 != 0), detiene el ciclo escribiendo 40006 = 0 en el maestro.

  ciclo_mon.py [segundos] [--iniciar] [--esp IP]

Por defecto solo mira. Con --iniciar escribe 40006 = 1 en el maestro (el robot con rol 1): eso
MUEVE LOS ROBOTS, usarlo solo si el usuario lo pidio. La IP del ESP es 192.168.1.10 si no se da.
"""
import json
import sys
import time
import urllib.request


def s16(v):
    """Registro sin signo a int16."""
    return v - 65536 if v > 32767 else v


def main():
    a = sys.argv[1:]
    esp = "192.168.1.10"
    if "--esp" in a:
        i = a.index("--esp")
        esp = a[i + 1]
        a = a[:i] + a[i + 2:]
    iniciar = "--iniciar" in a
    a = [x for x in a if x != "--iniciar"]
    dur = float(a[0]) if a else 90
    base = "http://" + esp

    def estado():
        return json.load(urllib.request.urlopen(base + "/api/estado", timeout=3))

    def escribir(r, reg, v):
        req = urllib.request.Request(f"{base}/api/escribir?r={r}&reg={reg}&v={v}", method="POST")
        try:
            return urllib.request.urlopen(req, timeout=5).read().decode()
        except Exception as e:
            return f"ERROR {e}"

    def maestro(e):
        m = [i + 1 for i, r in enumerate(e["r"]) if r["online"] and r["reg"][0] == 1]
        return m[0] if m else None

    t0 = time.time()
    if iniciar:
        m = maestro(estado())
        if not m:
            sys.exit("no hay maestro en linea (rol 1)")
        print(f"{0:6.1f}s iniciar R{m} (maestro):", escribir(m, 40006, 1), flush=True)
    ult = None
    paro = False
    while time.time() - t0 < dur:
        try:
            e = estado()
        except Exception as ex:
            print(f"{time.time() - t0:6.1f}s sin estado: {ex}", flush=True)
            time.sleep(0.5)
            continue
        partes = []
        for i, r in enumerate(e["r"]):
            g = r["reg"]
            if not r["online"]:
                partes.append(f"R{i + 1} OFFLINE")
                continue
            partes.append(f"R{i + 1} rol={g[0]} err={g[1]} pz={g[2]} zona={g[3]} sync={g[4]} ini={g[5]} "
                          f"xy=({s16(g[19]) / 10:7.1f},{s16(g[20]) / 10:7.1f}) v={g[10]}/{g[11]} exy={s16(g[23]) / 10}")
        clave = [(r["online"], r["reg"][:6]) for r in e["r"]]
        if clave != ult or int((time.time() - t0) * 2) % 10 == 0:
            print(f"{time.time() - t0:6.1f}s " + " | ".join(partes), flush=True)
            ult = clave
        if not paro and any(r["online"] and r["reg"][1] for r in e["r"]):
            m = maestro(e)
            print(f"{time.time() - t0:6.1f}s ERROR en un robot: detengo el ciclo en R{m}:",
                  escribir(m, 40006, 0) if m else "no hay maestro", flush=True)
            paro = True
            dur = min(dur, time.time() - t0 + 5)
        time.sleep(0.5)
    print("fin del monitoreo", flush=True)


if __name__ == "__main__":
    main()

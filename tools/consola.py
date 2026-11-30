"""
Consola de pruebas de una placa por SWD (en el examen no hay UART: la consola se usa por aca).

  consola.py pcb|sim "linea"            escribe la linea en rx_buf, como si llegara por USART1
  consola.py pcb|sim --leer [n]         muestra las ultimas n lineas de txt_buf (40 por defecto)
  consola.py pcb|sim --seguir seg [archivo] [--hasta patron]
                                        sigue la consola seg segundos (lineas nuevas con tiempo)

Usa las direcciones del .elf de build_fw/: tiene que ser el mismo que esta grabado
(compilar y grabar con tools/compilar.py y tools/grabar.py).
OJO: los comandos de consola pueden mover el robot. Ninguno se manda sin que el usuario lo pida.
"""
import re
import sys
import time

import comun

RX_TAM = 64		# Src/consola.c RX_TAM
TXT_TAM = 1024	# Src/consola.c TXT_TAM


def escribir(sn, sym, linea):
    """Pone la linea + CR en el buffer circular de recepcion y avanza rx_escribir."""
    w = comun.leer(sn, sym["rx_escribir"], 1)[0]
    r = comun.leer(sn, sym["rx_leer"], 1)[0]
    if w != r:
        comun.error(f"la placa todavia no leyo la linea anterior (rx_escribir {w}, rx_leer {r})")
    datos = (linea + "\r").encode("latin-1")
    if len(datos) >= RX_TAM:
        comun.error(f"linea de mas de {RX_TAM - 2} caracteres")
    args = []
    for b in datos:
        args += ["-w8", hex(sym["rx_buf"] + w), hex(b)]
        w = (w + 1) & (RX_TAM - 1)
    args += ["-w8", hex(sym["rx_escribir"]), hex(w)]
    o = comun.swd(sn, *args)
    print("ok" if "rror" not in o else o[-500:])


def lineas(sn, sym):
    """Lineas que hay hoy en el anillo de salida, de la mas vieja a la mas nueva."""
    w = int.from_bytes(comun.leer(sn, sym["txt_escribir"], 2), "little") % TXT_TAM
    d = comun.leer(sn, sym["txt_buf"], TXT_TAM)
    t = (d[w:] + d[:w]).decode("latin-1").replace("\x00", "")
    t = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", t).replace("STM32>", "")
    return [l.strip() for l in t.replace("\r", "\n").splitlines() if l.strip()]


def seguir(sn, sym, seg, archivo, hasta):
    """Imprime (y guarda) las lineas nuevas durante seg segundos o hasta ver el patron."""
    vistas = lineas(sn, sym)		# lo que ya estaba no se muestra
    t0 = time.time()
    f = open(archivo, "w", encoding="utf-8") if archivo else None
    while time.time() - t0 < seg:
        time.sleep(1.0)
        ls = lineas(sn, sym)
        k = 0
        for n in range(min(len(vistas), len(ls)), 0, -1):	# empalme con lo ya visto
            if vistas[-n:] == ls[:n]:
                k = n
                break
        nuevas = ls[k:]
        for l in nuevas:
            s = "%6.1f %s" % (time.time() - t0, l)
            print(s, flush=True)
            if f:
                f.write(s + "\n")
                f.flush()
        vistas = ls
        if hasta and any(re.search(hasta, l) for l in nuevas):
            break
    if f:
        f.close()


def main():
    a = sys.argv[1:]
    if len(a) < 2:
        sys.exit(__doc__)
    sn, elf = comun.placa(a[0])
    sym = comun.simbolos(elf)
    if a[1] == "--leer":
        n = int(a[2]) if len(a) > 2 else 40
        print("\n".join(lineas(sn, sym)[-n:]))
    elif a[1] == "--seguir":
        hasta = None
        if "--hasta" in a:
            i = a.index("--hasta")
            hasta = a[i + 1]
            a = a[:i] + a[i + 2:]
        seguir(sn, sym, float(a[2]), a[3] if len(a) > 3 else None, hasta)
    else:
        escribir(sn, sym, a[1])


if __name__ == "__main__":
    main()

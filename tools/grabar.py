"""
Graba una placa por SWD con el .elf compilado por tools/compilar.py.

  grabar.py pcb|sim

El ST-Link se elige por numero de serie (tools/placas.json), asi no se graba el firmware del robot
real en el simulador ni al reves. Graba con mode=UR (conecta bajo reset), verifica y resetea.
OJO: al resetear, el robot arranca; grabar solo con el robot en un lugar seguro y si el usuario lo pidio.
"""
import os
import subprocess
import sys

import comun


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    sn, elf = comun.placa(sys.argv[1])
    if not os.path.exists(elf):
        comun.error(f"no existe {elf}: primero tools/compilar.py {sys.argv[1]}")
    print(f"grabando {os.path.relpath(elf, comun.RAIZ)} en {sys.argv[1]} (ST-Link {sn})")
    r = subprocess.run([comun.cubeprog(), "-c", "port=SWD", f"sn={sn}", "mode=UR", "-w", elf, "-v", "-rst"],
                       capture_output=True, text=True, encoding="latin-1")
    o = r.stdout
    if "Download verified successfully" in o:
        print("ok: grabado y verificado")
    else:
        print(o[-1500:])
        comun.error("no se pudo grabar (cable SWD, alimentacion o numero de serie)")


if __name__ == "__main__":
    main()

"""
Compila el firmware con el toolchain de STM32CubeIDE, igual que lo que se viene grabando.

  compilar.py pcb|sim|todo

Deja build_fw/<placa>/*.o y el .elf (build_fw/pcb/scara.elf, build_fw/sim/scara_sim.elf).
Antes de compilar el simulador revisa que los archivos compartidos sean iguales a los de Src/.
"""
import filecmp
import glob
import os
import subprocess
import sys

import comun

CFLAGS = ["-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-mthumb", "--specs=nano.specs",
          "-std=gnu17", "-g", "-O2", "-DSTM32F411xE", "-Icmsis", "-ISrc", "-ffunction-sections",
          "-fdata-sections", "-Wall", "-Wextra"]
LDFLAGS = ["-T", "STM32F411CEUX_FLASH.ld", "--specs=nosys.specs", "-Wl,--gc-sections", "-static",
           "-u", "_printf_float", "-Wl,--start-group", "-lc", "-lm", "-Wl,--end-group"]

# Iguales en Src/ y Simulador/Src/ (brazo.c y sim.c son propios de cada uno).
COMPARTIDOS = ["ciclo.c", "ciclo.h", "tomar.c", "tomar.h", "buscar.c", "buscar.h", "registros.c",
               "registros.h", "config.c", "config.h", "can.c", "can.h"]


def revisar_compartidos():
    """Avisa si un archivo compartido quedo distinto entre Src/ y Simulador/Src/."""
    distintos = [f for f in COMPARTIDOS
                 if not filecmp.cmp(os.path.join(comun.RAIZ, "Src", f), os.path.join(comun.RAIZ, "Simulador", "Src", f), shallow=False)]
    if distintos:
        print("AVISO: distintos entre Src/ y Simulador/Src/: " + ", ".join(distintos))


def compilar(nombre):
    """Compila un proyecto y devuelve la ruta del .elf."""
    carpeta, elf = comun.PROYECTOS[nombre]
    out = os.path.join(comun.SALIDA, nombre)
    os.makedirs(out, exist_ok=True)
    gcc = comun.herramienta("gcc")
    fuentes = sorted(glob.glob(os.path.join(carpeta, "Src", "*.c"))) + [os.path.join(carpeta, "cmsis", "system_stm32f4xx.c")]
    objetos = []
    for f in fuentes + sorted(glob.glob(os.path.join(carpeta, "Startup", "*.s"))):
        o = os.path.join(out, os.path.splitext(os.path.basename(f))[0] + ".o")
        extra = ["-x", "assembler-with-cpp"] if f.endswith(".s") else []
        r = subprocess.run([gcc, *CFLAGS, *extra, "-c", f, "-o", o], cwd=carpeta, capture_output=True, text=True)
        avisos = [l for l in r.stderr.splitlines() if "error" in l or ("warning" in l and "format-truncation" not in l)]
        if avisos:
            print("\n".join(avisos))
        if r.returncode:
            comun.error(f"no compila {os.path.relpath(f, comun.RAIZ)}")
        objetos.append(o)
    ruta = os.path.join(out, elf)
    r = subprocess.run([gcc, *CFLAGS, *objetos, *LDFLAGS, "-o", ruta], cwd=carpeta, capture_output=True, text=True)
    if r.returncode:
        print(r.stderr[-2000:])
        comun.error("no linkea " + nombre)
    tam = subprocess.run([comun.herramienta("size"), ruta], capture_output=True, text=True).stdout.splitlines()[-1].split()
    print(f"{nombre}: {os.path.relpath(ruta, comun.RAIZ)}  (flash {int(tam[0]) + int(tam[1])} B, ram {int(tam[1]) + int(tam[2])} B)")
    return ruta


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ("pcb", "sim", "todo"):
        sys.exit(__doc__)
    revisar_compartidos()
    for n in (["pcb", "sim"] if sys.argv[1] == "todo" else [sys.argv[1]]):
        compilar(n)


if __name__ == "__main__":
    main()

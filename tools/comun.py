"""
Lo comun de las herramientas de tools/: rutas del proyecto, toolchain de ST, placas (ST-Link) y
acceso a la memoria del STM32 por SWD con STM32CubeProgrammer.

Las rutas de las herramientas se buscan solas en las carpetas de instalacion por defecto; si estan
en otro lado se fijan con variables de entorno:
  SCARA_GCC_BIN    carpeta con arm-none-eabi-gcc / arm-none-eabi-nm (la de STM32CubeIDE)
  SCARA_CUBEPROG   ruta de STM32_Programmer_CLI(.exe)
"""
import glob
import json
import os
import re
import shutil
import subprocess
import sys

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))	# carpeta SCARA_v3
SALIDA = os.path.join(RAIZ, "build_fw")							# objetos y .elf (no se suben)

# Proyecto de cada placa: carpeta y nombre del .elf.
PROYECTOS = {
    "pcb": (RAIZ, "scara.elf"),
    "sim": (os.path.join(RAIZ, "Simulador"), "scara_sim.elf"),
}


def error(msg):
    """Termina con un mensaje claro."""
    sys.exit("error: " + msg)


def gcc_bin():
    """Carpeta del toolchain arm-none-eabi (la que trae STM32CubeIDE)."""
    d = os.environ.get("SCARA_GCC_BIN")
    if d:
        return d
    if shutil.which("arm-none-eabi-gcc"):
        return os.path.dirname(shutil.which("arm-none-eabi-gcc"))
    for patron in [r"C:\ST\STM32CubeIDE*\STM32CubeIDE\plugins\*gnu-tools-for-stm32*\tools\bin",
                   "/opt/st/stm32cubeide*/plugins/*gnu-tools-for-stm32*/tools/bin"]:
        c = sorted(glob.glob(patron))
        if c:
            return c[-1]
    error("no encuentro arm-none-eabi-gcc: instala STM32CubeIDE o fija SCARA_GCC_BIN")


def herramienta(nombre):
    """Ruta de arm-none-eabi-<nombre>."""
    p = os.path.join(gcc_bin(), "arm-none-eabi-" + nombre)
    return p + ".exe" if os.name == "nt" else p


def cubeprog():
    """Ruta de STM32_Programmer_CLI."""
    p = os.environ.get("SCARA_CUBEPROG")
    if p:
        return p
    for c in [r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe",
              shutil.which("STM32_Programmer_CLI") or ""]:
        if c and os.path.exists(c):
            return c
    error("no encuentro STM32_Programmer_CLI: instala STM32CubeProgrammer o fija SCARA_CUBEPROG")


def placa(nombre):
    """(numero de serie del ST-Link, ruta del .elf compilado) de 'pcb' o 'sim'."""
    if nombre not in PROYECTOS:
        error("la placa es 'pcb' (robot real) o 'sim' (protoboard simulador)")
    with open(os.path.join(os.path.dirname(__file__), "placas.json"), encoding="utf-8") as f:
        sn = json.load(f)[nombre]["st_link"]
    return sn, os.path.join(SALIDA, nombre, PROYECTOS[nombre][1])


def simbolos(elf):
    """Direcciones de los simbolos del .elf (cambian en cada compilacion)."""
    if not os.path.exists(elf):
        error(f"no existe {elf}: compila con tools/compilar.py (tiene que ser el mismo que esta grabado)")
    s = {}
    for l in subprocess.run([herramienta("nm"), elf], capture_output=True, text=True, encoding="latin-1").stdout.splitlines():
        p = l.split()
        if len(p) == 3:
            s[p[2]] = int(p[0], 16)
    return s


def swd(sn, *args):
    """Corre STM32_Programmer_CLI conectado por SWD sin resetear (HOTPLUG); devuelve la salida."""
    o = subprocess.run([cubeprog(), "-c", "port=SWD", f"sn={sn}", "mode=HOTPLUG", *args],
                       capture_output=True, text=True, encoding="latin-1").stdout
    if "No STM32 target found" in o or "No debug probe" in o:
        error("no responde el ST-Link o la placa (cable SWD, alimentacion, numero de serie en placas.json)")
    return o


def leer(sn, direccion, n):
    """Lee n bytes de la RAM por SWD."""
    b = bytearray()
    for l in swd(sn, "-r8", hex(direccion), str(n)).splitlines():
        m = re.match(r"\s*0x[0-9A-Fa-f]+\s*:\s*(.*)", l)
        if m:
            b += bytes(int(x, 16) for x in m.group(1).split() if re.fullmatch(r"[0-9A-Fa-f]{2}", x))
    return bytes(b[:n])

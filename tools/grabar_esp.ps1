# Compila y graba el gateway ESP32-S3 (ESP-IDF 6).
#   .\tools\grabar_esp.ps1 [-Puerto COM6] [-SoloCompilar]
# Usa el perfil de PowerShell que instala ESP-IDF (C:\Espressif\tools\*.PowerShell_profile.ps1).
# Despues de grabar, los robots tardan ~1 min en volver a estar en linea.
param([string]$Puerto = "COM6", [switch]$SoloCompilar)

$ErrorActionPreference = "Stop"
$perfil = Get-ChildItem "C:\Espressif\tools\*.PowerShell_profile.ps1" -ErrorAction SilentlyContinue | Select-Object -Last 1
if (-not $perfil -and -not (Get-Command idf.py -ErrorAction SilentlyContinue)) { throw "no encuentro ESP-IDF (C:\Espressif)" }
if ($perfil) { . $perfil.FullName *> $null }

$gw = Join-Path (Split-Path $PSScriptRoot -Parent) "ScadaAndGate\GATEWAY_ESP32"
Set-Location $gw
if ($SoloCompilar) {
    idf.py build
} else {
    if (-not ([System.IO.Ports.SerialPort]::GetPortNames() -contains $Puerto)) {
        throw "no esta $Puerto (puertos: $([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')): conecta el USB del ESP32"
    }
    idf.py -p $Puerto build flash
}

# Installe "Balise Drone" pour l'utilisateur courant (aucun droit administrateur) et cree le raccourci Bureau.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $MyInvocation.MyCommand.Path
$exe  = Join-Path $root 'dist\BaliseDrone\BaliseDrone.exe'
$ico  = Join-Path $root 'app\assets\balise.ico'
$desktop = [Environment]::GetFolderPath('Desktop')     # suit la redirection OneDrive du Bureau
$link = Join-Path $desktop 'Balise Drone.lnk'

function Fail($msg) { Write-Host "ERREUR : $msg" -ForegroundColor Red; exit 1 }

if (Test-Path $exe) {
    $target = $exe; $args = ''; $wd = Split-Path $exe
} else {
    $ErrorActionPreference = 'Continue'   # PowerShell 5.1 : stderr d'un programme natif ne doit pas interrompre ; les codes de sortie sont verifies
    $venv = Join-Path $env:LOCALAPPDATA 'BaliseDrone\venv'
    $py   = Join-Path $venv 'Scripts\python.exe'
    $pyw  = Join-Path $venv 'Scripts\pythonw.exe'
    if (-not (Test-Path $py)) {
        & py -3 -m venv $venv
        if ($LASTEXITCODE -ne 0) { Fail "creation de l'environnement Python impossible (Python 3.10 a 3.14 requis)." }
    }
    & $py -c "import PySide6, serial" 2>$null
    if ($LASTEXITCODE -ne 0) {
        & $py --version
        & $py -m pip install --disable-pip-version-check -r (Join-Path $root 'requirements.txt')
        if ($LASTEXITCODE -ne 0) { Fail "installation des dependances impossible ; aucun raccourci cree." }
    }
    & $py (Join-Path $root 'app\balise_drone.py') --selftest
    if ($LASTEXITCODE -ne 0) { Fail "l'autotest a echoue ; aucun raccourci cree." }
    $ErrorActionPreference = 'Stop'
    $target = $pyw; $args = '"' + (Join-Path $root 'app\balise_drone.py') + '"'; $wd = Join-Path $root 'app'
}
$sh = New-Object -ComObject WScript.Shell
$sc = $sh.CreateShortcut($link)
$sc.TargetPath = $target
if ($args) { $sc.Arguments = $args }
$sc.WorkingDirectory = $wd
if (Test-Path $ico) { $sc.IconLocation = $ico }
$sc.Description = 'Balise Drone : parametrage de la balise de signalement'
$sc.Save()
Write-Host "Raccourci cree : $link"

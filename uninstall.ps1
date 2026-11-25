# Retire le raccourci Bureau et l'environnement Python de l'application. Les profils (%APPDATA%\BaliseDrone\profils) sont conserves.
$ErrorActionPreference = 'Stop'
$link = Join-Path ([Environment]::GetFolderPath('Desktop')) 'Balise Drone.lnk'
if (Test-Path $link) { Remove-Item $link; Write-Host "Raccourci supprime." }
$venv = Join-Path $env:LOCALAPPDATA 'BaliseDrone\venv'
if (Test-Path $venv) { Remove-Item -Recurse -Force $venv; Write-Host "Environnement supprime." }

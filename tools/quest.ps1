# Joue à Bobby the evil ball avec le casque Meta Quest (testé sur Quest 3S) :
#   la page du jeu, ouverte dans le navigateur du casque, filme avec la caméra du casque et envoie
#   les images au jeu (WSL), qui lui renvoie l'image du jeu et les sons.
# Tout passe par le câble USB-C (adb reverse), sans Wi-Fi.
#
# Prérequis : mode développeur + débogage USB autorisé dans le casque, caméra autorisée pour la page
#             (demandé la première fois), adb (fourni avec scrcpy : winget install Genymobile.scrcpy),
#             jeu compilé dans WSL.
# -Source droidcam : ancienne méthode, caméra lue par l'appli DroidCam (port 4747). Le casque la
#                    coupe dès qu'on passe en immersif : à réserver au jeu dans une fenêtre.
# Usage (PowerShell Windows) : powershell -ExecutionPolicy Bypass -File tools\quest.ps1 [-Build dossier]
# Sous macOS ou Linux : tools/quest.sh
param(
  [string]$Build = "",    # dossier de compilation dans WSL (defaut : build/ du projet)
  [string]$Project = "",  # projet dans WSL (defaut : celui de ce script)
  [ValidateSet("casque", "droidcam")][string]$Source = "casque",
  [int]$CamPort = 4747,
  [int]$GamePort = 8090,
  [string]$Record = ""   # ex. captures/quest.avi : enregistre ce que voit la caméra du casque
)

# Projet et distribution WSL d'apres l'emplacement du script (\\wsl.localhost\Ubuntu\home\...).
$wsl = @()
if (-not $Project) {
  $root = Split-Path $PSScriptRoot -Parent
  if ($root -match '^\\\\wsl(?:\.localhost|\$)\\([^\\]+)(\\.*)$') {
    $wsl = @("-d", $Matches[1])
    $Project = $Matches[2].Replace('\', '/')
  } else {
    $Project = wsl -e wslpath -a $root.Replace('\', '/')
  }
}
if (-not $Build) {
  $Build = "$Project/build"
  wsl @wsl -e test -x "$Build/BobbyGame"
  if ($LASTEXITCODE -ne 0) { $Build = "/tmp/reva-game-build" }
}
# Entre apostrophes pour bash (chemins avec espaces), sauf le ~ de debut.
function ConvertTo-ShellPath([string]$p) { if ($p.StartsWith("~/")) { "~/'" + $p.Substring(2) + "'" } else { "'$p'" } }
$buildSh = ConvertTo-ShellPath $Build
$projectSh = ConvertTo-ShellPath $Project
wsl @wsl -e bash -c "test -x $buildSh/BobbyGame"
if ($LASTEXITCODE -ne 0) {
  Write-Error "Jeu introuvable : le compiler dans WSL (cmake -S . -B build, puis cmake --build build --parallel)"; exit 1
}

$adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
if (-not $adb) {
  $adb = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -Filter adb.exe -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty FullName
}
if (-not $adb) { Write-Error "adb introuvable : winget install Genymobile.scrcpy"; exit 1 }

Write-Output "Casque : en attente (autoriser le debogage USB dans le casque si demande)..."
& $adb wait-for-device
# Localhost du casque -> jeu (WSL2 relaie le localhost de Windows vers Linux).
& $adb reverse tcp:$GamePort tcp:$GamePort | Out-Null
# Le casque doit être porté : posé, il se met en veille et ne filme plus.
# (timeout : sur le Quest, dumpsys peut rester bloqué et figer toute la liaison adb)
$awake = & $adb shell "timeout 3 dumpsys power 2>/dev/null | grep -m1 mWakefulness="
if ($awake -match "Asleep") { Write-Warning "Le casque est en veille : mets-le sur la tete." }

$camera = "casque"
if ($Source -eq "droidcam") {
  $camera = "droidcam:$CamPort"
  # Caméra du casque -> localhost du PC (127.0.0.1 seulement : rien n'est ouvert sur le réseau).
  & $adb forward tcp:$CamPort tcp:$CamPort | Out-Null
  # DroidCam arrête son serveur après une mise en veille : on la (re)met au premier plan si besoin.
  $listening = & $adb shell "timeout 3 netstat -lnt 2>/dev/null | grep -c ':$CamPort '"
  if ([int]$listening -lt 1) {
    Write-Output "DroidCam ne diffuse pas : ouverture de l'appli dans le casque..."
    & $adb shell "monkey -p com.dev47apps.droidcam -c android.intent.category.LAUNCHER 1" 2>$null | Out-Null
    Start-Sleep -Seconds 4
  }
} else {
  # DroidCam ouverte garderait la caméra : on la ferme.
  & $adb shell am force-stop com.dev47apps.droidcam 2>$null | Out-Null
}

# Navigateur fermé puis rouvert : pas de session immersive bloquée ni de vieille copie de la page.
& $adb shell am force-stop com.oculus.browser | Out-Null
# La page est ouverte seulement quand le jeu répond (sinon le navigateur affiche une copie en cache).
$pageCam = if ($camera -eq "casque") { "1" } else { "0" }  # avec DroidCam, la page ne filme pas
$opener = Start-Job -ArgumentList $adb, $GamePort, $pageCam {
  param($adb, $port, $cam)
  for ($i = 0; $i -lt 60; $i++) {
    try { Invoke-WebRequest -UseBasicParsing -TimeoutSec 2 "http://127.0.0.1:$port/" | Out-Null; break } catch { Start-Sleep -Seconds 1 }
  }
  & $adb reverse tcp:$port tcp:$port | Out-Null  # le casque a pu se reconnecter entre-temps
  # '&' échappé : l'URL passe par le shell du casque
  & $adb shell am start -a android.intent.action.VIEW -d "'http://localhost:$port/?cam=$cam&t=$([DateTime]::Now.Ticks)'" | Out-Null
}
# Chaque reconnexion USB du casque (cable qui bouge, veille, autorisation) efface la liaison
# casque -> jeu : on la verifie toutes les 2 s et on la retablit.
$link = Start-Job -ArgumentList $adb, $GamePort {
  param($adb, $port)
  while ($true) {
    Start-Sleep -Seconds 2
    $list = & $adb reverse --list 2>$null
    if ("$list" -notmatch "tcp:$port ") { & $adb reverse tcp:$port tcp:$port 2>$null | Out-Null }
  }
}
Write-Output "Le navigateur du casque s'ouvrira sur http://localhost:$GamePort des que le jeu sera pret"
if ($camera -eq "casque") { Write-Output "Premiere fois : autoriser la camera pour la page dans le casque." }

$record = if ($Record) { "--record $Record" } else { "" }
wsl @wsl -e bash -lc "cd $buildSh && ./BobbyGame $camera $projectSh/input_camera.yaml --assets $projectSh/assets --serve $GamePort $record"
Remove-Job $opener, $link -Force -ErrorAction SilentlyContinue

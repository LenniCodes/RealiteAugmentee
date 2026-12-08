# Joue à Bobby the evil ball avec le casque Meta Quest (testé sur Quest 3S) :
#   caméra du casque (appli DroidCam, port 4747) -> jeu dans WSL -> image du jeu dans le navigateur du casque.
# Tout passe par le câble USB-C (adb), sans Wi-Fi.
#
# Prérequis : mode développeur + débogage USB autorisé dans le casque, appli DroidCam ouverte dans le casque,
#             adb (fourni avec scrcpy : winget install Genymobile.scrcpy), jeu compilé dans WSL.
# Usage (PowerShell Windows) : powershell -ExecutionPolicy Bypass -File tools\quest.ps1 [-Build /tmp/reva-game-build]
param(
  [string]$Build = "/tmp/reva-game-build",
  [string]$Project = "~/opencv/RealiteAugmentee",
  [int]$CamPort = 4747,
  [int]$GamePort = 8090,
  [string]$Record = ""   # ex. captures/quest.avi : enregistre ce que voit la caméra du casque
)

$adb = (Get-Command adb -ErrorAction SilentlyContinue).Source
if (-not $adb) {
  $adb = Get-ChildItem "$env:LOCALAPPDATA\Microsoft\WinGet\Packages" -Recurse -Filter adb.exe -ErrorAction SilentlyContinue |
    Select-Object -First 1 -ExpandProperty FullName
}
if (-not $adb) { Write-Error "adb introuvable : winget install Genymobile.scrcpy"; exit 1 }

Write-Output "Casque : en attente (autoriser le debogage USB dans le casque si demande)..."
& $adb wait-for-device
# Caméra du casque -> localhost du PC (127.0.0.1 seulement : rien n'est ouvert sur le réseau).
& $adb forward tcp:$CamPort tcp:$CamPort | Out-Null
# Localhost du casque -> jeu (WSL2 relaie le localhost de Windows vers Linux).
& $adb reverse tcp:$GamePort tcp:$GamePort | Out-Null
# Le casque doit être porté : posé, il se met en veille et DroidCam ne filme plus.
# (timeout : sur le Quest, dumpsys peut rester bloqué et figer toute la liaison adb)
$awake = & $adb shell "timeout 3 dumpsys power 2>/dev/null | grep -m1 mWakefulness="
if ($awake -match "Asleep") { Write-Warning "Le casque est en veille : mets-le sur la tete." }

# DroidCam arrête son serveur après une mise en veille : on la (re)met au premier plan si besoin.
$listening = & $adb shell "timeout 3 netstat -lnt 2>/dev/null | grep -c ':$CamPort '"
if ([int]$listening -lt 1) {
  Write-Output "DroidCam ne diffuse pas : ouverture de l'appli dans le casque..."
  & $adb shell "monkey -p com.dev47apps.droidcam -c android.intent.category.LAUNCHER 1" 2>$null | Out-Null
  Start-Sleep -Seconds 4
}

# Navigateur fermé puis rouvert : pas de session immersive bloquée ni de vieille copie de la page.
& $adb shell am force-stop com.oculus.browser | Out-Null
# La page est ouverte seulement quand le jeu répond (sinon le navigateur affiche une copie en cache).
$opener = Start-Job -ArgumentList $adb, $GamePort {
  param($adb, $port)
  for ($i = 0; $i -lt 60; $i++) {
    try { Invoke-WebRequest -UseBasicParsing -TimeoutSec 2 "http://127.0.0.1:$port/sounds.json" | Out-Null; break } catch { Start-Sleep -Seconds 1 }
  }
  & $adb shell am start -a android.intent.action.VIEW -d "http://localhost:$port/?t=$([DateTime]::Now.Ticks)" | Out-Null
}
Write-Output "Le navigateur du casque s'ouvrira sur http://localhost:$GamePort des que le jeu sera pret"

$record = if ($Record) { "--record $Record" } else { "" }
wsl -e bash -lc "cd $Build && ./BobbyGame droidcam:$CamPort $Project/input_camera.yaml --assets $Project/assets --serve $GamePort $record"
Remove-Job $opener -Force -ErrorAction SilentlyContinue

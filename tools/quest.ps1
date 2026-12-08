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
# La page se reconnecte toute seule : on peut l'ouvrir avant que le jeu ne démarre.
& $adb shell am start -a android.intent.action.VIEW -d "http://localhost:$GamePort" | Out-Null
Write-Output "Navigateur du casque ouvert sur http://localhost:$GamePort (toucher l'image : plein ecran)"

# Le casque doit être porté : posé, il se met en veille et DroidCam ne filme plus.
$awake = & $adb shell "dumpsys power | grep -m1 mWakefulness="
if ($awake -match "Asleep") { Write-Warning "Le casque est en veille : mets-le sur la tete et ouvre DroidCam." }

$record = if ($Record) { "--record $Record" } else { "" }
wsl -e bash -lc "cd $Build && ./BobbyGame droidcam:$CamPort $Project/input_camera.yaml --assets $Project/assets --serve $GamePort $record"

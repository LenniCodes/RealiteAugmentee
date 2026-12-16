#!/usr/bin/env bash
# Joue à Bobby the evil ball avec le casque Meta Quest depuis macOS ou Linux (même rôle que
# quest.ps1, à utiliser sous Windows). Tout passe par le câble USB-C, sans Wi-Fi.
#
# Prérequis : mode développeur + débogage USB autorisé dans le casque, jeu compilé, et adb :
#   macOS : brew install --cask android-platform-tools
#   Linux : sudo apt install adb
# Usage : tools/quest.sh [dossier de compilation, build par défaut] [options de BobbyGame]
set -u

project="$(cd "$(dirname "$0")/.." && pwd)"
build="$project/build"
if [ $# -gt 0 ] && [ "${1#-}" = "$1" ]; then build="$1"; shift; fi
port=8090

fail() { echo "$1" >&2; exit 1; }

if grep -qi microsoft /proc/version 2>/dev/null; then
  fail "Sous WSL, Linux ne voit pas le casque. Depuis Windows : powershell -ExecutionPolicy Bypass -File tools\\quest.ps1"
fi
command -v adb >/dev/null || fail "adb introuvable : brew install --cask android-platform-tools (macOS) ou sudo apt install adb (Linux)"
[ -x "$build/BobbyGame" ] || fail "Jeu introuvable dans $build : cmake -S . -B build && cmake --build build --parallel"

echo "Casque : en attente (autoriser le débogage USB dans le casque si demandé)..."
adb wait-for-device || exit 1
adb reverse "tcp:$port" "tcp:$port" >/dev/null || exit 1  # localhost du casque -> jeu
# Navigateur fermé puis rouvert : pas de session immersive bloquée ni de vieille copie de la page.
adb shell am force-stop com.oculus.browser </dev/null >/dev/null 2>&1

# Ouvre la page quand le jeu répond, puis surveille la liaison : chaque reconnexion USB du casque
# (câble qui bouge, veille) l'efface.
helper() {
  for _ in $(seq 60); do
    curl -s -m 2 -o /dev/null "http://127.0.0.1:$port/" && break
    sleep 1
  done
  adb reverse "tcp:$port" "tcp:$port" >/dev/null 2>&1
  # '&' entre apostrophes : l'URL passe par le shell du casque.
  adb shell am start -a android.intent.action.VIEW -d "'http://localhost:$port/?cam=1&t=$(date +%s)'" </dev/null >/dev/null 2>&1
  while sleep 2; do
    adb reverse --list 2>/dev/null | grep -q "tcp:$port " || adb reverse "tcp:$port" "tcp:$port" >/dev/null 2>&1
  done
}
helper &
helper_pid=$!
trap 'kill "$helper_pid" 2>/dev/null' EXIT

echo "Le navigateur du casque s'ouvrira sur http://localhost:$port dès que le jeu sera prêt"
echo "Première fois : autoriser la caméra pour la page dans le casque."
"$build/BobbyGame" casque --serve "$port" "$@"

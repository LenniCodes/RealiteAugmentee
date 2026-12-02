# ReVA — Réalité augmentée avec OpenCV

Projet du cours de réalité augmentée / virtuelle / mixte (Polytech Marseille, 5A).
Sujet : <https://mavromatis.org/ravm/index.html>

Le projet se fait en trois parties : **AR** (suivi d'une feuille A4 et incrustation 3D), **VR** (labyrinthe et environnement virtuel) et **MR** (jeu de bille piloté par l'inclinaison de la feuille).
Ce README décrit où on en est sur la **partie AR**.

## Ce qui fonctionne

1. **Détection de la feuille A4** (`src/findPaperSheet.cpp`)
   - L'image est passée en niveaux de gris, puis seuillée (`threshold`) pour garder les zones claires.
   - On cherche les régions stables avec **MSER** et on garde la plus grande : c'est la feuille.
2. **Extraction des 4 coins** (`src/main.cpp`)
   - On prend le contour de la feuille, son enveloppe convexe, puis on l'approxime par un polygone (`approxPolyDP`) jusqu'à obtenir 4 sommets.
   - La position des coins est ensuite affinée au sous-pixel avec `cornerSubPix`.
3. **Ordonnancement des coins** (`orderCorners`, dans `src/pose.cpp`)
   - Les coins sont triés dans le sens horaire, et l'arête 0→1 est toujours un grand côté de la feuille.
   - Cette étape est indispensable : chaque coin de l'image doit correspondre au bon coin du modèle 3D.
4. **Paramètres de la caméra** (`loadCameraParams`)
   - On lit la matrice intrinsèque `K` et les coefficients de distorsion dans `input_camera.yaml` (fichier fourni).
   - Si la vidéo n'a pas la résolution prévue par le fichier (1280×720), `K` est mis à l'échelle automatiquement.
5. **Estimation de la pose** (`estimatePose`)
   - La feuille est modélisée par ses 4 coins en 3D : A4 de 297 × 210 mm, origine au centre, Z qui sort de la feuille.
   - `cv::solvePnP` (méthode `SOLVEPNP_IPPE`, faite pour les cibles planes) donne la rotation `rvec` et la translation `tvec` de la feuille par rapport à la caméra, en mm.
   - On calcule aussi l'erreur de reprojection pour vérifier la qualité de la pose.
6. **Incrustation 3D** (`drawCube`)
   - Un cube de 10 cm posé sur la feuille et le repère XYZ sont projetés dans l'image avec `projectPoints` et `drawFrameAxes`.

> Remarque : `solvePnP` ne calcule pas la distorsion. Il prend `K` et les coefficients de distorsion **en entrée**.
> Pour calibrer notre propre caméra, il faudra utiliser `cv::calibrateCamera` avec un damier.

## Structure

Chaque dossier de `include/` a son équivalent dans `src/` (un `.hpp` = un `.cpp`).

```
include/
  core/        types communs (CameraParams, TrackerParams, Quad), outils sur les quadrilatères
  io/          sources d'images (vidéo, image, webcam, flux), chargement du YAML, ouverture webcam
  vision/      détection de la feuille (Otsu 2 et 3 classes, contours, validation A4), affinage des bords
  geometry/    ordre des coins, solvePnP (IPPE)
  tracking/    SheetTracker : suivi dans le temps, flot optique, lissage One-Euro
  render/      cube, contour de la feuille, bandeau d'infos
  game/        jeu Bobby the evil ball : règles, physique, murs de Larry, inclinaison, rendu
src/app/
  main.cpp       CoursOpenCv : suivi de la feuille + cube (partie AR)
  game_main.cpp  BobbyGame : le jeu (partie MR)
tests/
  test_game.cpp  tests des règles du jeu (ctest)
input_camera.yaml    paramètres intrinsèques fournis (K, distorsion)
```

## Compiler et lancer

Dépendances : CMake, un compilateur C++ et OpenCV 4. Le code est testé avec OpenCV 4.5 et 4.6.

```bash
# Ubuntu / Debian
sudo apt install build-essential cmake ninja-build libopencv-dev
# ou avec Nix
nix --extra-experimental-features 'nix-command flakes' develop
```

```bash
# vidéo et image de test fournies par le prof (non versionnées)
wget https://mavromatis.org/ravm/input.mp4 https://mavromatis.org/ravm/input.jpg

cmake -S . -B build -G Ninja
cmake --build build
cd build && ./CoursOpenCv ../input.mp4 ../input_camera.yaml
```

Usage : `./CoursOpenCv [source] [camera.yaml] [--webcam [N]] [--size LxH]`. La source peut être une vidéo, une image, un index de webcam (`0`) ou un flux réseau (`http://...`).

Touches : `Échap` ou `q` pour quitter, `Espace` pour mettre en pause, `d` pour le debug (masque et zone de recherche), `r` pour relancer la détection, `s` pour une capture d'écran (vue annotée + image brute dans `captures/`). En quittant, le programme affiche un bilan : pourcentage d'images suivies, en coasting ou perdues, et temps de calcul.

### Webcam en direct

```bash
cd build && ./CoursOpenCv --webcam            # webcam 0, demandée en 1280x720 (résolution du YAML)
./CoursOpenCv --webcam 1 --size 640x480       # autre webcam / autre résolution
```

La webcam est ouverte en MJPG (nécessaire pour le 720p à 30 fps sur la plupart des webcams USB). Si elle n'a pas la résolution du YAML, `K` est mis à l'échelle de façon **uniforme** (même facteur pour fx et fy). Pour une webcam 4:3, c'est une approximation : il faudra la calibrer pour des poses précises.

**Sous WSL2**, Linux ne voit pas la webcam par défaut (`ls /dev/video*` ne renvoie rien). Il faut l'attacher avec [usbipd-win](https://github.com/dorssel/usbipd-win) :

```powershell
# Windows, PowerShell en administrateur (une seule fois) :
winget install --exact dorssel.usbipd-win
usbipd list                          # repérer le BUSID de la caméra (ex. "HP Wide Vision HD Camera")
usbipd bind --busid <BUSID>
# À chaque session (la webcam n'est alors plus disponible pour Windows) :
usbipd attach --wsl --busid <BUSID>
# Pour la rendre à Windows :
usbipd detach --busid <BUSID>
```

Dans Ubuntu, `ls /dev/video*` doit ensuite lister la caméra. Si `/dev/video0` n'est pas accessible, ajouter l'utilisateur au groupe `video`.

**Résolution sous usbipd.** usbipd transporte mal le flux vidéo des webcams en haute résolution : en 1280x720, seules les premières lignes de chaque image arrivent (le reste est recopié ou vert). Mesures sur la HP Wide Vision HD Camera :

| Réglage | Images entières |
|---|---|
| MJPG 1280x720 | 3 % des lignes (inutilisable) |
| MJPG 640x480 / 640x360 / 320x240 | 100 %, 30 fps |
| YUYV 320x240 | 18 % |

**Rejouer une session.** `--record captures/session.avi` enregistre les images brutes. On peut ensuite rejouer exactement les mêmes images pour corriger un cas difficile (`./CoursOpenCv captures/session.avi ../input_camera.yaml`).

**Robustesse (testée sur un enregistrement webcam de 612 images avec la feuille).**
- La validation de la forme A4 est **relative à la taille du quad** (2 % de sa diagonale pour accrocher, 3,5 % en suivi). Le seuil fixe en pixels laissait passer de petits rectangles du décor (fenêtre).
- Si Otsu ne trouve rien, on essaie un **Otsu à 3 classes** (sombre / carton / blanc) et on ne garde que le blanc. Cela règle le cas « feuille presque de face » où la feuille et le carton remplissent l'image.
- L'aire minimale est comptée sur l'image entière, et toutes les 15 images une **recherche plein cadre** vérifie qu'on ne suit pas un mauvais objet. Si une A4 nettement plus grande est ailleurs, on bascule dessus.
- Résultat : suivi 70,8 % → **75,0 %**, et surtout plus aucun faux suivi : l'ancienne version restait accrochée à une fenêtre du fond ou à la main. Vidéo du prof inchangée (100 %).
- Limites restantes : feuille très de biais avec les doigts sur son bord (le contour n'a plus la forme d'une A4), et feuille presque à plat vue en rasant. Dans ce dernier cas, le `K` emprunté à la caméra du prof est trop approximatif : il faut **calibrer la webcam**.

Le programme détecte les images tronquées au démarrage et **repasse automatiquement en 640x360**. C'est du 16:9 comme le YAML, donc `K` est exactement divisé par 2. Sur un vrai Linux (pas WSL), le 1280x720 fonctionne normalement.

À l'écran : les coins de la feuille sont numérotés de 0 à 3, le cube et le repère sont dessinés (X rouge, Y vert, Z bleu), et en haut s'affichent la distance caméra–feuille en mm et l'erreur de reprojection en pixels.

## Partie MR : Bobby the evil ball

> Bobby, la boule maléfique, ne veut qu'une chose : du SANG. Incline la feuille pour faire rouler Bobby et écraser Larry le bâtisseur. Mais Larry construit des murs du côté d'où tu arrives...

```bash
cd build && ./BobbyGame                 # webcam 0 (même repli 640x360 que CoursOpenCv sous WSL2)
./BobbyGame ../captures/session.avi     # ou une vidéo enregistrée
```

**Jouer.** Au début de chaque niveau, un compte à rebours de 3 s : tiens la feuille dans la position qui sera « à plat ». Ensuite, incliner la feuille par rapport à cette position fait rouler Bobby (le niveau à bulle en bas à droite montre la pente). Bobby doit arriver **assez vite** sur Larry pour l'écraser, sinon il rebondit. Tu as les mains prises par la feuille : les niveaux s'enchaînent et recommencent tout seuls.

| Niveau | Contenu |
|---|---|
| 1 | Larry, Bobby, et un mur toutes les 10 s (plus un mur « réflexe » quand Bobby fonce sur lui) |
| 2 | + murs **trampoline** (bleus) : renvoient Bobby plus vite, difficile à contrôler |
| 3 | + murs **à pics** (gris) : mort au contact, et **Evil Larry** (rouge, cornes) qui poursuit Bobby pour sa REVANCHE |

Une **enceinte** (murs bas couleur carton) borde la feuille : Bobby rebondit dessus au lieu de tomber dans le vide.

**Perdu si** Bobby touche un mur à pics, se fait attraper par Evil Larry, ou si Larry a construit **6 murs** : il est alors enfermé et intouchable.

Touches : `q` quitter, `Espace` recommencer le niveau, `1`/`2`/`3` choisir le niveau, `c` recalibrer « à plat », `i` inverser l'inclinaison, `d` contour de la feuille, `r` relancer la détection, `s` capture d'écran.

**Comment ça marche** (`include/game/`, `src/game/`) :
- **Repère** : celui de la feuille, en mm (origine au centre, Z vers la caméra). Larry est à l'origine. Tout est modélisé en 3D puis projeté avec la pose de la feuille (`projectPoints`), comme le cube : les objets restent posés sur la feuille.
- **Gravité** (`TiltGravity`) : on ne connaît pas la vraie verticale (caméra penchée, feuille tenue debout). On mémorise la pose de repos pendant le compte à rebours, et on fait comme si la feuille y était à plat. La gravité « vers le bas » est alors exprimée dans le repère de la feuille courante : `g_feuille = R^T · R_repos · (0, 0, -1)`. Sa composante dans le plan accélère Bobby.
- **Physique** (`physics.cpp`) : pas fixe de 1/240 s, découplé des images de la caméra. Euler semi-implicite, frottement, collisions cercle / segment épais avec un coefficient de restitution qui dépend du type de mur (0,35 normal, 0,5 enceinte, 1,5 + une impulsion pour le trampoline). La vitesse est volontairement faible pour qu'on garde le contrôle en tenant la feuille à la main : gravité de 1000 mm/s² pour 90°, frottement 1,2/s, plafond 420 mm/s. À 20° d'inclinaison, Bobby plafonne vers 280 mm/s. Tout se règle dans `PhysicsParams` (`include/game/game_types.hpp`).
- **Algorithme de Larry** (`LarryBuilder`) : les murs sont les 6 côtés d'un hexagone autour de Larry. Chaque nouveau mur va sur le côté libre **le plus en face de Bobby**, jamais sur Bobby lui-même. Larry construit à intervalle régulier, et par réflexe quand Bobby fonce sur lui, avec un temps de recharge par niveau.
- **Rendu** (`GameRenderer`) : tri du plus loin au plus proche (algorithme du peintre), ombre et taches de sang dessinées à plat sur la feuille. Bobby est un sprite : `assets/bobby.png` (avec transparence) s'il existe, sinon une boule rouge générée par le code (ombrage, reflet, tête de méchant).
- **Règles** (`Game`) : indépendantes de la caméra et de l'affichage, donc testables. `ctest` (ou `./test_game`) vérifie 22 règles : inclinaison, rebonds, trampoline, enceinte, vitesse maximale, choix du côté du mur, Larry écrasé ou non selon la vitesse, 6 murs, pics, Evil Larry, pause quand la feuille est perdue.

## Limites connues et prochaines étapes

- **Ambiguïté de 180°** : la feuille est symétrique, donc la pose peut basculer d'une demi-rotation entre deux images. Ça ne gêne pas pour le cube, mais il faudra la lever pour le labyrinthe. Deux pistes : garder la rotation la plus proche de celle de l'image précédente, ou dessiner un repère sur la feuille.
- **Stabilité** : la pose tremble un peu. Il faudra lisser `rvec`/`tvec` d'une image à l'autre et gérer les images où la feuille n'est pas détectée.
- **Robustesse de la détection** : le seuil fixe (180) dépend de l'éclairage. Il faudra tester un seuil adaptatif ou la méthode d'Otsu.
- **Calibration** : calibrer notre propre caméra avec `calibrateCamera` (damier).
- **Tests** : image fixe (`input.jpg`), nos propres vidéos. Le flux webcam en direct est disponible (`--webcam`), reste à le valider sur la caméra du PC.
- **Rendu** : passer l'affichage 3D en OpenGL (partie VR), et enregistrer la sortie en vidéo.

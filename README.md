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
6. **Incrustation 3D** : rendu **OpenGL** par défaut, OpenCV en secours (touche `g`)
   - OpenGL (`render/gl/`) : cube éclairé en Blinn-Phong avec ombre portée et repère XYZ, anti-crénelage 4x. Le fond est l'image de la caméra (réalité augmentée) ou un monde virtuel (touche `v`). L'image est relue par `glReadPixels` : on peut l'afficher, l'enregistrer (`--record-render rendu.avi`) ou la capturer (`s`).
   - OpenCV (`drawCube`) : cube en fil de fer et repère projetés avec `projectPoints` et `drawFrameAxes`.
   - Les 4 coins suivis sont marqués de cercles de couleur (0 rouge, 1 vert, 2 bleu, 3 jaune) : on voit tout de suite si l'ordre des coins saute.

### Rendu OpenGL (`include/render/gl/`)

- **Contexte sans fenêtre** (`GlContext`) : EGL « surfaceless » de Mesa sous Linux, CGL sous macOS, OpenGL 3.3 core. Il marche sous WSL2 (carte graphique via D3D12) et sans serveur X. On dessine dans un framebuffer multi-échantillons, on le résout, puis on relit l'image avec `glReadPixels` vers un `cv::Mat`, qu'on retourne verticalement (`cv::flip`).
- **Matrices OpenCV → OpenGL** (`gl_math`) :
  - vue = `[R | t]` avec `R = Rodrigues(rvec)`, multipliée par `diag(1, -1, -1)` (y et z de la caméra retournés) ;
  - projection construite depuis `K` (fx, fy, cx, cy, décalage d'un demi-pixel) ;
  - envoi au shader en colonnes, c'est-à-dire la transposée (`toColumnMajor`).
  
  Un test vérifie qu'un point projeté par OpenGL tombe au même endroit que par `cv::projectPoints` (écart < 0,05 px). La **distorsion** de l'objectif (k1, k2, p1, p2, k3) est appliquée dans les vertex shaders.
- **Ressources en RAII** (`gl_objects`) : shaders, textures, maillages, framebuffers. La texture de la caméra est allouée une fois puis mise à jour par `glTexSubImage2D` (réutilisation, vérifiée par un test). Les maillages sont envoyés une fois au GPU et redessinés avec une matrice de modèle par objet.
- **Un programme par type de géométrie** (`shaders.cpp`) :
  - ombre (profondeur vue de la lumière) ;
  - fond caméra ;
  - ciel (cubemap) ;
  - feuille (reçoit les ombres et les dessins posés à plat) ;
  - Phong (personnages, Bobby texturé, cube) ;
  - murs (motifs procéduraux : briques, ressort, rivets, bois, pointes rougies) ;
  - feu (émissif animé, mélange additif).
- **Éclairage Blinn-Phong** : matériau ambiant / diffus / spéculaire / brillance par objet (brique mate, métal brillant, plastique...).
- **Ombres portées** : la carte d'ombre est rendue en **perspective** depuis une lumière ponctuelle, avec un filtrage PCF 3×3.
- **Bobby** est un modèle Blender (`assets/bobby.obj`, couleurs dans `assets/evilball.mtl`), envoyé une fois au GPU, un maillage par couleur, avec des normales adoucies. Il **roule** : son orientation suit son déplacement, sans glisser. Si le fichier manque, il est remplacé par une **sphère UV** (48 × 32) avec une texture générée, des **mipmaps** et un filtrage anisotrope.
- **Mode virtuel** : un ciel en cubemap généré (dégradé, soleil, nuages, montagnes, prairie) et une table en bois (texture mipmappée) remplacent l'image de la caméra.
- **Performances** : le rendu OpenGL prend environ 10 ms par image en 640×480 sur la carte graphique intégrée (Intel UHD via WSL2). `render_snapshot` mesure ce temps et produit des images de contrôle depuis une vidéo enregistrée :

  ```bash
  ./render_snapshot ../captures/quest.avi ../input_camera.yaml /tmp/rendu 4 1300
  ```

> Remarque : `solvePnP` ne calcule pas la distorsion. Il prend `K` et les coefficients de distorsion **en entrée**.
> Pour calibrer notre propre caméra, il faudra utiliser `cv::calibrateCamera` avec un damier.

## Structure

Chaque dossier de `include/` a son équivalent dans `src/` (un `.hpp` = un `.cpp`). Tout le code du projet est dans l'espace de noms `reva` (`reva::gl` pour OpenGL, `reva::config` pour la configuration).

```
include/
  core/        types communs (CameraParams, TrackerParams, Quad), quadrilatères,
               config.hpp (configuration centralisée), errors.hpp (exceptions typées)
  io/          sources d'images (vidéo, image, webcam, flux), chargement du YAML, ouverture webcam
  vision/      détection de la feuille (Otsu 2 et 3 classes, contours, validation A4), affinage des bords
  geometry/    ordre des coins, solvePnP (IPPE)
  tracking/    SheetTracker : suivi dans le temps, flot optique, lissage One-Euro
  render/      cube, contour de la feuille, bandeau d'infos (OpenCV)
  render/gl/   rendu OpenGL : contexte EGL, matrices OpenCV -> OpenGL, shaders, textures, ombres
  game/        jeu Bobby the evil ball : règles, physique, murs de Larry, inclinaison, rendu, réglages
  audio/       son du jeu : bruitages synthétisés, lecture .wav, mixage SDL2, sons selon les événements
src/app/
  main.cpp       CoursOpenCv : suivi de la feuille + cube (partie AR)
  game_main.cpp  BobbyGame : le jeu (parties VR et MR)
tools/           replay_tracker (rejoue une vidéo dans le suivi), render_snapshot (images et temps de rendu)
tests/
  test_game.cpp  tests automatiques (ctest) : règles, physique, IA, suivi, rendu OpenGL, réglages
docs/            Doxyfile (documentation du code), grille_evaluation.md
input_camera.yaml    paramètres intrinsèques fournis (K, distorsion)
```

**Configuration.** Les constantes du projet sont réunies dans `core/config.hpp` : dimensions de la feuille, chemins par défaut, port du casque, réglages du rendu (anti-crénelage, carte d'ombre, lumière) et objectifs de performance. Les jeux de paramètres réglables restent des structures commentées, avec leurs valeurs par défaut :
- `TrackerParams` pour la détection et le suivi ;
- `PhysicsParams` et `LevelConfig` pour le jeu ;
- `GameSettings` pour les réglages du joueur, sauvegardés.

**Erreurs.** Les erreurs remontent sous forme d'exceptions typées (`core/errors.hpp`) jusqu'au `main`, qui affiche un message clair et quitte avec le code 1 :
- `SourceError` : la caméra ou la vidéo ne s'ouvre pas ;
- `CalibrationError` : le YAML de la caméra est absent ou invalide ;
- `ConfigError` : option ou fichier de réglages invalide ;
- `RenderError` : OpenGL est indisponible, et l'on bascule alors sur le rendu OpenCV ;
- `NetworkError` : le port du casque est déjà pris.

## Installer et tester

Le projet se compile sous **Linux** et **macOS**. Sous **Windows**, il se compile dans WSL2 (voir plus bas).

**1. Installer les dépendances** : CMake, un compilateur C++17, OpenCV (4 ou 5) et SDL2 (le son, facultatif).

```bash
# macOS (Homebrew : https://brew.sh ; compilateur : xcode-select --install)
brew install cmake pkgconf opencv sdl2

# Ubuntu / Debian, et Windows dans WSL2
sudo apt install build-essential cmake pkg-config libopencv-dev libegl-dev libopengl-dev libgl-dev libsdl2-dev
```

**2. Récupérer et compiler**

```bash
git clone https://github.com/LenniCodes/RealiteAugmentee.git
cd RealiteAugmentee
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure    # règles, suivi, rendu : sans caméra
```

S'il manque une bibliothèque, CMake affiche la commande pour l'installer.

**3. Jouer.** Il faut une feuille A4 blanche, posée sur un fond plus sombre.

```bash
./build/BobbyGame            # webcam 0 (1, 2... pour une autre)
./build/BobbyGame casque     # caméra du navigateur : ouvrir http://localhost:8090 sur cette machine
tools/quest.sh               # casque Meta Quest, depuis macOS ou Linux (voir « Jouer avec le casque »)
```

Les programmes retrouvent seuls `assets/` et `input_camera.yaml`, quel que soit le dossier d'où on les lance.

- **macOS** : la première fois, autoriser la caméra pour le Terminal (Réglages Système > Confidentialité et sécurité > Caméra), puis relancer.
- **Windows** : installer WSL2 une fois (`wsl --install` dans PowerShell en administrateur), puis suivre les étapes 1 à 3 dans Ubuntu. Linux n'y voit pas la webcam : le plus simple est `./build/BobbyGame casque`, puis ouvrir `http://localhost:8090` dans le navigateur de Windows, qui filme à sa place. Sinon, voir « Webcam en direct ».
- **Dossier déplacé ou cloné avec un ancien `build/`** (erreur « CMakeCache.txt directory is different ») : supprimer `build/` et recommencer.

À chaque push, GitHub compile le projet et lance les tests sur Linux et macOS (`.github/workflows/build.yml`).

### Partie AR : le suivi seul

```bash
# vidéo et image de test fournies par le prof (non versionnées), à la racine du projet
curl -O https://mavromatis.org/ravm/input.mp4 -O https://mavromatis.org/ravm/input.jpg
./build/CoursOpenCv
```

Usage : `./CoursOpenCv [source] [camera.yaml] [--webcam [N]] [--size LxH] [--record brut.avi] [--record-render rendu.avi] [--opencv]`. La source peut être une vidéo, une image, un index de webcam (`0`) ou un flux réseau (`http://...`).

Touches :
- `Échap` ou `q` : quitter ;
- `Espace` : pause ;
- `d` : debug (masque et zone de recherche) ;
- `r` : relancer la détection ;
- `g` : rendu OpenGL / OpenCV ;
- `v` : réalité augmentée / monde virtuel ;
- `s` : capture d'écran (vue annotée + image brute dans `captures/`). En quittant, le programme affiche un bilan : pourcentage d'images suivies, en coasting ou perdues, et temps de calcul.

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
| 1 | Larry, Bobby, un mur toutes les 9 s (plus un mur « réflexe » quand Bobby fonce sur lui) et une **barricade** sur le chemin de Bobby |
| 2 | + murs **trampoline** (bleus) : renvoient Bobby plus vite, difficile à contrôler ; 2 barricades |
| 3 | + murs **à pics** : mort au contact. Les pics sortent des **faces** du mur (pas du dessus), pour qu'on les voie bien d'en haut |
| 4 | + Larry lance des **boules de feu** là où Bobby va passer |
| 5 | + **Larry se déplace**, lentement, avec ses murs. Il va là où le joueur a le plus de mal à arriver d'après ses parties passées : les endroits que ses chemins gagnants ne desservent pas, derrière les pièges, du côté qu'il attaque le moins. Il ne va ni dans un coin refuge ni contre une barricade, et s'arrête pour se défendre quand Bobby est tout près |
| 6 | + **enceinte à pics** : tous les bords tuent, sauf autour du coin de départ (le coin refuge en haut à gauche) |

Une **enceinte** (murs bas couleur carton) borde la feuille : Bobby rebondit dessus au lieu de tomber dans le vide. Bobby, Larry et les murs sont petits par rapport à la feuille (Bobby : 16 mm de diamètre) : il y a de la place pour manœuvrer, et pour que Larry barre le chemin.

**Perdu si** Bobby touche un mur à pics, prend une boule de feu, ou si Larry a construit **6 murs** : il est alors enfermé et intouchable.

**Coins à l'abri.** Les 4 coins de la feuille (quarts de disque verts, 50 mm de rayon) sont des refuges : une boule de feu s'y éteint sans faire de dégât, Larry n'y tire pas et n'y pose pas de barricade.

**Chemin conseillé.** Pendant le compte à rebours, un chemin en pointillés blancs part de Bobby et va jusqu'à Larry. Au début, c'est le plus court chemin. Ensuite, il est appris sur toutes les parties déjà jouées, gagnées comme perdues (`game/play_learning`). La feuille est découpée en cases de 10 mm. Pour chaque case, on compte les parties passées par là, puis on en déduit son coût :
- **taux de victoire des parties passées par là**, comparé à celui du niveau. Une case peu visitée reste proche de la moyenne : deux parties ne suffisent pas à juger ;
- **part des victoires qui y passent** : un chemin gagnant éprouvé attire. Les victoires rapides comptent plus ;
- **taux de mort par passage** (boule de feu, pics) : un piège repousse ;
- les coins à l'abri coûtent un peu moins.

Une partie compte une seule fois par case : rester sur place ne rend pas un endroit plus « gagnant » que d'y passer. Les vieilles parties s'effacent peu à peu, chacune compte 5 % de moins à chaque nouvelle partie du niveau. Le chemin suit donc les progrès du joueur et les adaptations de Larry. Le chemin conseillé est un A\* pondéré par ces coûts, calculés séparément pour chaque niveau. Le texte en bas de l'image indique combien de parties ont servi.

Un fichier d'apprentissage de l'ancienne version (qui ne gardait que la fin des victoires) est recopié en `bobby_learning.yml.v1`. Larry garde sa mémoire, mais le terrain est réappris.

**Larry apprend aussi.** Il utilise la même carte des coûts pour deviner par où le joueur va passer, et y place ses barricades. Sa mémoire des directions d'attaque et son estimation du niveau du joueur sont gardées d'une session à l'autre. Tout est enregistré dans `data/bobby_learning.yml` (non versionné). `--data FICHIER` choisit un autre fichier ; supprimer le fichier repart de zéro.

### L'IA de Larry (`game/larry_ai`)

Larry ne se contente plus de construire face à Bobby : il observe, prévoit et s'adapte.

| Idée | Comment |
|---|---|
| **Anticipation** | À chaque image, Larry fait tourner le moteur physique en avance (0,8 s, avec l'inclinaison actuelle) pour prévoir la trajectoire de Bobby. Il construit du côté par où Bobby **va** arriver, et réagit dès qu'il prévoit l'impact (pas seulement quand Bobby est déjà proche). |
| **Planification (A\*)** | Plus court chemin de Bobby jusqu'à lui sur une grille de 5 mm (murs élargis du rayon de Bobby). Larry pose ses **barricades** en travers de ce chemin, à l'endroit qui le rallonge le plus, et vérifie avec un second A\* qu'il reste toujours un passage : il ne peut pas enfermer Bobby. La plus vieille barricade s'écroule quand il en pose une de trop. |
| **Tir anticipé** | Une boule de feu va moins vite que Bobby lancé : Larry vise le premier point de la trajectoire prévue que la boule peut atteindre **en même temps** que Bobby. Seule parade : changer de direction après le tir. Les barricades et l'enceinte éteignent les boules de feu. |
| **Choix du matériau** | Bobby fonce sur lui : plus de chances d'un mur **à pics** (il va s'empaler). Bobby loin ou lent : plutôt un **trampoline** (pour l'éjecter). Les chances du niveau restent la base. |
| **Mémoire** | Larry retient par où le joueur attaque (12 directions, oubli progressif en ~1 min 30). Quand Bobby hésite, il renforce ces côtés en priorité. |
| **Difficulté adaptative** | Larry estime le niveau du joueur (-1 à +1) : une victoire rapide le fait monter, une défaite le fait baisser. Contre un bon joueur, il construit et tire plus vite, prévoit plus loin, pose plus de barricades et vise sans erreur ; contre un joueur en difficulté, il se calme. Le bandeau affiche « Larry indulgent / normal / sérieux ». |

Touche `a` : voir ce que pense Larry (trajectoire prévue en orange, chemin A\* en bleu, point visé en croix rouge).

**Menu pause** : `Échap`, `p` ou un clic dans la fenêtre l'ouvrent et figent la partie. On y choisit *Reprendre*, *Recommencer le niveau*, *Niveau 1* à *6*, *Mode : monde virtuel / réalité augmentée* (`v`), *Rendu : OpenGL / OpenCV* (`g`), *Réglages* (`e`) ou *Quitter*, aux flèches + `Entrée` ou à la souris.

**Réglages et préréglages** (`GameSettings`) : *doux* (boule lente et freinée, pour débuter), *normal* et *nerveux* (inclinaison sensible, rebonds vifs) changent la sensibilité, le frottement, la vitesse maximale et les rebonds. Le choix, le rendu et l'affichage des performances sont sauvegardés dans `data/bobby_settings.yml`. On peut y mettre ses propres valeurs, entre 0,2 et 5 : le préréglage devient *perso*.

**Rendu du jeu** : OpenGL par défaut. Bobby est une sphère texturée qui roule. Larry, les murs et les pics sont en 3D, éclairés en Blinn-Phong, avec des ombres portées. En **monde virtuel**, le fond caméra est remplacé par un ciel, une prairie et une table en bois ; dans le casque, c'est la page qui montre son monde autour du terrain. `--record-render partie.avi` enregistre l'image du jeu relue par `glReadPixels`. `--opencv` revient au rendu OpenCV. Il s'ouvre aussi tout seul après une défaite, avec *Recommencer le niveau* présélectionné, sauf dans le casque. Dans le casque, un bouton **MENU** reste en haut à droite. On le vise avec la main ou la manette (un anneau blanc suit le rayon), puis on **pince** (ou on appuie sur la gâchette) pour l'ouvrir. Les boutons du menu se choisissent de la même façon. Le clic part de là où l'on visait **au début** du pincement (en pinçant, la main bouge et le rayon glissait sur le bouton voisin), et un clic juste à côté d'un bouton compte pour le plus proche.

**Feuille mal détectée.** Recommencer un niveau (menu, `Espace`, touches `1` à `6`) relance aussi la **détection** de la feuille : si le suivi s'était accroché à autre chose, il repart de zéro. Pour éviter ces faux départs, un premier accrochage doit tenir 3 images de suite et ressembler à une feuille vierge : intérieur clair et uniforme, plus clair que son pourtour (un écran, un tableau, une fenêtre sur la rue sont refusés). En cours de suivi, le jeu vérifie régulièrement que c'est toujours le cas, et lâche sinon. Le compte à rebours repart de zéro si la feuille est perdue. Quand la feuille est retrouvée en pleine partie, tout se fige 2 s (« Feuille retrouvée : tiens-la à plat ») le temps de recalibrer la position « à plat ».

Touches : `q` quitter, `Espace` recommencer le niveau, `1` à `6` choisir le niveau, `c` recalibrer « à plat », `i` inverser l'inclinaison, `d` contour de la feuille, `a` ce que pense Larry, `r` relancer la détection, `m` couper/remettre le son, `s` capture d'écran, `v` monde virtuel / réalité augmentée (casque), `f` performances (images/s, temps du suivi et du rendu, en bas à gauche).

**Son.** Au début de chaque nouveau niveau (pas quand on recommence le même), Bobby puis Larry se lancent une réplique. Il y en a aussi une quand Bobby écrase Larry et quand Larry a raison de Bobby. Pas de réplique de victoire à la fin du niveau 6 : celle de Larry écrasé suffit. Les répliques passent l'une après l'autre, jamais en même temps. Chaque choc a son bruit, selon le matériau et plus fort si Bobby arrive vite :

| Événement | Bruit (`assets/sounds/`) |
|---|---|
| mur de Larry normal | choc sourd de brique (`wall_normal.wav`) |
| enceinte | « pof » mat (`wall_border.wav`) |
| trampoline | « boing » (`wall_bouncy.wav`) |
| mur à pics | choc métallique (`wall_spiked.wav`) |
| Bobby rebondit sur Larry | couinement (`larry_bump.wav`) |
| Larry écrasé | « splatch » (`larry_crushed.wav`) |
| Larry pose un mur | « tok tok » (`wall_built.wav`) |
| Larry lance une boule de feu | « fwoosh » (`fireball.wav`) |
| boule de feu éteinte par un mur | « pschhh » (`fireball_out.wav`) |

Les bruitages sont **synthétisés par le code** (`src/audio/synth.cpp`) : il suffit de déposer un `.wav` du même nom pour en changer un. Les répliques sont nos enregistrements (WAV, n'importe quelle fréquence, mono ou stéréo ; les blancs autour sont retirés et le volume égalisé au chargement) :

| Fichier | Quand |
|---|---|
| `voice_level1_bobby.wav` puis `voice_level1_larry.wav` (idem `level2`, `level3` ; pas de réplique pour les niveaux 4 à 6) | début du niveau |
| `voice_crushed.wav` | Bobby écrase Larry |
| `voice_lost.wav` | défaite |

Une réplique d'une seule voix peut aussi s'appeler `voice_<nom>.wav` (elle passe alors avant le dialogue). `tools/make_voices.ps1` crée avec la voix française de Windows celles qui manquent, sans jamais écraser un enregistrement. Le son passe par SDL2 (`sudo apt install libsdl2-dev`, sinon le jeu est muet) ; sous WSL2, WSLg l'envoie aux haut-parleurs de Windows. `./BobbyGame --sound-test` joue tous les sons à la suite, `--mute` lance le jeu sans le son.

**Comment ça marche** (`include/game/`, `src/game/`) :
- **Repère** : celui de la feuille, en mm (origine au centre, Z vers la caméra). Larry part de l'origine (il se déplace aux niveaux 5 et 6). Tout est modélisé en 3D puis projeté avec la pose de la feuille (`projectPoints`), comme le cube : les objets restent posés sur la feuille.
- **Gravité** (`TiltGravity`) : on ne connaît pas la vraie verticale (caméra penchée, feuille tenue debout). On mémorise la pose de repos pendant le compte à rebours, et on fait comme si la feuille y était à plat. La gravité « vers le bas » est alors exprimée dans le repère de la feuille courante : `g_feuille = R^T · R_repos · (0, 0, -1)`. Sa composante dans le plan accélère Bobby.
- **Physique** (`physics.cpp`) : pas fixe de 1/240 s, découplé des images de la caméra. Euler semi-implicite, frottement, collisions cercle / segment épais avec un coefficient de restitution qui dépend du type de mur (0,35 normal, 0,5 enceinte, 1,5 + une impulsion pour le trampoline). La vitesse est volontairement faible pour qu'on garde le contrôle en tenant la feuille à la main : gravité de 1000 mm/s² pour 90°, frottement 1,2/s, plafond 420 mm/s. À 20° d'inclinaison, Bobby plafonne vers 280 mm/s. Tout se règle dans `PhysicsParams` (`include/game/game_types.hpp`).
- **Algorithme de Larry** (`LarryBuilder`) : les murs sont les 6 côtés d'un hexagone autour de Larry. Chaque nouveau mur va sur le côté libre **le plus en face de Bobby**, jamais sur Bobby lui-même. Larry construit à intervalle régulier, et par réflexe quand Bobby fonce sur lui, avec un temps de recharge par niveau.
- **Rendu** (`GameRenderer`) : tri du plus loin au plus proche (algorithme du peintre), ombre et taches de sang dessinées à plat sur la feuille. Bobby est un sprite : `assets/bobby.png` (avec transparence) s'il existe, sinon une boule rouge générée par le code (ombrage, reflet, tête de méchant).
- **Règles** (`Game`) : indépendantes de la caméra et de l'affichage, donc testables. `ctest` (ou `./test_game`) vérifie 135 règles : repères de cadrage, matrices OpenCV -> OpenGL (comparées à projectPoints, distorsion comprise), rendu OpenGL (position, fond, ombre portée, texture réutilisée, mode virtuel), réglages et préréglages, exceptions typées, inclinaison (dont l'orientation du casque), rebonds, trampoline, enceinte, vitesse maximale, choix du côté du mur, Larry écrasé ou non selon la vitesse, 6 murs, pics, boules de feu, l'IA de Larry (A*, prévision, tir anticipé, anticipation, mémoire, barricades, matériau, adaptation), coins à l'abri, apprentissage du chemin conseillé et sa sauvegarde, commandes du casque (viser, pincer), images de la caméra du casque reçues par la page (/frame), pause quand la feuille est perdue, le menu pause (clavier, souris), et le son (événements de la partie, un bruit par matériau, volume selon la vitesse, répliques, lecture/écriture .wav). `Game` ne joue aucun son lui-même : il publie des événements (`takeEvents()`), que `GameSounds` traduit en sons.

### Jouer avec le casque Meta Quest

La page du jeu, ouverte dans le navigateur du casque, filme la feuille avec la caméra du casque et envoie les images au jeu. Le casque affiche ensuite le jeu en direct. Tout passe par le câble USB-C, sans Wi-Fi et sans appli à installer dans le casque. Testé sur Quest 3S.

1. Une seule fois : activer le **mode développeur** du casque (organisation sur developers.meta.com, puis appli Meta Horizon sur le téléphone, puis redémarrer le casque). Installer ensuite `adb` : `winget install Genymobile.scrcpy` (Windows), `brew install --cask android-platform-tools` (macOS) ou `sudo apt install adb` (Linux).
2. Brancher le casque et accepter « Autoriser le débogage USB » dans le casque.
3. Lancer le jeu : `powershell -ExecutionPolicy Bypass -File tools\quest.ps1` sous Windows (dans le dossier du projet, `\\wsl.localhost\Ubuntu\home\...`), `tools/quest.sh` sous macOS ou Linux.
4. La première fois, autoriser la **caméra** pour la page dans le casque.

Ce que fait le script :
- `adb reverse tcp:8090` permet au casque de joindre le jeu à l'adresse `http://localhost:8090`.
- Il lance `BobbyGame casque --serve 8090`, puis ouvre la page dans le navigateur du casque quand le jeu répond.

La page prend une caméra « facing back » du casque, qui filme devant soi. La « front » est la caméra virtuelle de l'avatar. La page l'ouvre en 640x480 avec `getUserMedia` et envoie au jeu environ 30 images JPEG par seconde (`POST /frame`). Le jeu prend toujours la plus récente. Pendant la session immersive, le navigateur reste au premier plan, donc la caméra continue de filmer.

**Repères de cadrage** (`game/framing`). Avec le monde virtuel autour, on ne voit plus où s'arrête le champ de la caméra. Des équerres blanches en marquent donc les coins ; une cible au centre aide à placer la feuille au début du niveau ou quand elle est perdue (verte quand la feuille est bien au milieu) ; et une flèche orange dit dans quel sens la ramener quand elle approche du bord (moins de 8 % de l'image) ou vient de sortir.

**Monde virtuel.** En immersif, l'image du jeu flotte devant les yeux et un monde virtuel l'entoure : une **prairie** (herbe et fleurs qui ondulent, arbres, collines, nuages) aux niveaux 1 à 3, un **village détruit** (maisons en ruine, feux, fumée, arbres brûlés) aux niveaux 4 et 5, avec le château du boss qui se dresse au loin au niveau 5, et le **château du boss** au niveau 6 (remparts, tours, donjon aux fenêtres allumées, douves et rivières de lave, braises). Le monde commence **dès le bord des murs** : le jeu peint en magenta tout ce qui est hors du terrain (l'enveloppe de la feuille et de ce qui dépasse au-dessus, `GameRenderer::keyOutsidePlayArea`), et la page rend ces pixels transparents (bord adouci). Le masque voyage donc dans l'image elle-même, toujours en phase avec elle. Quand on cherche la feuille (pas de pose) ou que le menu est ouvert, on revoit toute la pièce. Le menu (*Mode*) ou la touche `v` bascule instantanément entre monde virtuel et réalité augmentée (la pièce autour du terrain). Le jeu envoie le niveau et le mode à la page (événements `level N`, `world 0/1`) ; le monde est posé sur le vrai sol quand le casque le connaît (`local-floor`). Il est entièrement fabriqué par le code (`assets/web/world.js`, aucun fichier 3D), en un seul tracé par œil. Pour le voir sur PC : ouvrir `assets/web/world_preview.html` via un petit serveur (`python3 -m http.server` dans `assets/web`), touches `1` à `6`, glisser pour regarder. Dans la console du casque, `bobby.setWorld(false)` revient au fond noir.

**Documentation et évaluation.** `doxygen docs/Doxyfile` génère la documentation du code dans `docs/html/`. `docs/grille_evaluation.md` reprend les grilles RA, RV et RM critère par critère : niveau estimé, où le voir dans le code, ce qui manque. Côté performances :
- suivi : environ 2,8 ms par image (≈ 360 images/s en rejouant `captures/quest.avi`) ;
- rendu OpenGL : environ 10 ms ;
- rendu OpenCV : environ 1 ms.

Le jeu affiche ses images/s (touche `f`).

**Ancienne méthode : `-Source droidcam`.** La caméra est lue par l'appli DroidCam (`adb forward tcp:4747`, flux lu avec le `curl.exe` de Windows, car Linux sous WSL2 ne voit pas le localhost de Windows). Mais le Quest 3S coupe la caméra des applis en arrière-plan dès qu'on passe en immersif, et l'image se fige. Cette méthode reste utile pour jouer dans une fenêtre. La source `cmd:<commande>` lit n'importe quel flux MJPEG sur la sortie d'une commande. `--serve PORT` diffuse l'image du jeu en MJPEG ; on peut aussi la regarder sur le PC à l'adresse `http://localhost:8090`. Le serveur n'est visible que depuis cette machine.

Dans le casque, le bouton **« Jouer dans le casque »** ouvre une session WebXR immersive. L'image (caméra du casque + jeu) est collée au regard : on baisse la tête vers la feuille et on la voit avec le jeu par-dessus. Le stick droit règle la taille de l'image, le stick gauche sa hauteur. Le son est joué par le casque : la page reçoit les sons à jouer sur `/events`.

**Réglage de la détection sur un enregistrement du casque** : `--record captures/quest.avi` enregistre la caméra, puis `replay_tracker video.avi input_camera.yaml` rejoue la vidéo sans affichage. Il donne la part d'images suivies et perdues, la durée des pertes, le retard et le tremblement du contour, ainsi qu'une estimation de la focale tirée des feuilles vues en perspective. Résultats sur 4 200 images :
- **Focale** : 432 px estimés pour 442 px utilisés, donc `input_camera.yaml` mis à l'échelle convient.
- **Pertes** : la feuille n'est perdue que quand elle sort du champ.
- **Retard du contour** : le lissage réglé pour une caméra fixe faisait traîner le contour jusqu'à 11 px derrière la feuille à chaque mouvement de tête. Avec une caméra sur la tête (`droidcam`, `--head`), le lissage plus réactif ramène ce retard à 2,5 px.

Limites :
- Le jeu est vu à travers la caméra du casque (640x480, avec un peu de retard), et non en vraie réalité mixte. Pour cela, il faudrait une appli Unity.
- Une feuille qui sort en partie du champ n'est plus suivie : la caméra du casque est étroite, il faut garder la feuille entière dans la vue.
- Dans le casque, la page WebXR envoie l'orientation de la tête au jeu (`/pose`) : la pose de la feuille est ramenée dans le repère de la pièce, donc bouger la tête ne fait plus rouler Bobby, seule la feuille qui penche compte. On suppose la caméra alignée sur le regard ; le retard de la caméra sur la tête se règle avec `--head-delay MS` (150 ms par défaut). Hors immersif (pas d'orientation reçue), l'inclinaison reste relative à la caméra.

## Limites connues et prochaines étapes

- **Ambiguïté de 180°** : la feuille est symétrique, donc la pose peut basculer d'une demi-rotation entre deux images. Ça ne gêne pas pour le cube, mais il faudra la lever pour le labyrinthe. Deux pistes : garder la rotation la plus proche de celle de l'image précédente, ou dessiner un repère sur la feuille.
- **Stabilité** : la pose tremble un peu. Il faudra lisser `rvec`/`tvec` d'une image à l'autre et gérer les images où la feuille n'est pas détectée.
- **Robustesse de la détection** : le seuil fixe (180) dépend de l'éclairage. Il faudra tester un seuil adaptatif ou la méthode d'Otsu.
- **Calibration** : calibrer notre propre caméra avec `calibrateCamera` (damier).
- **Tests** : image fixe (`input.jpg`), nos propres vidéos. Le flux webcam en direct est disponible (`--webcam`), reste à le valider sur la caméra du PC.
- **Rendu** : passer l'affichage 3D en OpenGL (partie VR), et enregistrer la sortie en vidéo.

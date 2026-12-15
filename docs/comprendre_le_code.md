# Comprendre le code de RealiteAugmentee

Ce document explique **comment le projet marche de bout en bout** : ce que fait chaque dossier, chaque
classe, et surtout **pourquoi** elle est écrite comme ça. On peut le lire dans l'ordre (une image de la
caméra, de son arrivée jusqu'à l'écran), ou aller directement à une partie.

> **Quelle version ?** Ce document décrit le code tel qu'il est dans le dossier de travail.
> Les parties marquées **[pas encore poussé]** ne sont pas dans le commit `46610bc` envoyé sur GitHub :
> elles attendent le test dans le casque.
> Ce sont le rendu OpenGL, les réglages, l'espace de noms `reva`, `config.hpp` / `errors.hpp`, le mode AR/VR (`v`),
> le compteur de performances (`f`) et le monde virtuel découpé autour du terrain. Le menu du casque cliqué au
> début du pincement en fait aussi partie.

---

## Sommaire

1. [Vue d'ensemble : le trajet d'une image](#1-vue-densemble--le-trajet-dune-image)
2. [Les dossiers](#2-les-dossiers)
3. [Les repères et les unités](#3-les-repères-et-les-unités-à-lire-avant-tout)
4. [Vision : trouver la feuille](#4-vision--trouver-la-feuille)
5. [Suivi : ne pas la perdre](#5-suivi--ne-pas-la-perdre)
6. [Pose : où est la feuille en 3D](#6-pose--où-est-la-feuille-en-3d)
7. [Inclinaison : de la pose à la gravité](#7-inclinaison--de-la-pose-à-la-gravité)
8. [Le jeu : règles et physique](#8-le-jeu--règles-et-physique)
9. [L'IA de Larry](#9-lia-de-larry)
10. [L'apprentissage des parties](#10-lapprentissage-des-parties)
11. [Le rendu OpenCV](#11-le-rendu-opencv)
12. [Le rendu OpenGL](#12-le-rendu-opengl-pas-encore-poussé) [pas encore poussé]
13. [Le son](#13-le-son)
14. [Le casque Quest](#14-le-casque-quest)
15. [Le programme principal du jeu](#15-le-programme-principal-du-jeu-game_maincpp)
16. [Le programme du cours (CoursOpenCv)](#16-le-programme-du-cours-coursopencv)
17. [Erreurs, configuration, réglages](#17-erreurs-configuration-réglages)
18. [Tests et outils](#18-tests-et-outils)
19. [« Je veux changer X, où ? »](#19--je-veux-changer-x-où-)
20. [Lexique](#20-lexique)

---

## 1. Vue d'ensemble : le trajet d'une image

Il y a deux programmes :

- **CoursOpenCv** (`src/app/main.cpp`) : la partie « réalité augmentée » du cours. On filme une feuille A4,
  le programme la trouve et dessine un cube posé dessus.
- **BobbyGame** (`src/app/game_main.cpp`) : le jeu « Bobby the evil ball » (partie réalité mixte). On incline
  la feuille pour faire rouler Bobby, une boule, et écraser Larry, qui se protège en construisant des murs.

Les deux partagent la même bibliothèque, `reva_core`, qui contient tout le reste. À chaque image, le jeu fait ceci :

```mermaid
flowchart LR
  A[Caméra<br/>webcam, vidéo,<br/>casque] -->|image BGR| B[SheetTracker<br/>trouve et suit<br/>la feuille]
  B -->|4 coins| C[estimatePose<br/>solvePnP]
  C -->|rvec, tvec| D[TiltGravity<br/>gravité dans<br/>le plan de la feuille]
  D -->|accel mm/s²| E[Game::update<br/>physique, Larry,<br/>règles]
  E --> F[GameRenderer<br/>OpenCV ou OpenGL]
  C -->|rvec, tvec| F
  F -->|image finale| G[Fenêtre PC<br/>+ casque via HTTP]
  E -->|événements| H[GameSounds<br/>PC ou casque]
```

En une phrase : on **trouve les 4 coins** de la feuille dans l'image, on en déduit **sa position en 3D**,
on compare son inclinaison à une position « à plat » mémorisée pour obtenir **une gravité virtuelle**, le
**jeu avance** avec cette gravité, puis on **dessine** le jeu en 3D **avec la même pose**, pour qu'il ait l'air
posé sur la feuille.

---

## 2. Les dossiers

| Dossier | Contenu |
|---|---|
| `include/` | Les en-têtes (`.hpp`) : **c'est là qu'est la documentation de chaque fonction** (commentaires `///`). |
| `src/` | Le code (`.cpp`), rangé comme `include/`. |
| `src/app/` | Les deux `main` : `main.cpp` (CoursOpenCv) et `game_main.cpp` (BobbyGame). |
| `core/` | Types communs (`CameraParams`, `Quad`, `TrackerParams`), outils sur les quadrilatères, [pas encore poussé] `config.hpp` (constantes) et `errors.hpp` (exceptions). |
| `io/` | Entrées/sorties : sources d'images (`FrameSource`), webcam, chargement de la calibration, serveur HTTP pour le casque (`MjpegServer`), lecture d'un flux MJPEG (`MjpegPipe`). |
| `vision/` | Détection de la feuille dans une image (`SheetDetector`) et affinage sous-pixel des bords (`refineQuad`). |
| `tracking/` | Suivi d'une image à l'autre (`SheetTracker`) et lissage (`OneEuroFilter`). |
| `geometry/` | Pose 3D de la feuille (`estimatePose`, `bestA4Order`). |
| `render/` | Dessins simples (cube, contour, HUD) ; [pas encore poussé] `render/gl/` : le moteur OpenGL. |
| `game/` | Le jeu : règles (`Game`), physique, niveaux, IA de Larry, apprentissage, menu, réglages, rendu du jeu. |
| `audio/` | Sons : synthèse, lecture de .wav, mixage, sortie PC (SDL2) ou casque (navigateur). |
| `assets/` | `web/` (page du casque + monde virtuel), `sounds/` (répliques et bruitages). |
| `tests/` | `test_game.cpp` : tous les tests automatiques. |
| `tools/` | `quest.ps1` (lancer le jeu dans le casque), `replay_tracker.cpp` (rejouer une vidéo dans le suivi), [pas encore poussé] `render_snapshot.cpp`. |
| `data/` | (ignoré par git) les parties apprises et les réglages du joueur. |
| `input_camera.yaml` | Calibration de la caméra : matrice K et distorsion. |

Tout le code de la bibliothèque est dans l'espace de noms `reva` [pas encore poussé]. Les chemins par défaut
commencent par `../` parce qu'on lance les programmes depuis le dossier `build/`.

---

## 3. Les repères et les unités (à lire avant tout)

C'est la source principale de confusion, donc une fois pour toutes :

- **Repère de la feuille = repère du jeu.** Unité : le **millimètre**.
  - Origine au **centre** de la feuille.
  - **X** le long du grand côté (297 mm), **Y** le long du petit côté (210 mm).
  - **Z** sort de la feuille, vers la caméra.
  - Larry est à l'origine (sauf aux niveaux 5 et 6, où il se déplace).
  - Tout ce qui est dans `Game` (Bobby, murs, boules de feu) est en mm dans ce repère, en 2D (`Vec2`).
- **Repère caméra OpenCV.** X vers la droite, Y vers le **bas**, Z vers l'**avant** (vers la scène).
- **Pose `(rvec, tvec)`.** Elle passe du repère de la feuille au repère caméra : `p_cam = R·p_feuille + t`.
  - `R = Rodrigues(rvec)` est une rotation 3×3 ; `rvec` est sa forme compacte (axe × angle).
  - `tvec` est la position du centre de la feuille vue par la caméra, en mm.
- **Repère OpenGL** [pas encore poussé]. Y vers le **haut**, Z vers l'**arrière**. On passe de l'un à l'autre
  en retournant Y et Z (`diag(1, −1, −1)`), voir [§12](#12-le-rendu-opengl-pas-encore-poussé).
- **Casque (WebXR).** Le quaternion de la tête est dans un repère « pièce » où Y est la vraie verticale.
- **Temps.** En secondes. La physique avance par **pas fixes de 1/240 s**.

---

## 4. Vision : trouver la feuille

Fichiers : `src/vision/sheet_detector.cpp` et `src/vision/edge_refiner.cpp`.

**Le but** : dans une image en niveaux de gris, trouver un quadrilatère clair qui a la forme d'une A4 vue en
perspective.

`SheetDetector::detect(gray, reference, allowFullFrame, out)` :

1. **Zone de recherche.**
   - Si on suivait déjà la feuille (`reference` = ses coins à l'image d'avant), on ne cherche que dans son
     rectangle englobant agrandi de 25 %. C'est plus rapide, et on ne se fait pas voler par un autre objet.
   - Sinon, on cherche dans toute l'image.
2. **Réduction.** La zone est réduite à 960 px de large au plus (`procWidth`), puis légèrement floutée.
3. **Masque binaire** (blanc = feuille), dans `buildMask` :
   - **Sans référence : seuil d'Otsu**, qui choisit automatiquement le seuil séparant les clairs des sombres.
     En secours, **Otsu à 3 classes** (`otsu3Upper`) : si la feuille est posée sur un support moyennement clair
     (carton, mur), l'Otsu classique les met ensemble. Avec 3 classes, le support tombe dans la classe
     du milieu et seule la feuille reste au-dessus.
   - **Avec référence :** on mesure la luminosité moyenne **dedans** (quad réduit à 60 %) et **autour**
     (anneau à 112 %). Le seuil est pris au milieu. Il s'adapte ainsi à l'éclairage de chaque instant.
4. **Nettoyage.** Une ouverture morphologique enlève les petits points isolés.
5. **Contours**, avec les filtres de `collectCandidates` :
   - Assez grand : au moins 2 % de l'image entière. On mesure sur l'image entière, pas sur la zone :
     sinon une petite fenêtre du décor passerait.
   - Ne touche pas le bord de la zone (une feuille coupée par le bord n'a pas ses vrais coins).
   - Enveloppe convexe simplifiée en **4 sommets** (`approxPolyDP`, tolérance de 2 % à 6 %).
   - Angles plausibles (`plausibleQuad`) : aucun coin trop aigu ou trop plat.
   - Le contour remplit au moins 80 % du quadrilatère.
6. **Choix** (`pickBest`). Les 3 meilleurs candidats passent par :
   - **`refineQuad`** : affinage sous-pixel, voir plus bas.
   - **`bestA4Order`** : on essaie les 4 façons d'associer les coins aux coins de l'A4 et on garde celle dont la
     **pose 3D reprojette le mieux** (voir [§6](#6-pose--où-est-la-feuille-en-3d)). Si l'erreur dépasse 2 %
     de la diagonale (3,5 % en suivi), ce n'est pas une A4 : un écran 16/9 ou une porte n'ont pas les
     bonnes proportions.

**`refineQuad` (affinage des bords)**

Les coins trouvés par le masque sont imprécis de quelques pixels. Pour chacun des 4 côtés :

- on prend 10 à 40 points le long du côté ;
- en chacun, on lit un **profil de luminosité perpendiculaire** au bord et on garde l'endroit où le gradient
  est le plus fort, avec une précision sous-pixel (interpolation parabolique) ;
- on ajuste une **droite** sur ces points (`fitLine` avec la norme Huber, qui ignore les points aberrants
  comme un doigt sur le bord).

Les nouveaux coins sont les **intersections des 4 droites**. On le fait deux fois, la seconde avec un rayon
de recherche plus petit. Si un coin bouge trop, on garde l'ancien : c'est un garde-fou.

---

## 5. Suivi : ne pas la perdre

Fichiers : `src/tracking/sheet_tracker.cpp` et `src/tracking/one_euro_filter.cpp`.

`SheetTracker::process(frame, dt)` est appelé à chaque image. Il a trois états :

- **Lost** : pas de feuille ;
- **Tracking** : la feuille est trouvée ;
- **Coasting** : on vient de la rater, on continue quelques images sur l'estimation.

**1. Accrochage (état Lost), volontairement méfiant**

Un candidat doit :

- avoir une bonne forme d'A4 (erreur < 2 % de la diagonale) ;
- ressembler à une **feuille blanche** (`looksLikeBlankSheet`) : intérieur uniforme (écart-type du gris
  ≤ 38) et plus clair que son pourtour. Cela rejette écrans, tableaux et fenêtres, qui ont du contenu ;
- être **confirmé 3 images de suite** au même endroit (`kConfirmFrames`), pour qu'un reflet entrevu ne
  lance pas la partie.

**2. Suivi (état Tracking)**

- La détection cherche autour de la position précédente.
- Si elle échoue, on utilise le **flux optique** (`flowQuad`, Lucas-Kanade) : on suit les 4 coins d'une
  image à l'autre. Le suivi est vérifié **aller-retour** : on refait le chemin à l'envers et les coins doivent
  retomber à moins de 2 px de leur départ. Puis `refineQuad` recale sur les vrais bords.
- Si rien ne marche, on passe en **Coasting** pendant 8 images au plus, puis Lost.
- On refuse les **sauts** trop grands d'une image à l'autre.
- **Garde-fou** toutes les 15 images (`fullScanEvery`) : on cherche aussi dans toute l'image.
  - Si on suit quelque chose qui n'est plus une feuille blanche, on lâche.
  - Si une vraie feuille, nettement plus grande, est ailleurs, on passe dessus.

**3. Lissage : le filtre One-Euro**

Chacune des 8 coordonnées (4 coins × x, y) a son `OneEuroFilter`. C'est un filtre passe-bas **dont la
coupure monte avec la vitesse** :

- immobile, il lisse fort, donc pas de tremblement ;
- en mouvement rapide, il lisse peu, donc pas de retard.

Pour une caméra sur la tête (casque), on le rend plus réactif dans `game_main.cpp` (`filterMinCutoff = 2.5`,
`beta = 0.2`), car toute l'image bouge à chaque mouvement de tête.

**4. Pose finale**

La pose est recalculée à partir des coins lissés.

**`acquisitions()`** compte les accrochages. Quand ce nombre change, le jeu sait que la feuille vient d'être
retrouvée et qu'il doit **recalibrer « à plat »** (voir [§8](#8-le-jeu--règles-et-physique)).

---

## 6. Pose : où est la feuille en 3D

Fichier : `src/geometry/pose_estimator.cpp`.

- **`a4ObjectPoints()`** donne les 4 coins de l'A4 dans le repère de la feuille :
  (−148,5 ; 105 ; 0), (148,5 ; 105 ; 0), etc.
- **`estimatePose(coinsImage, cam, rvec, tvec, &err)`** appelle `cv::solvePnP` avec la méthode **IPPE**. Elle est
  faite pour les objets plans et donne une solution exacte et stable à partir de 4 points.
  - On mesure ensuite l'**erreur de reprojection** : on reprojette les coins 3D avec la pose trouvée
    (`projectPoints`) et on calcule l'écart moyen en pixels avec les coins détectés. Une petite erreur veut
    dire que les 4 points sont bien ceux d'une A4.
  - La pose est refusée si la feuille serait derrière la caméra (`tvec.z ≤ 0`).
- **`bestA4Order`** : un quadrilatère détecté n'a pas d'ordre de coins connu. On teste les 4 rotations et on
  garde la meilleure. En cas d'égalité, on prend celle qui commence en haut à gauche, pour que la feuille
  ne « tourne » pas d'un quart de tour d'une image à l'autre.

**La calibration** (`input_camera.yaml`, lue par `loadCameraParams`) donne :

- **K**, la matrice intrinsèque : focales `fx`, `fy` et centre optique `cx`, `cy` ;
- la **distorsion** de l'objectif.

Si l'image n'a pas la résolution de la calibration, K est mise à l'échelle **uniformément**.

---

## 7. Inclinaison : de la pose à la gravité

Fichier : `src/game/tilt.cpp`.

**Le problème.** On ne connaît pas la vraie verticale : la caméra peut être penchée, et la feuille tenue debout.

**La solution : une pose de repos.**

- Pendant le compte à rebours, `TiltGravity::calibrate(rvec)` mémorise la direction « bas » de la feuille
  vue par la caméra : `bas = R · (0, 0, −1)`.
- Ensuite, `accel(rvec, g)` exprime ce même « bas » dans le repère de la feuille **actuelle** : `Rᵀ · bas`.
  - Si la feuille n'a pas bougé, on retrouve (0, 0, −1) : aucune composante dans le plan, Bobby ne roule pas.
  - Si on l'incline, une composante (x, y) apparaît : c'est l'accélération de Bobby, multipliée par
    `g = 1000 mm/s²`, une gravité adoucie pour rester jouable.

**Avec le casque, la caméra est sur la tête.** Tourner la tête changerait la pose sans que la feuille bouge. La
page du casque envoie donc l'orientation de la tête (quaternion WebXR) :

- `worldFromHeadCamera(q)` construit la rotation de la caméra vers la pièce ;
- `sheetPoseInWorld` ramène la pose de la feuille dans le repère de la pièce.

Résultat : **seule la feuille qui penche fait rouler Bobby**. Comme la caméra a un peu de retard sur le capteur
d'orientation, on prend l'orientation d'il y a 150 ms (`--head-delay`).

---

## 8. Le jeu : règles et physique

Fichiers : `src/game/game.cpp`, `physics.cpp`, `levels.cpp`, `larry_builder.cpp` et `include/game/game_types.hpp`.

**`Game` ne dépend ni de la caméra ni de l'affichage.** On lui donne seulement le temps écoulé et la gravité.
C'est ce qui permet de le **tester** sans caméra.

### Les phases (`GamePhase`)

```
Ready (3 s, calibration « à plat »)  →  Playing  →  LarryCrushed (2,5 s)  →  niveau suivant
                                                 ↘  Lost (3 s)            →  même niveau
                          après le niveau 6 :        Victory (5 s)        →  niveau 1
```

- **Ready** : on tient la feuille dans la position qui servira de « à plat ». Si la feuille est perdue, le
  compte à rebours repart de zéro.
- **Playing** : si la feuille est perdue, le jeu **se fige**. Quand elle est retrouvée,
  `holdForRecalibration()` fige le jeu 2 s de plus et recalibre, car on la tient peut-être autrement.
- **Lost** : Bobby est tué (pics, boule de feu, chute) ou Larry est complètement enfermé (6 murs).

### La physique (`stepBall`)

**La simulation tourne à pas fixe.** `simulate()` accumule le temps et avance par pas de 1/240 s. Ainsi :

- le résultat ne dépend pas du nombre d'images par seconde ;
- une boule rapide ne traverse pas un mur fin.

**Le pas de calcul : Euler semi-implicite.** Dans l'ordre :

1. on ajoute la gravité à la vitesse ;
2. on applique le frottement `vitesse × e^(−1,2·dt)` ;
3. on plafonne la vitesse à 420 mm/s ;
4. on avance la position.

**Les murs** sont des **segments épais**. La collision teste un cercle contre un segment :

- on prend le point le plus proche sur le segment (`closestOnSegment`) ;
- s'il est trop près, on ressort la boule du mur et on réfléchit sa vitesse normale avec un coefficient de
  restitution `e`.

| Mur | `e` | Effet |
|---|---|---|
| Normal (brique) | 0,35 | Bobby repart moins vite. |
| Enceinte (bord de la feuille) | 0,5 | Rebond moyen. |
| Trampoline | 1,5 | Bobby repart **plus** vite, avec une impulsion de 150 mm/s en plus. |
| À pics | — | Bobby meurt. |

**Larry** est un cercle de 7,5 mm. Bobby l'**écrase** s'il arrive à **110 mm/s ou plus** (`killSpeed`). Sinon, il
rebondit dessus.

### Ce que fait Larry pendant `simulate`

- **Murs de son hexagone** :
  - un à intervalle régulier (`buildPeriod`) ;
  - un « réflexe » si Bobby fonce sur lui, ou si l'IA **prévoit** qu'il arrive dans moins de 0,35 s.
  - `LarryBuilder` place les 6 côtés d'un hexagone de 30 mm autour de lui.
- **Barricades** sur le chemin de Bobby (`buildBarricade`).
- **Boules de feu** à partir du niveau 4 (`throwFireball`).
  - Elles passent par-dessus l'hexagone et s'éteignent sur l'enceinte et les barricades.
  - Dans un **coin refuge** (quart de disque de 50 mm dans chaque coin), Bobby ne craint rien.
- **Déplacement** aux niveaux 5 et 6 (`moveLarry`), avec ses murs.

### Les niveaux (`levels.cpp`)

| Niveau | Nouveauté |
|---|---|
| 1 | Un mur toutes les ~9 s, murs réflexes, 1 barricade. |
| 2 | Murs **trampoline** (50 %), 2 barricades. |
| 3 | Murs **à pics** (35 %). |
| 4 | **Boules de feu** toutes les 3,5 s, lancées là où Bobby va passer. |
| 5 | **Larry se déplace** (18 mm/s) vers l'endroit le plus dur à atteindre. |
| 6 | **Enceinte à pics**, sauf autour du coin de départ. |

Ces valeurs sont ensuite **ajustées au joueur** par l'IA (`LarryAI::adapt`).

### Les événements

`Game` ne joue aucun son et n'affiche rien lui-même. Il **publie des événements** (`GameEvent`) : mur touché
(avec le matériau et la vitesse), mur posé, boule de feu, Larry écrasé, défaite… `game_main.cpp` les récupère
avec `takeEvents()` et les passe au son. Le jeu reste ainsi indépendant de la façon dont on le présente.

---

## 9. L'IA de Larry

Fichier : `src/game/larry_ai.cpp`. Le commentaire en tête de `include/game/larry_ai.hpp` résume tout.

Larry repose sur **quatre idées** :

1. **Anticipation**, dans `think()`.
   - À chaque image, Larry **fait tourner le vrai moteur physique en avance** (`predictTrajectory`) pendant
     0,4 à 1,2 s, en supposant que l'inclinaison ne change pas.
   - Il en déduit **quand** et **par où** Bobby atteindra son hexagone (`timeToFortress`, `approachAngle`), et
     un niveau de menace (`threat`).
   - Il construit donc du côté où Bobby **va** arriver, pas du côté où il est.
2. **Planification**, dans `planBarricade()`.
   - Larry calcule le **plus court chemin** de Bobby jusqu'à lui avec **A\*** (`findPath`).
     - La grille fait 5 mm, avec 8 voisins.
     - Une case est bloquée si Bobby ne peut pas y passer : la distance à un mur doit dépasser son rayon
       plus la moitié de l'épaisseur du mur.
   - Il essaie plusieurs barricades en travers de ce chemin et garde celle qui le **rallonge le plus**.
   - Il ne l'enferme jamais : un chemin doit toujours exister. Les barricades restent aussi hors des coins
     refuges et ne forment pas de couloir trop étroit.
3. **Mémoire**.
   - Larry note par où le joueur attaque, dans 12 secteurs angulaires (`attacks_`). Ce souvenir s'efface en
     environ 1 min 30.
   - Il renforce ces côtés (`chooseSlot` mélange la direction prévue et la mémoire).
   - Cette mémoire est **sauvegardée** d'une session à l'autre.
4. **Adaptation**.
   - Larry estime le niveau du joueur (`skill`, de −1 à +1) à partir de ses victoires rapides et de ses
     défaites.
   - Contre un bon joueur, il construit plus vite, prévoit plus loin et vise mieux.

**Les autres décisions :**

- **Le matériau du mur** (`chooseType`) :
  - à pics si Bobby fonce sur Larry, pour qu'il s'empale ;
  - trampoline s'il est loin ou lent, pour l'éjecter.
- **La visée des boules de feu** (`aimFireball` et `leadTarget`) : Larry tire avec **anticipation**, sur le
  premier point de la trajectoire prévue que la boule peut atteindre en même temps que Bobby. Un bruit
  de visée s'ajoute, d'autant plus petit que le joueur est fort.
- **La destination** (`chooseDestination`, niveaux 5 et 6) : l'endroit le plus « cher » à atteindre d'après
  l'apprentissage ([§10](#10-lapprentissage-des-parties)), loin des côtés d'attaque favoris du joueur.

**Touche `a`** : affiche ce que pense Larry (trajectoire prévue en orange, chemin A\* en bleu, point visé
en rouge).

---

## 10. L'apprentissage des parties

Fichier : `src/game/play_learning.cpp`, sauvegardé dans `data/bobby_learning.yml`.

Chaque essai terminé produit un `RunRecord` : le niveau, gagné ou perdu, la durée, et le **trajet de Bobby**
(un point toutes les 0,1 s). `PlayLearner` découpe la feuille en cases de 10 mm et tient trois cartes par niveau :

- **passages** : par où Bobby est passé ;
- **passages gagnants** : les mêmes, pour les parties gagnées, pondérés par la rapidité de la victoire ;
- **morts** : où Bobby a été tué.

Les vieilles parties comptent de moins en moins : chacune vaut 0,95 fois la suivante.

On en tire un **coût par case**, qui multiplie la longueur des pas de l'A\* :

- moins cher là où l'on gagne ;
- plus cher là où l'on meurt ;
- un peu moins cher dans les coins refuges.

Ce coût sert à deux choses :

- **le chemin conseillé** (pointillés blancs avant chaque niveau) : un A\* sur ce coût ;
- **Larry** : il s'en sert pour prévoir le chemin que les joueurs prennent **vraiment**, et pour choisir où
  se déplacer.

---

## 11. Le rendu OpenCV

Fichier : `src/game/game_renderer.cpp`. C'est le rendu de secours, sans carte graphique, et l'ancien rendu par défaut.

**Principe.** Tout est modélisé **en 3D dans le repère de la feuille** puis **projeté** avec la pose
(`cv::projectPoints`, distorsion comprise). C'est ce qui fait que les objets restent « posés » sur la feuille
quand on la bouge.

**Le dessin**, dans `drawSceneOpenCv`, appelé `drawScene` dans la version poussée :

1. **Par terre** (sur la feuille) : coins refuges, chemin conseillé, taches de sang, ombres.
2. **Les objets 3D** : chaque face de mur, chaque partie de Larry, les boules de feu et Bobby deviennent des
   `Item` avec une **profondeur** (distance à la caméra).
3. **L'algorithme du peintre** : on trie les `Item` du plus loin au plus proche et on les dessine dans cet
   ordre. Les objets proches recouvrent ainsi les lointains.
4. **Bobby** est un *sprite* : une image avec transparence (`sprites.cpp`, ou `assets/bobby.png` si elle existe),
   collée à la position projetée de son centre et à la bonne taille.

**`drawHud`** dessine en 2D par-dessus : le bandeau (niveau, prochain mur), les messages de phase et un niveau
à bulle.

---

## 12. Le rendu OpenGL [pas encore poussé]

Fichiers : `src/render/gl/`, `include/render/gl/` et `src/game/game_renderer_gl.cpp`.

**Pourquoi** : de vrais objets 3D éclairés, avec ombres portées, textures et anti-crénelage, ce que le rendu
OpenCV ne peut pas faire.

### Le contexte (`gl_objects.cpp`)

- On ouvre OpenGL **sans fenêtre** avec EGL (`GlContext`). On dessine dans une image cachée, puis on la relit
  avec `glReadPixels`. L'affichage reste celui d'OpenCV (`imshow`), et l'image peut aussi être envoyée au
  casque ou enregistrée.
- Des petites classes RAII libèrent automatiquement les ressources OpenGL : `Shader`, `Texture2D`, `CubeMap`,
  `Mesh`, `RenderTarget` (anti-crénelage MSAA 4×), `ShadowMap`.
- **`Texture2D::upload` réutilise la mémoire** de la texture quand la taille ne change pas (`glTexSubImage2D`),
  pour ne pas réallouer l'image caméra à chaque image.

### Le passage OpenCV → OpenGL (`gl_math.cpp`) : le point clé

- **Vue** : `viewFromPose(rvec, tvec) = diag(1, −1, −1) · [R | t]`. On applique la pose OpenCV, puis on retourne
  Y et Z pour passer dans le repère OpenGL.
- **Projection** : `projectionFromIntrinsics(K, taille, near, far)` construit la matrice de projection OpenGL
  **équivalente à K**. Elle tient compte du décalage d'un demi-pixel entre les deux conventions.
- **La distorsion de l'objectif** est appliquée dans le *vertex shader* (fonction `projectCV`), comme le fait
  `projectPoints`.
- Le test `testGlMath` vérifie qu'un point projeté par OpenGL tombe **exactement** là où `cv::projectPoints`
  le met : moins de 0,05 px d'écart.
- `toColumnMajor` : OpenCV range ses matrices ligne par ligne, OpenGL colonne par colonne. Il suffit donc de
  transposer.

### Les étapes d'une image (`scene_renderer.cpp`, `SceneRenderer::render`)

1. **Carte d'ombre.** On dessine la profondeur de la scène vue **depuis la lumière** (projection perspective).
2. **Fond.**
   - En réalité augmentée, l'image de la caméra.
   - En mode virtuel, un **ciel en cubemap** (généré par `makeSkyFaces`) et une **table en bois** texturée.
3. **La feuille.** Les ombres qu'elle reçoit et les dessins posés dessus (taches, chemin, coins), sous forme
   d'une image transparente prémultipliée (`SheetLayer`).
4. **Les objets opaques**, éclairés en **Blinn-Phong** : composantes ambiante, diffuse et spéculaire, réglées
   par un `Material`.
   - L'ombre portée est lissée en **PCF** : 9 échantillons de la carte d'ombre.
   - Il y a **un shader par type de géométrie** (`shaders.cpp`) :
     - `phong` : couleur ou texture ;
     - `wall` : motifs **procéduraux** brique, trampoline, rivets, bois et pointe rouge, calculés dans le
       shader et non lus dans une image ;
     - `fire` : bruit animé, en mélange additif.
5. **Les objets lumineux** (feu), en mélange additif.
6. **Résolution du MSAA**, puis **`glReadPixels`**, puis retournement vertical (OpenGL compte les lignes du bas).

### Le jeu en OpenGL (`game_renderer_gl.cpp`)

`GlGameScene` transforme l'état du jeu en `DrawItem` :

- les murs sont des boîtes, avec les pics sur leurs faces ;
- Larry est fait de cylindres et de sphères ;
- Bobby est une **sphère texturée** (`makeBobbyTexture`, avec mipmaps) **qui roule vraiment**. Sa rotation est
  intégrée à partir du déplacement (axe = Z × déplacement, angle = distance / rayon).

`GameRenderer::drawScene` choisit OpenGL ou OpenCV (touche `g`). **Si OpenGL n'est pas disponible**, la classe
`RenderError` est levée et le jeu repasse en OpenCV tout seul.

### Mode réalité augmentée ↔ monde virtuel (touche `v`)

- **Sur le PC**, le fond caméra est remplacé par le ciel et la table.
- **Dans le casque**, l'image envoyée est peinte en **magenta hors du terrain** (`keyOutsidePlayArea`). La page
  rend ces pixels transparents et montre à la place le monde virtuel de `world.js` (voir [§14](#14-le-casque-quest)).
  - On n'utilise pas le magenta tant qu'on **cherche la feuille** ou que le menu est ouvert : on voit alors
    toute la pièce.

---

## 13. Le son

Fichiers : `src/audio/`.

- **`synth.cpp`** fabrique chaque bruitage **par synthèse** (sinus, bruit filtré, enveloppes), sans fichier.
  Le jeu a donc du son même sans assets. Un `.wav` dans `assets/sounds/` (par exemple `wall_bouncy.wav`)
  remplace le bruitage synthétisé.
- **`sound.cpp`** lit et écrit les `.wav`. Il retire le silence des enregistrements et égalise leur volume.
- **`GameSounds`** traduit les `GameEvent` en sons :
  - un bruit par matériau, plus fort si le choc est rapide ;
  - pas de rafale quand Bobby frotte contre un mur ;
  - les **répliques** passent l'une après l'autre, jamais deux voix en même temps.
- **Les sorties** (`AudioOutput`, une interface) :
  - `SdlAudioOutput` : haut-parleurs du PC (SDL2), dans `audio_output.cpp` ;
  - `BrowserAudioOutput` : envoie les sons à la page du casque, qui les joue ;
  - `TeeAudioOutput` : les deux à la fois ;
  - `NullAudioOutput` : muet.

---

## 14. Le casque Quest

C'est la chaîne la plus longue. Tout passe par le câble USB-C, **sans Wi-Fi**.

```mermaid
sequenceDiagram
  participant P as Page web<br/>(navigateur du casque)
  participant S as MjpegServer<br/>(jeu dans WSL)
  P->>S: POST /frame  (image de la caméra du casque, JPEG)
  P->>S: /pose?q=x,y,z,w  (orientation de la tête, ~30/s)
  P->>S: /cmd?c=hover_X_Y, click_X_Y, key_on, restart
  S-->>P: /stream  (image du jeu, MJPEG)
  S-->>P: /events  (sons à jouer, niveau, mode)
  P->>S: /sound/<id>.wav  (télécharge chaque son une fois)
```

### `tools/quest.ps1` (PowerShell Windows)

- Fait `adb reverse tcp:8090 tcp:8090` : le `localhost:8090` du casque mène au jeu sur le PC.
- Ferme puis rouvre le navigateur du casque sur `http://localhost:8090`, une fois que le jeu répond.

### `MjpegServer` (`src/io/mjpeg_server.cpp`)

Un petit serveur HTTP écrit à la main avec des sockets, un thread par connexion :

- **`/stream`** : l'image du jeu en **MJPEG**, une suite de JPEG. Chaque spectateur reçoit toujours la plus
  récente.
- **`/frame`** : reçoit l'image de la caméra du casque. `waitCameraFrame` la donne à la boucle du jeu, qui la
  lit comme une source normale (`FrameSource` en mode « fonction »).
- **`/pose`** : garde 2 s d'historique des orientations de la tête, pour prendre celle d'il y a 150 ms.
- **`/cmd`** : les gestes du joueur.
- **`/events`** : *Server-Sent Events*, des lignes de texte poussées à la page (sons, niveau, mode).

### La page `assets/web/index.html`

- **Caméra** : `getUserMedia` choisit une caméra « facing back » en 640×480. Chaque image est envoyée par
  `POST /frame`. C'est la page qui filme, et non l'appli DroidCam, parce que le casque coupe la caméra des
  applis en arrière-plan dès qu'on passe en immersif.
- **WebXR immersif** :
  - l'image du jeu est affichée sur un rectangle **à 1 m devant les yeux, qui suit la tête** ;
  - autour, le **monde virtuel** (`world.js`) : prairie aux niveaux 1-3, village détruit aux niveaux 4-5,
    château du boss au niveau 6. Tout est fait de triangles générés par le code, sans fichier 3D.
  - les pixels magenta de l'image deviennent transparents (shader `keyOn`).
- **Viser et cliquer** :
  - on calcule où le rayon de chaque main ou manette coupe le rectangle de l'image et on l'envoie en
    pixels (`hover_X_Y`) ;
  - un **pincement** envoie `click_X_Y` **à l'endroit visé au début du pincement** : en pinçant, la main
    bouge et le rayon glisse.
  - Le jeu traite ces commandes comme des clics de souris sur le bouton MENU et dans le menu.
- **Le son** : la page télécharge chaque son et le joue quand `/events` le demande.

`world_preview.html` affiche les mondes dans un navigateur de PC, pour les régler sans casque.

---

## 15. Le programme principal du jeu (`game_main.cpp`)

`main` appelle `run()` dans un `try/catch`. Les erreurs du projet sont des sous-classes de `reva::Error` et
affichent un message clair. Voici `run()`, dans l'ordre.

### Préparation

1. **Options** de la ligne de commande : source, calibration, `--serve`, `--record`, `--opencv`… Voir `usage()`.
2. **Serveur HTTP** s'il y a `--serve` ou la source `casque`. Il sert tous les fichiers de `assets/web`.
3. **Source d'images**. `FrameSource` accepte :
   - une webcam (`0`, `1`…) ;
   - une vidéo ou une image ;
   - un flux `http://` ;
   - `cmd:<commande>` (MJPEG sur la sortie d'une commande) ;
   - `droidcam` ;
   - `casque` (images reçues par `/frame`).
4. **Calibration**, puis **tracker**, avec un lissage plus réactif pour une caméra portée sur la tête.
5. **Réglages** (`GameSettings::load`), **`Game`**, **`TiltGravity`** et **`GameRenderer`** (OpenGL si possible).
6. **Apprentissage** (`PlayLearner::load`), avec la mémoire de Larry.
7. **Son** : sur le casque si on diffuse, sinon sur le PC.

### La boucle (une itération par image)

1. Lire une image et mesurer `dt`. Pour une vidéo, `dt` vaut `1/fps`, pour rejouer au bon rythme.
2. `tracker.process(frame)`.
3. Calculer la pose « inclinaison » : celle du tracker, ou ramenée dans la pièce si le casque envoie son
   orientation.
4. Si la feuille vient d'être retrouvée, `game.holdForRecalibration()`. Pendant un compte à rebours,
   `tilt.calibrate`.
5. `accel = tilt.accel(...)`, puis `game.update(dt, accel, havePose)`, sauf si le menu est ouvert.
6. Traiter les événements :
   - un nouveau niveau prépare le chemin conseillé ;
   - une défaite ouvre le menu sur le PC ;
   - les sons sont joués ;
   - une partie finie est apprise et sauvegardée.
7. **Dessiner** :
   - `renderer.drawScene` puis `drawHud` ;
   - pour le casque, une copie avec le magenta hors du terrain et le bouton MENU ;
   - menu pause, compteur de performances (touche `f`).
8. **Envoyer au casque** (`publish`), enregistrer (`--record-render`), afficher (`imshow`).
9. **Entrées** : clavier (`waitKeyEx`), souris, commandes du casque (`takeCommands`).

### Les touches

Elles sont listées dans `usage()` :

| Touche | Action |
|---|---|
| Échap, `p` | Menu pause |
| `q` | Quitter |
| Espace | Recommencer le niveau |
| `1` à `6` | Aller à un niveau |
| `c` | Recalibrer « à plat » |
| `i` | Inverser l'inclinaison |
| `d` | Contour de la feuille |
| `a` | Pensées de Larry |
| `r` | Relancer la détection |
| `m` | Couper ou remettre le son |
| `s` | Capture d'écran |
| `v` | Monde virtuel ↔ réalité augmentée |
| `g` | Rendu OpenGL ↔ OpenCV |
| `e` | Préréglage suivant |
| `f` | Performances |

Recommencer un niveau **remet aussi le suivi à zéro** (`restartLevel`). Si le suivi s'était accroché à autre
chose, on repart proprement.

---

## 16. Le programme du cours (CoursOpenCv)

Fichier : `src/app/main.cpp`. C'est la même chaîne en plus simple :

1. source d'images ;
2. `SheetTracker` ;
3. pose ;
4. dessin d'un **cube** posé sur la feuille, avec ses axes. Avec OpenGL [pas encore poussé], c'est un cube
   éclairé avec ombre ; sinon c'est `drawCube` en traits.

Le HUD affiche l'état du suivi (TRACKING / COASTING / LOST), le temps de calcul et l'erreur de reprojection.

| Touche | Action |
|---|---|
| Espace | Pause |
| `d` | Masque de détection (fenêtre de débogage) |
| `r` | Relancer la détection |
| `v` | Fond virtuel |
| `g` | Rendu OpenGL ↔ OpenCV |
| `s` | Capture d'écran |
| `q`, Échap | Quitter |

---

## 17. Erreurs, configuration, réglages

- **`core/errors.hpp`** [pas encore poussé] : `reva::Error` et ses cas particuliers, `SourceError` (caméra
  introuvable), `CalibrationError` (YAML absent ou faux), `ConfigError`, `RenderError` et `NetworkError`. Une
  fonction qui échoue **lève une exception typée** au lieu de renvoyer `false`. `main` les attrape et affiche
  le message.
- **`core/config.hpp`** [pas encore poussé] : toutes les constantes en un seul endroit, dans `reva::config`.
  On y trouve la taille de la feuille, les chemins par défaut, le port 8090, le MSAA, la taille de la carte
  d'ombre, la direction de la lumière…
- **`game/settings.cpp`** [pas encore poussé] : `GameSettings`, sauvegardé dans `data/bobby_settings.yml`.
  - Préréglages « doux », « normal » et « nerveux » : facteurs sur la sensibilité, le frottement, la vitesse
    et le rebond.
  - Ces facteurs s'appliquent aux `PhysicsParams` (`apply`).
  - Une valeur modifiée à la main donne le préréglage « perso ».
  - Une valeur absurde lève `ConfigError`.
- **Les paramètres du suivi** sont dans `TrackerParams` (`core/types.hpp`). **Les paramètres physiques** sont
  dans `PhysicsParams` (`game/game_types.hpp`), chacun avec un commentaire qui dit à quoi il sert.

---

## 18. Tests et outils

- **`tests/test_game.cpp`** (`./test_game` ou `ctest`) : environ 100 vérifications dans la version poussée, 125
  avec les ajouts. Ils testent sans caméra :
  - l'inclinaison ;
  - les rebonds et les matériaux ;
  - Larry écrasé ou non ;
  - l'IA (A\*, prévision, tir anticipé, barricades qui n'enferment jamais) ;
  - l'apprentissage et sa sauvegarde ;
  - le menu (clavier, souris, clics du casque) ;
  - le serveur HTTP (commandes, `/frame`) ;
  - le son ;
  - [pas encore poussé] les matrices OpenGL comparées à `projectPoints`, le rendu OpenGL (position, fond,
    ombre portée, mode virtuel), les réglages et les exceptions.

  Chaque test est une fonction `testXxx()` appelée dans `main()`. Pour comprendre une règle du jeu, **le
  test correspondant est souvent l'exemple le plus clair**.
- **`tools/replay_tracker.cpp`** : rejoue une vidéo enregistrée (`--record`) dans le suivi et compte les
  décrochages. Il sert à régler la détection sans refaire de prise.
- **`tools/render_snapshot.cpp`** [pas encore poussé] : rend quelques images d'une vidéo en OpenGL (AR et VR) et
  en OpenCV, et affiche les temps.
- **`docs/Doxyfile`** [pas encore poussé] : `doxygen docs/Doxyfile` génère la documentation HTML à partir des
  commentaires `///`.

---

## 19. « Je veux changer X, où ? »

| Je veux… | Où |
|---|---|
| Rendre Bobby plus ou moins rapide, ou plus ou moins sensible | `PhysicsParams` (`game_types.hpp`) : `gravity`, `damping`, `maxSpeed` ; ou les préréglages dans `settings.cpp`. |
| Changer la difficulté d'un niveau | `levels.cpp`. |
| Ajouter un niveau | `kLevelCount` (`game_types.hpp`), `levels.cpp`, le menu (`pause_menu.cpp`), le monde du niveau (`world.js`). |
| Changer le comportement de Larry | `larry_ai.cpp` : `think`, `chooseSlot`, `chooseType`, `planBarricade`, `aimFireball`. |
| Changer quand Larry construit | `Game::simulate` (fin de la fonction). |
| Un nouveau type de mur | `WallType`, `stepBall` (rebond), les deux rendus (`styleOf` et le motif du shader `wall`), le son (`sfxForWall`). |
| La détection rate la feuille | `TrackerParams` ; `buildMask` et `collectCandidates` ; `looksLikeBlankSheet` ; tester avec `replay_tracker`. |
| La feuille tremble ou traîne | `filterMinCutoff` et `filterBeta` (One-Euro) ; réglage casque dans `game_main.cpp`. |
| L'aspect des objets 3D | `game_renderer_gl.cpp` (formes, matériaux) ; `shaders.cpp` (éclairage, motifs). |
| Le monde virtuel du casque | `assets/web/world.js` ; aperçu avec `world_preview.html`. |
| Un son | Déposer un `.wav` dans `assets/sounds/` (noms dans `game_sounds.hpp`), ou modifier `synth.cpp`. |
| Un bouton du menu | `PauseMenu` (`pause_menu.cpp`), puis le `switch` dans `game_main.cpp`. |

---

## 20. Lexique

- **A\*** : algorithme de plus court chemin sur une grille. Il explore d'abord les cases les plus prometteuses
  (coût déjà parcouru + distance restante estimée).
- **Anti-crénelage (MSAA)** : chaque pixel est calculé avec plusieurs échantillons, ce qui adoucit les bords
  en escalier.
- **Blinn-Phong** : modèle d'éclairage = ambiance + diffus (la face est-elle tournée vers la lumière ?)
  + spéculaire (le reflet brillant).
- **Carte d'ombre (shadow map)** : image de profondeur vue depuis la lumière. Un point est à l'ombre si
  quelque chose est plus près de la lumière que lui.
- **Cubemap** : 6 images formant un cube autour de la caméra. On s'en sert pour un ciel.
- **Erreur de reprojection** : écart en pixels entre les coins détectés et les coins 3D reprojetés avec la
  pose trouvée. Elle mesure la confiance dans la pose.
- **Flux optique (Lucas-Kanade)** : estime le déplacement de points entre deux images en comparant leur
  voisinage.
- **K (matrice intrinsèque)** : focales et centre optique de la caméra, obtenus par calibration.
- **MJPEG** : vidéo faite d'une simple suite d'images JPEG, facile à envoyer par HTTP.
- **One-Euro** : filtre de lissage adaptatif. Il lisse fort à l'arrêt et peu en mouvement.
- **Otsu** : choix automatique du seuil qui sépare au mieux les pixels clairs et sombres d'une image.
- **PCF** : moyenne de plusieurs tests de la carte d'ombre, pour un bord d'ombre doux.
- **Pose (rvec, tvec)** : rotation et translation de la feuille par rapport à la caméra.
- **RAII** : une ressource (texture, socket) est libérée automatiquement à la destruction de l'objet qui la
  possède.
- **Rodrigues** : conversion entre une rotation 3×3 et sa forme compacte, un vecteur dont la direction est
  l'axe et la longueur l'angle.
- **Shader** : petit programme exécuté par la carte graphique. Le *vertex shader* place les sommets, le
  *fragment shader* colorie les pixels.
- **solvePnP (IPPE)** : retrouve la pose d'un objet connu à partir de ses points dans l'image. IPPE est la
  méthode adaptée aux objets plans.
- **WebXR** : l'API des navigateurs pour la réalité virtuelle et augmentée : position de la tête, affichage
  par œil, mains, manettes.

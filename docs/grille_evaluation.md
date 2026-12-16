# Bobby the evil ball face aux grilles d'évaluation

Auto-évaluation critère par critère (1 insuffisant, 2 satisfaisant, 3 bon, 4 excellent), avec où le
vérifier dans le code. La génération procédurale du labyrinthe a été laissée de côté (choix du
projet : les murs sont construits par l'IA de Larry pendant la partie).

## 1. Réalité augmentée (88 points)

| Critère | Niveau | Où / pourquoi |
|---|---|---|
| Structure modulaire | 4 | Espace de noms `reva` (`reva::gl`, `reva::config`), un dossier par rôle (`core`, `io`, `vision`, `tracking`, `geometry`, `render`, `render/gl`, `game`, `audio`), une classe par responsabilité |
| Documentation | 4 | Commentaires Doxygen (`///`, `@file`, `@throws`) sur les classes et fonctions publiques, `docs/Doxyfile`, README détaillé |
| Gestion des ressources | 4 | RAII partout : `cv::Mat`, `std::unique_ptr`, ressources OpenGL (`GlHandle` : textures, VBO, VAO, FBO, programmes libérés au destructeur), contexte EGL, threads du serveur |
| Détection de marqueur | 4 | `SheetDetector` : ROI adaptative autour de la feuille suivie, Otsu 2 et 3 classes, validation temporelle (3 images), test « feuille vierge » |
| Calibration caméra | 4 | `loadCameraParams` : K + distorsion depuis le YAML, K remise à l'échelle, `CalibrationError` si invalide ; distorsion utilisée par `solvePnP`, `projectPoints` et les vertex shaders |
| Estimation de pose | 4 | `bestA4Order` (4 ordres, erreur de reprojection relative), saut inter-images refusé |
| Traitement d'image | 4 | flou, Otsu adaptatif, seuil local autour de la feuille suivie, morphologie, coins sous-pixel |
| Robustesse suivi | 4 | filtre One Euro, flot optique en secours, recherche plein cadre périodique, recalibration à la reprise |
| Superposition 3D | 4 | OpenGL : projection depuis K, vue depuis (rvec, tvec), distorsion dans les shaders ; test : écart < 0,05 px avec `projectPoints` |
| Performance temps réel | 4 | suivi ≈ 2,8 ms, rendu OpenGL ≈ 10 ms (640x480, Intel UHD), img/s affichées (touche `f`), `render_snapshot` mesure le rendu |
| Enregistrement vidéo | 4 | `--record-render F.avi` : image rendue relue par `glReadPixels` (`RenderTarget::readBgr`), plus `--record` pour les images brutes |
| Gestion d'erreurs | 4 | exceptions typées (`core/errors.hpp` : `SourceError`, `CalibrationError`, `ConfigError`, `RenderError`, `NetworkError`), `main` qui les attrape, repli OpenCV si OpenGL manque |
| Configuration | 4 | `reva::config` (`core/config.hpp`) centralise les constantes ; `TrackerParams`, `PhysicsParams`, `LevelConfig`, `GameSettings` commentés |
| Complexité visuelle | 4 | cercles de couleur aux coins (ordre 0-3), cube Phong + repère, murs 3D à motifs, pics, ombres, sang, chemin conseillé, HUD |
| Adaptabilité | 4 | sources multiples (webcam, vidéo, image, MJPEG, casque), niveaux décrits par `LevelConfig`, rendus interchangeables |
| Tri de points | 4 | `sortClockwise` + `bestA4Order` : correspondance coins physiques / virtuels garantie par l'erreur de reprojection |
| Transformation coordonnées | 4 | `gl_math` : Rodrigues, retournement `diag(1, -1, -1)`, projection depuis K, transposition en colonnes (`toColumnMajor`), testés |
| Optimisation pipeline | 4 | texture caméra réutilisée (`glTexSubImage2D`, testé), maillages envoyés une fois au GPU, emplacements des uniformes en cache, ROI de détection |
| Image statique | 3-4 ? | `CoursOpenCv input.jpg` (images fixes gérées par `FrameSource`) : à revérifier, `input.jpg` n'est pas dans le dépôt |
| Séquence vidéo fournie | 3-4 ? | `CoursOpenCv input.mp4` : à revérifier, `input.mp4` n'est pas dans le dépôt |
| Vidéo personnelle | 4 | `captures/*.avi` (casque, angles variés), `replay_tracker`, `render_snapshot` |
| Flux caméra temps réel | 4 | webcam, DroidCam, caméra du casque |

## 2. Réalité virtuelle (72 points)

| Critère | Niveau | Où / pourquoi |
|---|---|---|
| Structure / doc / ressources | 4 | comme ci-dessus |
| Intégrité du code RA | 4 | `CoursOpenCv` garde le suivi et le cube (OpenCV ou OpenGL au choix) |
| Positionnement relatif au marqueur | 4 | enceinte au bord exact de la feuille, murs de Larry autour de lui, tout en mm dans le repère de la feuille |
| Dynamique de suivi | 4 | tout est reprojeté à chaque image avec la pose filtrée |
| Sphère : génération | 4 | `Mesh::uvSphere` : 48 méridiens x 32 parallèles, normales et UV par sommet |
| Texturage | 4 | texture équirectangulaire (visage, taches) `makeBobbyTexture`, mipmaps + filtrage trilinéaire et anisotrope ; la boule roule sans glisser |
| Propriétés matériau | 4 | `gl::Material` : ambiant, diffus, spéculaire, brillance ; brique mate, métal brillant, plastique, peau, tissu |
| Ombre | 4 | carte d'ombre rendue en perspective depuis une lumière ponctuelle, ombres sur la feuille et entre objets (testé) |
| Performance ombre | 4 | une passe de profondeur 1024², PCF 3x3 sur la comparaison matérielle |
| Modèle d'éclairage | 4 | Blinn-Phong par fragment (`kLighting` dans `shaders.cpp`) |
| Shaders spécialisés | 4 | un programme par géométrie : ombre, fond caméra, ciel, feuille, Phong, murs (motifs procéduraux), feu (émissif animé) |
| Mode augmenté | 4 | fond caméra + objets 3D, test de profondeur, mélange (feuille prémultipliée, feu additif) |
| Mode virtuel | 4 | ciel en cubemap généré (soleil, nuages, montagnes, prairie) + table en bois ; casque : monde WebGL autour du terrain |
| Basculement AR <-> VR | 4 | touche `v` ou menu « Mode », instantané (PC et casque) |
| Qualité visuelle | 4 | anti-crénelage MSAA 4x (`RenderTarget`), mipmaps |
| Performance | 4 | ≈ 10 ms de rendu par image ; ≥ 25 img/s |

## 3. Réalité mixte (100 points)

| Critère | Niveau | Où / pourquoi |
|---|---|---|
| Structure / doc / ressources | 4 | comme ci-dessus |
| Mouvement selon inclinaison | 4 | `TiltGravity` : gravité projetée dans le plan, frottement et vitesse max réglables |
| Conversion pose -> inclinaison | 4 | pose ramenée dans le repère de la pièce avec l'orientation du casque |
| Intégration temporelle | 4 | pas fixe 1/240 s, Euler semi-implicite, dt bridé |
| Dissipation | 4 | frottement paramétrable (et réglable en jeu) |
| Stabilité tracking bruité | 4 | One Euro + recalibration quand la feuille est retrouvée |
| Collisions / rebonds / confinement / cas limites | 4 | cercle-segment épais, restitution par matériau, sous-pas, enceinte |
| Génération procédurale du labyrinthe | - | laissée de côté (choix du projet) |
| Maîtrise de la complexité | 3 | 6 niveaux de difficulté croissante, difficulté adaptative |
| Départ et arrivée | 3 | départ dans le coin refuge, Larry toujours atteignable (A* vérifie) |
| Géométrie 3D | 4 | murs, pics, enceinte en 3D OpenGL, éclairés, avec ombres |
| Boucle de jeu | 4 | compte à rebours, jeu, pause, recommencer, niveau suivant, victoire |
| Condition de victoire | 4 | Larry écrasé : texte, son, sang |
| Passage au niveau suivant | 4 | automatique, difficulté croissante |
| UI / HUD | 4 | niveau, consignes, niveau à bulle, menu, img/s |
| Paramètres optionnels | 4 | `GameSettings` : préréglages doux / normal / nerveux / perso, changés en jeu (menu, `e`), sauvegardés et relus (testé) |
| Intégration MR / performance / perte de suivi | 4 | gel + recalibration à la reprise |
| Tests | 4 | 125 tests automatiques (règles, physique, IA, suivi, matrices et rendu OpenGL, réglages, erreurs) + vidéos rejouées |

## Encore à vérifier

- `CoursOpenCv` sur `input.jpg` et `input.mp4` du sujet (non versionnés : `wget` dans le README).
- Générer la documentation : `sudo apt install doxygen`, puis `doxygen docs/Doxyfile`.

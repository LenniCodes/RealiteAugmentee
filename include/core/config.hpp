#ifndef CORE_CONFIG_HPP
#define CORE_CONFIG_HPP

/// @file
/// Configuration centralisée : toutes les constantes du projet (dimensions, chemins par défaut,
/// réseau, rendu, objectifs de performance) sont ici, dans `reva::config`.
///
/// Les jeux de paramètres réglables restent des structures avec leurs valeurs par défaut
/// commentées, regroupées ici par un `#include` : `TrackerParams` (détection et suivi,
/// core/types.hpp), `PhysicsParams` et `LevelConfig` (jeu, game/game_types.hpp),
/// `GameSettings` (réglages du joueur sauvegardés, game/settings.hpp).

#include "core/types.hpp"

namespace reva::config {

// ------------------------------------------------------------------ marqueur
/// Feuille A4 en paysage : largeur (axe x) et hauteur (axe y), en mm. Origine au centre,
/// z vers le haut (hors de la feuille).
inline constexpr double kSheetWidthMm = 297.0;
inline constexpr double kSheetHeightMm = 210.0;
inline const cv::Size2d kSheetSize(kSheetWidthMm, kSheetHeightMm);

// ------------------------------------------------------------------ fichiers
/// Dossier du projet, donné par CMake : les programmes se lancent depuis n'importe quel dossier.
#ifndef REVA_SOURCE_DIR
#define REVA_SOURCE_DIR ".."
#endif
inline constexpr const char* kDefaultCameraYaml = REVA_SOURCE_DIR "/input_camera.yaml";
inline constexpr const char* kDefaultVideo = REVA_SOURCE_DIR "/input.mp4";
inline constexpr const char* kDefaultAssets = REVA_SOURCE_DIR "/assets";
/// Relatifs au dossier des assets.
inline constexpr const char* kLearningFile = "/../data/bobby_learning.yml";
inline constexpr const char* kSettingsFile = "/../data/bobby_settings.yml";

// ------------------------------------------------------------------ casque / réseau
inline constexpr int kDefaultServePort = 8090;
inline constexpr double kDefaultHeadDelayS = 0.150;  ///< retard caméra -> orientation du casque
inline constexpr double kKeyHoldS = 3.0;             ///< fond incrusté tant que la page le demande

// ------------------------------------------------------------------ rendu OpenGL
inline constexpr int kMsaaSamples = 4;          ///< anti-crénelage multi-échantillons
inline constexpr int kShadowMapSize = 1024;     ///< carte d'ombre (px)
inline constexpr float kNearMm = 10.0f;         ///< plans de coupe de la caméra (mm)
inline constexpr float kFarMm = 20000.0f;
inline constexpr int kSphereSlices = 48;        ///< maillage de Bobby (méridiens)
inline constexpr int kSphereStacks = 32;        ///< (parallèles)
/// Direction d'où vient la lumière principale, repère de la feuille (normalisée au chargement).
inline constexpr float kLightDir[3] = {-0.45f, -0.35f, 1.0f};
inline constexpr float kDecalPxPerMm = 2.0f;    ///< résolution de la texture posée sur la feuille

// ------------------------------------------------------------------ performances
inline constexpr double kTargetFps = 25.0;

}  // namespace reva::config

#endif

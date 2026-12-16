#ifndef GAME_SETTINGS_HPP
#define GAME_SETTINGS_HPP

#include "game/game_types.hpp"

#include <string>
#include <vector>

namespace reva {

/// Réglages du joueur, sauvegardés entre deux parties (data/bobby_settings.yml) : facteurs
/// appliqués aux paramètres physiques de base, rendu et affichage.
///
/// Préréglages : « doux » (boule lente et freinée, pour débuter), « normal », « nerveux »
/// (inclinaison très sensible, rebonds vifs). « perso » : valeurs modifiées à la main dans le
/// fichier, conservées telles quelles.
struct GameSettings {
  std::string preset = "normal";
  double sensitivity = 1.0;  ///< x gravité : effet de l'inclinaison
  double friction = 1.0;     ///< x frottement de roulement
  double speed = 1.0;        ///< x vitesse maximale
  double bounce = 1.0;       ///< x restitution des murs (rebonds)
  bool openGl = true;        ///< rendu OpenGL (sinon OpenCV)
  bool showPerf = true;      ///< images/s et temps de calcul

  /// Paramètres physiques effectifs : `base` modifié par les facteurs.
  PhysicsParams apply(const PhysicsParams& base) const;

  /// Préréglage par son nom. @throws ConfigError si le nom est inconnu.
  static GameSettings fromPreset(const std::string& name);
  /// Noms des préréglages, dans l'ordre du menu.
  static const std::vector<std::string>& presetNames();
  /// Préréglage suivant (les réglages d'affichage sont conservés).
  GameSettings next() const;

  /// Écrit le fichier (YAML). @throws ConfigError si le fichier ne peut pas être écrit.
  void save(const std::string& path) const;
  /// Lit le fichier ; absent = réglages par défaut. @throws ConfigError si le contenu est invalide
  /// (facteur hors de [0,2 ; 5], préréglage inconnu).
  static GameSettings load(const std::string& path);
};

}  // namespace reva

#endif

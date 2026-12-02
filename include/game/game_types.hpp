#ifndef GAME_GAME_TYPES_HPP
#define GAME_GAME_TYPES_HPP

#include <opencv2/core.hpp>

/// Repère du jeu = repère de la feuille (mm) : origine au centre, X le long du grand côté,
/// Y le long du petit côté, Z vers la caméra. Larry se tient à l'origine.
using Vec2 = cv::Vec2d;

enum class WallType { Normal, Bouncy, Spiked, Border };  ///< Border : mur d'enceinte au bord de la feuille

/// Un mur construit par Larry : un segment épais posé sur la feuille.
struct Wall {
  Vec2 a, b;                         ///< extrémités (mm)
  WallType type = WallType::Normal;
  int slot = -1;                     ///< côté de l'hexagone autour de Larry (0..5)
  double age = 0.0;                  ///< secondes depuis la construction (animation de montée)
};

/// Bobby, la boule.
struct Ball {
  Vec2 pos;
  Vec2 vel;
  double radius = 14.0;  ///< mm
};

/// Réglages physiques (mm, s).
struct PhysicsParams {
  // Vitesse réglée pour qu'on garde le contrôle en tenant la feuille à la main : à 20° d'inclinaison,
  // Bobby plafonne vers 280 mm/s (gravity·sin(20°) / damping).
  double gravity = 1000.0;         ///< accélération pour une inclinaison de 90° (très adoucie)
  double damping = 1.2;            ///< frottement de roulement (1/s) : Bobby s'arrête vite si on remet à plat
  double maxSpeed = 420.0;
  double wallThickness = 6.0;
  double wallHeight = 22.0;
  double borderHeight = 12.0;      ///< murs d'enceinte, plus bas pour ne pas cacher la feuille
  double wallRestitution = 0.35;   ///< mur normal : Bobby repart moins vite
  double borderRestitution = 0.5;  ///< enceinte
  double bouncyRestitution = 1.5;  ///< trampoline : Bobby repart plus vite...
  double bouncyKick = 150.0;       ///< ... avec une impulsion en plus
  double larryRadius = 13.0;
  double killSpeed = 110.0;        ///< vitesse min pour écraser Larry (sinon Bobby rebondit dessus)
  double step = 1.0 / 240.0;       ///< pas fixe de la simulation
};

/// Réglages d'un niveau.
struct LevelConfig {
  int number = 1;
  double buildPeriod = 10.0;    ///< Larry construit un mur toutes les N s...
  double reactRadius = 0.0;     ///< ... et dès que Bobby approche à moins de R mm (0 = jamais)
  double reactCooldown = 0.0;   ///< délai minimal entre deux murs "réflexes"
  double bouncyChance = 0.0;    ///< probabilité qu'un mur soit un trampoline
  double spikedChance = 0.0;    ///< probabilité qu'un mur soit à pics
  bool evilLarry = false;       ///< Evil Larry poursuit Bobby
  double evilSpeed = 0.0;       ///< vitesse d'Evil Larry (mm/s)
};

constexpr int kLevelCount = 3;
LevelConfig levelConfig(int level);  ///< niveaux 1 à 3

#endif

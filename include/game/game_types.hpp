#ifndef GAME_GAME_TYPES_HPP
#define GAME_GAME_TYPES_HPP

#include <opencv2/core.hpp>

namespace reva {

/// Repère du jeu = repère de la feuille (mm) : origine au centre, X le long du grand côté,
/// Y le long du petit côté, Z vers la caméra. Larry part de l'origine (il ne bouge qu'au niveau 5 et 6).
using Vec2 = cv::Vec2d;

enum class WallType { Normal, Bouncy, Spiked, Border };  ///< Border : mur d'enceinte au bord de la feuille

/// Un mur construit par Larry : un segment épais posé sur la feuille.
struct Wall {
  Vec2 a, b;                         ///< extrémités (mm)
  WallType type = WallType::Normal;
  int slot = -1;                     ///< côté de l'hexagone autour de Larry (0..5)
  double age = 0.0;                  ///< secondes depuis la construction (animation de montée)
  bool outer = false;                ///< mur de l'enceinte (bas, au bord de la feuille), même à pics
};

/// Bobby, la boule. Petit par rapport à la feuille (297 x 210 mm) pour laisser de la place au
/// jeu : Larry a de quoi barrer le chemin, et le joueur de quoi le contourner.
struct Ball {
  Vec2 pos;
  Vec2 vel;
  double radius = 8.0;  ///< mm
};

/// Boule de feu lancée par Larry (niveaux 4 à 6). Larry la lance par-dessus ses propres murs ; elle
/// s'éteint sur l'enceinte et sur les barricades.
struct Fireball {
  Vec2 pos;
  Vec2 vel;
  Vec2 target;           ///< point visé (là où Larry prévoit que Bobby sera)
  double radius = 4.0;   ///< mm
  double age = 0.0;
};

/// Réglages physiques (mm, s).
struct PhysicsParams {
  // Vitesse réglée pour qu'on garde le contrôle en tenant la feuille à la main : à 20° d'inclinaison,
  // Bobby plafonne vers 280 mm/s (gravity·sin(20°) / damping).
  double gravity = 1000.0;         ///< accélération pour une inclinaison de 90° (très adoucie)
  double damping = 1.2;            ///< frottement de roulement (1/s) : Bobby s'arrête vite si on remet à plat
  double maxSpeed = 420.0;
  // Tailles réduites (~0,6x) : la feuille paraît plus grande, Larry a de la place pour manœuvrer.
  double wallThickness = 4.0;
  double wallHeight = 13.0;
  double borderHeight = 8.0;       ///< murs d'enceinte, plus bas pour ne pas cacher la feuille
  double fortressRadius = 30.0;    ///< distance de Larry au milieu des murs de son hexagone
  double barricadeLength = 30.0;   ///< murs que Larry pose au milieu du terrain
  double wallRestitution = 0.35;   ///< mur normal : Bobby repart moins vite
  double borderRestitution = 0.5;  ///< enceinte
  double bouncyRestitution = 1.5;  ///< trampoline : Bobby repart plus vite...
  double bouncyKick = 150.0;       ///< ... avec une impulsion en plus
  double larryRadius = 7.5;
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
  int maxBarricades = 0;        ///< murs que Larry peut poser sur le chemin de Bobby (0 = aucun)
  double barricadePeriod = 0.0; ///< délai entre deux barricades (s)
  double fireballPeriod = 0.0;  ///< Larry lance une boule de feu toutes les N s (0 = jamais)
  double fireballSpeed = 0.0;   ///< vitesse des boules de feu (mm/s)
  double larrySpeed = 0.0;      ///< Larry se déplace (avec ses murs) à cette vitesse (mm/s ; 0 = immobile)
  bool spikedBorders = false;   ///< enceinte à pics, sauf autour du coin de départ
};

/// Coins refuges : dans un quart de disque de ce rayon autour de chaque coin de la feuille, Bobby
/// ne prend aucun dégât (les boules de feu s'y éteignent, Larry n'y pose pas de barricade).
constexpr double kSafeCornerRadius = 50.0;
/// Centre de Bobby dans un des 4 coins refuges de la feuille `sheet` ?
inline bool inSafeCorner(Vec2 p, cv::Size2d sheet) {
  const Vec2 corner(p[0] < 0 ? -sheet.width / 2 : sheet.width / 2, p[1] < 0 ? -sheet.height / 2 : sheet.height / 2);
  return cv::norm(p - corner) < kSafeCornerRadius;
}

constexpr int kLevelCount = 6;
LevelConfig levelConfig(int level);  ///< niveaux 1 à 6

}  // namespace reva

#endif

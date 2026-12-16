#ifndef GAME_PHYSICS_HPP
#define GAME_PHYSICS_HPP

#include "game/game_types.hpp"

#include <vector>

namespace reva {

/// Bobby a touché un mur pendant un pas.
struct WallContact {
  int wall = -1;
  WallType type = WallType::Normal;
  double impactSpeed = 0.0;  ///< vitesse normale au moment du choc (mm/s)
};

/// Avance Bobby d'un pas `dt` : gravité dans le plan de la feuille (`accel`, mm/s²), frottement,
/// puis collisions avec les murs (cercle contre segment épais). Renvoie les murs touchés.
std::vector<WallContact> stepBall(Ball& ball, Vec2 accel, double dt, const std::vector<Wall>& walls,
                                  const PhysicsParams& p);

/// Bobby est tombé : son centre est sorti de la feuille (`sheet` = largeur x hauteur en mm).
bool offSheet(const Ball& ball, cv::Size2d sheet);

/// Point du segment [a, b] le plus proche de p.
Vec2 closestOnSegment(Vec2 p, Vec2 a, Vec2 b);

}  // namespace reva

#endif

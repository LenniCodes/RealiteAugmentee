#ifndef GAME_LARRY_BUILDER_HPP
#define GAME_LARRY_BUILDER_HPP

#include "game/game_types.hpp"

#include <vector>

namespace reva {

/// Algorithme de construction de Larry.
///
/// Larry construit ses murs sur les 6 côtés d'un hexagone centré sur lui. Chaque nouveau mur va
/// sur le côté libre le plus en face de Bobby : il se place entre Larry et la boule, du côté d'où
/// elle arrive. Quand les 6 côtés sont construits, Larry est enfermé et intouchable.
class LarryBuilder {
 public:
  static constexpr int kSlots = 6;

  /// `apothem` : distance de Larry au milieu de chaque mur (mm).
  explicit LarryBuilder(double apothem = PhysicsParams().fortressRadius) : apothem_(apothem) {}

  /// Côté libre le plus en face de Bobby, sans le recouvrir (distance > `clearance` mm).
  /// -1 si aucun côté ne convient.
  int chooseSlot(const Ball& ball, const std::vector<Wall>& walls, double clearance) const;

  /// Mur du côté `slot` de l'hexagone centré sur `center` (là où est Larry).
  Wall makeWall(int slot, WallType type, Vec2 center = Vec2(0, 0)) const;

  double apothem() const { return apothem_; }

 private:
  double apothem_;
};

}  // namespace reva

#endif

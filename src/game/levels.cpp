#include "game/game_types.hpp"

#include <algorithm>

namespace reva {

LevelConfig levelConfig(int level) {
  LevelConfig c;
  c.number = std::clamp(level, 1, kLevelCount);
  switch (c.number) {
    case 1:  // Larry, Bobby, un mur toutes les 10 s et une barricade sur le chemin de Bobby
      // reactRadius : assez loin de l'hexagone de murs (30 mm) pour que le mur se construise
      // devant Bobby et pas sur lui.
      c.buildPeriod = 10.0;
      c.reactRadius = 65.0;
      c.reactCooldown = 5.0;
      c.maxBarricades = 1;
      c.barricadePeriod = 8.0;
      break;
    case 2:  // + murs trampoline : ralentissent... ou éjectent Bobby
      c.buildPeriod = 8.0;
      c.reactRadius = 72.0;
      c.reactCooldown = 3.5;
      c.bouncyChance = 0.5;
      c.maxBarricades = 2;
      c.barricadePeriod = 6.0;
      break;
    default:  // 3 : + murs à pics
      c.buildPeriod = 7.0;
      c.reactRadius = 78.0;
      c.reactCooldown = 3.0;
      c.bouncyChance = 0.3;
      c.spikedChance = 0.35;
      c.maxBarricades = 2;
      c.barricadePeriod = 6.0;
      // 4 : + boules de feu lancées là où Bobby va passer
      if (c.number >= 4) {
        c.fireballPeriod = 3.5;
        c.fireballSpeed = 170.0;
      }
      // 5 : + Larry se déplace (avec ses murs) vers l'endroit le plus dur à atteindre pour ce
      // joueur, d'après ses parties passées. Un peu moins de boules de feu pour compenser.
      if (c.number >= 5) {
        c.larrySpeed = 18.0;
        c.fireballPeriod = 4.0;
      }
      // 6 : + enceinte à pics, sauf autour du coin de départ
      if (c.number >= 6) c.spikedBorders = true;
      break;
  }
  // Larry construit ses murs 10 % plus vite que les valeurs ci-dessus (murs réguliers et réflexes).
  constexpr double kWallSpeedup = 1.10;
  c.buildPeriod /= kWallSpeedup;
  c.reactCooldown /= kWallSpeedup;
  return c;
}

}  // namespace reva

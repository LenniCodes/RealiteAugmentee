#include "game/game_types.hpp"

#include <algorithm>

LevelConfig levelConfig(int level) {
  LevelConfig c;
  c.number = std::clamp(level, 1, kLevelCount);
  switch (c.number) {
    case 1:  // Larry, Bobby et un mur toutes les 10 s
      // reactRadius : assez loin de l'hexagone de murs (50 mm) pour que le mur se construise
      // devant Bobby et pas sur lui.
      c.buildPeriod = 10.0;
      c.reactRadius = 95.0;
      c.reactCooldown = 5.0;
      break;
    case 2:  // + murs trampoline : ralentissent... ou éjectent Bobby de la feuille
      c.buildPeriod = 8.0;
      c.reactRadius = 105.0;
      c.reactCooldown = 3.5;
      c.bouncyChance = 0.5;
      break;
    default:  // 3 : + murs à pics et Evil Larry qui veut sa REVANCHE
      c.buildPeriod = 7.0;
      c.reactRadius = 110.0;
      c.reactCooldown = 3.0;
      c.bouncyChance = 0.3;
      c.spikedChance = 0.35;
      c.evilLarry = true;
      c.evilSpeed = 28.0;
      break;
  }
  return c;
}

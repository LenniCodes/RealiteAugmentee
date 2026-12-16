#include "game/larry_builder.hpp"

#include "game/physics.hpp"

#include <cmath>

namespace reva {

namespace {
constexpr double kPi = 3.14159265358979323846;

double slotAngle(int slot) { return slot * 2.0 * kPi / LarryBuilder::kSlots; }

// Écart angulaire dans [0, pi].
double angleGap(double a, double b) {
  double d = std::fmod(std::abs(a - b), 2.0 * kPi);
  return d > kPi ? 2.0 * kPi - d : d;
}
}  // namespace

Wall LarryBuilder::makeWall(int slot, WallType type, Vec2 larry) const {
  const double th = slotAngle(slot);
  const double half = apothem_ * std::tan(kPi / kSlots);  // demi-côté de l'hexagone
  const Vec2 center = larry + Vec2(apothem_ * std::cos(th), apothem_ * std::sin(th));
  const Vec2 tangent(-std::sin(th), std::cos(th));
  Wall w;
  w.a = center - half * tangent;
  w.b = center + half * tangent;
  w.type = type;
  w.slot = slot;
  return w;
}

int LarryBuilder::chooseSlot(const Ball& ball, const std::vector<Wall>& walls, double clearance) const {
  bool taken[kSlots] = {};
  for (const Wall& w : walls)
    if (w.slot >= 0 && w.slot < kSlots) taken[w.slot] = true;

  const double toBall = std::atan2(ball.pos[1], ball.pos[0]);  // Larry est à l'origine
  int best = -1;
  double bestGap = 1e9;
  for (int s = 0; s < kSlots; ++s) {
    if (taken[s]) continue;
    Wall w = makeWall(s, WallType::Normal);
    // Ne jamais construire un mur sur Bobby (il serait coincé dedans).
    if (cv::norm(ball.pos - closestOnSegment(ball.pos, w.a, w.b)) < clearance) continue;
    double gap = angleGap(slotAngle(s), toBall);
    if (gap < bestGap) {
      bestGap = gap;
      best = s;
    }
  }
  return best;
}

}  // namespace reva

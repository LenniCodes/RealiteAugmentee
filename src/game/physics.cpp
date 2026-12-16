#include "game/physics.hpp"

#include <algorithm>
#include <cmath>

namespace reva {

Vec2 closestOnSegment(Vec2 p, Vec2 a, Vec2 b) {
  Vec2 ab = b - a;
  double len2 = ab.dot(ab);
  if (len2 <= 1e-12) return a;
  double t = std::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
  return a + t * ab;
}

std::vector<WallContact> stepBall(Ball& ball, Vec2 accel, double dt, const std::vector<Wall>& walls,
                                  const PhysicsParams& p) {
  // Euler semi-implicite : vitesse puis position (stable à pas fixe).
  ball.vel += accel * dt;
  ball.vel *= std::exp(-p.damping * dt);
  double speed = cv::norm(ball.vel);
  if (speed > p.maxSpeed) ball.vel *= p.maxSpeed / speed;
  ball.pos += ball.vel * dt;

  std::vector<WallContact> contacts;
  const double reach = ball.radius + p.wallThickness / 2.0;
  for (int i = 0; i < int(walls.size()); ++i) {
    const Wall& w = walls[i];
    Vec2 c = closestOnSegment(ball.pos, w.a, w.b);
    Vec2 d = ball.pos - c;
    double dist = cv::norm(d);
    if (dist >= reach) continue;

    // Normale du choc : de la surface du mur vers Bobby.
    Vec2 n;
    if (dist > 1e-9) {
      n = d / dist;
    } else {  // centre exactement sur le mur : normale du segment
      Vec2 ab = w.b - w.a;
      n = Vec2(-ab[1], ab[0]) / std::max(1e-9, cv::norm(ab));
    }
    ball.pos = c + n * reach;  // on ressort Bobby du mur

    double vn = ball.vel.dot(n);
    if (vn >= 0) continue;  // déjà en train de s'éloigner
    double e = w.type == WallType::Bouncy   ? p.bouncyRestitution
               : w.type == WallType::Border ? p.borderRestitution
                                            : p.wallRestitution;
    ball.vel -= (1.0 + e) * vn * n;
    if (w.type == WallType::Bouncy) ball.vel += p.bouncyKick * n;
    contacts.push_back({i, w.type, -vn});
  }
  return contacts;
}

bool offSheet(const Ball& ball, cv::Size2d sheet) {
  return std::abs(ball.pos[0]) > sheet.width / 2.0 || std::abs(ball.pos[1]) > sheet.height / 2.0;
}

}  // namespace reva

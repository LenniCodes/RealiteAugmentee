#include "game/larry_ai.hpp"

#include "game/larry_builder.hpp"
#include "game/physics.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>

namespace {

constexpr double kPi = 3.14159265358979323846;

/// Écart angulaire dans [0, pi].
double angleGap(double a, double b) {
  double d = std::fmod(std::abs(a - b), 2.0 * kPi);
  return d > kPi ? 2.0 * kPi - d : d;
}

double distToSegment(Vec2 p, const Wall& w) { return cv::norm(p - closestOnSegment(p, w.a, w.b)); }

/// Plus petite distance entre deux segments (échantillonnée : suffisant pour des murs courts).
double segmentGap(const Wall& u, const Wall& v) {
  double best = std::numeric_limits<double>::max();
  for (int i = 0; i <= 8; ++i) {
    const double t = i / 8.0;
    best = std::min(best, distToSegment(u.a + t * (u.b - u.a), v));
    best = std::min(best, distToSegment(v.a + t * (v.b - v.a), u));
  }
  return best;
}

Vec2 rotate(Vec2 v, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return Vec2(c * v[0] - s * v[1], s * v[0] + c * v[1]);
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Outils

std::vector<Vec2> findPath(Vec2 from, Vec2 to, const std::vector<Wall>& walls, cv::Size2d sheet, double clearance,
                           double cell) {
  const int nx = std::max(1, int(std::ceil(sheet.width / cell)));
  const int ny = std::max(1, int(std::ceil(sheet.height / cell)));
  const int n = nx * ny;
  auto center = [&](int k) {
    return Vec2(-sheet.width / 2 + (k % nx + 0.5) * cell, -sheet.height / 2 + (k / nx + 0.5) * cell);
  };
  auto cellOf = [&](Vec2 p) {
    const int i = std::clamp(int(std::floor((p[0] + sheet.width / 2) / cell)), 0, nx - 1);
    const int j = std::clamp(int(std::floor((p[1] + sheet.height / 2) / cell)), 0, ny - 1);
    return j * nx + i;
  };

  // Cases où Bobby ne tient pas (trop près d'un mur).
  std::vector<char> blocked(n, 0);
  for (int k = 0; k < n; ++k) {
    const Vec2 c = center(k);
    for (const Wall& w : walls)
      if (distToSegment(c, w) < clearance) {
        blocked[k] = 1;
        break;
      }
  }
  const int start = cellOf(from), goal = cellOf(to);
  blocked[start] = blocked[goal] = 0;  // Bobby collé à un mur doit quand même pouvoir partir
  if (start == goal) return {from, to};

  // A* : coût = longueur parcourue, heuristique = distance à vol d'oiseau (jamais surestimée).
  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<char> closed(n, 0);
  using Node = std::pair<double, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
  const Vec2 goalC = center(goal);
  g[start] = 0.0;
  open.push({cv::norm(center(start) - goalC), start});
  while (!open.empty()) {
    const int k = open.top().second;
    open.pop();
    if (closed[k]) continue;
    closed[k] = 1;
    if (k == goal) break;
    const int i = k % nx, j = k / nx;
    for (int dj = -1; dj <= 1; ++dj)
      for (int di = -1; di <= 1; ++di) {
        if (!di && !dj) continue;
        const int ni = i + di, nj = j + dj;
        if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
        const int nk = nj * nx + ni;
        if (blocked[nk] || closed[nk]) continue;
        if (di && dj && (blocked[j * nx + ni] || blocked[nj * nx + i])) continue;  // pas de coin coupé
        const double ng = g[k] + (di && dj ? std::sqrt(2.0) : 1.0) * cell;
        if (ng < g[nk]) {
          g[nk] = ng;
          parent[nk] = k;
          open.push({ng + cv::norm(center(nk) - goalC), nk});
        }
      }
  }
  if (!closed[goal]) return {};

  std::vector<Vec2> path;
  for (int k = goal; k != -1; k = parent[k]) path.push_back(center(k));
  std::reverse(path.begin(), path.end());
  path.front() = from;
  path.back() = to;
  return path;
}

double pathLength(const std::vector<Vec2>& path) {
  double L = 0.0;
  for (size_t i = 1; i < path.size(); ++i) L += cv::norm(path[i] - path[i - 1]);
  return L;
}

std::vector<Vec2> predictTrajectory(const Ball& ball, Vec2 accel, const std::vector<Wall>& walls,
                                    const PhysicsParams& p, double horizon, double sample) {
  Ball b = ball;
  std::vector<Vec2> out{b.pos};
  const int perSample = std::max(1, int(std::lround(sample / p.step)));
  const int n = int(horizon / sample);
  for (int s = 0; s < n; ++s) {
    for (int k = 0; k < perSample; ++k) stepBall(b, accel, p.step, walls, p);
    out.push_back(b.pos);
  }
  return out;
}

bool leadTarget(Vec2 from, double speed, const std::vector<Vec2>& predicted, double sample, Vec2& aim) {
  for (size_t i = 0; i < predicted.size(); ++i)
    if (cv::norm(predicted[i] - from) <= speed * (i * sample)) {
      aim = predicted[i];
      return true;
    }
  return false;
}

// ---------------------------------------------------------------------------------------------
// LarryAI

LarryAI::LarryAI(const PhysicsParams& p, cv::Size2d sheet) : params_(p), sheet_(sheet) {}

void LarryAI::setSkill(double s) { skill_ = std::clamp(s, -1.0, 1.0); }

void LarryAI::onLevelEnd(bool won, double playTime) {
  // Victoire rapide = joueur fort ; défaite = Larry se calme un peu.
  if (won) setSkill(skill_ + (playTime < 20.0 ? 0.4 : playTime < 45.0 ? 0.25 : 0.1));
  else setSkill(skill_ - 0.2);
}

LevelConfig LarryAI::adapt(const LevelConfig& base) const {
  LevelConfig c = base;
  const double k = 1.0 + 0.35 * skill_;  // > 1 : Larry plus rapide
  c.buildPeriod = base.buildPeriod / k;
  c.reactCooldown = base.reactCooldown / k;
  c.reactRadius = base.reactRadius * (1.0 + 0.15 * skill_);
  if (base.maxBarricades > 0) {
    c.maxBarricades = std::max(1, base.maxBarricades + int(std::lround(skill_)));
    c.barricadePeriod = base.barricadePeriod / k;
  }
  if (base.fireballPeriod > 0) {
    c.fireballPeriod = base.fireballPeriod / k;
    c.fireballSpeed = base.fireballSpeed * (1.0 + 0.2 * skill_);
  }
  return c;
}

void LarryAI::think(const Ball& ball, Vec2 accel, const std::vector<Wall>& solid, double dt) {
  LarryThoughts& th = thoughts_;
  const double sample = 1.0 / 30.0;
  th.predicted = predictTrajectory(ball, accel, solid, params_, horizon(), sample);

  // 1. Anticipation : quand et par où Bobby atteindra-t-il l'hexagone ?
  const double ring = params_.fortressRadius + params_.wallThickness / 2 + ball.radius + 4.0;
  th.timeToFortress = -1.0;
  th.threat = 0.0;
  for (size_t i = 1; i < th.predicted.size(); ++i) {
    if (cv::norm(th.predicted[i]) >= ring) continue;
    const double t = i * sample;
    const double speed = cv::norm(th.predicted[i] - th.predicted[i - 1]) / sample;
    th.timeToFortress = t;
    th.approachAngle = std::atan2(th.predicted[i][1], th.predicted[i][0]);
    th.threat = std::clamp(1.0 - t / horizon(), 0.0, 1.0) * std::clamp(speed / params_.killSpeed, 0.3, 1.0);
    break;
  }

  // 2. Plus court chemin jusqu'à Larry (recalculé quelques fois par seconde).
  pathTimer_ -= dt;
  if (pathTimer_ <= 0.0 || th.path.empty()) {
    th.path = findPath(ball.pos, Vec2(0, 0), solid, sheet_, ball.radius + params_.wallThickness / 2 + 1.0);
    pathTimer_ = 0.15;
  }
  if (th.timeToFortress < 0) {
    // Pas d'attaque en cours : Larry pense au côté par lequel le plus court chemin entre chez lui.
    th.approachAngle = std::atan2(ball.pos[1], ball.pos[0]);
    for (const Vec2& p : th.path)
      if (cv::norm(p) < ring) {
        th.approachAngle = std::atan2(p[1], p[0]);
        break;
      }
  }

  // 3. Mémoire : Bobby arrive sur l'hexagone en fonçant -> on note la direction de l'attaque.
  const double d = cv::norm(ball.pos), v = cv::norm(ball.vel);
  if (d > 1e-6 && d < ring + 25.0 && v > 30.0 && ball.vel.dot(-ball.pos) > 0.5 * v * d) {
    double a = std::atan2(ball.pos[1], ball.pos[0]);
    if (a < 0) a += 2.0 * kPi;
    attacks_[int(a / (2.0 * kPi) * kBins) % kBins] += dt * v / 100.0;
  }
  const double decay = std::exp(-dt / 90.0);  // on oublie peu à peu (1 min 30)
  for (double& x : attacks_) x *= decay;
}

double LarryAI::attackWeight(double angle) const {
  const double mx = *std::max_element(attacks_.begin(), attacks_.end());
  if (mx < 0.05) return 0.0;  // pas encore assez d'observations
  double w = 0.0;
  for (int b = 0; b < kBins; ++b) {
    const double c = std::cos(angle - (b + 0.5) * 2.0 * kPi / kBins);
    if (c > 0) w += attacks_[b] / mx * c * c;
  }
  return std::min(1.0, w);
}

int LarryAI::chooseSlot(const Ball& ball, const std::vector<Wall>& fortress, double clearance) const {
  const LarryBuilder lb(params_.fortressRadius);
  bool taken[LarryBuilder::kSlots] = {};
  for (const Wall& w : fortress)
    if (w.slot >= 0 && w.slot < LarryBuilder::kSlots) taken[w.slot] = true;

  // Direction prévue d'abord ; la mémoire départage (et compte plus quand Bobby n'attaque pas).
  const double dirW = thoughts_.threat > 0 ? 1.0 : 0.7;
  const double memW = 0.35 + 0.25 * std::max(0.0, skill_);
  int best = -1;
  double bestScore = -1e9;
  for (int s = 0; s < LarryBuilder::kSlots; ++s) {
    if (taken[s]) continue;
    const Wall w = lb.makeWall(s, WallType::Normal);
    if (distToSegment(ball.pos, w) < clearance) continue;  // jamais de mur sur Bobby
    const double a = s * 2.0 * kPi / LarryBuilder::kSlots;
    const double score = dirW * std::cos(angleGap(a, thoughts_.approachAngle)) + memW * attackWeight(a);
    if (score > bestScore) {
      bestScore = score;
      best = s;
    }
  }
  return best;
}

WallType LarryAI::chooseType(const LevelConfig& c, double r) const {
  const double t = thoughts_.threat;
  const double pS = c.spikedChance >= 1.0 ? 1.0 : std::min(1.0, c.spikedChance * (0.6 + 0.9 * t));
  double pB = c.bouncyChance >= 1.0 ? 1.0 : c.bouncyChance * (1.3 - 0.6 * t);
  if (pS + pB > 1.0) pB = 1.0 - pS;
  if (r < pS) return WallType::Spiked;
  if (r < pS + pB) return WallType::Bouncy;
  return WallType::Normal;
}

bool LarryAI::planBarricade(const Ball& ball, const std::vector<Wall>& solid, Wall& out) const {
  const std::vector<Vec2>& path = thoughts_.path;
  if (path.size() < 3) return false;
  const double clearance = ball.radius + params_.wallThickness / 2 + 1.0;
  const double L0 = pathLength(path);
  const double half = params_.barricadeLength / 2;
  double bestGain = 4.0;  // une barricade qui ne rallonge rien ne sert à rien
  bool found = false;

  for (double along : {40.0, 55.0, 70.0, 90.0}) {
    // Point du chemin à `along` mm devant Bobby, et direction du chemin à cet endroit.
    Vec2 P, T;
    bool onPath = false;
    double acc = 0.0;
    for (size_t i = 1; i < path.size() && !onPath; ++i) {
      const double seg = cv::norm(path[i] - path[i - 1]);
      if (seg > 1e-9 && acc + seg >= along) {
        T = (path[i] - path[i - 1]) / seg;
        P = path[i - 1] + T * (along - acc);
        onPath = true;
      }
      acc += seg;
    }
    if (!onPath || cv::norm(P) < params_.fortressRadius + 28.0) continue;
    const Vec2 N(-T[1], T[0]);  // la barricade se met en travers du chemin

    for (double offset : {0.0, -8.0, 8.0}) {
      const Vec2 C = P + N * offset;
      Wall w;
      w.a = C - N * half;
      w.b = C + N * half;
      w.slot = -1;
      bool ok = true;
      for (const Vec2& e : {w.a, w.b})
        ok = ok && std::abs(e[0]) < sheet_.width / 2 - 10 && std::abs(e[1]) < sheet_.height / 2 - 10;
      ok = ok && distToSegment(ball.pos, w) > ball.radius + params_.wallThickness + 8.0;  // pas sur Bobby
      ok = ok && distToSegment(Vec2(0, 0), w) > params_.fortressRadius + 20.0;
      // Pas collée à un autre mur : un couloir trop étroit serait un piège sans issue.
      for (const Wall& other : solid)
        ok = ok && segmentGap(w, other) > 2 * ball.radius + params_.wallThickness + 2.0;
      if (!ok) continue;

      std::vector<Wall> with = solid;
      with.push_back(w);
      const std::vector<Vec2> detour = findPath(ball.pos, Vec2(0, 0), with, sheet_, clearance);
      if (detour.empty()) continue;  // jamais enfermer Bobby
      const double gain = pathLength(detour) - L0;
      if (gain > bestGain) {
        bestGain = gain;
        out = w;
        found = true;
      }
    }
  }
  return found;
}

Vec2 LarryAI::aimFireball(const Ball& ball, Vec2 accel, const std::vector<Wall>& solid, double speed, double noise) {
  const double sample = 1.0 / 30.0;
  const std::vector<Vec2> pred = predictTrajectory(ball, accel, solid, params_, 2.0, sample);
  Vec2 aim;
  if (!leadTarget(Vec2(0, 0), speed, pred, sample, aim)) {
    // Bobby hors de portée de la prévision : visée linéaire sur sa vitesse actuelle.
    aim = ball.pos + ball.vel * (cv::norm(ball.pos) / std::max(1.0, speed));
  }
  // Erreur de visée : jusqu'à ~0,2 rad contre un débutant, nulle contre un très bon joueur.
  aim = rotate(aim, std::clamp(noise, -1.0, 1.0) * 0.1 * (1.0 - skill_));
  thoughts_.haveAim = true;
  thoughts_.aim = aim;
  return aim;
}

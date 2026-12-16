#include "game/game.hpp"

#include "game/physics.hpp"

#include <algorithm>
#include <cmath>

namespace reva {

Game::Game(const PhysicsParams& p, cv::Size2d sheet, unsigned seed)
    : params_(p), sheet_(sheet), builder_(p.fortressRadius), ai_(p, sheet), rng_(seed) {
  borders_ = makeBorders(sheet_, params_, false);
  startLevel(1);
}

std::vector<Wall> Game::makeBorders(cv::Size2d sheet, const PhysicsParams& p, bool spiked) {
  // Enceinte : 4 murs le long des bords, face extérieure au ras de la feuille.
  const double x = sheet.width / 2.0 - p.wallThickness / 2.0, y = sheet.height / 2.0 - p.wallThickness / 2.0;
  const Vec2 corners[4] = {Vec2(-x, y), Vec2(x, y), Vec2(x, -y), Vec2(-x, -y)};  // corners[0] : coin de départ
  // Longueur d'enceinte (depuis le coin de départ) qui reste sans pics : tout ce qui est dans le
  // coin refuge de départ.
  const double gap = sheet.width / 2.0 - x;
  const double safe = std::sqrt(std::max(0.0, kSafeCornerRadius * kSafeCornerRadius - gap * gap)) - gap;
  std::vector<Wall> out;
  auto add = [&](Vec2 a, Vec2 b, WallType t) {
    Wall w;
    w.a = a;
    w.b = b;
    w.type = t;
    w.outer = true;
    w.age = 1e9;  // déjà construit
    out.push_back(w);
  };
  for (int i = 0; i < 4; ++i) {
    const Vec2 a = corners[i], b = corners[(i + 1) % 4];
    if (!spiked) {
      add(a, b, WallType::Border);
      continue;
    }
    const Vec2 dir = (b - a) / cv::norm(b - a);
    if (i == 0) {  // haut : part du coin de départ
      add(a, a + dir * safe, WallType::Border);
      add(a + dir * safe, b, WallType::Spiked);
    } else if (i == 3) {  // gauche : arrive au coin de départ
      add(a, b - dir * safe, WallType::Spiked);
      add(b - dir * safe, b, WallType::Border);
    } else {
      add(a, b, WallType::Spiked);
    }
  }
  return out;
}

double Game::fortressReach() const {
  return params_.fortressRadius / std::cos(3.14159265358979323846 / LarryBuilder::kSlots) + params_.wallThickness;
}

void Game::setPhase(GamePhase p) {
  phase_ = p;
  phaseTime_ = 0.0;
}

void Game::startLevel(int level) { startLevel(levelConfig(level)); }

Vec2 Game::startPosition() const {
  return Vec2(-sheet_.width / 2 + 30.0, sheet_.height / 2 - 30.0);  // dans le coin refuge
}

bool Game::takeFinishedRun(RunRecord& out) {
  if (!haveFinished_) return false;
  out = finished_;
  haveFinished_ = false;
  return true;
}

void Game::finishRun(bool won, const std::string& cause) {
  finished_ = RunRecord();
  finished_.level = config_.number;
  finished_.won = won;
  finished_.time = phaseTime_;
  finished_.trail = trail_;
  finished_.trail.push_back(ball_.pos);
  finished_.cause = cause;
  haveFinished_ = true;
}

std::vector<GameEvent> Game::takeEvents() {
  std::vector<GameEvent> out;
  out.swap(events_);
  return out;
}

void Game::startLevel(const LevelConfig& config) {
  GameEvent start{GameEvent::Kind::LevelStart};
  start.level = config.number;
  start.retry = started_ && config.number == config_.number;
  started_ = true;
  emit(start);
  config_ = ai_.adapt(config);  // Larry s'ajuste au niveau du joueur
  borders_ = makeBorders(sheet_, params_, config_.spikedBorders);
  larryPos_ = larryDest_ = Vec2(0, 0);
  destTimer_ = 0.0;
  ai_.setPosition(larryPos_);
  ai_.clearDestination();
  walls_.clear();
  barricades_.clear();
  fireballs_.clear();
  splats_.clear();
  lostReason_.clear();
  // Bobby part du coin refuge en haut à gauche.
  ball_ = Ball();
  ball_.pos = startPosition();
  trail_.clear();
  trailTimer_ = 0.0;
  accumulator_ = sinceBuild_ = sinceReact_ = sinceBarricade_ = sinceFireball_ = buildAnim_ = 0.0;
  sinceReact_ = config_.reactCooldown;  // le premier mur réflexe est possible tout de suite
  resumeIn_ = 0.0;
  setPhase(GamePhase::Ready);
}

void Game::holdForRecalibration() {
  if (phase_ == GamePhase::Playing) resumeIn_ = kResumeTime;
}

void Game::update(double dt, Vec2 accel, bool havePose) {
  dt = std::clamp(dt, 0.0, 0.1);  // une image très en retard ne doit pas téléporter Bobby

  // Larry penche doucement du côté où la feuille penche.
  Vec2 target = accel / std::max(1.0, params_.gravity);
  double a = 1.0 - std::exp(-6.0 * dt);
  lean_ += a * (target - lean_);
  for (Wall& w : walls_) w.age += dt;
  for (Wall& w : barricades_) w.age += dt;
  buildAnim_ = std::max(0.0, buildAnim_ - dt);

  switch (phase_) {
    case GamePhase::Ready:
      // On attend la feuille pour calibrer la position "à plat" : perdue, le compte à rebours
      // repart de zéro (la position calibrée doit venir de 3 s sur la feuille, pas d'autre chose).
      if (!havePose) {
        phaseTime_ = 0.0;
        return;
      }
      phaseTime_ += dt;
      if (phaseTime_ >= kReadyTime) setPhase(GamePhase::Playing);
      return;
    case GamePhase::Playing:
      if (!havePose) return;  // feuille perdue : le jeu se fige
      if (resumeIn_ > 0) {
        resumeIn_ = std::max(0.0, resumeIn_ - dt);
        return;
      }
      phaseTime_ += dt;
      simulate(dt, accel);
      return;
    case GamePhase::LarryCrushed:
      phaseTime_ += dt;
      if (phaseTime_ >= kCrushedTime) {
        if (config_.number < kLevelCount) {
          startLevel(config_.number + 1);
        } else {
          setPhase(GamePhase::Victory);
          emit({GameEvent::Kind::Victory});
        }
      }
      return;
    case GamePhase::Lost:
      phaseTime_ += dt;
      if (phaseTime_ >= kLostTime) startLevel(config_.number);
      return;
    case GamePhase::Victory:
      phaseTime_ += dt;
      if (phaseTime_ >= kVictoryTime) startLevel(1);
      return;
  }
}

std::vector<Wall> Game::solidWalls() const {
  std::vector<Wall> solid = walls_;
  solid.insert(solid.end(), barricades_.begin(), barricades_.end());
  solid.insert(solid.end(), borders_.begin(), borders_.end());
  return solid;
}

void Game::moveLarry(double dt) {
  if (config_.larrySpeed <= 0) return;
  destTimer_ -= dt;
  if (destTimer_ <= 0.0) {  // Larry revoit où aller (Bobby bouge, des barricades apparaissent)
    larryDest_ = ai_.chooseDestination(ball_, barricades_, borders_);
    destTimer_ = 1.5;
  }
  const Vec2 to = larryDest_ - larryPos_;
  const double d = cv::norm(to);
  if (d < 0.5) return;
  // Bobby tout près : Larry s'arrête et se défend (ses murs ne doivent pas pousser Bobby).
  const double reach = fortressReach();
  if (cv::norm(ball_.pos - larryPos_) < reach + ball_.radius + 25.0) return;
  const Vec2 step = to / d * std::min(d, config_.larrySpeed * dt);
  const Vec2 next = larryPos_ + step;
  for (const Wall& b : barricades_)
    if (cv::norm(next - closestOnSegment(next, b.a, b.b)) < reach + 4.0) return;  // bloqué par une barricade
  larryPos_ = next;
  for (Wall& w : walls_) {  // ses murs le suivent
    w.a += step;
    w.b += step;
  }
  ai_.setPosition(larryPos_);
}

void Game::simulate(double dt, Vec2 accel) {
  moveLarry(dt);
  const std::vector<Wall> solid = solidWalls();
  ai_.think(ball_, accel, solid, dt);  // Larry observe et prévoit avant d'agir
  trailTimer_ -= dt;
  if (trailTimer_ <= 0.0) {  // trajet de Bobby, pour apprendre des parties
    trail_.push_back(ball_.pos);
    trailTimer_ = RunRecord::kTrailStep;
  }

  accumulator_ += dt;
  while (accumulator_ >= params_.step && phase_ == GamePhase::Playing) {
    accumulator_ -= params_.step;
    const double h = params_.step;

    for (const WallContact& c : stepBall(ball_, accel, h, solid, params_)) {
      // Un pic tue même à faible vitesse : on joue toujours son bruit.
      if (c.impactSpeed >= kMinHitSpeed || c.type == WallType::Spiked) {
        GameEvent hit{GameEvent::Kind::WallHit};
        hit.wall = c.type;
        hit.strength = c.impactSpeed;
        emit(hit);
      }
      if (c.type == WallType::Spiked) {
        lose("Bobby s'est empale sur un mur a pics");
        return;
      }
    }

    // Larry : écrasé si Bobby arrive assez vite, sinon Bobby rebondit dessus.
    const double reach = ball_.radius + params_.larryRadius;
    const Vec2 rel = ball_.pos - larryPos_;
    const double dist = cv::norm(rel);
    if (dist < reach) {
      if (cv::norm(ball_.vel) >= params_.killSpeed) {
        crushLarry();
        return;
      }
      Vec2 n = dist > 1e-9 ? rel / dist : Vec2(1, 0);
      ball_.pos = larryPos_ + n * reach;
      double vn = ball_.vel.dot(n);
      if (vn < 0) {
        ball_.vel -= 1.6 * vn * n;
        if (-vn >= kMinHitSpeed) {
          GameEvent bump{GameEvent::Kind::LarryBump};
          bump.strength = -vn;
          emit(bump);
        }
      }
    }

    if (offSheet(ball_, sheet_)) {  // filet de sécurité : l'enceinte l'empêche normalement
      lose("Bobby est tombe de la feuille");
      return;
    }

    // Boules de feu : lancées par-dessus l'hexagone, éteintes par l'enceinte et les barricades.
    for (size_t i = 0; i < fireballs_.size();) {
      Fireball& f = fireballs_[i];
      f.pos += f.vel * h;
      f.age += h;
      if (cv::norm(f.pos - ball_.pos) < f.radius + ball_.radius) {
        if (!inSafeCorner(ball_.pos, sheet_)) {
          lose("Bobby a pris une boule de feu");
          return;
        }
        emit({GameEvent::Kind::FireballOut});  // coin refuge : la boule de feu s'éteint sur Bobby
        fireballs_.erase(fireballs_.begin() + long(i));
        continue;
      }
      bool hitWall = false;
      for (const std::vector<Wall>* set : {&barricades_, &borders_})
        for (const Wall& w : *set)
          hitWall = hitWall || cv::norm(f.pos - closestOnSegment(f.pos, w.a, w.b)) < f.radius + params_.wallThickness / 2;
      if (hitWall || f.age > 4.0) {
        if (hitWall) emit({GameEvent::Kind::FireballOut});
        fireballs_.erase(fireballs_.begin() + long(i));
      } else {
        ++i;
      }
    }
  }
  if (phase_ != GamePhase::Playing) return;

  // Murs de l'hexagone : à intervalle régulier, et par réflexe quand Bobby fonce sur Larry, ou
  // quand Larry PRÉVOIT qu'il va arriver (trajectoire simulée).
  const LarryThoughts& th = ai_.thoughts();
  sinceBuild_ += dt;
  sinceReact_ += dt;
  sinceBarricade_ += dt;
  sinceFireball_ += dt;
  const Vec2 rel = ball_.pos - larryPos_;
  const bool charging = cv::norm(rel) < config_.reactRadius && ball_.vel.dot(-rel) > 0;
  const bool foreseen = th.timeToFortress >= 0 && th.timeToFortress < 0.35 && th.threat > 0.3;
  if (sinceBuild_ >= config_.buildPeriod) {
    buildWall();
  } else if (config_.reactRadius > 0 && sinceReact_ >= config_.reactCooldown && (charging || foreseen)) {
    buildWall();
    sinceReact_ = 0.0;
  }
  if (phase_ != GamePhase::Playing) return;

  if (config_.maxBarricades > 0 && sinceBarricade_ >= config_.barricadePeriod) buildBarricade();
  if (config_.fireballPeriod > 0 && sinceFireball_ >= config_.fireballPeriod) throwFireball(accel);
}

void Game::buildWall() {
  sinceBuild_ = 0.0;
  const double clearance = ball_.radius + params_.wallThickness / 2.0 + 2.0;
  int slot = ai_.chooseSlot(ball_, walls_, clearance);
  if (slot < 0) return;  // Bobby bloque le seul côté libre : Larry attend

  std::uniform_real_distribution<double> u(0.0, 1.0);
  const WallType type = ai_.chooseType(config_, u(rng_));
  walls_.push_back(builder_.makeWall(slot, type, larryPos_));
  buildAnim_ = 0.6;
  GameEvent built{GameEvent::Kind::WallBuilt};
  built.wall = type;
  emit(built);

  if (int(walls_.size()) >= LarryBuilder::kSlots) lose("Larry s'est enferme derriere 6 murs : il est protege");
}

void Game::buildBarricade() {
  Wall w;
  if (!ai_.planBarricade(ball_, solidWalls(), w)) {
    sinceBarricade_ = config_.barricadePeriod - 1.0;  // rien d'utile pour l'instant : on réessaie dans 1 s
    return;
  }
  sinceBarricade_ = 0.0;
  if (int(barricades_.size()) >= config_.maxBarricades) barricades_.erase(barricades_.begin());  // la plus vieille s'écroule
  // Les barricades ne sont jamais à pics : elles bloquent, elles ne tuent pas.
  std::uniform_real_distribution<double> u(0.0, 1.0);
  w.type = u(rng_) < config_.bouncyChance ? WallType::Bouncy : WallType::Normal;
  barricades_.push_back(w);
  buildAnim_ = 0.6;
  GameEvent built{GameEvent::Kind::WallBuilt};
  built.wall = w.type;
  emit(built);
}

void Game::throwFireball(Vec2 accel) {
  // Bobby collé à l'hexagone (trop près pour viser) ou à l'abri dans un coin : Larry attend
  // qu'il en sorte pour tirer.
  if (cv::norm(ball_.pos - larryPos_) < params_.fortressRadius + ball_.radius + 15.0) return;
  if (inSafeCorner(ball_.pos, sheet_)) return;
  sinceFireball_ = 0.0;
  std::uniform_real_distribution<double> u(-1.0, 1.0);
  Fireball f;
  f.target = ai_.aimFireball(ball_, accel, solidWalls(), config_.fireballSpeed, u(rng_));
  const Vec2 dir = f.target - larryPos_;
  const double d = cv::norm(dir);
  f.vel = (d > 1e-9 ? dir / d : Vec2(1, 0)) * config_.fireballSpeed;
  f.pos = larryPos_;
  fireballs_.push_back(f);
  buildAnim_ = 0.4;  // Larry lève les bras pour lancer
  emit({GameEvent::Kind::FireballThrown});
}

void Game::lose(const std::string& why) {
  lostReason_ = why;
  ai_.onLevelEnd(false, phaseTime_);
  finishRun(false, why);
  fireballs_.clear();
  setPhase(GamePhase::Lost);
  emit({GameEvent::Kind::Lost});
}

void Game::crushLarry() {
  // Taches de sang autour de Larry, projetées dans la direction du choc.
  ai_.onLevelEnd(true, phaseTime_);
  finishRun(true, "");
  fireballs_.clear();
  std::uniform_real_distribution<double> ang(-1.2, 1.2), dist(3.0, 20.0), rad(1.5, 5.5);
  double dir = std::atan2(ball_.vel[1], ball_.vel[0]);
  splats_.clear();
  splats_.push_back({larryPos_, 8.5});
  for (int i = 0; i < 14; ++i) {
    double a = dir + ang(rng_), d = dist(rng_);
    splats_.push_back({larryPos_ + Vec2(d * std::cos(a), d * std::sin(a)), rad(rng_)});
  }
  setPhase(GamePhase::LarryCrushed);
  emit({GameEvent::Kind::LarryCrushed});
}

}  // namespace reva

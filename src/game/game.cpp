#include "game/game.hpp"

#include "game/physics.hpp"

#include <algorithm>
#include <cmath>

Game::Game(const PhysicsParams& p, cv::Size2d sheet, unsigned seed)
    : params_(p), sheet_(sheet), rng_(seed) {
  // Enceinte : 4 murs le long des bords, face extérieure au ras de la feuille.
  const double x = sheet_.width / 2.0 - p.wallThickness / 2.0, y = sheet_.height / 2.0 - p.wallThickness / 2.0;
  const Vec2 corners[4] = {Vec2(-x, y), Vec2(x, y), Vec2(x, -y), Vec2(-x, -y)};
  for (int i = 0; i < 4; ++i) {
    Wall w;
    w.a = corners[i];
    w.b = corners[(i + 1) % 4];
    w.type = WallType::Border;
    w.age = 1e9;  // déjà construit
    borders_.push_back(w);
  }
  startLevel(1);
}

void Game::setPhase(GamePhase p) {
  phase_ = p;
  phaseTime_ = 0.0;
}

void Game::startLevel(int level) { startLevel(levelConfig(level)); }

void Game::startLevel(const LevelConfig& config) {
  config_ = config;
  walls_.clear();
  splats_.clear();
  lostReason_.clear();
  // Bobby part d'un coin, Evil Larry du coin opposé.
  ball_ = Ball();
  ball_.pos = Vec2(-0.37 * sheet_.width, 0.30 * sheet_.height);
  evil_ = Vec2(0.37 * sheet_.width, -0.30 * sheet_.height);
  accumulator_ = sinceBuild_ = sinceReact_ = buildAnim_ = 0.0;
  sinceReact_ = config_.reactCooldown;  // le premier mur réflexe est possible tout de suite
  setPhase(GamePhase::Ready);
}

void Game::update(double dt, Vec2 accel, bool havePose) {
  dt = std::clamp(dt, 0.0, 0.1);  // une image très en retard ne doit pas téléporter Bobby

  // Larry penche doucement du côté où la feuille penche.
  Vec2 target = accel / std::max(1.0, params_.gravity);
  double a = 1.0 - std::exp(-6.0 * dt);
  lean_ += a * (target - lean_);
  for (Wall& w : walls_) w.age += dt;
  buildAnim_ = std::max(0.0, buildAnim_ - dt);

  switch (phase_) {
    case GamePhase::Ready:
      if (!havePose) return;  // on attend la feuille pour calibrer la position "à plat"
      phaseTime_ += dt;
      if (phaseTime_ >= kReadyTime) setPhase(GamePhase::Playing);
      return;
    case GamePhase::Playing:
      if (!havePose) return;  // feuille perdue : le jeu se fige
      phaseTime_ += dt;
      simulate(dt, accel);
      return;
    case GamePhase::LarryCrushed:
      phaseTime_ += dt;
      if (phaseTime_ >= kCrushedTime) {
        if (config_.number < kLevelCount) startLevel(config_.number + 1);
        else setPhase(GamePhase::Victory);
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

void Game::simulate(double dt, Vec2 accel) {
  std::vector<Wall> solid = walls_;  // murs de Larry + enceinte
  solid.insert(solid.end(), borders_.begin(), borders_.end());
  accumulator_ += dt;
  while (accumulator_ >= params_.step && phase_ == GamePhase::Playing) {
    accumulator_ -= params_.step;
    const double h = params_.step;

    for (const WallContact& c : stepBall(ball_, accel, h, solid, params_)) {
      if (c.type == WallType::Spiked) {
        lose("Bobby s'est empale sur un mur a pics");
        return;
      }
    }

    // Larry (à l'origine) : écrasé si Bobby arrive assez vite, sinon Bobby rebondit dessus.
    const double reach = ball_.radius + params_.larryRadius;
    const double dist = cv::norm(ball_.pos);
    if (dist < reach) {
      if (cv::norm(ball_.vel) >= params_.killSpeed) {
        crushLarry();
        return;
      }
      Vec2 n = dist > 1e-9 ? ball_.pos / dist : Vec2(1, 0);
      ball_.pos = n * reach;
      double vn = ball_.vel.dot(n);
      if (vn < 0) ball_.vel -= 1.6 * vn * n;
    }

    if (offSheet(ball_, sheet_)) {  // filet de sécurité : l'enceinte l'empêche normalement
      lose("Bobby est tombe de la feuille");
      return;
    }

    if (config_.evilLarry) {
      Vec2 toBall = ball_.pos - evil_;
      double d = cv::norm(toBall);
      if (d > 1e-9) evil_ += toBall / d * std::min(d, config_.evilSpeed * h);
      if (d < reach) {
        lose("Evil Larry a eu sa REVANCHE");
        return;
      }
    }
  }

  // Construction des murs : à intervalle régulier, et par réflexe quand Bobby fonce sur Larry.
  sinceBuild_ += dt;
  sinceReact_ += dt;
  if (sinceBuild_ >= config_.buildPeriod) {
    buildWall();
  } else if (config_.reactRadius > 0 && sinceReact_ >= config_.reactCooldown &&
             cv::norm(ball_.pos) < config_.reactRadius && ball_.vel.dot(-ball_.pos) > 0) {
    buildWall();
    sinceReact_ = 0.0;
  }
}

void Game::buildWall() {
  sinceBuild_ = 0.0;
  const double clearance = ball_.radius + params_.wallThickness / 2.0 + 2.0;
  int slot = builder_.chooseSlot(ball_, walls_, clearance);
  if (slot < 0) return;  // Bobby bloque le seul côté libre : Larry attend

  std::uniform_real_distribution<double> u(0.0, 1.0);
  double r = u(rng_);
  WallType type = WallType::Normal;
  if (r < config_.spikedChance) type = WallType::Spiked;
  else if (r < config_.spikedChance + config_.bouncyChance) type = WallType::Bouncy;
  walls_.push_back(builder_.makeWall(slot, type));
  buildAnim_ = 0.6;

  if (int(walls_.size()) >= LarryBuilder::kSlots) lose("Larry s'est enferme derriere 6 murs : il est protege");
}

void Game::lose(const std::string& why) {
  lostReason_ = why;
  setPhase(GamePhase::Lost);
}

void Game::crushLarry() {
  // Taches de sang autour de Larry, projetées dans la direction du choc.
  std::uniform_real_distribution<double> ang(-1.2, 1.2), dist(4.0, 30.0), rad(2.5, 9.0);
  double dir = std::atan2(ball_.vel[1], ball_.vel[0]);
  splats_.clear();
  splats_.push_back({Vec2(0, 0), 14.0});
  for (int i = 0; i < 14; ++i) {
    double a = dir + ang(rng_), d = dist(rng_);
    splats_.push_back({Vec2(d * std::cos(a), d * std::sin(a)), rad(rng_)});
  }
  setPhase(GamePhase::LarryCrushed);
}

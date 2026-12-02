#ifndef GAME_GAME_HPP
#define GAME_GAME_HPP

#include "game/game_types.hpp"
#include "game/larry_builder.hpp"

#include <random>
#include <string>
#include <vector>

enum class GamePhase {
  Ready,         ///< compte à rebours : le joueur tient la feuille dans sa position "à plat"
  Playing,
  LarryCrushed,  ///< Larry écrasé : niveau suivant après une courte pause
  Lost,          ///< Bobby est mort ou Larry est enfermé : le niveau recommence
  Victory,       ///< les 3 niveaux sont finis : la partie recommence au niveau 1
};

/// Tache de sang laissée par Larry (dans le plan de la feuille).
struct Splat {
  Vec2 pos;
  double radius;
};

/// Règles du jeu "Bobby the evil ball". Ne dépend ni de la caméra ni de l'affichage :
/// on lui donne le temps écoulé et la gravité dans le plan de la feuille.
class Game {
 public:
  static constexpr double kReadyTime = 3.0;
  static constexpr double kCrushedTime = 2.5;
  static constexpr double kLostTime = 3.0;
  static constexpr double kVictoryTime = 5.0;

  explicit Game(const PhysicsParams& p = PhysicsParams(), cv::Size2d sheet = cv::Size2d(297, 210),
                unsigned seed = 42);

  /// (Re)démarre un niveau (1..3) en phase Ready.
  void startLevel(int level);
  /// Démarre un niveau aux réglages personnalisés (tests, niveaux maison).
  void startLevel(const LevelConfig& config);

  /// Avance la partie de `dt` secondes. `accel` : gravité dans le plan de la feuille (mm/s²).
  /// `havePose` : la feuille est suivie. Sinon, le jeu se fige (Ready et Playing).
  void update(double dt, Vec2 accel, bool havePose = true);

  GamePhase phase() const { return phase_; }
  double phaseTime() const { return phaseTime_; }
  int level() const { return config_.number; }
  const LevelConfig& config() const { return config_; }
  const PhysicsParams& physics() const { return params_; }
  cv::Size2d sheet() const { return sheet_; }

  const Ball& ball() const { return ball_; }
  const std::vector<Wall>& walls() const { return walls_; }      ///< murs de Larry (6 = perdu)
  const std::vector<Wall>& borders() const { return borders_; }  ///< enceinte au bord de la feuille
  const std::vector<Splat>& splats() const { return splats_; }
  bool evilActive() const { return config_.evilLarry; }
  Vec2 evilPos() const { return evil_; }
  Vec2 larryLean() const { return lean_; }        ///< penchement de Larry (suit l'inclinaison)
  double buildAnim() const { return buildAnim_; }  ///< > 0 pendant que Larry pose un mur
  double nextWallIn() const { return config_.buildPeriod - sinceBuild_; }
  const std::string& lostReason() const { return lostReason_; }

 private:
  void setPhase(GamePhase p);
  void simulate(double dt, Vec2 accel);
  void buildWall();
  void lose(const std::string& why);
  void crushLarry();

  PhysicsParams params_;
  cv::Size2d sheet_;
  LarryBuilder builder_;
  std::mt19937 rng_;

  LevelConfig config_;
  GamePhase phase_ = GamePhase::Ready;
  double phaseTime_ = 0.0;
  double accumulator_ = 0.0;  ///< temps pas encore simulé (pas fixe)
  double sinceBuild_ = 0.0, sinceReact_ = 0.0;
  double buildAnim_ = 0.0;

  Ball ball_;
  std::vector<Wall> walls_;
  std::vector<Wall> borders_;
  std::vector<Splat> splats_;
  Vec2 evil_, lean_;
  std::string lostReason_;
};

#endif

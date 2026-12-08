#ifndef GAME_GAME_HPP
#define GAME_GAME_HPP

#include "game/game_types.hpp"
#include "game/larry_ai.hpp"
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

/// Ce qui vient de se passer dans la partie, pour le son (ou tout autre retour au joueur).
struct GameEvent {
  enum class Kind {
    LevelStart,    ///< un niveau commence (`level`, `retry` = on le recommence après une défaite)
    WallHit,       ///< Bobby cogne un mur (`wall` = matériau, `strength` = vitesse du choc en mm/s)
    LarryBump,     ///< Bobby rebondit sur Larry sans l'écraser
    WallBuilt,     ///< Larry pose un mur (`wall`) : sur son hexagone ou en barricade
    FireballThrown,  ///< Larry lance une boule de feu
    FireballOut,     ///< une boule de feu s'éteint contre un mur
    LarryCrushed,
    Lost,
    Victory,
  };
  Kind kind;
  WallType wall = WallType::Normal;
  double strength = 0.0;
  int level = 0;
  bool retry = false;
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
  const std::vector<Wall>& barricades() const { return barricades_; }  ///< murs posés sur le chemin de Bobby
  const std::vector<Fireball>& fireballs() const { return fireballs_; }
  const std::vector<Splat>& splats() const { return splats_; }
  const LarryThoughts& larryThoughts() const { return ai_.thoughts(); }
  /// Niveau du joueur estimé par Larry (-1 .. +1) : Larry s'y adapte au niveau suivant.
  double playerSkill() const { return ai_.skill(); }
  LarryAI& ai() { return ai_; }
  Vec2 larryLean() const { return lean_; }        ///< penchement de Larry (suit l'inclinaison)
  double buildAnim() const { return buildAnim_; }  ///< > 0 pendant que Larry pose un mur
  double nextWallIn() const { return config_.buildPeriod - sinceBuild_; }
  const std::string& lostReason() const { return lostReason_; }

  /// Événements survenus depuis le dernier appel (la liste est vidée).
  std::vector<GameEvent> takeEvents();

  /// En dessous de cette vitesse (mm/s), un contact avec un mur est un frottement, pas un choc.
  static constexpr double kMinHitSpeed = 30.0;

 private:
  void emit(GameEvent e) { events_.push_back(e); }
  void setPhase(GamePhase p);
  void simulate(double dt, Vec2 accel);
  void buildWall();
  void buildBarricade();
  void throwFireball(Vec2 accel);
  /// Murs contre lesquels Bobby roule : hexagone de Larry + barricades + enceinte.
  std::vector<Wall> solidWalls() const;
  void lose(const std::string& why);
  void crushLarry();

  PhysicsParams params_;
  cv::Size2d sheet_;
  LarryBuilder builder_;
  LarryAI ai_;
  std::mt19937 rng_;

  LevelConfig config_;
  GamePhase phase_ = GamePhase::Ready;
  double phaseTime_ = 0.0;
  double accumulator_ = 0.0;  ///< temps pas encore simulé (pas fixe)
  double sinceBuild_ = 0.0, sinceReact_ = 0.0, sinceBarricade_ = 0.0, sinceFireball_ = 0.0;
  double buildAnim_ = 0.0;

  Ball ball_;
  std::vector<Wall> walls_;
  std::vector<Wall> barricades_;
  std::vector<Wall> borders_;
  std::vector<Fireball> fireballs_;
  std::vector<Splat> splats_;
  Vec2 lean_;
  std::string lostReason_;
  std::vector<GameEvent> events_;
  bool started_ = false;  ///< un niveau a déjà été lancé (pour distinguer un nouveau niveau d'un essai)
};

#endif

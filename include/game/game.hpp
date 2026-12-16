#ifndef GAME_GAME_HPP
#define GAME_GAME_HPP

#include "game/game_types.hpp"
#include "game/larry_ai.hpp"
#include "game/larry_builder.hpp"

#include <random>
#include <string>
#include <vector>

namespace reva {

enum class GamePhase {
  Ready,         ///< compte à rebours : le joueur tient la feuille dans sa position "à plat"
  Playing,
  LarryCrushed,  ///< Larry écrasé : niveau suivant après une courte pause
  Lost,          ///< Bobby est mort ou Larry est enfermé : le niveau recommence
  Victory,       ///< tous les niveaux sont finis : la partie recommence au niveau 1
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

/// Une partie jouée (un essai d'un niveau), pour apprendre des joueurs.
struct RunRecord {
  int level = 1;
  bool won = false;        ///< Larry écrasé
  double time = 0.0;       ///< durée de jeu (s)
  std::vector<Vec2> trail; ///< positions de Bobby, toutes les kTrailStep s
  std::string cause;       ///< raison de la défaite (vide si gagné)
  static constexpr double kTrailStep = 0.1;
};

/// Règles du jeu "Bobby the evil ball". Ne dépend ni de la caméra ni de l'affichage :
/// on lui donne le temps écoulé et la gravité dans le plan de la feuille.
class Game {
 public:
  static constexpr double kReadyTime = 3.0;
  static constexpr double kCrushedTime = 2.5;
  static constexpr double kLostTime = 3.0;
  static constexpr double kVictoryTime = 5.0;
  static constexpr double kResumeTime = 2.0;  ///< reprise après avoir retrouvé la feuille

  explicit Game(const PhysicsParams& p = PhysicsParams(), cv::Size2d sheet = cv::Size2d(297, 210),
                unsigned seed = 42);

  /// (Re)démarre un niveau (1..kLevelCount) en phase Ready.
  void startLevel(int level);
  /// Démarre un niveau aux réglages personnalisés (tests, niveaux maison).
  void startLevel(const LevelConfig& config);

  /// Avance la partie de `dt` secondes. `accel` : gravité dans le plan de la feuille (mm/s²).
  /// `havePose` : la feuille est suivie. Sinon, le jeu se fige (Ready et Playing).
  void update(double dt, Vec2 accel, bool havePose = true);

  /// La feuille vient d'être retrouvée (peut-être tenue autrement) : en cours de partie, tout se
  /// fige le temps d'un court compte à rebours, pendant lequel on recalibre la position « à plat ».
  void holdForRecalibration();
  /// Secondes avant la reprise (0 = pas de reprise en cours).
  double resumeIn() const { return resumeIn_; }
  /// La position « à plat » doit être recalibrée en ce moment (compte à rebours ou reprise).
  bool calibrating() const { return phase_ == GamePhase::Ready || resumeIn_ > 0; }

  GamePhase phase() const { return phase_; }
  double phaseTime() const { return phaseTime_; }
  int level() const { return config_.number; }
  const LevelConfig& config() const { return config_; }
  const PhysicsParams& physics() const { return params_; }
  /// Nouveaux paramètres physiques (réglages du joueur) : effet immédiat sur la boule, les murs
  /// d'enceinte suivent au prochain niveau.
  void setPhysics(const PhysicsParams& p) { params_ = p; }
  cv::Size2d sheet() const { return sheet_; }

  const Ball& ball() const { return ball_; }
  const std::vector<Wall>& walls() const { return walls_; }      ///< murs de Larry (6 = perdu)
  const std::vector<Wall>& borders() const { return borders_; }  ///< enceinte au bord de la feuille
  /// Où est Larry : à l'origine, sauf aux niveaux où il se déplace (avec ses murs).
  Vec2 larryPosition() const { return larryPos_; }
  /// Enceinte : 4 murs au bord de la feuille. `spiked` : à pics, sauf près du coin de départ.
  static std::vector<Wall> makeBorders(cv::Size2d sheet, const PhysicsParams& p, bool spiked);
  /// Plus grande distance de Larry à un point de ses murs (hexagone + épaisseur).
  double fortressReach() const;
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
  /// Partie qui vient de se terminer (victoire ou défaite), une seule fois ; faux sinon.
  bool takeFinishedRun(RunRecord& out);
  /// Position de départ de Bobby (dans le coin refuge en haut à gauche).
  Vec2 startPosition() const;

  /// En dessous de cette vitesse (mm/s), un contact avec un mur est un frottement, pas un choc.
  static constexpr double kMinHitSpeed = 30.0;

 private:
  void emit(GameEvent e) { events_.push_back(e); }
  void setPhase(GamePhase p);
  void simulate(double dt, Vec2 accel);
  void buildWall();
  void buildBarricade();
  void throwFireball(Vec2 accel);
  void moveLarry(double dt);
  /// Murs contre lesquels Bobby roule : hexagone de Larry + barricades + enceinte.
  std::vector<Wall> solidWalls() const;
  void lose(const std::string& why);
  void crushLarry();
  void finishRun(bool won, const std::string& cause);

  PhysicsParams params_;
  cv::Size2d sheet_;
  LarryBuilder builder_;
  LarryAI ai_;
  std::mt19937 rng_;

  LevelConfig config_;
  GamePhase phase_ = GamePhase::Ready;
  double phaseTime_ = 0.0;
  double resumeIn_ = 0.0;
  double accumulator_ = 0.0;  ///< temps pas encore simulé (pas fixe)
  double sinceBuild_ = 0.0, sinceReact_ = 0.0, sinceBarricade_ = 0.0, sinceFireball_ = 0.0;
  double buildAnim_ = 0.0;

  Ball ball_;
  std::vector<Wall> walls_;
  std::vector<Wall> barricades_;
  std::vector<Wall> borders_;
  std::vector<Fireball> fireballs_;
  std::vector<Splat> splats_;
  Vec2 larryPos_{0, 0}, larryDest_{0, 0};
  double destTimer_ = 0.0;  ///< avant que Larry choisisse à nouveau où aller
  Vec2 lean_;
  std::string lostReason_;
  std::vector<GameEvent> events_;
  std::vector<Vec2> trail_;  ///< trajet de Bobby pendant l'essai en cours
  double trailTimer_ = 0.0;
  RunRecord finished_;
  bool haveFinished_ = false;
  bool started_ = false;  ///< un niveau a déjà été lancé (pour distinguer un nouveau niveau d'un essai)
};

}  // namespace reva

#endif

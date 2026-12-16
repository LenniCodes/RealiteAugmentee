#ifndef GAME_LARRY_AI_HPP
#define GAME_LARRY_AI_HPP

#include "game/game_types.hpp"

#include <array>
#include <functional>
#include <vector>

// ---------------------------------------------------------------------------------------------
// Outils de l'IA de Larry (sans état, testables à part)
// ---------------------------------------------------------------------------------------------

namespace reva {

/// Plus court chemin de `from` à `to` sur la feuille (A* sur une grille de `cell` mm, 8 voisins).
/// Une case est bloquée si son centre est à moins de `clearance` mm d'un mur : on cherche donc un
/// chemin où Bobby passe vraiment. Vide si aucun chemin n'existe.
/// `costFactor` (facultatif, >= 0,3) : coût d'un mm à cet endroit (1 = normal) ; sert à suivre ce
/// que les joueurs ont appris (chemins gagnants moins chers, endroits mortels plus chers).
using CostMap = std::function<double(Vec2)>;
std::vector<Vec2> findPath(Vec2 from, Vec2 to, const std::vector<Wall>& walls, cv::Size2d sheet, double clearance,
                           double cell = 5.0, const CostMap& costFactor = {});
double pathLength(const std::vector<Vec2>& path);

/// Trajectoire prévue de Bobby pendant `horizon` s, si l'inclinaison actuelle (`accel`) ne change
/// pas : on fait tourner le vrai moteur physique en avance (rebonds sur les murs compris).
/// Un point toutes les `sample` s, en commençant par la position actuelle.
std::vector<Vec2> predictTrajectory(const Ball& ball, Vec2 accel, const std::vector<Wall>& walls,
                                    const PhysicsParams& p, double horizon, double sample = 1.0 / 30.0);

/// Tir avec anticipation : premier point de la trajectoire prévue que le projectile (parti de
/// `from` à `speed` mm/s) peut atteindre en même temps que Bobby. Faux si aucun.
bool leadTarget(Vec2 from, double speed, const std::vector<Vec2>& predicted, double sample, Vec2& aim);

// ---------------------------------------------------------------------------------------------
// Le cerveau de Larry
// ---------------------------------------------------------------------------------------------

/// Ce que Larry a en tête (affiché avec la touche 'a', vérifié par les tests).
struct LarryThoughts {
  std::vector<Vec2> predicted;   ///< trajectoire prévue de Bobby
  std::vector<Vec2> path;        ///< plus court chemin de Bobby jusqu'à Larry (A*)
  double threat = 0.0;           ///< 0 = tranquille ... 1 = Bobby va arriver vite sur l'hexagone
  double timeToFortress = -1.0;  ///< dans combien de s Bobby atteint l'hexagone (-1 = pas prévu)
  double approachAngle = 0.0;    ///< direction (vue de Larry) par où Bobby va arriver
  bool haveAim = false;
  Vec2 aim;                      ///< dernier point visé par une boule de feu
  bool haveDestination = false;
  Vec2 destination;              ///< où Larry se rend (niveaux 5 et 6)
};

/// IA de Larry. Quatre idées :
///  1. Anticipation : il prévoit la trajectoire de Bobby (moteur physique) et construit du côté
///     par où Bobby VA arriver, pas du côté où il est.
///  2. Planification : il calcule le plus court chemin de Bobby jusqu'à lui (A*) et pose des
///     barricades là où elles rallongent le plus ce chemin, sans jamais l'enfermer.
///  3. Mémoire : il retient par où le joueur attaque d'habitude et renforce ces côtés.
///  4. Adaptation : il évalue le niveau du joueur (victoires rapides, défaites) et ajuste son
///     rythme, sa portée de prévision et la précision de ses tirs.
class LarryAI {
 public:
  LarryAI(const PhysicsParams& p, cv::Size2d sheet);

  // --- Adaptation au joueur
  /// Fin d'un niveau : gagné (Larry écrasé) ou perdu, après `playTime` s de jeu.
  void onLevelEnd(bool won, double playTime);
  /// Niveau estimé du joueur : -1 (débutant) ... +1 (très fort). 0 au départ.
  double skill() const { return skill_; }
  void setSkill(double s);
  /// Réglages du niveau ajustés au joueur : plus rapide et plus précis contre un bon joueur.
  LevelConfig adapt(const LevelConfig& base) const;
  /// Jusqu'où (s) Larry prévoit la trajectoire de Bobby.
  double horizon() const { return 0.8 + 0.4 * skill_; }

  // --- Observation (à chaque image)
  void think(const Ball& ball, Vec2 accel, const std::vector<Wall>& solid, double dt);
  const LarryThoughts& thoughts() const { return thoughts_; }

  // --- Décisions
  /// Côté de l'hexagone à construire (-1 si aucun ne convient). Ne recouvre jamais Bobby.
  int chooseSlot(const Ball& ball, const std::vector<Wall>& fortress, double clearance) const;
  /// Matériau du mur : à pics si Bobby fonce sur Larry (il va s'empaler), trampoline s'il est
  /// loin ou lent (pour l'éjecter). `r` : tirage uniforme dans [0, 1[ ; les chances du niveau
  /// restent la base.
  WallType chooseType(const LevelConfig& c, double r) const;
  /// Barricade sur le chemin de Bobby, choisie pour rallonger le plus son chemin, sans le couper.
  bool planBarricade(const Ball& ball, const std::vector<Wall>& solid, Wall& out) const;
  /// Point visé par une boule de feu lancée depuis Larry à `speed` mm/s. `noise` dans [-1, 1] :
  /// erreur de visée, d'autant plus petite que le joueur est fort.
  Vec2 aimFireball(const Ball& ball, Vec2 accel, const std::vector<Wall>& solid, double speed, double noise);

  /// Mémoire des attaques : poids (0..1) de la direction `angle` (vue de Larry).
  double attackWeight(double angle) const;
  void forgetAttacks() { attacks_.fill(0.0); }

  static constexpr int kBins = 12;
  /// Mémoire brute (sauvegardée entre deux sessions : Larry se souvient du joueur).
  const std::array<double, kBins>& attacks() const { return attacks_; }
  void setAttacks(const std::array<double, kBins>& a) { attacks_ = a; }
  /// Habitudes des joueurs apprises sur les parties passées (coût d'un endroit, 1 = normal) :
  /// Larry s'en sert pour prévoir par où Bobby va passer, et y poser ses barricades.
  void setRouteCost(CostMap c) { routeCost_ = std::move(c); }

  // --- Déplacement (niveaux 5 et 6)
  /// Où est Larry (origine au départ). Toutes les décisions se font autour de ce point.
  void setPosition(Vec2 p) { home_ = p; }
  void clearDestination() { thoughts_.haveDestination = false; }
  Vec2 position() const { return home_; }
  /// Endroit où Larry a intérêt à aller : le plus « cher » à atteindre pour Bobby d'après les
  /// habitudes apprises des joueurs (chemins gagnants bon marché, pièges chers), loin des
  /// directions d'attaque favorites du joueur, sans trop s'éloigner d'où il est.
  /// Son hexagone ne doit toucher ni les `barricades` ni l'enceinte (`borders`).
  Vec2 chooseDestination(const Ball& ball, const std::vector<Wall>& barricades, const std::vector<Wall>& borders);

 private:
  PhysicsParams params_;
  cv::Size2d sheet_;
  Vec2 home_{0, 0};
  double skill_ = 0.0;
  std::array<double, kBins> attacks_{};
  double pathTimer_ = 0.0;
  CostMap routeCost_;
  LarryThoughts thoughts_;
};

}  // namespace reva

#endif

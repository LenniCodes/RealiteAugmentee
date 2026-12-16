#ifndef GAME_PLAY_LEARNING_HPP
#define GAME_PLAY_LEARNING_HPP

#include "game/game.hpp"
#include "game/larry_ai.hpp"

#include <array>
#include <string>
#include <vector>

namespace reva {

/// Apprentissage à partir des parties des joueurs (enregistrées sur disque, de session en session).
///
/// Pour chaque niveau, la feuille est découpée en cases de 10 mm. Chaque partie, gagnée OU perdue,
/// met à jour trois cartes :
///  - passages : par où Bobby est passé (une fois par partie et par case : rester sur place ne
///    compte pas plus que passer) ;
///  - passages gagnants : idem pour les parties gagnées, pondérées par la rapidité de la victoire ;
///  - morts : où Bobby a été tué (boule de feu, pics).
/// Les vieilles parties s'effacent peu à peu (chaque nouvelle partie du niveau compte 5 % de plus
/// que les précédentes) : l'apprentissage suit les progrès du joueur et ceux de Larry.
///
/// Coût d'une case (multiplie la longueur des pas de l'A*) :
///  - taux de victoire des parties passées par là, comparé au taux du niveau (estimation
///    prudente : peu de passages -> proche de la moyenne) ;
///  - part des victoires qui y passent : un chemin gagnant éprouvé attire ;
///  - taux de mort par passage : un piège repousse ;
///  - coins refuges un peu moins chers.
/// Un A* sur ce coût donne le chemin conseillé au joueur avant chaque niveau. Larry utilise la
/// même carte pour prévoir par où le joueur passera, et ce qu'il a retenu de ses attaques
/// (mémoire et niveau du joueur) est sauvegardé avec.
class PlayLearner {
 public:
  explicit PlayLearner(cv::Size2d sheet = cv::Size2d(297, 210), double cell = 10.0);

  /// Poids d'une partie par rapport à la suivante : 0,95 -> une partie de 14 parties plus tôt
  /// ne compte plus que pour moitié.
  static constexpr double kForget = 0.95;

  /// Apprend d'une partie terminée.
  void record(const RunRecord& run);

  /// Parties jouées / gagnées sur ce niveau (toutes, sans oubli).
  int runs(int level) const;
  int wins(int level) const;

  /// Coût d'un endroit appris pour ce niveau (1 = normal ; < 1 chemin gagnant ; > 1 dangereux).
  double cost(int level, Vec2 p) const;
  CostMap costMap(int level) const;

  /// Chemin conseillé de `start` jusqu'à Larry (origine) pour ce niveau.
  std::vector<Vec2> advisedPath(int level, Vec2 start, const std::vector<Wall>& walls, double clearance) const;

  // --- Ce que Larry a retenu du joueur (sauvegardé avec le reste)
  std::array<double, LarryAI::kBins> larryMemory{};
  double larrySkill = 0.0;

  /// Lecture / écriture (YAML OpenCV). load() garde l'état vide si le fichier manque ou ne
  /// correspond pas (autre taille de grille). Un fichier de l'ancienne version (cartes
  /// « bonnes / mauvaises cases ») garde la mémoire de Larry mais pas les cartes, et une copie
  /// <fichier>.v1 en est faite.
  bool load(const std::string& path);
  bool save(const std::string& path) const;
  /// Vrai si load() a trouvé l'ancienne version (cartes à réapprendre).
  bool migratedFromV1() const { return migrated_; }

 private:
  struct LevelData {
    int runs = 0, wins = 0;
    double runsW = 0, winsW = 0;  ///< parties et victoires pondérées (oubli, qualité des victoires)
    cv::Mat visits, winVisits, deaths;  ///< CV_32F, une valeur par case
  };
  LevelData& data(int level);
  const LevelData& data(int level) const;
  cv::Point cellOf(Vec2 p) const;
  /// Cases touchées par le trajet, chacune au plus une fois (max et non somme), de 0 à 1.
  cv::Mat footprint(const std::vector<Vec2>& trail) const;
  void splat(cv::Mat& m, Vec2 p, double weight, double radiusCells) const;

  cv::Size2d sheet_;
  double cell_;
  cv::Size grid_;
  std::array<LevelData, kLevelCount> levels_;
  bool migrated_ = false;
};

}  // namespace reva

#endif

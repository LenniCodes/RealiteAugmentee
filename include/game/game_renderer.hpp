#ifndef GAME_GAME_RENDERER_HPP
#define GAME_GAME_RENDERER_HPP

#include "core/types.hpp"
#include "game/game.hpp"

#include <string>

/// Affichage du jeu par-dessus l'image caméra. Tout est modélisé en 3D dans le repère de la
/// feuille (mm) puis projeté avec la pose : les objets restent "posés" sur la feuille.
class GameRenderer {
 public:
  /// `assetDir` : dossier où chercher bobby.png (sinon boule générée).
  explicit GameRenderer(const std::string& assetDir = "assets");

  /// Scène 3D : taches de sang, murs, Larry, boules de feu et Bobby, du plus loin au plus proche.
  /// `time` : horloge pour les petites animations (s).
  void drawScene(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                 const Game& game, double time) const;

  /// Bandeau, messages de phase et niveau à bulle (2D, par-dessus tout).
  void drawHud(cv::Mat& img, const Game& game, bool havePose, Vec2 accel) const;

  /// Affiche ce que pense Larry : trajectoire prévue, plus court chemin, point visé.
  void setShowThoughts(bool on) { showThoughts_ = on; }
  bool showThoughts() const { return showThoughts_; }

  /// Chemin conseillé (pointillés), montré avant le début du niveau. `games` : nombre de parties
  /// dont il a été appris (0 = simple plus court chemin).
  void setGuide(std::vector<Vec2> path, int games) {
    guide_ = std::move(path);
    guideGames_ = games;
  }

  /// Bouton « MENU » (pour le casque : on le vise avec la main ou la manette et on pince).
  static cv::Rect menuButton(cv::Size img);
  static void drawMenuButton(cv::Mat& img, bool hover);

 private:
  cv::Mat bobby_;  ///< sprite BGRA
  bool showThoughts_ = false;
  std::vector<Vec2> guide_;
  int guideGames_ = 0;
};

#endif

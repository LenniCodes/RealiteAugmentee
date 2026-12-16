#ifndef GAME_GAME_RENDERER_HPP
#define GAME_GAME_RENDERER_HPP

#include "core/types.hpp"
#include "game/game.hpp"
#include "game/mesh.hpp"

#include <memory>
#include <string>

namespace reva {

struct GlGameScene;

/// Affichage du jeu par-dessus l'image caméra. Tout est modélisé en 3D dans le repère de la
/// feuille (mm) puis projeté avec la pose : les objets restent "posés" sur la feuille.
///
/// Deux rendus : OpenGL (par défaut quand il est disponible : sphère texturée, Blinn-Phong,
/// ombres portées, anti-crénelage, fond virtuel) et OpenCV (projectPoints + algorithme du
/// peintre, sans carte graphique).
class GameRenderer {
 public:
  /// `assetDir` : dossier où chercher bobby.png (sinon boule générée).
  explicit GameRenderer(const std::string& assetDir = "assets");
  ~GameRenderer();

  /// Passe au rendu OpenGL. @throws RenderError s'il est indisponible (on reste en OpenCV).
  void enableOpenGl();
  void disableOpenGl();
  bool openGl() const { return gl_ != nullptr; }
  /// Description du rendu OpenGL (version, carte graphique), vide en OpenCV.
  std::string openGlDescription() const;
  /// Fond : caméra (réalité augmentée) ou monde virtuel (ciel, table). OpenGL seulement.
  void setVirtualBackground(bool on) { virtualBackground_ = on; }
  bool virtualBackground() const { return virtualBackground_; }

  /// Scène 3D : taches de sang, murs, Larry, boules de feu et Bobby. `img` : image de la caméra
  /// en entrée, image du jeu en sortie. `time` : horloge pour les animations (s).
  void drawScene(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                 const Game& game, double time);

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

  /// Contour, dans l'image, de tout ce que le jeu peut dessiner : la feuille et ce qui en dépasse
  /// vers le haut (murs, Larry qui lève les bras), jusqu'à `height` mm au-dessus de la feuille.
  static std::vector<cv::Point> playAreaOutline(const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                                                cv::Size2d sheet, double height = 45.0);
  /// Couleur « transparente » de l'image envoyée au casque : la page y montre le monde virtuel.
  static cv::Scalar keyColor() { return cv::Scalar(255, 0, 255); }  // magenta (BGR)
  /// Peint en keyColor() tout ce qui est hors du terrain de jeu : le monde virtuel commence au
  /// bord des murs.
  static void keyOutsidePlayArea(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                                 cv::Size2d sheet);

  /// Bouton « MENU » (pour le casque : on le vise avec la main ou la manette et on pince).
  static cv::Rect menuButton(cv::Size img);
  static void drawMenuButton(cv::Mat& img, bool hover);

 private:
  void drawSceneOpenCv(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                       const Game& game, double time) const;

  std::unique_ptr<GlGameScene> gl_;
  bool virtualBackground_ = false;
  cv::Mat bobby_;  ///< sprite BGRA
  bool showThoughts_ = false;
  std::vector<Vec2> guide_;
  int guideGames_ = 0;
  Mesh bobbyModel_;  ///< bobby.obj (modèle Blender) ; vide s'il est absent : sprite ou boule texturée
};

}  // namespace reva

#endif

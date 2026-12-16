#ifndef GAME_FRAMING_HPP
#define GAME_FRAMING_HPP

#include "core/types.hpp"

#include <opencv2/core.hpp>
#include <string>

namespace reva {

/// Où est la feuille dans le champ de la caméra. Dans le casque, avec le monde virtuel tout
/// autour, le joueur ne voit pas les bords de l'image : sans repère, il fait sortir la feuille.
struct Framing {
  bool known = false;        ///< la feuille a déjà été vue
  cv::Point2f center;        ///< centre de la feuille (fraction de l'image, 0 à 1)
  cv::Point push{0, 0};      ///< sens où ramener la feuille (-1, 0, 1 par axe ; y vers le bas)
  bool nearEdge = false;     ///< un coin est tout près du bord : le suivi va la perdre
  bool tooClose = false;     ///< la feuille remplit l'image d'un bord à l'autre : il faut l'éloigner

  /// Feuille bien placée au milieu de l'image.
  bool centered() const;
};

/// Marge (fraction de l'image) sous laquelle un coin est trop près du bord.
constexpr double kFramingMargin = 0.08;

/// Analyse la position des 4 coins `corners` (pixels) dans une image de taille `img`.
Framing analyzeFraming(const Quad& corners, cv::Size img);

/// Consigne pour le joueur (vide si tout va bien). `visible` : la feuille est suivie en ce moment ;
/// sinon `f` est sa dernière position connue, qui dit par où elle est sortie.
std::string framingMessage(const Framing& f, bool visible);

/// Dessine les repères :
///  - `showBounds` : équerres aux coins du champ de la caméra (blanches, orange si un coin en sort) ;
///  - `placing` (début de niveau, feuille perdue) : cible au centre, verte quand la feuille y est ;
///  - flèche et consigne quand la feuille va sortir ou vient de sortir.
void drawFramingGuide(cv::Mat& img, const Framing& f, bool visible, bool placing, bool showBounds, double time);

}  // namespace reva

#endif

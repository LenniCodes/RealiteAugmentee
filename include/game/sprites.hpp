#ifndef GAME_SPRITES_HPP
#define GAME_SPRITES_HPP

#include <opencv2/core.hpp>
#include <string>

namespace reva {

/// Asset de Bobby : `dir/bobby.png` (image BGRA avec transparence) s'il existe, sinon une boule
/// rouge générée (ombrage, reflet, tête de méchant). Taille carrée.
cv::Mat loadBobbySprite(const std::string& dir, int size = 256);

/// Boule rouge générée par le code.
cv::Mat makeBobbySprite(int size);

/// Visage de Bobby (yeux, sourcils, crocs) sur une image BGRA, centré en (c, c), rayon r.
void drawBobbyFace(cv::Mat& bgra, double c, double r);

/// Texture de Bobby pour la sphère 3D (BGR, largeur x largeur/2, projection équirectangulaire :
/// u = longitude, v = colatitude). Visage tourné vers -x, taches pour voir la boule rouler.
cv::Mat makeBobbyTexture(int width = 1024);

/// Colle un sprite BGRA centré en `center`, de diamètre `diameter` px (avec gestion des bords).
void blendSprite(cv::Mat& dst, const cv::Mat& spriteBGRA, cv::Point2f center, double diameter);

}  // namespace reva

#endif

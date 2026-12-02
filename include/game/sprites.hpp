#ifndef GAME_SPRITES_HPP
#define GAME_SPRITES_HPP

#include <opencv2/core.hpp>
#include <string>

/// Asset de Bobby : `dir/bobby.png` (image BGRA avec transparence) s'il existe, sinon une boule
/// rouge générée (ombrage, reflet, tête de méchant). Taille carrée.
cv::Mat loadBobbySprite(const std::string& dir, int size = 256);

/// Boule rouge générée par le code.
cv::Mat makeBobbySprite(int size);

/// Colle un sprite BGRA centré en `center`, de diamètre `diameter` px (avec gestion des bords).
void blendSprite(cv::Mat& dst, const cv::Mat& spriteBGRA, cv::Point2f center, double diameter);

#endif

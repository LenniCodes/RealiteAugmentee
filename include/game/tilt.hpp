#ifndef GAME_TILT_HPP
#define GAME_TILT_HPP

#include "game/game_types.hpp"

namespace reva {

/// Gravité virtuelle dans le plan de la feuille, à partir de la pose suivie.
///
/// On ne connaît pas la vraie verticale (la caméra peut être penchée, la feuille tenue debout).
/// On mémorise donc une pose "de repos" (calibrate) et on fait comme si la feuille y était à plat :
/// la gravité pointe alors vers l'intérieur de la feuille (-Z). Quand on incline la feuille par
/// rapport à cette pose, la gravité a une composante dans son plan, qui fait rouler Bobby.
class TiltGravity {
 public:
  /// Mémorise la pose de repos (rvec de la feuille dans le repère caméra).
  void calibrate(const cv::Mat& rvec);
  bool calibrated() const { return calibrated_; }

  /// Accélération dans le plan de la feuille (mm/s²) pour la pose `rvec`. `g` = gravité pour 90°.
  Vec2 accel(const cv::Mat& rvec, double g) const;

 private:
  cv::Vec3d downCam_;  ///< "vers le bas" de la pose de repos, dans le repère caméra
  bool calibrated_ = false;
};

/// Caméra portée sur la tête : passage du repère caméra (OpenCV : X droite, Y bas, Z devant) au
/// repère de la pièce, à partir de l'orientation de la tête (quaternion WebXR x, y, z, w ; repère
/// de la tête : X droite, Y haut, Z derrière). On suppose la caméra alignée sur le regard.
cv::Matx33d worldFromHeadCamera(const cv::Vec4d& q);

/// Pose de la feuille ramenée dans le repère de la pièce : rvec' = Rodrigues(worldFromCam · R).
/// Donnée à TiltGravity à la place de la pose caméra, elle rend l'inclinaison indépendante des
/// mouvements de la tête : seule la feuille qui penche fait rouler Bobby.
cv::Mat sheetPoseInWorld(const cv::Mat& rvec, const cv::Matx33d& worldFromCam);

}  // namespace reva

#endif

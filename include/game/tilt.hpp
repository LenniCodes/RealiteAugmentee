#ifndef GAME_TILT_HPP
#define GAME_TILT_HPP

#include "game/game_types.hpp"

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

#endif

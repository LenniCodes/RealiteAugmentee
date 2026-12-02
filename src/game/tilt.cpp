#include "game/tilt.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

namespace {
cv::Matx33d rotation(const cv::Mat& rvec) {
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  R.convertTo(R, CV_64F);
  return cv::Matx33d(R);
}
}  // namespace

void TiltGravity::calibrate(const cv::Mat& rvec) {
  if (rvec.empty()) return;
  // R passe du repère feuille au repère caméra ; "bas" au repos = -Z de la feuille.
  downCam_ = rotation(rvec) * cv::Vec3d(0, 0, -1);
  calibrated_ = true;
}

Vec2 TiltGravity::accel(const cv::Mat& rvec, double g) const {
  if (!calibrated_ || rvec.empty()) return Vec2(0, 0);
  // Gravité exprimée dans le repère de la feuille actuelle : R^T * bas_caméra.
  cv::Vec3d gSheet = rotation(rvec).t() * downCam_;
  return Vec2(gSheet[0], gSheet[1]) * g;  // seule la composante dans le plan fait rouler Bobby
}

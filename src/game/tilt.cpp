#include "game/tilt.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

namespace reva {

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

cv::Matx33d worldFromHeadCamera(const cv::Vec4d& q) {
  const double x = q[0], y = q[1], z = q[2], w = q[3];
  const cv::Matx33d head(1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                         2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                         2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y));
  // Axes de la caméra OpenCV dans le repère de la tête WebXR : Y et Z sont retournés.
  const cv::Matx33d headFromCam(1, 0, 0, 0, -1, 0, 0, 0, -1);
  return head * headFromCam;
}

cv::Mat sheetPoseInWorld(const cv::Mat& rvec, const cv::Matx33d& worldFromCam) {
  if (rvec.empty()) return rvec;
  cv::Mat R(worldFromCam * rotation(rvec)), out;
  cv::Rodrigues(R, out);
  return out;
}

Vec2 TiltGravity::accel(const cv::Mat& rvec, double g) const {
  if (!calibrated_ || rvec.empty()) return Vec2(0, 0);
  // Gravité exprimée dans le repère de la feuille actuelle : R^T * bas_caméra.
  cv::Vec3d gSheet = rotation(rvec).t() * downCam_;
  return Vec2(gSheet[0], gSheet[1]) * g;  // seule la composante dans le plan fait rouler Bobby
}

}  // namespace reva

#include "render/gl/gl_math.hpp"

#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include <algorithm>
#include <cmath>

namespace reva::gl {

Mat4 viewFromPose(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat R64, t64;
  cv::Rodrigues(rvec, R64);
  R64.convertTo(R64, CV_32F);
  tvec.convertTo(t64, CV_32F);
  const cv::Matx33f R(R64);
  const cv::Vec3f t(t64.at<float>(0), t64.at<float>(1), t64.at<float>(2));
  // [R | t] (objet -> caméra OpenCV), puis diag(1, -1, -1) : caméra OpenCV -> caméra OpenGL.
  const float flip[3] = {1.f, -1.f, -1.f};
  Mat4 V = Mat4::eye();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) V(r, c) = flip[r] * R(r, c);
    V(r, 3) = flip[r] * t[r];
  }
  return V;
}

Mat4 projectionFromIntrinsics(const cv::Mat& K, cv::Size size, float n, float f) {
  cv::Mat k;
  K.convertTo(k, CV_32F);
  const float fx = k.at<float>(0, 0), fy = k.at<float>(1, 1), s = k.at<float>(0, 1);
  // Centre des pixels : (0, 0) en OpenCV = (0,5 ; 0,5) en OpenGL.
  const float cx = k.at<float>(0, 2) + 0.5f, cy = k.at<float>(1, 2) + 0.5f;
  const float w = float(size.width), h = float(size.height);
  // Avec (X, Y, Z) en repère caméra OpenGL : u = fx X/(-Z) + s (-Y)/(-Z) + cx, v = fy Y/Z + cy,
  // NDC x = 2u/w - 1, NDC y = 1 - 2v/h (haut de l'image en +1), w_clip = -Z.
  Mat4 P = Mat4::zeros();
  P(0, 0) = 2.f * fx / w;
  P(0, 1) = -2.f * s / w;
  P(0, 2) = 1.f - 2.f * cx / w;
  P(1, 1) = 2.f * fy / h;
  P(1, 2) = 2.f * cy / h - 1.f;
  P(2, 2) = -(f + n) / (f - n);
  P(2, 3) = -2.f * f * n / (f - n);
  P(3, 2) = -1.f;
  return P;
}

Mat4 ortho(float l, float r, float b, float t, float n, float f) {
  Mat4 M = Mat4::eye();
  M(0, 0) = 2.f / (r - l);
  M(1, 1) = 2.f / (t - b);
  M(2, 2) = -2.f / (f - n);
  M(0, 3) = -(r + l) / (r - l);
  M(1, 3) = -(t + b) / (t - b);
  M(2, 3) = -(f + n) / (f - n);
  return M;
}

Mat4 perspective(float fovy, float aspect, float n, float f) {
  const float c = 1.f / std::tan(fovy / 2.f);
  Mat4 M = Mat4::zeros();
  M(0, 0) = c / aspect;
  M(1, 1) = c;
  M(2, 2) = -(f + n) / (f - n);
  M(2, 3) = -2.f * f * n / (f - n);
  M(3, 2) = -1.f;
  return M;
}

Mat4 lookAt(Vec3f eye, Vec3f target, Vec3f up) {
  const Vec3f fwd = cv::normalize(target - eye);
  const Vec3f side = cv::normalize(fwd.cross(up));
  const Vec3f u = side.cross(fwd);
  Mat4 M = Mat4::eye();
  for (int c = 0; c < 3; ++c) {
    M(0, c) = side[c];
    M(1, c) = u[c];
    M(2, c) = -fwd[c];
  }
  M(0, 3) = -side.dot(eye);
  M(1, 3) = -u.dot(eye);
  M(2, 3) = fwd.dot(eye);
  return M;
}

Mat4 translation(float x, float y, float z) {
  Mat4 M = Mat4::eye();
  M(0, 3) = x;
  M(1, 3) = y;
  M(2, 3) = z;
  return M;
}

Mat4 scaling(float sx, float sy, float sz) {
  Mat4 M = Mat4::eye();
  M(0, 0) = sx;
  M(1, 1) = sy;
  M(2, 2) = sz;
  return M;
}

Mat4 rotationZ(float a) {
  Mat4 M = Mat4::eye();
  M(0, 0) = std::cos(a);
  M(0, 1) = -std::sin(a);
  M(1, 0) = std::sin(a);
  M(1, 1) = std::cos(a);
  return M;
}

Mat4 fromRotation(const cv::Matx33f& R) {
  Mat4 M = Mat4::eye();
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) M(r, c) = R(r, c);
  return M;
}

Mat4 alignZ(Vec3f dir) {
  const float len = float(cv::norm(dir));
  if (len < 1e-6f) return Mat4::eye();
  const Vec3f z = dir / len;
  const Vec3f helper = std::abs(z[2]) < 0.9f ? Vec3f(0, 0, 1) : Vec3f(1, 0, 0);
  const Vec3f x = cv::normalize(helper.cross(z));
  const Vec3f y = z.cross(x);
  cv::Matx33f R;
  for (int r = 0; r < 3; ++r) {
    R(r, 0) = x[r];
    R(r, 1) = y[r];
    R(r, 2) = z[r];
  }
  return fromRotation(R);
}

std::array<float, 16> toColumnMajor(const Mat4& m) {
  std::array<float, 16> out{};
  for (int c = 0; c < 4; ++c)
    for (int r = 0; r < 4; ++r) out[c * 4 + r] = m(r, c);  // transposition
  return out;
}

std::array<float, 5> distortionCoeffs(const CameraParams& cam) {
  std::array<float, 5> d{};
  if (cam.dist.empty()) return d;
  cv::Mat flat = cam.dist.reshape(1, 1);
  flat.convertTo(flat, CV_32F);
  for (int i = 0; i < std::min(5, flat.cols); ++i) d[i] = flat.at<float>(0, i);
  return d;
}

cv::Point2f projectLikeShader(const CameraParams& cam, const Mat4& view, cv::Size size, cv::Point3f p) {
  // Mêmes étapes que projectCV() dans les vertex shaders (render/gl/shaders.cpp).
  const cv::Vec4f e = view * cv::Vec4f(p.x, p.y, p.z, 1.f);  // repère caméra OpenGL
  const float zc = -e[2];                                     // profondeur OpenCV
  float x = e[0] / zc, y = -e[1] / zc;                        // coordonnées normalisées OpenCV
  const std::array<float, 5> d = distortionCoeffs(cam);
  const float r2 = x * x + y * y;
  const float radial = 1.f + d[0] * r2 + d[1] * r2 * r2 + d[4] * r2 * r2 * r2;
  const float xd = x * radial + 2.f * d[2] * x * y + d[3] * (r2 + 2.f * x * x);
  const float yd = y * radial + d[2] * (r2 + 2.f * y * y) + 2.f * d[3] * x * y;
  cv::Mat k;
  cam.K.convertTo(k, CV_32F);
  (void)size;
  return {k.at<float>(0, 0) * xd + k.at<float>(0, 1) * yd + k.at<float>(0, 2), k.at<float>(1, 1) * yd + k.at<float>(1, 2)};
}

}  // namespace reva::gl

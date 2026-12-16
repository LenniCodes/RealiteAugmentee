#include "game/sprites.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace reva {

cv::Mat makeBobbySprite(int size) {
  cv::Mat s(size, size, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  const double r = size / 2.0 - 1.0, c = size / 2.0;
  const cv::Vec3d light = cv::normalize(cv::Vec3d(-0.45, -0.6, 0.75));

  // Sphère rouge éclairée en haut à gauche : diffus + reflet spéculaire.
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      double dx = (x + 0.5 - c) / r, dy = (y + 0.5 - c) / r, d2 = dx * dx + dy * dy;
      if (d2 > 1.0) continue;
      cv::Vec3d n(dx, dy, std::sqrt(1.0 - d2));
      double diff = std::max(0.0, n.dot(light));
      cv::Vec3d refl = 2.0 * n.dot(light) * n - light;
      double spec = std::pow(std::max(0.0, refl[2]), 40.0);
      double k = 0.22 + 0.78 * diff;
      double b = std::min(255.0, 25 * k + 255 * spec), g = std::min(255.0, 20 * k + 255 * spec),
             red = std::min(255.0, 225 * k + 255 * spec);
      double edge = std::clamp((1.0 - std::sqrt(d2)) * r, 0.0, 1.0);  // bord adouci
      s.at<cv::Vec4b>(y, x) = cv::Vec4b(cv::saturate_cast<uchar>(b), cv::saturate_cast<uchar>(g),
                                        cv::saturate_cast<uchar>(red), cv::saturate_cast<uchar>(255 * edge));
    }
  }

  drawBobbyFace(s, c, r);
  return s;
}

void drawBobbyFace(cv::Mat& s, double c, double r) {
  // Visage de méchant (dessiné sur l'image BGRA, alpha opaque).
  const int size = s.cols;
  auto P = [&](double fx, double fy) { return cv::Point(int(c + fx * r), int(c + fy * r)); };
  const int t = std::max(2, size / 40);
  const cv::Scalar black(15, 10, 10, 255), white(245, 245, 245, 255);
  // Yeux et pupilles
  cv::ellipse(s, P(-0.33, -0.12), cv::Size(int(0.17 * r), int(0.14 * r)), 0, 0, 360, white, cv::FILLED, cv::LINE_AA);
  cv::ellipse(s, P(0.33, -0.12), cv::Size(int(0.17 * r), int(0.14 * r)), 0, 0, 360, white, cv::FILLED, cv::LINE_AA);
  cv::circle(s, P(-0.29, -0.09), int(0.08 * r), black, cv::FILLED, cv::LINE_AA);
  cv::circle(s, P(0.29, -0.09), int(0.08 * r), black, cv::FILLED, cv::LINE_AA);
  // Sourcils froncés
  cv::line(s, P(-0.55, -0.42), P(-0.12, -0.24), black, 3 * t, cv::LINE_AA);
  cv::line(s, P(0.55, -0.42), P(0.12, -0.24), black, 3 * t, cv::LINE_AA);
  // Sourire carnassier avec des crocs
  std::vector<cv::Point> mouth;
  for (int i = 0; i <= 20; ++i) {
    double a = 0.15 * CV_PI + 0.7 * CV_PI * i / 20.0;
    mouth.push_back(P(0.55 * std::cos(a), 0.12 + 0.38 * std::sin(a)));
  }
  mouth.push_back(P(-0.5, 0.22));
  mouth.push_back(P(0.5, 0.22));
  cv::fillPoly(s, std::vector<std::vector<cv::Point>>{mouth}, black, cv::LINE_AA);
  for (double fx : {-0.32, -0.1, 0.12, 0.34}) {
    std::vector<cv::Point> fang = {P(fx - 0.07, 0.22), P(fx + 0.07, 0.22), P(fx, 0.36)};
    cv::fillConvexPoly(s, fang, white, cv::LINE_AA);
  }
  // Goutte de sang au coin de la bouche
  cv::circle(s, P(0.42, 0.42), int(0.06 * r), cv::Scalar(10, 10, 140, 255), cv::FILLED, cv::LINE_AA);
}

cv::Mat makeBobbyTexture(int width) {
  const int w = width, h = width / 2;
  // Visage seul, sur fond transparent : pas l'ombrage ni le reflet du sprite (la sphère 3D a
  // son propre éclairage).
  cv::Mat sprite(512, 512, CV_8UC4, cv::Scalar(0, 0, 0, 0));
  const double c = 256.0, r = 255.0;
  drawBobbyFace(sprite, c, r);
  cv::Mat tex(h, w, CV_8UC3);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      // Même paramétrage que Mesh::uvSphere : u = longitude, v = colatitude (0 = pôle +z).
      const double phi = 2 * CV_PI * (x + 0.5) / w, theta = CV_PI * (y + 0.5) / h;
      const cv::Vec3d d(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta));
      // Rouge marbré + taches sombres (on voit la boule rouler).
      const double mottle = 0.9 + 0.1 * std::sin(9 * phi) * std::sin(7 * theta);
      cv::Vec3b col(cv::saturate_cast<uchar>(28 * mottle), cv::saturate_cast<uchar>(22 * mottle),
                    cv::saturate_cast<uchar>(215 * mottle));
      for (const cv::Vec3d spot : {cv::Vec3d(1, 0, 0), cv::Vec3d(0, 1, 0.3), cv::Vec3d(0, -1, -0.4), cv::Vec3d(0.2, 0, -1),
                                   cv::Vec3d(0.3, 0.2, 1)})
        if (d.dot(cv::normalize(spot)) > 0.96) col = cv::Vec3b(20, 15, 120);
      // Visage sur l'hémisphère tourné vers -x : projection orthographique du sprite.
      if (d[0] < -0.2) {
        const double sx = -d[1], sy = -d[2];  // droite du visage = -y, haut = +z
        const cv::Point p(int(c + sx * r), int(c + sy * r));
        if (p.inside(cv::Rect(0, 0, sprite.cols, sprite.rows))) {
          const cv::Vec4b s = sprite.at<cv::Vec4b>(p);
          const double a = s[3] / 255.0;  // bords anti-crénelés
          for (int k = 0; k < 3; ++k) col[k] = cv::saturate_cast<uchar>(col[k] * (1 - a) + s[k] * a);
        }
      }
      tex.at<cv::Vec3b>(y, x) = col;
    }
  return tex;
}

cv::Mat loadBobbySprite(const std::string& dir, int size) {
  const std::string path = dir + "/bobby.png";
  if (std::filesystem::exists(path)) {
    cv::Mat img = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (!img.empty()) {
      if (img.channels() == 3) cv::cvtColor(img, img, cv::COLOR_BGR2BGRA);
      if (img.channels() == 4) return img;
    }
  }
  return makeBobbySprite(size);
}

void blendSprite(cv::Mat& dst, const cv::Mat& sprite, cv::Point2f center, double diameter) {
  int d = int(std::round(diameter));
  if (d < 2 || sprite.empty()) return;
  cv::Mat s;
  cv::resize(sprite, s, cv::Size(d, d), 0, 0, d < sprite.cols ? cv::INTER_AREA : cv::INTER_LINEAR);
  const int x0 = int(std::round(center.x - d / 2.0)), y0 = int(std::round(center.y - d / 2.0));
  for (int y = std::max(0, -y0); y < d && y0 + y < dst.rows; ++y) {
    const cv::Vec4b* sp = s.ptr<cv::Vec4b>(y);
    cv::Vec3b* dp = dst.ptr<cv::Vec3b>(y0 + y);
    for (int x = std::max(0, -x0); x < d && x0 + x < dst.cols; ++x) {
      const float a = sp[x][3] / 255.f;
      if (a <= 0.f) continue;
      cv::Vec3b& o = dp[x0 + x];
      for (int k = 0; k < 3; ++k) o[k] = cv::saturate_cast<uchar>(a * sp[x][k] + (1.f - a) * o[k]);
    }
  }
}

}  // namespace reva

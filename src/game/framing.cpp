#include "game/framing.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace reva {

namespace {

const cv::Scalar kWhite(255, 255, 255), kGreen(90, 230, 90), kOrange(0, 150, 255);

/// Trait épais bordé de noir : lisible sur la caméra comme sur le monde virtuel.
void line2(cv::Mat& img, cv::Point a, cv::Point b, cv::Scalar color, int th) {
  cv::line(img, a, b, cv::Scalar(0, 0, 0), th + 3, cv::LINE_AA);
  cv::line(img, a, b, color, th, cv::LINE_AA);
}

/// Équerres aux 4 coins d'un rectangle.
void brackets(cv::Mat& img, const cv::Rect& r, int len, cv::Scalar color, int th) {
  for (int sx : {0, 1})
    for (int sy : {0, 1}) {
      const cv::Point c(r.x + sx * r.width, r.y + sy * r.height);
      const int dx = sx ? -len : len, dy = sy ? -len : len;
      line2(img, c, c + cv::Point(dx, 0), color, th);
      line2(img, c, c + cv::Point(0, dy), color, th);
    }
}

/// Grosse flèche pleine de `tail` vers `tip`.
void arrow(cv::Mat& img, cv::Point2f tail, cv::Point2f tip, float width, cv::Scalar color) {
  const cv::Point2f d = (tip - tail) * float(1.0 / std::max(1e-6, cv::norm(tip - tail))), n(-d.y, d.x);
  const cv::Point2f neck = tip - d * (width * 1.6f);
  std::vector<cv::Point> p;
  for (const cv::Point2f& q : {tail + n * (width * 0.4f), neck + n * (width * 0.4f), neck + n * width, tip,
                               neck - n * width, neck - n * (width * 0.4f), tail - n * (width * 0.4f)})
    p.emplace_back(cvRound(q.x), cvRound(q.y));
  cv::fillPoly(img, std::vector<std::vector<cv::Point>>{p}, color, cv::LINE_AA);
  cv::polylines(img, p, true, cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
}

void text(cv::Mat& img, const std::string& s, int y, double scale, cv::Scalar color) {
  int base = 0;
  const cv::Size sz = cv::getTextSize(s, cv::FONT_HERSHEY_DUPLEX, scale, 1, &base);
  const cv::Point at((img.cols - sz.width) / 2, y);
  cv::putText(img, s, at, cv::FONT_HERSHEY_DUPLEX, scale, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
  cv::putText(img, s, at, cv::FONT_HERSHEY_DUPLEX, scale, color, 1, cv::LINE_AA);
}

}  // namespace

bool Framing::centered() const {
  return known && !nearEdge && !tooClose && std::abs(center.x - 0.5f) < 0.12f && std::abs(center.y - 0.5f) < 0.14f;
}

Framing analyzeFraming(const Quad& corners, cv::Size img) {
  Framing f;
  if (corners.size() != 4 || img.area() <= 0) return f;
  f.known = true;
  float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f;
  for (const cv::Point2f& c : corners) {
    const float x = c.x / img.width, y = c.y / img.height;
    x0 = std::min(x0, x), x1 = std::max(x1, x);
    y0 = std::min(y0, y), y1 = std::max(y1, y);
    f.center += cv::Point2f(x, y) * 0.25f;
  }
  const float m = float(kFramingMargin);
  const bool left = x0 < m, right = x1 > 1 - m, top = y0 < m, bottom = y1 > 1 - m;
  f.nearEdge = left || right || top || bottom;
  f.tooClose = (left && right) || (top && bottom);
  f.push = {int(left) - int(right), int(top) - int(bottom)};
  return f;
}

std::string framingMessage(const Framing& f, bool visible) {
  if (!f.known || !f.nearEdge) return visible ? "" : "Place la feuille dans le cadre";
  if (f.tooClose) return "Eloigne un peu la feuille";
  if (visible) {
    if (f.push.x != 0 && f.push.y != 0) return "Ramene la feuille vers le centre";
    if (f.push.x != 0) return f.push.x > 0 ? "Ramene la feuille vers la droite" : "Ramene la feuille vers la gauche";
    return f.push.y > 0 ? "Ramene la feuille vers le bas" : "Ramene la feuille vers le haut";
  }
  if (f.push.x != 0) return f.push.x > 0 ? "Feuille sortie a gauche : ramene-la" : "Feuille sortie a droite : ramene-la";
  return f.push.y > 0 ? "Feuille sortie en haut : ramene-la" : "Feuille sortie en bas : ramene-la";
}

void drawFramingGuide(cv::Mat& img, const Framing& f, bool visible, bool placing, bool showBounds, double time) {
  const double big = img.cols / 640.0;
  const bool warn = f.known && f.nearEdge;
  if (showBounds) {
    const int in = int(8 * big), top = int(42 * big);  // sous le bandeau du haut
    brackets(img, cv::Rect(in, top, img.cols - 2 * in, img.rows - top - in), int(38 * big),
             warn || !visible ? kOrange : kWhite, std::max(2, int(2 * big)));
  }
  if (placing) {
    // Cible : une A4 au milieu de l'image.
    const int w = int(0.64 * img.cols), h = std::min(int(w * 210.0 / 297.0), int(0.64 * img.rows));
    const cv::Scalar c = visible && f.centered() ? kGreen : kWhite;
    brackets(img, cv::Rect((img.cols - w) / 2, (img.rows - h) / 2, w, h), int(46 * big), c, std::max(3, int(3 * big)));
  }
  if (warn && !f.tooClose) {
    // Flèche qui part du bord concerné et pousse vers le centre (elle avance et recule).
    const cv::Point2f mid(img.cols / 2.f, img.rows / 2.f), dir(float(f.push.x), float(f.push.y));
    const float slide = float((6 + 6 * std::sin(time * 6)) * big), len = float(62 * big);
    const cv::Point2f edge(mid.x - dir.x * (mid.x - float(24 * big)), mid.y - dir.y * (mid.y - float(52 * big)));
    const cv::Point2f d = dir * float(1.0 / cv::norm(dir));
    arrow(img, edge + d * slide, edge + d * (slide + len), float(17 * big), kOrange);
  }
  const std::string msg = framingMessage(f, visible);
  if (!msg.empty()) text(img, msg, img.rows - int(44 * big), 0.65 * big, warn ? kOrange : kWhite);
}

}  // namespace reva

#include "game/game_renderer.hpp"

#include "core/cv_geometry.hpp"
#include "game/larry_builder.hpp"
#include "game/mesh.hpp"
#include "game/sprites.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

namespace reva {

namespace {

using P3 = cv::Point3d;

/// Projection du repère de la feuille vers l'image.
class Projector {
 public:
  Projector(const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec) : cam_(cam), rvec_(rvec), tvec_(tvec) {
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    R.convertTo(R, CV_64F);
    R_ = cv::Matx33d(R);
    cv::Mat t;
    tvec.convertTo(t, CV_64F);
    t_ = cv::Vec3d(t.at<double>(0), t.at<double>(1), t.at<double>(2));
  }
  std::vector<cv::Point2f> project(const std::vector<P3>& pts) const {
    std::vector<cv::Point2f> out;
    if (pts.empty()) return out;
    // projectPoints veut la même précision en entrée et en sortie : points 3D en float.
    std::vector<cv::Point3f> in(pts.begin(), pts.end());
    cv::projectPoints(in, rvec_, tvec_, cam_.K, cam_.dist, out);
    return out;
  }
  cv::Point2f project(const P3& p) const { return project(std::vector<P3>{p})[0]; }
  /// Profondeur (distance le long de l'axe optique, mm) : sert à trier du plus loin au plus proche.
  double depth(const P3& p) const { return (R_ * cv::Vec3d(p.x, p.y, p.z) + t_)[2]; }
  /// Pixels par mm à l'endroit du point p (pour l'épaisseur des traits et la taille des sprites).
  double pxPerMm(const P3& p) const { return cam_.K.at<double>(0, 0) / std::max(1.0, depth(p)); }

 private:
  const CameraParams& cam_;
  const cv::Mat& rvec_;
  const cv::Mat& tvec_;
  cv::Matx33d R_;
  cv::Vec3d t_;
};

std::vector<cv::Point> toInt(const std::vector<cv::Point2f>& v) {
  std::vector<cv::Point> o;
  for (const auto& p : v) o.emplace_back(cvRound(p.x), cvRound(p.y));
  return o;
}

/// Polygone semi-transparent (ombres, sang) posé sur la feuille.
void fillBlend(cv::Mat& img, const std::vector<cv::Point2f>& poly, cv::Scalar color, double alpha) {
  std::vector<cv::Point> pts = toInt(poly);
  cv::Rect box = cv::boundingRect(pts) & cv::Rect(0, 0, img.cols, img.rows);
  if (box.area() <= 0) return;
  cv::Mat roi = img(box), layer = roi.clone();
  for (auto& p : pts) p -= box.tl();
  cv::fillPoly(layer, std::vector<std::vector<cv::Point>>{pts}, color, cv::LINE_AA);
  cv::addWeighted(layer, alpha, roi, 1.0 - alpha, 0.0, roi);
}

std::vector<P3> discOnSheet(Vec2 c, double r, int n = 24) {
  std::vector<P3> pts;
  for (int i = 0; i < n; ++i) {
    double a = 2 * CV_PI * i / n;
    pts.emplace_back(c[0] + r * std::cos(a), c[1] + r * std::sin(a), 0.0);
  }
  return pts;
}

/// Un élément à dessiner, trié par profondeur (peintre : du plus loin au plus proche).
struct Item {
  double depth;
  std::function<void(cv::Mat&)> draw;
};

// ------------------------------------------------------------------ murs

struct WallStyle {
  cv::Scalar top, side, detail;
};

WallStyle styleOf(WallType t) {
  switch (t) {
    case WallType::Bouncy: return {{235, 205, 90}, {200, 150, 40}, {255, 255, 255}};
    case WallType::Spiked: return {{175, 175, 175}, {115, 115, 120}, {40, 40, 40}};
    case WallType::Border: return {{110, 160, 200}, {70, 115, 160}, {45, 75, 110}};  // carton / bois
    case WallType::Normal: break;
  }
  return {{120, 160, 225}, {60, 95, 175}, {45, 60, 105}};  // brique
}

void addWall(std::vector<Item>& items, const Projector& pj, const Wall& w, const PhysicsParams& p) {
  const double grow = std::min(1.0, w.age / 0.35);  // le mur sort de la feuille en 0,35 s
  const double h = (w.outer ? p.borderHeight : p.wallHeight) * grow;
  const double half = p.wallThickness / 2.0;
  Vec2 ab = w.b - w.a;
  Vec2 n = Vec2(-ab[1], ab[0]) / std::max(1e-9, cv::norm(ab)) * half;
  Vec2 base[4] = {w.a + n, w.b + n, w.b - n, w.a - n};
  std::vector<P3> c;
  for (double z : {0.0, h})
    for (const Vec2& q : base) c.emplace_back(q[0], q[1], z);
  std::vector<cv::Point2f> pc = pj.project(c);
  const WallStyle st = styleOf(w.type);

  // Faces : 4 côtés + dessus. Chaque face est un élément trié à part.
  const int faces[5][4] = {{0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}, {4, 5, 6, 7}};
  for (int f = 0; f < 5; ++f) {
    std::vector<cv::Point2f> poly;
    double d = 0;
    for (int k : faces[f]) {
      poly.push_back(pc[k]);
      d += pj.depth(c[k]) / 4.0;
    }
    const bool top = f == 4, longSide = f == 0 || f == 2;
    items.push_back({d, [poly, st, top, longSide, type = w.type](cv::Mat& img) {
                       cv::fillConvexPoly(img, toInt(poly), top ? st.top : st.side, cv::LINE_AA);
                       cv::polylines(img, toInt(poly), true, st.detail, 1, cv::LINE_AA);
                       if (!longSide) return;
                       // Détail sur les grands côtés : joints de brique ou ressort de trampoline.
                       cv::Point2f a = (poly[0] + poly[3]) * 0.5f, b = (poly[1] + poly[2]) * 0.5f;
                       if (type == WallType::Bouncy) {
                         std::vector<cv::Point> zig;
                         for (int i = 0; i <= 8; ++i) {
                           float t = i / 8.f;
                           cv::Point2f m = a + t * (b - a);
                           cv::Point2f up = (i % 2 ? (poly[3] - poly[0]) : (poly[0] - poly[3])) * 0.3f;
                           zig.push_back(m + up);
                         }
                         cv::polylines(img, zig, false, st.detail, 2, cv::LINE_AA);
                       } else if (type == WallType::Normal) {
                         cv::line(img, a, b, st.detail, 1, cv::LINE_AA);
                         for (int i = 1; i < 4; ++i) {
                           float t = i / 4.f;
                           cv::Point2f m0 = poly[0] + t * (poly[1] - poly[0]), m1 = a + t * (b - a);
                           cv::line(img, m0, m1, st.detail, 1, cv::LINE_AA);
                         }
                       }
                     }});
  }

  // Pics : pyramides couchées qui sortent des grandes faces (pas du dessus : vus de haut, ils se
  // confondaient avec le mur), pointes rouges de sang. Enceinte : seulement côté terrain.
  if (w.type == WallType::Spiked && grow >= 1.0) {
    const double len = cv::norm(ab);
    const Vec2 along = ab / std::max(1e-9, len), nHat = n / half;
    const int nSpikes = std::max(3, int(len / 7.0));
    const double hw = std::min(3.0, len / nSpikes * 0.42), hz = std::min(h * 0.32, 3.2), reach = 5.0;
    const Vec2 mid = (w.a + w.b) * 0.5;
    for (int side : {-1, 1}) {
      if (w.outer && (nHat * side).dot(mid) > 0) continue;  // face extérieure de l'enceinte
      for (int i = 0; i < nSpikes; ++i) {
        const Vec2 m = w.a + ab * ((i + 0.5) / nSpikes) + n * side;  // sur la face
        const Vec2 tip = m + nHat * (side * reach);
        const double z = h * 0.5;
        std::vector<P3> s = {{m[0] - along[0] * hw, m[1] - along[1] * hw, z},
                             {m[0], m[1], z + hz},
                             {m[0] + along[0] * hw, m[1] + along[1] * hw, z},
                             {m[0], m[1], z - hz},
                             {tip[0], tip[1], z}};
        std::vector<cv::Point2f> ps = pj.project(s);
        const double d = pj.depth(s[4]);
        items.push_back({d, [ps](cv::Mat& img) {
                           std::vector<cv::Point2f> hull;
                           cv::convexHull(ps, hull);
                           cv::fillConvexPoly(img, toInt(hull), cv::Scalar(215, 215, 222), cv::LINE_AA);
                           for (int k = 0; k < 4; ++k) cv::line(img, ps[k], ps[4], cv::Scalar(90, 90, 95), 1, cv::LINE_AA);
                           cv::polylines(img, toInt(hull), true, cv::Scalar(50, 50, 55), 1, cv::LINE_AA);
                           cv::circle(img, ps[4], 2, cv::Scalar(20, 20, 200), cv::FILLED, cv::LINE_AA);
                         }});
      }
    }
  }
}

// ------------------------------------------------------------------ personnages

/// Larry : bonhomme en bâtons debout sur la feuille, qui penche avec l'inclinaison.
void addLarry(std::vector<Item>& items, const Projector& pj, Vec2 at, Vec2 lean, double time, double buildAnim) {
  const double bob = 0.8 * std::sin(time * 3.0);
  const double k = 0.5;      // penchement : déplacement horizontal proportionnel à la hauteur
  const double size = 0.75;  // échelle du personnage (dimensions ci-dessous pour size = 1)
  auto pt = [&](double x, double y, double z) {
    x *= size;
    y *= size;
    z *= size;
    return P3(at[0] + x + k * lean[0] * z, at[1] + y + k * lean[1] * z, z + (z > 1 ? bob : 0.0));
  };
  const bool building = buildAnim > 0;
  const double hand = building ? 40.0 : 21.0, handX = building ? 7.0 : 11.0;
  std::vector<P3> j = {
      pt(-4, 0, 0), pt(4, 0, 0),             // pieds
      pt(0, 0, 16),                          // hanches
      pt(0, 0, 29),                          // épaules
      pt(-handX, 0, hand), pt(handX, 0, hand),  // mains
      pt(0, 0, 35.5),                        // centre de la tête
      pt(0, 0, 41),                          // dessus de la tête
  };
  std::vector<cv::Point2f> p = pj.project(j);
  const double s = pj.pxPerMm(j[6]) * size;
  const int th = std::max(2, int(std::round(1.6 * s)));
  const int headR = std::max(4, int(std::round(5.5 * s)));
  const cv::Scalar body(30, 30, 30), skin(150, 190, 235);

  items.push_back({pj.depth(j[2]), [=](cv::Mat& img) {
                     cv::line(img, p[0], p[2], body, th, cv::LINE_AA);
                     cv::line(img, p[1], p[2], body, th, cv::LINE_AA);
                     cv::line(img, p[2], p[3], body, th, cv::LINE_AA);
                     cv::line(img, p[3], p[4], body, th, cv::LINE_AA);
                     cv::line(img, p[3], p[5], body, th, cv::LINE_AA);
                     if (building) {  // brique tenue au-dessus de la tête
                       cv::Point2f c = (p[4] + p[5]) * 0.5f;
                       cv::Point2f half(float(5 * s), float(2.5 * s));
                       cv::rectangle(img, c - half, c + half, cv::Scalar(60, 95, 175), cv::FILLED);
                     }
                     cv::circle(img, p[6], headR, skin, cv::FILLED, cv::LINE_AA);
                     cv::circle(img, p[6], headR, body, std::max(1, th / 2), cv::LINE_AA);
                     // Yeux
                     cv::Point2f e(float(headR * 0.35), float(-headR * 0.1));
                     const cv::Scalar eye(20, 20, 20);
                     cv::circle(img, p[6] - cv::Point2f(e.x, -e.y), std::max(1, headR / 5), eye, cv::FILLED);
                     cv::circle(img, p[6] + e, std::max(1, headR / 5), eye, cv::FILLED);
                     {  // casque de chantier
                       cv::ellipse(img, p[6] - cv::Point2f(0, float(headR * 0.25)), cv::Size(headR + 2, headR), 0, 180,
                                   360, cv::Scalar(0, 210, 255), cv::FILLED, cv::LINE_AA);
                       cv::line(img, p[6] + cv::Point2f(float(-headR - 4), float(-headR * 0.25)),
                                p[6] + cv::Point2f(float(headR + 4), float(-headR * 0.25)), cv::Scalar(0, 170, 230),
                                std::max(2, th), cv::LINE_AA);
                     }
                   }});
}

/// Boule de feu : traînée de flammes derrière elle, cœur jaune, halo orange qui palpite.
void addFireball(std::vector<Item>& items, const Projector& pj, const Fireball& f, double time) {
  const double flight = 6.0;  // hauteur de vol (mm) : Larry la lance par-dessus ses murs
  const Vec2 back = f.vel / std::max(1e-9, cv::norm(f.vel));
  for (int i = 3; i >= 0; --i) {
    const Vec2 at = f.pos - back * (i * f.radius * 1.3);
    const P3 c(at[0], at[1], flight);
    const cv::Point2f pc = pj.project(c);
    const double pulse = 1.0 + 0.15 * std::sin(time * 25.0 + i);
    const double r = f.radius * (1.0 - 0.18 * i) * pulse * pj.pxPerMm(c);
    const bool core = i == 0;
    items.push_back({pj.depth(c) - 0.01 * (4 - i), [pc, r, core, i](cv::Mat& img) {
                       const cv::Scalar outer = core ? cv::Scalar(0, 120, 255) : cv::Scalar(0, 70 + 30 * i, 230);
                       cv::circle(img, pc, std::max(2, int(r * 1.35)), outer, cv::FILLED, cv::LINE_AA);
                       if (core) {
                         cv::circle(img, pc, std::max(1, int(r * 0.9)), cv::Scalar(0, 210, 255), cv::FILLED, cv::LINE_AA);
                         cv::circle(img, pc, std::max(1, int(r * 0.45)), cv::Scalar(200, 255, 255), cv::FILLED, cv::LINE_AA);
                       }
                     }});
  }
}

/// Ce que Larry pense : trajectoire prévue de Bobby (orange), plus court chemin A* (bleu),
/// point visé par la dernière boule de feu (croix rouge).
void drawThoughts(cv::Mat& img, const Projector& pj, const Game& game) {
  const LarryThoughts& th = game.larryThoughts();
  auto onSheet = [&](const std::vector<Vec2>& v) {
    std::vector<P3> p;
    for (const Vec2& q : v) p.emplace_back(q[0], q[1], 0.5);
    return toInt(pj.project(p));
  };
  if (th.path.size() > 1) cv::polylines(img, onSheet(th.path), false, cv::Scalar(255, 200, 0), 2, cv::LINE_AA);
  const std::vector<cv::Point> pred = onSheet(th.predicted);
  for (size_t i = 0; i < pred.size(); i += 2) cv::circle(img, pred[i], 2, cv::Scalar(0, 140, 255), cv::FILLED);
  if (th.haveAim) {
    const cv::Point a = onSheet({th.aim})[0];
    cv::drawMarker(img, a, cv::Scalar(30, 30, 255), cv::MARKER_TILTED_CROSS, 14, 2, cv::LINE_AA);
  }
  if (th.haveDestination) {  // où Larry se rend (niveaux 5 et 6)
    const std::vector<cv::Point> d = onSheet({game.larryPosition(), th.destination});
    cv::line(img, d[0], d[1], cv::Scalar(200, 120, 255), 1, cv::LINE_AA);
    cv::drawMarker(img, d[1], cv::Scalar(200, 120, 255), cv::MARKER_DIAMOND, 12, 2, cv::LINE_AA);
  }
}

/// Coins refuges : quart de disque vert pâle dans chaque coin de la feuille.
void drawSafeCorners(cv::Mat& img, const Projector& pj, cv::Size2d sheet) {
  for (int sx : {-1, 1})
    for (int sy : {-1, 1}) {
      const Vec2 corner(sx * sheet.width / 2, sy * sheet.height / 2);
      std::vector<P3> pts{{corner[0], corner[1], 0.0}};
      const double a0 = std::atan2(-sy, 0.0), a1 = std::atan2(0.0, -sx);  // vers l'intérieur
      double from = std::min(a0, a1), to = std::max(a0, a1);
      if (to - from > CV_PI) std::swap(from, to), to += 2 * CV_PI;
      for (int i = 0; i <= 12; ++i) {
        const double a = from + (to - from) * i / 12;
        pts.emplace_back(corner[0] + kSafeCornerRadius * std::cos(a), corner[1] + kSafeCornerRadius * std::sin(a), 0.0);
      }
      const std::vector<cv::Point2f> poly = pj.project(pts);
      fillBlend(img, poly, {120, 220, 120}, 0.28);
      std::vector<cv::Point2f> arc(poly.begin() + 1, poly.end());
      cv::polylines(img, toInt(arc), false, cv::Scalar(60, 170, 60), 1, cv::LINE_AA);
    }
}

/// Chemin conseillé : pointillés blancs bordés de noir, du départ de Bobby jusqu'à Larry.
void drawGuide(cv::Mat& img, const Projector& pj, const std::vector<Vec2>& path, double time) {
  if (path.size() < 2) return;
  std::vector<P3> dots;
  const double spacing = 9.0, phase = std::fmod(time * 12.0, spacing);  // les points avancent vers Larry
  double acc = spacing - phase;
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec2 a = path[i - 1], b = path[i];
    const double len = cv::norm(b - a);
    while (acc <= len) {
      const Vec2 p = a + (b - a) * (acc / len);
      if (cv::norm(p) > 14.0) dots.emplace_back(p[0], p[1], 0.5);  // pas sur Larry
      acc += spacing;
    }
    acc -= len;
  }
  for (const cv::Point2f& q : pj.project(dots)) {
    cv::circle(img, q, 4, cv::Scalar(0, 0, 0), cv::FILLED, cv::LINE_AA);
    cv::circle(img, q, 3, cv::Scalar(255, 255, 255), cv::FILLED, cv::LINE_AA);
  }
}

/// Dessine un modèle Blender (.obj) dont l'origine est posée en `origin` (repère de la feuille, mm, Z vers le haut).
/// Rendu logiciel : triangles triés du plus loin au plus proche, faces arrière ignorées, ombrage plat.
void addModel(std::vector<Item>& items, const Projector& pj, const Mesh& mesh, P3 origin, Vec2 lean, double yaw,
              double scale, double bob) {
  if (mesh.empty()) return;
  const double k = 0.5;  // penchement : même loi que addLarry
  const double cy = std::cos(yaw), sy = std::sin(yaw);

  // 1) Sommets du modèle -> repère de la feuille (échelle, rotation autour de Z, penchement, rebond).
  std::vector<P3> world;
  world.reserve(mesh.vertices.size());
  for (const P3& v : mesh.vertices) {
    const double x = v.x * scale, y = v.y * scale, z = v.z * scale;
    const double rx = cy * x - sy * y, ry = sy * x + cy * y;
    world.emplace_back(origin.x + rx + k * lean[0] * z, origin.y + ry + k * lean[1] * z,
                       origin.z + z + (z > 1 ? bob : 0.0));
  }

  // 2) Projection de tous les sommets en un seul appel, profondeur par sommet.
  const std::vector<cv::Point2f> img2d = pj.project(world);
  std::vector<double> depth(world.size());
  for (size_t i = 0; i < world.size(); ++i) depth[i] = pj.depth(world[i]);

  // 3) Triangles visibles, ombrés. Lumière fixe dans le repère de la feuille.
  struct ShadedTri {
    double depth;
    cv::Point p[3];
    cv::Scalar color;
  };
  const P3 light = P3(-0.35, -0.4, 0.85) * (1.0 / std::sqrt(0.35 * 0.35 + 0.4 * 0.4 + 0.85 * 0.85));
  auto tris = std::make_shared<std::vector<ShadedTri>>();
  tris->reserve(mesh.tris.size());
  for (const Mesh::Tri& t : mesh.tris) {
    const cv::Point2f &a = img2d[t.v[0]], &b = img2d[t.v[1]], &c = img2d[t.v[2]];
    // Face arrière : en pixels (y vers le bas), une face tournée vers la caméra (sommets anti-horaires
    // vus de l'extérieur, convention Blender) a une aire signée négative. Si le modèle semble creux ou
    // disparaît, inverser ce signe : l'export a probablement des normales inversées.
    const double area2 = double(b.x - a.x) * (c.y - a.y) - double(b.y - a.y) * (c.x - a.x);
    if (area2 >= 0) continue;

    P3 n = (world[t.v[1]] - world[t.v[0]]).cross(world[t.v[2]] - world[t.v[0]]);
    const double len = std::sqrt(n.dot(n));
    if (len < 1e-9) continue;
    n *= 1.0 / len;
    const double shade = 0.4 + 0.6 * std::max(0.0, n.dot(light));

    const cv::Scalar base = mesh.materials[t.mat];
    ShadedTri s;
    s.depth = (depth[t.v[0]] + depth[t.v[1]] + depth[t.v[2]]) / 3.0;
    s.p[0] = cv::Point(cvRound(a.x), cvRound(a.y));
    s.p[1] = cv::Point(cvRound(b.x), cvRound(b.y));
    s.p[2] = cv::Point(cvRound(c.x), cvRound(c.y));
    s.color = cv::Scalar(base[0] * shade, base[1] * shade, base[2] * shade);
    tris->push_back(s);
  }
  if (tris->empty()) return;
  std::sort(tris->begin(), tris->end(), [](const ShadedTri& a, const ShadedTri& b) { return a.depth > b.depth; });

  // Le modèle entier est un seul Item, trié selon la profondeur de son origine parmi les murs et Larry.
  const double itemDepth = pj.depth(origin);
  items.push_back({itemDepth, [tris](cv::Mat& img) {
                     for (const ShadedTri& t : *tris) {
                       cv::fillConvexPoly(img, t.p, 3, t.color, cv::LINE_8);
                       cv::polylines(img, std::vector<cv::Point>(t.p, t.p + 3), true, t.color, 1, cv::LINE_AA);  // cache les jointures
                     }
                   }});
}

/// Bobby : ombre sur la feuille + sprite à la position projetée du centre de la boule.
void addBobby(std::vector<Item>& items, const Projector& pj, const Ball& ball, const cv::Mat& sprite) {
  const P3 center(ball.pos[0], ball.pos[1], ball.radius);
  const cv::Point2f pc = pj.project(center);
  const double diameter = 2.0 * ball.radius * pj.pxPerMm(center);
  items.push_back({pj.depth(center), [&sprite, pc, diameter](cv::Mat& img) {
                     blendSprite(img, sprite, pc, diameter);
                   }});
}

/// Alternative à addBobby : Bobby en modèle Blender (.obj), centré sur le centre de la boule.
/// L'échelle est automatique : le modèle est ajusté pour que son rayon corresponde à ball.radius.
/// Le visage (-x) est tourné vers la caméra (`eye`, repère de la feuille).
void addBobbyModel(std::vector<Item>& items, const Projector& pj, const Mesh& mesh, const Ball& ball, Vec2 eye) {
  const double r = mesh.boundingRadius();
  if (r <= 1e-9) return;
  const double yaw = std::atan2(ball.pos[1] - eye[1], ball.pos[0] - eye[0]);
  addModel(items, pj, mesh, P3(ball.pos[0], ball.pos[1], ball.radius), Vec2(0, 0), yaw, ball.radius / r, 0.0);
}

/// Position de la caméra au-dessus de la feuille : C = -R^T t.
Vec2 cameraOnSheet(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat R, t;
  cv::Rodrigues(rvec, R);
  R.convertTo(R, CV_64F);
  tvec.convertTo(t, CV_64F);
  const cv::Mat c = -R.t() * t.reshape(1, 3);
  return Vec2(c.at<double>(0), c.at<double>(1));
}

// ------------------------------------------------------------------ HUD

void outlinedText(cv::Mat& img, const std::string& s, cv::Point org, double scale, cv::Scalar color, int th) {
  cv::putText(img, s, org, cv::FONT_HERSHEY_DUPLEX, scale, cv::Scalar(0, 0, 0), th + 3, cv::LINE_AA);
  cv::putText(img, s, org, cv::FONT_HERSHEY_DUPLEX, scale, color, th, cv::LINE_AA);
}

void centeredText(cv::Mat& img, const std::string& s, int y, double scale, cv::Scalar color, int th) {
  int base = 0;
  cv::Size sz = cv::getTextSize(s, cv::FONT_HERSHEY_DUPLEX, scale, th, &base);
  outlinedText(img, s, {(img.cols - sz.width) / 2, y}, scale, color, th);
}

}  // namespace

void GameRenderer::drawSceneOpenCv(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                                   const Game& game, double time) const {
  if (rvec.empty() || tvec.empty()) return;
  Projector pj(cam, rvec, tvec);

  // Posés à plat sur la feuille (sous tout le reste) : coins refuges, chemin conseillé, sang, ombres.
  drawSafeCorners(img, pj, game.sheet());
  if (game.phase() == GamePhase::Ready) drawGuide(img, pj, guide_, time);
  for (const Splat& s : game.splats()) fillBlend(img, pj.project(discOnSheet(s.pos, s.radius, 14)), {20, 10, 150}, 0.85);
  const Ball& ball = game.ball();
  fillBlend(img, pj.project(discOnSheet(ball.pos + Vec2(2, 2), ball.radius * 0.9)), {0, 0, 0}, 0.4);
  const Vec2 larryPos = game.larryPosition();
  if (game.phase() != GamePhase::LarryCrushed && game.phase() != GamePhase::Victory)
    fillBlend(img, pj.project(discOnSheet(larryPos, 4.0)), {0, 0, 0}, 0.3);

  std::vector<Item> items;
  for (const Wall& w : game.borders()) addWall(items, pj, w, game.physics());
  for (const Wall& w : game.walls()) addWall(items, pj, w, game.physics());
  if (game.phase() != GamePhase::LarryCrushed && game.phase() != GamePhase::Victory)
    addLarry(items, pj, larryPos, game.larryLean(), time, game.buildAnim());
  for (const Wall& w : game.barricades()) addWall(items, pj, w, game.physics());
  for (const Fireball& f : game.fireballs()) addFireball(items, pj, f, time);
  if (game.phase() != GamePhase::Lost || game.lostReason().find("tombe") == std::string::npos) {
    // Modèle Blender s'il est chargé, sinon le sprite.
    if (!bobbyModel_.empty())
      addBobbyModel(items, pj, bobbyModel_, ball, cameraOnSheet(rvec, tvec));
    else
      addBobby(items, pj, ball, bobby_);
  }

  std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.depth > b.depth; });
  for (const Item& it : items) it.draw(img);
  if (showThoughts_ && game.phase() == GamePhase::Playing) drawThoughts(img, pj, game);
}

std::vector<cv::Point> GameRenderer::playAreaOutline(const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                                                     cv::Size2d sheet, double height) {
  // Pavé feuille x [0, height] : son enveloppe dans l'image contient tout ce que dessine le jeu.
  const double x = sheet.width / 2 + 1.0, y = sheet.height / 2 + 1.0;
  std::vector<cv::Point3d> box;
  for (double z : {0.0, height})
    for (const cv::Point2d c : {cv::Point2d(-x, -y), cv::Point2d(x, -y), cv::Point2d(x, y), cv::Point2d(-x, y)})
      box.emplace_back(c.x, c.y, z);
  std::vector<cv::Point2d> img;
  cv::projectPoints(box, rvec, tvec, cam.K, cam.dist, img);
  std::vector<cv::Point> pts, hull;
  for (const auto& p : img) pts.emplace_back(cvRound(std::clamp(p.x, -1e5, 1e5)), cvRound(std::clamp(p.y, -1e5, 1e5)));
  cv::convexHull(pts, hull);
  return hull;
}

void GameRenderer::keyOutsidePlayArea(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                                      cv::Size2d sheet) {
  cv::Mat outside(img.size(), CV_8U, cv::Scalar(255));
  cv::fillConvexPoly(outside, playAreaOutline(cam, rvec, tvec, sheet), cv::Scalar(0), cv::LINE_8);
  img.setTo(keyColor(), outside);
}

cv::Rect GameRenderer::menuButton(cv::Size img) {
  const int w = std::max(70, img.width / 7), h = std::max(26, img.height / 14);
  return {img.width - w - 8, 40, w, h};
}

void GameRenderer::drawMenuButton(cv::Mat& img, bool hover) {
  const cv::Rect r = menuButton(img.size());
  cv::rectangle(img, r, hover ? cv::Scalar(40, 40, 200) : cv::Scalar(50, 50, 50), cv::FILLED);
  cv::rectangle(img, r, cv::Scalar(255, 255, 255), hover ? 2 : 1, cv::LINE_AA);
  const double sc = r.height / 40.0;
  int base = 0;
  const cv::Size sz = cv::getTextSize("MENU", cv::FONT_HERSHEY_DUPLEX, sc, 1, &base);
  cv::putText(img, "MENU", {r.x + (r.width - sz.width) / 2, r.y + (r.height + sz.height) / 2},
              cv::FONT_HERSHEY_DUPLEX, sc, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
}

void GameRenderer::drawHud(cv::Mat& img, const Game& game, bool havePose, Vec2 accel) const {
  // Bandeau du haut
  cv::Mat bar = img(cv::Rect(0, 0, img.cols, std::min(img.rows, 34)));
  cv::Mat dark(bar.size(), bar.type(), cv::Scalar(0, 0, 0));
  cv::addWeighted(dark, 0.55, bar, 0.45, 0, bar);
  const LevelConfig& c = game.config();
  std::string info = cv::format("Niveau %d/%d | Murs %d/%d", c.number, kLevelCount, int(game.walls().size()),
                                LarryBuilder::kSlots);
  if (game.phase() == GamePhase::Playing) info += cv::format(" | mur dans %.0f s", std::max(0.0, game.nextWallIn()));
  // Larry s'adapte : niveau du joueur qu'il a estimé (-1 débutant .. +1 très fort).
  info += cv::format(" | Larry %s", game.playerSkill() > 0.25    ? "serieux"
                                    : game.playerSkill() < -0.25 ? "indulgent"
                                                                 : "normal");
  cv::putText(img, info, {8, 23}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);

  const int mid = img.rows / 2;
  const double big = img.cols / 640.0;  // taille du texte relative à la largeur de l'image
  switch (game.phase()) {
    case GamePhase::Ready: {
      // Feuille vue : textes en haut de l'image, pour ne pas cacher le chemin conseillé.
      const int y0 = havePose ? int(72 * big) : mid - int(40 * big);
      centeredText(img, cv::format("NIVEAU %d", c.number), y0, (havePose ? 1.0 : 1.3) * big, {0, 220, 255}, 2);
      static const char* hints[kLevelCount] = {
          "Ecrase Larry avant qu'il ne s'enferme !",
          "Attention aux murs trampoline",
          "Murs a pics : ne les touche pas !",
          "Boules de feu : ne reste pas immobile !",
          "Larry se deplace : il fuit tes chemins favoris",
          "Bords a pics : seul ton coin de depart est sur",
      };
      const std::string hint = hints[std::clamp(c.number, 1, kLevelCount) - 1];
      centeredText(img, hint, y0 + int(28 * big), 0.55 * big, {255, 255, 255}, 1);
      if (!havePose) {
        centeredText(img, "Montre la feuille a la camera", y0 + int(70 * big), 0.7 * big, {0, 200, 255}, 1);
      } else {
        int n = int(std::ceil(Game::kReadyTime - game.phaseTime()));
        centeredText(img, cv::format("Tiens la feuille comme 'a plat'... %d", std::max(1, n)), y0 + int(54 * big),
                     0.6 * big, {120, 255, 120}, 1);
        if (guide_.size() > 1)
          centeredText(img,
                       guideGames_ > 0 ? cv::format("Pointilles : chemin conseille (appris sur %d partie%s)",
                                                    guideGames_, guideGames_ > 1 ? "s" : "")
                                       : std::string("Pointilles : chemin le plus court - coins verts : a l'abri"),
                       img.rows - int(18 * big), 0.5 * big, {255, 255, 255}, 1);
      }
      break;
    }
    case GamePhase::Playing:
      if (!havePose) {
        centeredText(img, "Feuille perdue : jeu en pause", mid, 0.8 * big, {0, 200, 255}, 2);
      } else if (game.resumeIn() > 0) {
        centeredText(img, cv::format("Feuille retrouvee : tiens-la 'a plat'... %d", int(std::ceil(game.resumeIn()))),
                     int(72 * big), 0.7 * big, {120, 255, 120}, 2);
      }
      break;
    case GamePhase::LarryCrushed:
      centeredText(img, "LARRY ECRASE !", mid - int(10 * big), 1.4 * big, {40, 40, 230}, 3);
      centeredText(img, "BLOOD !!!", mid + int(35 * big), 1.0 * big, {40, 40, 230}, 2);
      break;
    case GamePhase::Lost:
      centeredText(img, "PERDU", mid - int(10 * big), 1.5 * big, {60, 60, 255}, 3);
      centeredText(img, game.lostReason(), mid + int(30 * big), 0.6 * big, {255, 255, 255}, 1);
      break;
    case GamePhase::Victory:
      centeredText(img, "VICTOIRE !", mid - int(10 * big), 1.5 * big, {0, 220, 255}, 3);
      centeredText(img, "Bobby a eu tout le sang qu'il voulait", mid + int(30 * big), 0.6 * big, {255, 255, 255}, 1);
      break;
  }

  // Niveau à bulle : où penche la feuille (et donc où roule Bobby).
  const int R = std::max(18, img.rows / 14);
  const cv::Point c0(img.cols - R - 12, img.rows - R - 12);
  cv::circle(img, c0, R, cv::Scalar(30, 30, 30), cv::FILLED, cv::LINE_AA);
  cv::circle(img, c0, R, cv::Scalar(200, 200, 200), 1, cv::LINE_AA);
  cv::circle(img, c0, R / 3, cv::Scalar(120, 120, 120), 1, cv::LINE_AA);
  Vec2 t = accel / std::max(1.0, game.physics().gravity);
  double m = cv::norm(t);
  if (m > 1.0) t /= m;
  // X de la feuille ~ droite de l'image, Y de la feuille ~ haut de l'image (feuille vue de face).
  cv::circle(img, c0 + cv::Point(cvRound(t[0] * (R - 5)), cvRound(-t[1] * (R - 5))), 5, cv::Scalar(40, 40, 230),
             cv::FILLED, cv::LINE_AA);
}

}  // namespace reva

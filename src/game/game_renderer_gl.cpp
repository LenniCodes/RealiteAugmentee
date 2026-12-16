// Rendu OpenGL du jeu : la scène (murs, pics, Larry, Bobby, boules de feu) devient une liste
// d'objets 3D dessinés par gl::SceneRenderer ; ce qui est posé à plat sur la feuille (sang,
// chemin conseillé, coins refuges, pensées de Larry) est dessiné dans une texture de la feuille.

#include "core/cv_geometry.hpp"
#include "core/config.hpp"
#include "game/game_renderer.hpp"
#include "game/sprites.hpp"
#include "render/gl/scene_renderer.hpp"

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>

namespace reva {

using gl::DrawItem;
using gl::Geometry;
using gl::Mat4;
using gl::Material;
using gl::Shading;

namespace {

cv::Vec3f rgb(int r, int g, int b) { return cv::Vec3f(r, g, b) / 255.f; }

const Material kBrick{{0.45f, 0.45f, 0.45f}, {0.8f, 0.8f, 0.8f}, {0.08f, 0.08f, 0.08f}, 8.f};
const Material kPlastic{{0.4f, 0.4f, 0.4f}, {0.8f, 0.8f, 0.8f}, {0.45f, 0.45f, 0.45f}, 40.f};
const Material kMetal{{0.35f, 0.35f, 0.38f}, {0.6f, 0.6f, 0.65f}, {0.9f, 0.9f, 0.95f}, 90.f};
const Material kWood{{0.45f, 0.45f, 0.45f}, {0.8f, 0.8f, 0.8f}, {0.1f, 0.1f, 0.1f}, 10.f};
const Material kSkin{{0.45f, 0.45f, 0.45f}, {0.8f, 0.8f, 0.8f}, {0.25f, 0.25f, 0.25f}, 20.f};
const Material kCloth{{0.4f, 0.4f, 0.4f}, {0.7f, 0.7f, 0.7f}, {0.05f, 0.05f, 0.05f}, 6.f};
const Material kGloss{{0.4f, 0.4f, 0.4f}, {0.8f, 0.8f, 0.8f}, {0.7f, 0.7f, 0.7f}, 60.f};

Mat4 at(cv::Vec3f p) { return gl::translation(p[0], p[1], p[2]); }

/// Cylindre de rayon r entre deux points (membres de Larry).
DrawItem limb(cv::Vec3f a, cv::Vec3f b, float r, cv::Vec3f color, const Material& m) {
  DrawItem it;
  it.geometry = Geometry::Cylinder;
  it.model = at(a) * gl::alignZ(b - a) * gl::scaling(r, r, float(cv::norm(b - a)));
  it.color = color;
  it.material = m;
  return it;
}

DrawItem ball(cv::Vec3f c, cv::Vec3f radii, cv::Vec3f color, const Material& m) {
  DrawItem it;
  it.geometry = Geometry::Sphere;
  it.model = at(c) * gl::scaling(radii[0], radii[1], radii[2]);
  it.color = color;
  it.material = m;
  return it;
}

}  // namespace

/// État du rendu OpenGL du jeu (pimpl de GameRenderer).
struct GlGameScene {
  gl::SceneRenderer scene;
  const gl::Texture2D* bobbyTex = nullptr;
  cv::Matx33f bobbyRot = cv::Matx33f::eye();  ///< orientation de la boule (elle roule)
  Vec2 lastBall{1e9, 1e9};
  std::vector<DrawItem> items;
  gl::SheetLayer layer;

  struct Part {
    const gl::Mesh* mesh;
    cv::Vec3f color;
  };
  std::vector<Part> bobbyParts;  ///< modèle Blender, un maillage par couleur ; vide : boule texturée

  explicit GlGameScene(const Mesh& model) {
    bobbyTex = scene.texture(makeBobbyTexture(1024));
    loadBobby(model);
  }

  /// Envoie le modèle au GPU, ramené au rayon 1. Normales adoucies, sauf aux arêtes vives (> 45°).
  void loadBobby(const Mesh& model) {
    const double radius = model.boundingRadius();
    if (model.empty() || radius <= 1e-9) return;
    std::vector<cv::Vec3f> faceN;  // longueur proportionnelle à l'aire
    std::vector<std::vector<int>> around(model.vertices.size());
    for (size_t i = 0; i < model.tris.size(); ++i) {
      const Mesh::Tri& t = model.tris[i];
      const cv::Point3d a = model.vertices[t.v[0]], n = (model.vertices[t.v[1]] - a).cross(model.vertices[t.v[2]] - a);
      faceN.emplace_back(float(n.x), float(n.y), float(n.z));
      for (int v : t.v) around[v].push_back(int(i));
    }
    for (size_t mat = 0; mat < model.materials.size(); ++mat) {
      std::vector<gl::Vertex> vertices;
      std::vector<unsigned> indices;
      for (size_t i = 0; i < model.tris.size(); ++i) {
        const float len = float(cv::norm(faceN[i]));
        if (model.tris[i].mat != int(mat) || len < 1e-12f) continue;
        for (int v : model.tris[i].v) {
          cv::Vec3f n(0, 0, 0);
          for (int f : around[v])
            if (faceN[f].dot(faceN[i]) > 0.707f * len * float(cv::norm(faceN[f]))) n += faceN[f];
          n = cv::normalize(n);
          const cv::Point3d p = model.vertices[v] * (1.0 / radius);
          indices.push_back(unsigned(vertices.size()));
          vertices.push_back({float(p.x), float(p.y), float(p.z), n[0], n[1], n[2], 0, 0});
        }
      }
      const cv::Scalar& c = model.materials[mat];
      if (!indices.empty())
        bobbyParts.push_back({scene.mesh(vertices, indices), cv::Vec3f(float(c[2]), float(c[1]), float(c[0])) / 255.f});
    }
  }

  void addWall(const Wall& w, const PhysicsParams& p) {
    const double grow = std::min(1.0, w.age / 0.35);
    const float h = float((w.outer ? p.borderHeight : p.wallHeight) * grow);
    if (h < 0.2f) return;
    const Vec2 ab = w.b - w.a;
    const float len = float(cv::norm(ab)), t = float(p.wallThickness);
    const Vec2 mid = (w.a + w.b) * 0.5;
    DrawItem it;
    it.geometry = Geometry::Box;
    it.shading = Shading::Wall;
    it.model = gl::translation(float(mid[0]), float(mid[1]), h / 2) * gl::rotationZ(float(std::atan2(ab[1], ab[0]))) *
               gl::scaling(len, t, h);
    it.size = cv::Vec3f(len, t, h);
    switch (w.type) {
      case WallType::Bouncy:
        it.pattern = 1, it.color = rgb(235, 190, 40), it.colorTop = rgb(250, 215, 90), it.detail = rgb(255, 255, 255);
        it.material = kPlastic;
        break;
      case WallType::Spiked:
        it.pattern = 2, it.color = rgb(120, 115, 115), it.colorTop = rgb(175, 175, 175), it.detail = rgb(60, 60, 60);
        it.material = kMetal;
        break;
      case WallType::Border:
        it.pattern = 3, it.color = rgb(160, 115, 70), it.colorTop = rgb(200, 160, 110), it.detail = rgb(110, 75, 45);
        it.material = kWood;
        break;
      case WallType::Normal:
        it.pattern = 0, it.color = rgb(175, 95, 60), it.colorTop = rgb(225, 160, 120), it.detail = rgb(225, 215, 200);
        it.material = kBrick;
        break;
    }
    items.push_back(it);

    // Pics sur les grandes faces (enceinte : côté terrain seulement), comme le rendu OpenCV.
    if (w.type == WallType::Spiked && grow >= 1.0) {
      const Vec2 along = ab / std::max(1e-9, double(len));
      const Vec2 nHat(-along[1], along[0]);
      const int nSpikes = std::max(3, int(len / 7.0));
      const float hw = std::min(3.f, len / nSpikes * 0.42f), hz = std::min(h * 0.32f, 3.2f), reach = 5.f;
      for (int side : {-1, 1}) {
        if (w.outer && (nHat * side).dot(mid) > 0) continue;
        const cv::Vec3f dir(float(nHat[0] * side), float(nHat[1] * side), 0.f), up(0, 0, 1);
        const cv::Vec3f y = up.cross(dir);
        cv::Matx33f R;
        for (int r = 0; r < 3; ++r) R(r, 0) = dir[r], R(r, 1) = y[r], R(r, 2) = up[r];
        for (int i = 0; i < nSpikes; ++i) {
          const Vec2 m = w.a + ab * ((i + 0.5) / nSpikes) + nHat * (side * t / 2.0);
          DrawItem s;
          s.geometry = Geometry::Spike;
          s.shading = Shading::Wall;
          s.pattern = 4;
          s.color = s.colorTop = rgb(215, 215, 222);
          s.material = kMetal;
          s.size = cv::Vec3f(reach, 2 * hw, 2 * hz);
          s.model = gl::translation(float(m[0]), float(m[1]), h * 0.5f) * gl::fromRotation(R) *
                    gl::scaling(reach, 2 * hw, 2 * hz);
          items.push_back(s);
        }
      }
    }
  }

  void addLarry(Vec2 pos, Vec2 lean, double time, double buildAnim, cv::Vec3f eye) {
    const float bob = float(0.8 * std::sin(time * 3.0)), k = 0.5f, size = 0.75f;
    auto pt = [&](float x, float y, float z) {
      x *= size, y *= size, z *= size;
      return cv::Vec3f(float(pos[0]) + x + k * float(lean[0]) * z, float(pos[1]) + y + k * float(lean[1]) * z,
                       z + (z > 1 ? bob : 0.f));
    };
    const bool building = buildAnim > 0;
    const float hand = building ? 40.f : 21.f, handX = building ? 7.f : 11.f;
    // Larry regarde la caméra (comme le dessin OpenCV) : axes « face » et « côté » horizontaux.
    cv::Vec3f face(eye[0] - float(pos[0]), eye[1] - float(pos[1]), 0.f);
    face = cv::norm(face) > 1e-3 ? cv::normalize(face) : cv::Vec3f(0, -1, 0);
    const cv::Vec3f side = cv::Vec3f(0, 0, 1).cross(face);
    auto off = [&](cv::Vec3f c, float f, float s, float z) { return c + face * f + side * s + cv::Vec3f(0, 0, z); };
    const cv::Vec3f footL = off(pt(0, 0, 0), 0, -4 * size, 0), footR = off(pt(0, 0, 0), 0, 4 * size, 0);
    const cv::Vec3f hips = pt(0, 0, 16), shoulders = pt(0, 0, 29), head = pt(0, 0, 35.5f);
    const cv::Vec3f handL = off(pt(0, 0, hand), 0, -handX * size, 0), handR = off(pt(0, 0, hand), 0, handX * size, 0);
    const cv::Vec3f body = rgb(35, 35, 40), skin = rgb(235, 190, 150), helmet = rgb(255, 205, 0);
    const float limbR = 0.75f * size * 1.4f;
    items.push_back(limb(footL, hips, limbR, rgb(40, 60, 120), kCloth));
    items.push_back(limb(footR, hips, limbR, rgb(40, 60, 120), kCloth));
    items.push_back(limb(hips, shoulders, limbR * 1.6f, rgb(230, 110, 20), kCloth));  // gilet orange
    items.push_back(limb(shoulders, handL, limbR, body, kCloth));
    items.push_back(limb(shoulders, handR, limbR, body, kCloth));
    const float headR = 5.5f * size;
    items.push_back(ball(head, {headR, headR, headR}, skin, kSkin));
    for (float s : {-1.f, 1.f})  // yeux
      items.push_back(ball(off(head, headR * 0.85f, s * headR * 0.35f, headR * 0.1f), {0.8f, 0.8f, 0.8f},
                           rgb(15, 15, 15), kGloss));
    items.push_back(ball(head + cv::Vec3f(0, 0, headR * 0.3f), {headR * 1.08f, headR * 1.08f, headR * 0.85f}, helmet,
                         kGloss));  // casque de chantier
    DrawItem brim = limb(head + cv::Vec3f(0, 0, headR * 0.25f), head + cv::Vec3f(0, 0, headR * 0.4f), headR * 1.45f,
                         rgb(240, 175, 0), kGloss);
    items.push_back(brim);
    if (building) {  // brique tenue au-dessus de la tête
      DrawItem b;
      b.geometry = Geometry::Box;
      b.shading = Shading::Wall;
      b.pattern = 0;
      b.color = b.colorTop = rgb(175, 95, 60);
      b.detail = rgb(225, 215, 200);
      b.material = kBrick;
      b.size = cv::Vec3f(10, 4, 4);
      const cv::Vec3f c = (handL + handR) * 0.5f;
      b.model = at(c) * gl::fromRotation(cv::Matx33f(side[0], face[0], 0, side[1], face[1], 0, 0, 0, 1)) *
                gl::scaling(10 * size, 4 * size, 4 * size);
      items.push_back(b);
    }
  }

  void addBobby(const Ball& b, cv::Vec3f eye) {
    const float r = float(b.radius);
    const Vec2 step = b.pos - lastBall;
    const cv::Vec3f c(float(b.pos[0]), float(b.pos[1]), r);
    if (cv::norm(step) > 30.0) {
      // Nouvelle partie (ou téléportation) : le visage regarde la caméra.
      const cv::Vec3f f = cv::normalize(eye - c), x = -f;
      const cv::Vec3f y = cv::normalize(cv::Vec3f(0, 0, 1).cross(x)), z = x.cross(y);
      for (int i = 0; i < 3; ++i) bobbyRot(i, 0) = x[i], bobbyRot(i, 1) = y[i], bobbyRot(i, 2) = z[i];
    } else if (cv::norm(step) > 1e-6) {
      // Roulement sans glisser : rotation d'angle d/r autour de z x déplacement.
      const cv::Vec3f axis = cv::Vec3f(0, 0, 1).cross(cv::Vec3f(float(step[0]), float(step[1]), 0));
      const cv::Vec3f rv = cv::normalize(axis) * float(cv::norm(step) / r);
      cv::Matx33f dR;
      cv::Rodrigues(rv, dR);
      bobbyRot = dR * bobbyRot;
      cv::SVD svd(cv::Mat(bobbyRot), cv::SVD::FULL_UV);  // reste une rotation malgré les arrondis
      bobbyRot = cv::Matx33f(cv::Mat(svd.u * svd.vt));
    }
    lastBall = b.pos;
    DrawItem it;
    it.geometry = Geometry::Sphere;
    it.model = at(c) * gl::fromRotation(bobbyRot) * gl::scaling(r, r, r);
    it.material = kPlastic;
    if (bobbyParts.empty()) {
      it.texture = bobbyTex;
      items.push_back(it);
    }
    for (const Part& part : bobbyParts) {
      it.mesh = part.mesh;
      it.color = part.color;
      items.push_back(it);
    }
  }

  void addFireball(const Fireball& f, double time) {
    const Vec2 back = f.vel / std::max(1e-9, cv::norm(f.vel));
    for (int i = 3; i >= 0; --i) {
      const Vec2 p = f.pos - back * (i * f.radius * 1.3);
      const float pulse = float(1.0 + 0.15 * std::sin(time * 25.0 + i));
      const float r = float(f.radius * (1.0 - 0.18 * i)) * pulse * 1.2f;
      DrawItem it;
      it.geometry = Geometry::Sphere;
      it.shading = Shading::Fire;
      it.model = gl::translation(float(p[0]), float(p[1]), 6.f) * gl::scaling(r, r, r);
      it.intensity = 1.f - 0.2f * i;
      items.push_back(it);
    }
  }
};

// ------------------------------------------------------------------ dessins à plat sur la feuille

namespace {

/// Image de la feuille vue de dessus : 1 mm = s px, origine au centre.
struct SheetCanvas {
  cv::Mat img;  // BGRA prémultiplié
  cv::Size2d sheet;
  float s;
  cv::Point2f px(Vec2 p) const { return {float((p[0] + sheet.width / 2) * s), float((p[1] + sheet.height / 2) * s)}; }
  std::vector<cv::Point> poly(const std::vector<Vec2>& v) const {
    std::vector<cv::Point> o;
    for (const Vec2& q : v) {
      const cv::Point2f p = px(q);
      o.emplace_back(cvRound(p.x), cvRound(p.y));
    }
    return o;
  }
  static cv::Scalar opaque(cv::Scalar bgr) { return cv::Scalar(bgr[0], bgr[1], bgr[2], 255); }
  /// Polygone semi-transparent : mélange en prémultiplié (couleur et alpha ensemble).
  void fill(const std::vector<Vec2>& v, cv::Scalar bgr, double alpha) {
    std::vector<cv::Point> pts = poly(v);
    const cv::Rect box = cv::boundingRect(pts) & cv::Rect(0, 0, img.cols, img.rows);
    if (box.area() <= 0) return;
    cv::Mat roi = img(box), layer = roi.clone();
    for (auto& p : pts) p -= box.tl();
    cv::fillPoly(layer, std::vector<std::vector<cv::Point>>{pts}, opaque(bgr), cv::LINE_AA);
    cv::addWeighted(layer, alpha, roi, 1.0 - alpha, 0.0, roi);
  }
};

std::vector<Vec2> disc(Vec2 c, double r, int n) {
  std::vector<Vec2> v;
  for (int i = 0; i < n; ++i) v.emplace_back(c[0] + r * std::cos(2 * CV_PI * i / n), c[1] + r * std::sin(2 * CV_PI * i / n));
  return v;
}

void drawFlat(SheetCanvas& c, const Game& game, const std::vector<Vec2>& guide, bool thoughts, double time) {
  // Coins refuges.
  for (int sx : {-1, 1})
    for (int sy : {-1, 1}) {
      const Vec2 corner(sx * c.sheet.width / 2, sy * c.sheet.height / 2);
      std::vector<Vec2> arc;
      const double a0 = std::atan2(-sy, 0.0), a1 = std::atan2(0.0, -sx);
      double from = std::min(a0, a1), to = std::max(a0, a1);
      if (to - from > CV_PI) std::swap(from, to), to += 2 * CV_PI;
      for (int i = 0; i <= 12; ++i) {
        const double a = from + (to - from) * i / 12;
        arc.emplace_back(corner[0] + kSafeCornerRadius * std::cos(a), corner[1] + kSafeCornerRadius * std::sin(a));
      }
      std::vector<Vec2> pie = arc;
      pie.insert(pie.begin(), corner);
      c.fill(pie, {120, 220, 120}, 0.28);
      cv::polylines(c.img, c.poly(arc), false, SheetCanvas::opaque({60, 170, 60}), 2, cv::LINE_AA);
    }
  // Chemin conseillé (avant le départ) : pointillés qui avancent vers Larry.
  if (game.phase() == GamePhase::Ready && guide.size() > 1) {
    const double spacing = 9.0, phase = std::fmod(time * 12.0, spacing);
    double acc = spacing - phase;
    for (size_t i = 1; i < guide.size(); ++i) {
      const Vec2 a = guide[i - 1], b = guide[i];
      const double len = cv::norm(b - a);
      while (acc <= len) {
        const Vec2 p = a + (b - a) * (acc / len);
        if (cv::norm(p) > 14.0) {
          cv::circle(c.img, c.px(p), int(2.2 * c.s), SheetCanvas::opaque({0, 0, 0}), cv::FILLED, cv::LINE_AA);
          cv::circle(c.img, c.px(p), int(1.6 * c.s), SheetCanvas::opaque({255, 255, 255}), cv::FILLED, cv::LINE_AA);
        }
        acc += spacing;
      }
      acc -= len;
    }
  }
  // Taches de sang.
  for (const Splat& s : game.splats()) c.fill(disc(s.pos, s.radius, 18), {20, 10, 150}, 0.85);
  // Ce que pense Larry.
  if (thoughts && game.phase() == GamePhase::Playing) {
    const LarryThoughts& th = game.larryThoughts();
    if (th.path.size() > 1) cv::polylines(c.img, c.poly(th.path), false, SheetCanvas::opaque({255, 200, 0}), 3, cv::LINE_AA);
    for (size_t i = 0; i < th.predicted.size(); i += 2)
      cv::circle(c.img, c.px(th.predicted[i]), 3, SheetCanvas::opaque({0, 140, 255}), cv::FILLED, cv::LINE_AA);
    if (th.haveAim)
      cv::drawMarker(c.img, c.px(th.aim), SheetCanvas::opaque({30, 30, 255}), cv::MARKER_TILTED_CROSS, 20, 3, cv::LINE_AA);
    if (th.haveDestination) {
      cv::line(c.img, c.px(game.larryPosition()), c.px(th.destination), SheetCanvas::opaque({200, 120, 255}), 2, cv::LINE_AA);
      cv::drawMarker(c.img, c.px(th.destination), SheetCanvas::opaque({200, 120, 255}), cv::MARKER_DIAMOND, 18, 3,
                     cv::LINE_AA);
    }
  }
}

}  // namespace

// ------------------------------------------------------------------ GameRenderer, partie OpenGL

// Constructeur et destructeur ici : GlGameScene y est complet (unique_ptr).
GameRenderer::GameRenderer(const std::string& assetDir) : bobby_(loadBobbySprite(assetDir)), bobbyModel_(Mesh::loadObj(assetDir + "/bobby.obj")) {
  // Dans bobby.obj, le visage est vers +x et le haut vers +y ; dans le jeu, visage -x et haut +z.
  bobbyModel_.rotate(cv::Matx33d(-1, 0, 0, 0, 0, 1, 0, 1, 0));
}
GameRenderer::~GameRenderer() = default;

void GameRenderer::enableOpenGl() {
  if (!gl_) gl_ = std::make_unique<GlGameScene>(bobbyModel_);
}

void GameRenderer::disableOpenGl() { gl_.reset(); }

std::string GameRenderer::openGlDescription() const { return gl_ ? gl_->scene.description() : std::string(); }

void GameRenderer::drawScene(cv::Mat& img, const CameraParams& cam, const cv::Mat& rvec, const cv::Mat& tvec,
                             const Game& game, double time) {
  if (!gl_) {
    drawSceneOpenCv(img, cam, rvec, tvec, game, time);
    return;
  }
  if (rvec.empty() || tvec.empty()) return;
  GlGameScene& g = *gl_;
  // Position de la caméra dans le repère de la feuille : C = -R^T t.
  cv::Mat R, t;
  cv::Rodrigues(rvec, R);
  tvec.convertTo(t, CV_64F);
  R.convertTo(R, CV_64F);
  const cv::Mat C = -R.t() * t;
  const cv::Vec3f eye(float(C.at<double>(0)), float(C.at<double>(1)), float(C.at<double>(2)));

  g.items.clear();
  const PhysicsParams& p = game.physics();
  for (const Wall& w : game.borders()) g.addWall(w, p);
  for (const Wall& w : game.walls()) g.addWall(w, p);
  for (const Wall& w : game.barricades()) g.addWall(w, p);
  if (game.phase() != GamePhase::LarryCrushed && game.phase() != GamePhase::Victory)
    g.addLarry(game.larryPosition(), game.larryLean(), time, game.buildAnim(), eye);
  for (const Fireball& f : game.fireballs()) g.addFireball(f, time);
  if (game.phase() != GamePhase::Lost || game.lostReason().find("tombe") == std::string::npos)
    g.addBobby(game.ball(), eye);

  // Dessins à plat : texture de la feuille (réutilisée d'une image à l'autre).
  const float s = config::kDecalPxPerMm;
  const cv::Size decalSize(int(game.sheet().width * s), int(game.sheet().height * s));
  if (g.layer.decalBgra.size() != decalSize) g.layer.decalBgra.create(decalSize, CV_8UC4);
  g.layer.decalBgra.setTo(cv::Scalar::all(0));
  g.layer.sizeMm = game.sheet();
  SheetCanvas canvas{g.layer.decalBgra, game.sheet(), s};
  drawFlat(canvas, game, guide_, showThoughts_, time);

  gl::FrameInput in;
  in.camera = img;
  in.cam = &cam;
  in.rvec = rvec;
  in.tvec = tvec;
  in.background = virtualBackground_ ? gl::Background::Virtual : gl::Background::Camera;
  in.time = time;
  cv::Mat out;
  g.scene.render(in, g.items, &g.layer, out);
  img = out;
}

}  // namespace reva

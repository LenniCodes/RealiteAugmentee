#include "render/gl/scene_renderer.hpp"

#include "core/config.hpp"
#include "gl_platform.hpp"
#include "shaders.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <deque>

namespace reva::gl {

struct SceneRenderer::Impl {
  Shader depth, background, sky, sheet, phong, wall, fire;
  Mesh box, sphere, cylinder, spike, quad;
  RenderTarget target;
  ShadowMap shadow;
  CubeMap skyMap;
  Texture2D wood, decal;
  std::deque<Texture2D> textures;  // textures chargées par l'appelant (adresses stables)

  std::deque<Mesh> meshes;         // maillages chargés par l'appelant

  const Mesh& mesh(const DrawItem& it) const {
    if (it.mesh) return *it.mesh;
    switch (it.geometry) {
      case Geometry::Sphere: return sphere;
      case Geometry::Cylinder: return cylinder;
      case Geometry::Spike: return spike;
      case Geometry::Quad: return quad;
      case Geometry::Box: break;
    }
    return box;
  }
};

namespace {
Shader build(const shaders::Source& s) { return Shader(s.name, s.vertex, s.fragment); }
cv::Vec3f lightFromConfig() {
  const cv::Vec3f d(config::kLightDir[0], config::kLightDir[1], config::kLightDir[2]);
  return cv::normalize(d) * 650.f;
}
}  // namespace

SceneRenderer::SceneRenderer() : impl_(std::make_unique<Impl>()), lightPos_(lightFromConfig()) {
  Impl& m = *impl_;
  m.depth = build(shaders::depth());
  m.background = build(shaders::background());
  m.sky = build(shaders::sky());
  m.sheet = build(shaders::sheet());
  m.phong = build(shaders::phong());
  m.wall = build(shaders::wall());
  m.fire = build(shaders::fire());
  m.box = Mesh::box();
  m.sphere = Mesh::uvSphere(config::kSphereSlices, config::kSphereStacks);
  m.cylinder = Mesh::cylinder(20);
  m.spike = Mesh::spike();
  m.quad = Mesh::quad();
  m.shadow.resize(config::kShadowMapSize);
  m.skyMap.upload(makeSkyFaces(256, cv::normalize(lightPos_)));
  m.wood.upload(makeWoodTexture(512), true, true);
  checkGl("initialisation du rendu");
}

SceneRenderer::~SceneRenderer() = default;

std::string SceneRenderer::description() const { return context_.description(); }

const Texture2D* SceneRenderer::texture(const cv::Mat& img, bool repeat) {
  impl_->textures.emplace_back();
  impl_->textures.back().upload(img, true, repeat);
  return &impl_->textures.back();
}

const Mesh* SceneRenderer::mesh(const std::vector<Vertex>& vertices, const std::vector<unsigned>& indices) {
  impl_->meshes.emplace_back(vertices, indices);
  return &impl_->meshes.back();
}

void SceneRenderer::render(const FrameInput& in, const std::vector<DrawItem>& items, const SheetLayer* sheet,
                           cv::Mat& out) {
  Impl& m = *impl_;
  context_.makeCurrent();
  const cv::Size size = in.camera.size();
  m.target.resize(size, config::kMsaaSamples);
  const bool havePose = in.cam && !in.rvec.empty() && !in.tvec.empty();
  const bool virtualBg = havePose && in.background == Background::Virtual;

  Mat4 view = Mat4::eye(), proj = Mat4::eye();
  if (havePose) {
    view = viewFromPose(in.rvec, in.tvec);
    proj = projectionFromIntrinsics(in.cam->K, size, config::kNearMm, config::kFarMm);
  }
  // Lumière ponctuelle au-dessus de la feuille : sa carte d'ombre est une vue en perspective.
  const Mat4 lightVP = perspective(float(CV_PI) / 3.f, 1.f, 100.f, 2000.f) *
                       lookAt(lightPos_, cv::Vec3f(0, 0, 0), cv::Vec3f(0, 1, 0));

  // 1. Ombres : profondeur des objets vue depuis la lumière.
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDisable(GL_BLEND);
  m.shadow.bindForDrawing();
  glClear(GL_DEPTH_BUFFER_BIT);
  if (havePose) {
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 2.f);
    m.depth.use();
    m.depth.set("uLightVP", lightVP);
    for (const DrawItem& it : items) {
      if (!it.castShadow || it.shading == Shading::Fire) continue;
      m.depth.set("uModel", it.model);
      m.mesh(it).draw();
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
  }

  // 2. Fond.
  m.target.bindForDrawing();
  glClearColor(0, 0, 0, 1);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  if (virtualBg) {
    m.sky.use();
    m.sky.set("uInvProj", Mat4(proj.inv()));
    m.sky.set("uInvView", Mat4(view.inv()));
    m.sky.set("uSky", 0);
    m.skyMap.bind(0);
  } else {
    cameraTex_.upload(in.camera);  // même texture à chaque image : seulement les pixels changent
    m.background.use();
    m.background.set("uImage", 0);
    cameraTex_.bind(0);
  }
  m.quad.draw();
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);

  if (havePose) {
    const Mat4 invView = view.inv();
    const cv::Vec3f eye(invView(0, 3), invView(1, 3), invView(2, 3));
    const cv::Mat k = [&] {
      cv::Mat f;
      in.cam->K.convertTo(f, CV_32F);
      return f;
    }();
    const std::array<float, 5> dist = distortionCoeffs(*in.cam);
    auto common = [&](const Shader& s) {
      s.use();
      s.set("uView", view);
      s.set("uProj", proj);
      s.set("uK", cv::Vec4f(k.at<float>(0, 0), k.at<float>(1, 1), k.at<float>(0, 2), k.at<float>(1, 2)));
      s.setArray("uDist", dist.data(), 5);
      s.set("uViewport", cv::Vec2f(float(size.width), float(size.height)));
      s.set("uLightPos", lightPos_);
      s.set("uLightColor", cv::Vec3f(1.f, 0.97f, 0.92f));
      s.set("uEye", eye);
      s.set("uLightVP", lightVP);
      s.set("uShadowMap", 1);
      s.set("uShadowTexel", 1.f / float(m.shadow.size()));
    };
    auto material = [](const Shader& s, const Material& mt) {
      s.set("uAmbient", mt.ambient);
      s.set("uDiffuse", mt.diffuse);
      s.set("uSpecular", mt.specular);
      s.set("uShininess", mt.shininess);
    };
    m.shadow.bind(1);

    // 3a. Mode virtuel : table en bois sous la feuille.
    if (virtualBg) {
      common(m.phong);
      material(m.phong, Material{{0.45f, 0.45f, 0.45f}, {0.75f, 0.75f, 0.75f}, {0.15f, 0.15f, 0.15f}, 16.f});
      m.phong.set("uModel", translation(-380.f, -280.f, -0.6f) * scaling(760.f, 560.f, 1.f));
      m.phong.set("uUseTexture", 1);
      m.phong.set("uTexture", 0);
      m.phong.set("uAlpha", 1.f);
      m.wood.bind(0);
      m.quad.draw();
    }

    // 3b. Feuille : ombres reçues + dessins à plat (mélange prémultiplié).
    if (sheet) {
      common(m.sheet);
      material(m.sheet, Material{{0.55f, 0.55f, 0.55f}, {0.5f, 0.5f, 0.5f}, {0.05f, 0.05f, 0.05f}, 8.f});
      const float w = float(sheet->sizeMm.width), h = float(sheet->sizeMm.height);
      m.sheet.set("uModel", translation(-w / 2, -h / 2, 0.f) * scaling(w, h, 1.f));
      m.sheet.set("uPaper", virtualBg ? 1 : 0);
      m.sheet.set("uDecal", 2);
      m.decal.upload(sheet->decalBgra);
      m.decal.bind(2);
      glEnable(GL_BLEND);
      glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
      glDepthMask(GL_FALSE);  // la feuille ne cache rien : les objets posés dessus restent entiers
      m.quad.draw();
      glDepthMask(GL_TRUE);
      glDisable(GL_BLEND);
    }

    // 3c. Objets opaques, chacun avec le programme de son type.
    for (const DrawItem& it : items) {
      if (it.shading == Shading::Fire) continue;
      const Shader& s = it.shading == Shading::Wall ? m.wall : m.phong;
      common(s);
      material(s, it.material);
      s.set("uModel", it.model);
      s.set("uColor", it.color);
      if (it.shading == Shading::Wall) {
        s.set("uColorTop", it.colorTop);
        s.set("uDetail", it.detail);
        s.set("uSize", it.size);
        s.set("uPattern", it.pattern);
      } else {
        s.set("uUseTexture", it.texture ? 1 : 0);
        s.set("uAlpha", 1.f);
        if (it.texture) {
          s.set("uTexture", 0);
          it.texture->bind(0);
        }
      }
      m.mesh(it).draw();
    }

    // 4. Feu : lumière ajoutée à l'image, sans masquer ce qui est derrière.
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE);
    glDepthMask(GL_FALSE);
    m.fire.use();
    for (const DrawItem& it : items) {
      if (it.shading != Shading::Fire) continue;
      common(m.fire);
      m.fire.set("uModel", it.model);
      m.fire.set("uTime", float(in.time));
      m.fire.set("uIntensity", it.intensity);
      m.mesh(it).draw();
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
  }

  // 5. Anti-crénelage résolu, puis lecture de l'image.
  m.target.readBgr(out);
  checkGl("rendu de l'image");
}

// ------------------------------------------------------------------ textures générées

namespace {
float hash2(float x, float y) {
  const float h = std::sin(x * 127.1f + y * 311.7f) * 43758.5453f;
  return h - std::floor(h);
}
float valueNoise(float x, float y) {
  const float ix = std::floor(x), iy = std::floor(y), fx = x - ix, fy = y - iy;
  const float sx = fx * fx * (3 - 2 * fx), sy = fy * fy * (3 - 2 * fy);
  const float a = hash2(ix, iy), b = hash2(ix + 1, iy), c = hash2(ix, iy + 1), d = hash2(ix + 1, iy + 1);
  return (a + (b - a) * sx) + ((c + (d - c) * sx) - (a + (b - a) * sx)) * sy;
}
float fbm(float x, float y) {
  float s = 0, amp = 0.5f;
  for (int i = 0; i < 4; ++i, x *= 2.03f, y *= 2.03f, amp *= 0.5f) s += amp * valueNoise(x, y);
  return s;
}
cv::Vec3f mix3(cv::Vec3f a, cv::Vec3f b, float t) { return a + (b - a) * std::clamp(t, 0.f, 1.f); }

/// Couleur du ciel dans la direction d (z = haut), RGB 0..1.
cv::Vec3f skyColor(cv::Vec3f d, cv::Vec3f sun) {
  const float elev = d[2];
  const float az = std::atan2(d[1], d[0]);
  // Montagnes bleutées à l'horizon, prairie en dessous.
  const float ridge = 0.05f + 0.07f * fbm(az * 2.2f + 10.f, 0.3f) + 0.03f * std::sin(az * 5.f);
  if (elev < 0.f) {
    const float t = std::min(1.f, -elev * 3.f);
    const float n = fbm(d[0] / (-elev + 0.05f) * 0.4f, d[1] / (-elev + 0.05f) * 0.4f);
    return mix3(cv::Vec3f(0.55f, 0.68f, 0.52f), cv::Vec3f(0.24f, 0.46f, 0.18f) * (0.8f + 0.4f * n), t);
  }
  if (elev < ridge) {
    const float t = elev / ridge;
    return mix3(cv::Vec3f(0.36f, 0.45f, 0.55f), cv::Vec3f(0.5f, 0.6f, 0.7f), t * 0.6f);
  }
  cv::Vec3f c = mix3(cv::Vec3f(0.82f, 0.88f, 0.95f), cv::Vec3f(0.28f, 0.5f, 0.88f), std::pow(elev, 0.6f));
  // Nuages : bruit projeté sur un plafond.
  const float k = 1.f / (elev + 0.08f);
  const float cl = fbm(d[0] * k * 1.4f + 3.f, d[1] * k * 1.4f);
  c = mix3(c, cv::Vec3f(1.f, 1.f, 1.f), std::clamp((cl - 0.52f) * 3.f, 0.f, 0.85f) * std::min(1.f, elev * 6.f));
  const float sd = std::max(0.f, d.dot(sun));
  c += cv::Vec3f(1.f, 0.9f, 0.7f) * (std::pow(sd, 400.f) * 2.f + std::pow(sd, 12.f) * 0.25f);
  return c;
}
}  // namespace

std::vector<cv::Mat> makeSkyFaces(int n, cv::Vec3f sun) {
  std::vector<cv::Mat> faces;
  for (int f = 0; f < 6; ++f) {
    cv::Mat img(n, n, CV_8UC3);
    for (int j = 0; j < n; ++j)
      for (int i = 0; i < n; ++i) {
        const float sc = 2.f * (i + 0.5f) / n - 1.f, tc = 2.f * (j + 0.5f) / n - 1.f;
        cv::Vec3f s;  // direction du cubemap (conventions OpenGL des faces)
        switch (f) {
          case 0: s = {1, -tc, -sc}; break;
          case 1: s = {-1, -tc, sc}; break;
          case 2: s = {sc, 1, tc}; break;
          case 3: s = {sc, -1, -tc}; break;
          case 4: s = {sc, -tc, 1}; break;
          default: s = {-sc, -tc, -1}; break;
        }
        // Le shader échantillonne (d.x, d.z, -d.y) : on revient au repère de la feuille.
        const cv::Vec3f d = cv::normalize(cv::Vec3f(s[0], -s[2], s[1]));
        const cv::Vec3f c = skyColor(d, sun);
        img.at<cv::Vec3b>(j, i) = cv::Vec3b(cv::saturate_cast<uchar>(c[2] * 255), cv::saturate_cast<uchar>(c[1] * 255),
                                            cv::saturate_cast<uchar>(c[0] * 255));
      }
    faces.push_back(img);
  }
  return faces;
}

cv::Mat makeWoodTexture(int n) {
  cv::Mat img(n, n, CV_8UC3);
  for (int y = 0; y < n; ++y)
    for (int x = 0; x < n; ++x) {
      const float u = float(x) / n, v = float(y) / n;
      const float plank = std::floor(v * 5.f);
      // Veines le long des planches (axe u), légèrement ondulées.
      const float grain = std::sin(v * 5.f * 38.f + 5.f * fbm(u * 3.f + plank * 7.f, v * 6.f));
      const float seam = std::abs(v * 5.f - plank - 0.5f) > 0.485f ? 0.55f : 1.f;
      const float shade = (0.8f + 0.07f * grain + 0.1f * fbm(u * 20.f, v * 2.f) + 0.1f * hash2(plank, 3.f)) * seam;
      img.at<cv::Vec3b>(y, x) = cv::Vec3b(cv::saturate_cast<uchar>(55 * shade), cv::saturate_cast<uchar>(105 * shade),
                                          cv::saturate_cast<uchar>(160 * shade));
    }
  return img;
}

}  // namespace reva::gl

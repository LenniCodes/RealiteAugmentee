#ifndef RENDER_GL_SCENE_RENDERER_HPP
#define RENDER_GL_SCENE_RENDERER_HPP

#include "core/cv_geometry.hpp"
#include "core/types.hpp"
#include "render/gl/gl_objects.hpp"

#include <memory>
#include <vector>

namespace reva::gl {

/// Fond de l'image : la caméra (réalité augmentée) ou un monde virtuel (ciel + table).
enum class Background { Camera, Virtual };

/// Propriétés de matériau du modèle de Phong (couleurs en RGB, 0 à 1).
struct Material {
  cv::Vec3f ambient{0.35f, 0.35f, 0.35f};  ///< part de la couleur éclairée par l'ambiance
  cv::Vec3f diffuse{0.8f, 0.8f, 0.8f};     ///< part diffuse (Lambert)
  cv::Vec3f specular{0.2f, 0.2f, 0.2f};    ///< reflet (couleur de la tache spéculaire)
  float shininess = 24.f;                  ///< brillance : plus elle est grande, plus le reflet est petit
};

enum class Geometry { Box, Sphere, Cylinder, Spike, Quad };

/// Programme utilisé : un par type de géométrie.
enum class Shading {
  Phong,  ///< couleur unie ou texture (personnages, Bobby, cube)
  Wall,   ///< motifs procéduraux de murs
  Fire,   ///< émissif additif (boules de feu)
};

/// Un objet à dessiner : maillage partagé + matrice de modèle (repère de la feuille, mm).
struct DrawItem {
  Geometry geometry = Geometry::Box;
  const Mesh* mesh = nullptr;   ///< maillage chargé (SceneRenderer::mesh), à la place de `geometry`
  Mat4 model = Mat4::eye();
  Shading shading = Shading::Phong;
  Material material;
  cv::Vec3f color{1, 1, 1};     ///< couleur de base (Phong / mur : faces latérales)
  cv::Vec3f colorTop{1, 1, 1};  ///< mur : dessus
  cv::Vec3f detail{0, 0, 0};    ///< mur : joints, ressort, rivets
  cv::Vec3f size{1, 1, 1};      ///< mur : dimensions en mm (échelle des motifs)
  int pattern = 0;              ///< mur : 0 brique, 1 trampoline, 2 métal, 3 bois, 4 pointe
  const Texture2D* texture = nullptr;
  float intensity = 1.f;        ///< feu
  bool castShadow = true;
};

/// Ce qui est posé à plat sur la feuille (taches, chemins, coins) : image BGRA prémultipliée
/// couvrant toute la feuille, ligne 0 = bord y = -H/2.
struct SheetLayer {
  cv::Size2d sizeMm;
  cv::Mat decalBgra;
};

/// Une image à produire.
struct FrameInput {
  cv::Mat camera;            ///< image de la caméra (BGR), fond du mode augmenté
  const CameraParams* cam = nullptr;
  cv::Mat rvec, tvec;        ///< pose de la feuille ; vides = pas de pose (fond seul)
  Background background = Background::Camera;
  double time = 0.0;
};

/// Rendu OpenGL d'une scène posée sur la feuille, superposée à l'image de la caméra :
/// 1. carte d'ombre vue depuis la lumière (perspective) ;
/// 2. fond : image de la caméra (texture réutilisée) ou ciel en cubemap + table virtuelle ;
/// 3. feuille (ombres reçues + dessins) puis objets opaques (Blinn-Phong, ombres PCF) ;
/// 4. objets émissifs en mélange additif ;
/// 5. anti-crénelage 4x résolu puis lecture par glReadPixels.
/// Projection et vue viennent de K, de la distorsion et de (rvec, tvec) : les objets tombent
/// exactement là où cv::projectPoints les placerait.
class SceneRenderer {
 public:
  /// @throws RenderError si OpenGL n'est pas disponible.
  SceneRenderer();
  ~SceneRenderer();
  SceneRenderer(const SceneRenderer&) = delete;
  SceneRenderer& operator=(const SceneRenderer&) = delete;

  /// Dessine et relit l'image (BGR, taille de l'image caméra).
  void render(const FrameInput& in, const std::vector<DrawItem>& items, const SheetLayer* sheet, cv::Mat& out);

  /// Charge une texture (avec mipmaps) dont la durée de vie est celle du rendu.
  const Texture2D* texture(const cv::Mat& img, bool repeat = false);

  /// Envoie un maillage au GPU ; sa durée de vie est celle du rendu.
  const Mesh* mesh(const std::vector<Vertex>& vertices, const std::vector<unsigned>& indices);

  std::string description() const;
  /// Position de la lumière (repère de la feuille, mm).
  cv::Vec3f lightPosition() const { return lightPos_; }
  int cameraTextureReallocations() const { return cameraTex_.reallocations(); }

 private:
  struct Impl;
  GlContext context_;  // premier membre : détruit en dernier
  std::unique_ptr<Impl> impl_;
  Texture2D cameraTex_;
  cv::Vec3f lightPos_;
};

/// Faces du ciel (cubemap +X, -X, +Y, -Y, +Z, -Z), générées par le code : dégradé, soleil dans
/// la direction `sun`, nuages, montagnes et prairie à l'horizon. z = haut de la feuille.
std::vector<cv::Mat> makeSkyFaces(int size, cv::Vec3f sun);
/// Texture de bois (table du mode virtuel), qui se répète.
cv::Mat makeWoodTexture(int size);

}  // namespace reva::gl

#endif

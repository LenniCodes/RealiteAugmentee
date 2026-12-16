#ifndef RENDER_GL_GL_OBJECTS_HPP
#define RENDER_GL_GL_OBJECTS_HPP

/// @file
/// Ressources OpenGL en RAII : chaque objet libère sa ressource GPU dans son destructeur, se
/// déplace mais ne se copie pas. Un contexte OpenGL doit être courant (voir GlContext).

#include "render/gl/gl_math.hpp"

#include <opencv2/core.hpp>

#include <string>
#include <unordered_map>
#include <vector>

namespace reva::gl {

/// Contexte OpenGL 3.3 (profil core) sans fenêtre : EGL sur l'affichage « surfaceless » de Mesa
/// sous Linux, CGL sous macOS.
/// On dessine dans des framebuffers et on relit l'image avec glReadPixels.
/// @throws RenderError si OpenGL 3.3 est indisponible.
class GlContext {
 public:
  GlContext();
  ~GlContext();
  GlContext(const GlContext&) = delete;
  GlContext& operator=(const GlContext&) = delete;
  void makeCurrent();
  /// Carte graphique et version (ex. "4.1 (Core Profile) Mesa ... | D3D12 (Intel...)").
  std::string description() const;

 private:
  void* display_ = nullptr;  ///< EGL seulement
  void* context_ = nullptr;
};

/// Base RAII : un identifiant OpenGL et la fonction qui le libère.
class GlHandle {
 public:
  GlHandle() = default;
  GlHandle(unsigned id, void (*release)(unsigned)) : id_(id), release_(release) {}
  ~GlHandle() { reset(); }
  GlHandle(GlHandle&& o) noexcept : id_(o.id_), release_(o.release_) { o.id_ = 0; }
  GlHandle& operator=(GlHandle&& o) noexcept {
    if (this != &o) {
      reset();
      id_ = o.id_;
      release_ = o.release_;
      o.id_ = 0;
    }
    return *this;
  }
  GlHandle(const GlHandle&) = delete;
  GlHandle& operator=(const GlHandle&) = delete;
  unsigned id() const { return id_; }
  explicit operator bool() const { return id_ != 0; }
  void reset() {
    if (id_ && release_) release_(id_);
    id_ = 0;
  }

 private:
  unsigned id_ = 0;
  void (*release_)(unsigned) = nullptr;
};

/// Programme GLSL (vertex + fragment). Les emplacements des uniformes sont mis en cache.
/// @throws RenderError avec le journal du compilateur si un shader ne compile pas.
class Shader {
 public:
  Shader() = default;
  Shader(const std::string& name, const std::string& vertexSrc, const std::string& fragmentSrc);
  void use() const;
  void set(const char* name, float v) const;
  void set(const char* name, int v) const;
  void set(const char* name, cv::Vec2f v) const;
  void set(const char* name, cv::Vec3f v) const;
  void set(const char* name, cv::Vec4f v) const;
  void set(const char* name, const Mat4& m) const;  ///< transposée -> rangement OpenGL
  void setArray(const char* name, const float* v, int count) const;
  unsigned id() const { return program_.id(); }

 private:
  int location(const char* name) const;
  GlHandle program_;
  std::string name_;
  mutable std::unordered_map<std::string, int> locations_;
};

/// Texture 2D. `upload` réutilise la même texture (glTexSubImage2D) tant que la taille ne change
/// pas : pas de réallocation à chaque image de la caméra.
class Texture2D {
 public:
  Texture2D() = default;
  /// `mipmaps` : génère la pyramide (glGenerateMipmap) et filtre en trilinéaire (+ anisotrope).
  void upload(const cv::Mat& img, bool mipmaps = false, bool repeat = false);
  void bind(int unit) const;
  cv::Size size() const { return size_; }
  bool empty() const { return !tex_; }
  int reallocations() const { return reallocations_; }  ///< pour vérifier la réutilisation

 private:
  GlHandle tex_;
  cv::Size size_;
  int channels_ = 0;
  bool mipmaps_ = false;
  int reallocations_ = 0;
};

/// Cubemap (ciel du mode virtuel) : 6 faces carrées dans l'ordre +X, -X, +Y, -Y, +Z, -Z.
class CubeMap {
 public:
  void upload(const std::vector<cv::Mat>& faces);
  void bind(int unit) const;

 private:
  GlHandle tex_;
};

/// Sommet : position, normale, coordonnées de texture (u, v).
struct Vertex {
  float px, py, pz;
  float nx, ny, nz;
  float u, v;
};

/// Maillage indexé, envoyé une fois au GPU (VAO + VBO + EBO), dessiné autant de fois que voulu
/// avec des matrices de modèle différentes.
class Mesh {
 public:
  Mesh() = default;
  Mesh(const std::vector<Vertex>& vertices, const std::vector<unsigned>& indices);
  void draw() const;
  int triangles() const { return count_ / 3; }

  /// Cube unité centré (côtés de 1), normales par face, UV par face.
  static Mesh box();
  /// Sphère UV de rayon 1 : `slices` méridiens, `stacks` parallèles ; u = longitude, v = latitude.
  static Mesh uvSphere(int slices, int stacks);
  /// Cylindre de rayon 1, de z = 0 à z = 1, avec ses deux disques.
  static Mesh cylinder(int slices);
  /// Pyramide à base carrée (côté 1, dans le plan x = 0) et pointe en (1, 0, 0) : les pics.
  static Mesh spike();
  /// Carré unité dans le plan z = 0, normale +z, UV de 0 à 1.
  static Mesh quad();

 private:
  GlHandle vao_, vbo_, ebo_;
  int count_ = 0;
};

/// Cible de rendu : framebuffer multi-échantillons (couleur + profondeur) pour l'anti-crénelage,
/// résolu dans un framebuffer simple puis relu par glReadPixels.
class RenderTarget {
 public:
  void resize(cv::Size size, int samples);
  void bindForDrawing() const;
  /// Résout l'anti-crénelage (glBlitFramebuffer) et relit l'image (BGR, à l'endroit).
  void readBgr(cv::Mat& out) const;
  cv::Size size() const { return size_; }

 private:
  GlHandle msFbo_, msColor_, msDepth_, fbo_, color_;
  cv::Size size_;
  int samples_ = 0;
};

/// Carte d'ombre : texture de profondeur vue depuis la lumière, comparée en douceur (PCF
/// matériel : GL_COMPARE_REF_TO_TEXTURE + filtrage linéaire).
class ShadowMap {
 public:
  void resize(int size);
  void bindForDrawing() const;
  void bind(int unit) const;
  int size() const { return size_; }

 private:
  GlHandle fbo_, depth_;
  int size_ = 0;
};

/// Vérifie qu'OpenGL n'a pas signalé d'erreur. @throws RenderError
void checkGl(const char* where);

}  // namespace reva::gl

#endif

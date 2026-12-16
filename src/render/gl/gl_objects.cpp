#include "render/gl/gl_objects.hpp"

#include "core/errors.hpp"
#include "gl_platform.hpp"

#ifdef __APPLE__
#include <OpenGL/OpenGL.h>
#else
#include <EGL/egl.h>
#include <EGL/eglext.h>
#endif

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace reva::gl {

namespace {

/// Unité de texture réservée aux envois (upload) : les unités 0 à 2 servent au dessin.
constexpr int kUploadUnit = 15;

void deleteTexture(unsigned id) { glDeleteTextures(1, &id); }
void deleteBuffer(unsigned id) { glDeleteBuffers(1, &id); }
void deleteVertexArray(unsigned id) { glDeleteVertexArrays(1, &id); }
void deleteFramebuffer(unsigned id) { glDeleteFramebuffers(1, &id); }
void deleteRenderbuffer(unsigned id) { glDeleteRenderbuffers(1, &id); }
void deleteProgram(unsigned id) { glDeleteProgram(id); }

GlHandle newTexture() {
  GLuint id = 0;
  glGenTextures(1, &id);
  return GlHandle(id, deleteTexture);
}
GlHandle newBuffer() {
  GLuint id = 0;
  glGenBuffers(1, &id);
  return GlHandle(id, deleteBuffer);
}
GlHandle newFramebuffer() {
  GLuint id = 0;
  glGenFramebuffers(1, &id);
  return GlHandle(id, deleteFramebuffer);
}
GlHandle newRenderbuffer() {
  GLuint id = 0;
  glGenRenderbuffers(1, &id);
  return GlHandle(id, deleteRenderbuffer);
}

GLuint compile(GLenum type, std::string src, const std::string& name) {
  // GLSL 3.30 n'accepte que l'ASCII, même en commentaire : certains pilotes refusent nos accents.
  for (char& c : src)
    if (static_cast<unsigned char>(c) > 127) c = '?';
  GLuint s = glCreateShader(type);
  const char* p = src.c_str();
  glShaderSource(s, 1, &p, nullptr);
  glCompileShader(s);
  GLint ok = 0;
  glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[2048];
    glGetShaderInfoLog(s, sizeof(log), nullptr, log);
    glDeleteShader(s);
    throw RenderError("Shader '" + name + "' (" + (type == GL_VERTEX_SHADER ? "vertex" : "fragment") +
                      ") ne compile pas :\n" + log);
  }
  return s;
}

void checkFramebuffer(const char* what) {
  const GLenum st = glCheckFramebufferStatus(GL_FRAMEBUFFER);
  if (st != GL_FRAMEBUFFER_COMPLETE)
    throw RenderError(std::string("Framebuffer incomplet (") + what + cv::format(") : 0x%x", st));
}

}  // namespace

void checkGl(const char* where) {
  const GLenum e = glGetError();
  if (e != GL_NO_ERROR) throw RenderError(std::string("Erreur OpenGL dans ") + where + cv::format(" : 0x%x", e));
}

// ------------------------------------------------------------------ contexte

#ifdef __APPLE__

// macOS : CGL crée un contexte sans fenêtre, il suffit pour dessiner dans un framebuffer.
GlContext::GlContext() {
  CGLPixelFormatObj format = nullptr;
  GLint count = 0;
  CGLError err = kCGLBadPixelFormat;
  for (CGLOpenGLProfile profile : {kCGLOGLPVersion_GL4_Core, kCGLOGLPVersion_3_2_Core}) {
    const CGLPixelFormatAttribute attr[] = {kCGLPFAOpenGLProfile, static_cast<CGLPixelFormatAttribute>(profile),
                                            static_cast<CGLPixelFormatAttribute>(0)};
    err = CGLChoosePixelFormat(attr, &format, &count);
    if (err == kCGLNoError && format) break;
  }
  if (err != kCGLNoError || !format)
    throw RenderError(std::string("OpenGL indisponible (CGL) : ") + CGLErrorString(err));
  CGLContextObj c = nullptr;
  err = CGLCreateContext(format, nullptr, &c);
  CGLDestroyPixelFormat(format);
  if (err != kCGLNoError || !c)
    throw RenderError(std::string("Contexte OpenGL impossible (CGL) : ") + CGLErrorString(err));
  context_ = c;
  makeCurrent();
}

GlContext::~GlContext() {
  CGLSetCurrentContext(nullptr);
  CGLDestroyContext(static_cast<CGLContextObj>(context_));
}

void GlContext::makeCurrent() {
  const CGLError err = CGLSetCurrentContext(static_cast<CGLContextObj>(context_));
  if (err != kCGLNoError) throw RenderError(std::string("CGLSetCurrentContext a echoue : ") + CGLErrorString(err));
}

#else

GlContext::GlContext() {
  EGLDisplay d = EGL_NO_DISPLAY;
  // Affichage « surfaceless » : aucune fenêtre ni serveur X nécessaire (WSL, machine distante).
  auto getPlatformDisplay =
      reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
  if (getPlatformDisplay) d = getPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
  if (d == EGL_NO_DISPLAY) d = eglGetDisplay(EGL_DEFAULT_DISPLAY);
  EGLint major = 0, minor = 0;
  if (d == EGL_NO_DISPLAY || !eglInitialize(d, &major, &minor))
    throw RenderError("EGL indisponible : pas de rendu OpenGL (sudo apt install libegl1 mesa-utils)");
  display_ = d;
  const EGLint cfgAttr[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
  EGLConfig cfg = nullptr;
  EGLint n = 0;
  eglChooseConfig(d, cfgAttr, &cfg, 1, &n);
  eglBindAPI(EGL_OPENGL_API);
  const EGLint ctxAttr[] = {EGL_CONTEXT_MAJOR_VERSION, 3, EGL_CONTEXT_MINOR_VERSION, 3,
                            EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT, EGL_NONE};
  EGLContext c = eglCreateContext(d, n > 0 ? cfg : nullptr, EGL_NO_CONTEXT, ctxAttr);
  if (c == EGL_NO_CONTEXT) {
    eglTerminate(d);
    throw RenderError(cv::format("Contexte OpenGL 3.3 impossible (EGL 0x%x)", eglGetError()));
  }
  context_ = c;
  makeCurrent();
}

GlContext::~GlContext() {
  auto d = static_cast<EGLDisplay>(display_);
  eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  eglDestroyContext(d, static_cast<EGLContext>(context_));
  eglTerminate(d);
}

void GlContext::makeCurrent() {
  if (!eglMakeCurrent(static_cast<EGLDisplay>(display_), EGL_NO_SURFACE, EGL_NO_SURFACE,
                      static_cast<EGLContext>(context_)))
    throw RenderError(cv::format("eglMakeCurrent a echoue (0x%x)", eglGetError()));
}

#endif

std::string GlContext::description() const {
  return std::string(reinterpret_cast<const char*>(glGetString(GL_VERSION))) + " | " +
         reinterpret_cast<const char*>(glGetString(GL_RENDERER));
}

// ------------------------------------------------------------------ shaders

Shader::Shader(const std::string& name, const std::string& vs, const std::string& fs) : name_(name) {
  const GLuint v = compile(GL_VERTEX_SHADER, vs, name), f = compile(GL_FRAGMENT_SHADER, fs, name);
  const GLuint p = glCreateProgram();
  glAttachShader(p, v);
  glAttachShader(p, f);
  glBindAttribLocation(p, 0, "aPos");
  glBindAttribLocation(p, 1, "aNormal");
  glBindAttribLocation(p, 2, "aUv");
  glLinkProgram(p);
  glDeleteShader(v);
  glDeleteShader(f);
  GLint ok = 0;
  glGetProgramiv(p, GL_LINK_STATUS, &ok);
  if (!ok) {
    char log[2048];
    glGetProgramInfoLog(p, sizeof(log), nullptr, log);
    glDeleteProgram(p);
    throw RenderError("Programme '" + name + "' : edition des liens impossible :\n" + log);
  }
  program_ = GlHandle(p, deleteProgram);
}

void Shader::use() const { glUseProgram(program_.id()); }

int Shader::location(const char* name) const {
  auto it = locations_.find(name);
  if (it != locations_.end()) return it->second;
  const int loc = glGetUniformLocation(program_.id(), name);
  locations_.emplace(name, loc);
  return loc;
}

void Shader::set(const char* n, float v) const { glUniform1f(location(n), v); }
void Shader::set(const char* n, int v) const { glUniform1i(location(n), v); }
void Shader::set(const char* n, cv::Vec2f v) const { glUniform2f(location(n), v[0], v[1]); }
void Shader::set(const char* n, cv::Vec3f v) const { glUniform3f(location(n), v[0], v[1], v[2]); }
void Shader::set(const char* n, cv::Vec4f v) const { glUniform4f(location(n), v[0], v[1], v[2], v[3]); }
void Shader::set(const char* n, const Mat4& m) const {
  const std::array<float, 16> cm = toColumnMajor(m);
  glUniformMatrix4fv(location(n), 1, GL_FALSE, cm.data());
}
void Shader::setArray(const char* n, const float* v, int count) const { glUniform1fv(location(n), count, v); }

// ------------------------------------------------------------------ textures

void Texture2D::upload(const cv::Mat& img, bool mipmaps, bool repeat) {
  CV_Assert(img.depth() == CV_8U && (img.channels() == 3 || img.channels() == 4 || img.channels() == 1));
  const GLenum fmt = img.channels() == 4 ? GL_BGRA : img.channels() == 3 ? GL_BGR : GL_RED;
  const GLenum internal = img.channels() == 4 ? GL_RGBA8 : img.channels() == 3 ? GL_RGB8 : GL_R8;
  cv::Mat src = img.isContinuous() ? img : img.clone();
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glActiveTexture(GL_TEXTURE0 + kUploadUnit);  // ne pas remplacer une texture liée pour le dessin
  if (!tex_ || size_ != img.size() || channels_ != img.channels() || mipmaps_ != mipmaps) {
    // Nouvelle taille : allocation (rare). Sinon on réécrit seulement les pixels.
    if (!tex_) tex_ = newTexture();
    glBindTexture(GL_TEXTURE_2D, tex_.id());
    glTexImage2D(GL_TEXTURE_2D, 0, GLint(internal), src.cols, src.rows, 0, fmt, GL_UNSIGNED_BYTE, src.data);
    size_ = img.size();
    channels_ = img.channels();
    mipmaps_ = mipmaps;
    reallocations_++;
    const GLint wrap = repeat ? GL_REPEAT : GL_CLAMP_TO_EDGE;
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mipmaps ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    if (mipmaps) {
      GLfloat maxAniso = 1.f;
      glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &maxAniso);
      glGetError();  // extension absente : pas grave
      if (maxAniso > 1.f) glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, std::min(8.f, maxAniso));
    }
  } else {
    glBindTexture(GL_TEXTURE_2D, tex_.id());
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, src.cols, src.rows, fmt, GL_UNSIGNED_BYTE, src.data);
  }
  if (mipmaps) glGenerateMipmap(GL_TEXTURE_2D);
}

void Texture2D::bind(int unit) const {
  glActiveTexture(GL_TEXTURE0 + unit);
  glBindTexture(GL_TEXTURE_2D, tex_.id());
}

void CubeMap::upload(const std::vector<cv::Mat>& faces) {
  CV_Assert(faces.size() == 6);
  if (!tex_) tex_ = newTexture();
  glActiveTexture(GL_TEXTURE0 + kUploadUnit);
  glBindTexture(GL_TEXTURE_CUBE_MAP, tex_.id());
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  for (int i = 0; i < 6; ++i) {
    cv::Mat f = faces[i].isContinuous() ? faces[i] : faces[i].clone();
    glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + i, 0, GL_RGB8, f.cols, f.rows, 0, GL_BGR, GL_UNSIGNED_BYTE, f.data);
  }
  glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
  glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  for (GLenum w : {GL_TEXTURE_WRAP_S, GL_TEXTURE_WRAP_T, GL_TEXTURE_WRAP_R})
    glTexParameteri(GL_TEXTURE_CUBE_MAP, w, GL_CLAMP_TO_EDGE);
  glGenerateMipmap(GL_TEXTURE_CUBE_MAP);
}

void CubeMap::bind(int unit) const {
  glActiveTexture(GL_TEXTURE0 + unit);
  glBindTexture(GL_TEXTURE_CUBE_MAP, tex_.id());
}

// ------------------------------------------------------------------ maillages

Mesh::Mesh(const std::vector<Vertex>& vertices, const std::vector<unsigned>& indices) {
  GLuint vao = 0;
  glGenVertexArrays(1, &vao);
  vao_ = GlHandle(vao, deleteVertexArray);
  vbo_ = newBuffer();
  ebo_ = newBuffer();
  glBindVertexArray(vao);
  glBindBuffer(GL_ARRAY_BUFFER, vbo_.id());
  glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size() * sizeof(Vertex)), vertices.data(), GL_STATIC_DRAW);
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_.id());
  glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(indices.size() * sizeof(unsigned)), indices.data(), GL_STATIC_DRAW);
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, px)));
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, nx)));
  glEnableVertexAttribArray(2);
  glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(offsetof(Vertex, u)));
  glBindVertexArray(0);
  count_ = int(indices.size());
}

void Mesh::draw() const {
  glBindVertexArray(vao_.id());
  glDrawElements(GL_TRIANGLES, count_, GL_UNSIGNED_INT, nullptr);
}

namespace {
/// Ajoute un quadrilatère (4 sommets dans l'ordre trigonométrique vu de l'extérieur).
void addQuad(std::vector<Vertex>& v, std::vector<unsigned>& idx, const cv::Vec3f p[4], cv::Vec3f n) {
  const unsigned base = unsigned(v.size());
  const float uv[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  for (int i = 0; i < 4; ++i) v.push_back({p[i][0], p[i][1], p[i][2], n[0], n[1], n[2], uv[i][0], uv[i][1]});
  for (unsigned k : {0u, 1u, 2u, 0u, 2u, 3u}) idx.push_back(base + k);
}
}  // namespace

Mesh Mesh::box() {
  std::vector<Vertex> v;
  std::vector<unsigned> idx;
  const float h = 0.5f;
  // Pour chaque axe et chaque sens : une face.
  for (int axis = 0; axis < 3; ++axis)
    for (int s : {-1, 1}) {
      cv::Vec3f n(0, 0, 0);
      n[axis] = float(s);
      const int a = (axis + 1) % 3, b = (axis + 2) % 3;
      cv::Vec3f p[4];
      const float corners[4][2] = {{-h, -h}, {h, -h}, {h, h}, {-h, h}};
      for (int i = 0; i < 4; ++i) {
        p[i][axis] = s * h;
        p[i][a] = corners[i][0];
        p[i][b] = corners[i][1] * s;  // ordre inversé pour la face négative : normale sortante
      }
      addQuad(v, idx, p, n);
    }
  return Mesh(v, idx);
}

Mesh Mesh::uvSphere(int slices, int stacks) {
  std::vector<Vertex> v;
  std::vector<unsigned> idx;
  for (int i = 0; i <= stacks; ++i) {
    const float vv = float(i) / stacks, theta = float(CV_PI) * vv;  // 0 = pôle nord (+z)
    for (int j = 0; j <= slices; ++j) {
      const float uu = float(j) / slices, phi = 2.f * float(CV_PI) * uu;
      const float x = std::sin(theta) * std::cos(phi), y = std::sin(theta) * std::sin(phi), z = std::cos(theta);
      v.push_back({x, y, z, x, y, z, uu, vv});
    }
  }
  const unsigned row = unsigned(slices + 1);
  for (int i = 0; i < stacks; ++i)
    for (int j = 0; j < slices; ++j) {
      const unsigned a = unsigned(i) * row + unsigned(j), b = a + row;
      for (unsigned k : {a, b, a + 1, a + 1, b, b + 1}) idx.push_back(k);
    }
  return Mesh(v, idx);
}

Mesh Mesh::cylinder(int slices) {
  std::vector<Vertex> v;
  std::vector<unsigned> idx;
  for (int j = 0; j <= slices; ++j) {
    const float u = float(j) / slices, a = 2.f * float(CV_PI) * u, c = std::cos(a), s = std::sin(a);
    v.push_back({c, s, 0, c, s, 0, u, 0});
    v.push_back({c, s, 1, c, s, 0, u, 1});
  }
  for (int j = 0; j < slices; ++j) {
    const unsigned a = unsigned(2 * j);
    for (unsigned k : {a, a + 2, a + 1, a + 1, a + 2, a + 3}) idx.push_back(k);
  }
  for (int cap = 0; cap < 2; ++cap) {
    const float z = float(cap), nz = cap ? 1.f : -1.f;
    const unsigned centre = unsigned(v.size());
    v.push_back({0, 0, z, 0, 0, nz, 0.5f, 0.5f});
    for (int j = 0; j <= slices; ++j) {
      const float a = 2.f * float(CV_PI) * j / slices;
      v.push_back({std::cos(a), std::sin(a), z, 0, 0, nz, 0.5f + 0.5f * std::cos(a), 0.5f + 0.5f * std::sin(a)});
    }
    for (int j = 0; j < slices; ++j) {
      const unsigned p = centre + 1 + unsigned(j);
      if (cap) for (unsigned k : {centre, p, p + 1}) idx.push_back(k);
      else for (unsigned k : {centre, p + 1, p}) idx.push_back(k);
    }
  }
  return Mesh(v, idx);
}

Mesh Mesh::spike() {
  std::vector<Vertex> v;
  std::vector<unsigned> idx;
  const cv::Vec3f tip(1, 0, 0);
  const cv::Vec3f base[4] = {{0, -0.5f, -0.5f}, {0, 0.5f, -0.5f}, {0, 0.5f, 0.5f}, {0, -0.5f, 0.5f}};
  for (int i = 0; i < 4; ++i) {
    const cv::Vec3f a = base[i], b = base[(i + 1) % 4];
    const cv::Vec3f n = cv::normalize((b - a).cross(tip - a));
    const unsigned s = unsigned(v.size());
    v.push_back({a[0], a[1], a[2], n[0], n[1], n[2], 0, 0});
    v.push_back({b[0], b[1], b[2], n[0], n[1], n[2], 1, 0});
    v.push_back({tip[0], tip[1], tip[2], n[0], n[1], n[2], 0.5f, 1});
    for (unsigned k : {s, s + 1, s + 2}) idx.push_back(k);
  }
  return Mesh(v, idx);
}

Mesh Mesh::quad() {
  std::vector<Vertex> v = {{0, 0, 0, 0, 0, 1, 0, 0}, {1, 0, 0, 0, 0, 1, 1, 0}, {1, 1, 0, 0, 0, 1, 1, 1}, {0, 1, 0, 0, 0, 1, 0, 1}};
  return Mesh(v, {0, 1, 2, 0, 2, 3});
}

// ------------------------------------------------------------------ cibles de rendu

void RenderTarget::resize(cv::Size size, int samples) {
  if (size == size_ && samples == samples_ && fbo_) return;
  size_ = size;
  samples_ = samples;
  msFbo_ = newFramebuffer();
  msColor_ = newRenderbuffer();
  msDepth_ = newRenderbuffer();
  glBindFramebuffer(GL_FRAMEBUFFER, msFbo_.id());
  glBindRenderbuffer(GL_RENDERBUFFER, msColor_.id());
  glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_RGBA8, size.width, size.height);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, msColor_.id());
  glBindRenderbuffer(GL_RENDERBUFFER, msDepth_.id());
  glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, GL_DEPTH_COMPONENT24, size.width, size.height);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, msDepth_.id());
  checkFramebuffer("multi-echantillons");
  fbo_ = newFramebuffer();
  color_ = newRenderbuffer();
  glBindFramebuffer(GL_FRAMEBUFFER, fbo_.id());
  glBindRenderbuffer(GL_RENDERBUFFER, color_.id());
  glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, size.width, size.height);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, color_.id());
  checkFramebuffer("resolution");
}

void RenderTarget::bindForDrawing() const {
  glBindFramebuffer(GL_FRAMEBUFFER, msFbo_.id());
  glViewport(0, 0, size_.width, size_.height);
}

void RenderTarget::readBgr(cv::Mat& out) const {
  glBindFramebuffer(GL_READ_FRAMEBUFFER, msFbo_.id());
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fbo_.id());
  glBlitFramebuffer(0, 0, size_.width, size_.height, 0, 0, size_.width, size_.height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
  glBindFramebuffer(GL_READ_FRAMEBUFFER, fbo_.id());
  out.create(size_, CV_8UC3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, size_.width, size_.height, GL_BGR, GL_UNSIGNED_BYTE, out.data);
  cv::flip(out, out, 0);  // OpenGL : première ligne en bas
}

void ShadowMap::resize(int size) {
  if (size == size_ && fbo_) return;
  size_ = size;
  depth_ = newTexture();
  glActiveTexture(GL_TEXTURE0 + kUploadUnit);
  glBindTexture(GL_TEXTURE_2D, depth_.id());
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, size, size, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_BORDER);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_BORDER);
  const float white[4] = {1, 1, 1, 1};  // hors de la carte : pas d'ombre
  glTexParameterfv(GL_TEXTURE_2D, GL_TEXTURE_BORDER_COLOR, white);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
  fbo_ = newFramebuffer();
  glBindFramebuffer(GL_FRAMEBUFFER, fbo_.id());
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth_.id(), 0);
  glDrawBuffer(GL_NONE);
  glReadBuffer(GL_NONE);
  checkFramebuffer("carte d'ombre");
}

void ShadowMap::bindForDrawing() const {
  glBindFramebuffer(GL_FRAMEBUFFER, fbo_.id());
  glViewport(0, 0, size_, size_);
}

void ShadowMap::bind(int unit) const {
  glActiveTexture(GL_TEXTURE0 + unit);
  glBindTexture(GL_TEXTURE_2D, depth_.id());
}

}  // namespace reva::gl

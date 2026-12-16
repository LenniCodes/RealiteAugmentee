#include "shaders.hpp"

#include "core/cv_geometry.hpp"

namespace reva::gl::shaders {

namespace {

const char* kHeader = "#version 330 core\n";

/// Projection d'un point du repère de la feuille vers l'écran, comme cv::projectPoints :
/// vue OpenGL (issue de rvec, tvec), distorsion de l'objectif (k1, k2, p1, p2, k3) appliquée en
/// coordonnées normalisées, puis passage en NDC. La profondeur vient de la matrice de projection
/// (issue de K). Sans distorsion, le résultat est exactement uProj * uView * p.
const char* kProject = R"(
uniform mat4 uView, uProj;
uniform vec4 uK;        // fx, fy, cx, cy (convention OpenCV)
uniform float uDist[5]; // k1, k2, p1, p2, k3
uniform vec2 uViewport; // largeur, hauteur (px)
vec4 projectCV(vec3 p) {
  vec4 e = uView * vec4(p, 1.0);
  vec4 clip = uProj * e;
  float zc = -e.z;
  if (zc <= 1e-3) return clip;  // derrière la caméra : coupé par OpenGL
  float x = e.x / zc, y = -e.y / zc;
  float r2 = x * x + y * y;
  float radial = 1.0 + uDist[0] * r2 + uDist[1] * r2 * r2 + uDist[4] * r2 * r2 * r2;
  float xd = x * radial + 2.0 * uDist[2] * x * y + uDist[3] * (r2 + 2.0 * x * x);
  float yd = y * radial + uDist[2] * (r2 + 2.0 * y * y) + 2.0 * uDist[3] * x * y;
  vec2 px = vec2(uK.x * xd + uK.z + 0.5, uK.y * yd + uK.w + 0.5);
  vec2 ndc = vec2(2.0 * px.x / uViewport.x - 1.0, 1.0 - 2.0 * px.y / uViewport.y);
  return vec4(ndc * clip.w, clip.z, clip.w);
}
)";

/// Éclairage Blinn-Phong (lumière ponctuelle) et ombre portée (carte d'ombre en perspective,
/// filtrage PCF 3x3 sur la comparaison matérielle).
const char* kLighting = R"(
uniform vec3 uLightPos, uEye, uLightColor;
uniform vec3 uAmbient, uDiffuse, uSpecular;
uniform float uShininess;
uniform mat4 uLightVP;
uniform sampler2DShadow uShadowMap;
uniform float uShadowTexel;
float shadowAt(vec3 worldPos, vec3 n) {
  vec4 lp = uLightVP * vec4(worldPos + n * 0.6, 1.0);  // décalage normal : pas d'acné d'ombre
  vec3 q = lp.xyz / lp.w * 0.5 + 0.5;
  if (q.z > 1.0 || q.x < 0.0 || q.x > 1.0 || q.y < 0.0 || q.y > 1.0) return 1.0;
  float s = 0.0;
  for (int i = -1; i <= 1; ++i)
    for (int j = -1; j <= 1; ++j)
      s += texture(uShadowMap, vec3(q.xy + vec2(i, j) * uShadowTexel, q.z - 0.0015));
  return s / 9.0;
}
vec3 blinnPhong(vec3 base, vec3 worldPos, vec3 n, float shadow) {
  vec3 l = normalize(uLightPos - worldPos);
  vec3 v = normalize(uEye - worldPos);
  if (dot(n, v) < 0.0) n = -n;  // faces vues de dos
  vec3 h = normalize(l + v);
  float diff = max(dot(n, l), 0.0);
  float spec = diff > 0.0 ? pow(max(dot(n, h), 0.0), uShininess) : 0.0;
  return uAmbient * base + shadow * uLightColor * (uDiffuse * base * diff + uSpecular * spec);
}
)";

/// Sommet standard : position monde, normale monde, UV, position locale (motifs).
const char* kSceneVertex = R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec2 aUv;
uniform mat4 uModel;
out vec3 vWorld, vNormal, vLocal;
out vec2 vUv;
void main() {
  vec4 w = uModel * vec4(aPos, 1.0);
  vWorld = w.xyz;
  vNormal = normalize(mat3(transpose(inverse(uModel))) * aNormal);
  vLocal = aPos;
  vUv = aUv;
  gl_Position = projectCV(w.xyz);
}
)";

std::string sceneVertex() { return std::string(kHeader) + kProject + kSceneVertex; }

}  // namespace

Source depth() {
  return {"ombre", std::string(kHeader) + R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uModel, uLightVP;
void main() { gl_Position = uLightVP * uModel * vec4(aPos, 1.0); }
)",
          std::string(kHeader) + "void main() {}\n"};
}

Source background() {
  return {"fond camera", std::string(kHeader) + R"(
layout(location = 0) in vec3 aPos;
out vec2 vUv;
void main() {
  vec2 ndc = aPos.xy * 2.0 - 1.0;          // carré unité -> écran entier
  vUv = vec2(aPos.x, 1.0 - aPos.y);         // ligne 0 de l'image = haut de l'écran
  gl_Position = vec4(ndc, 0.999, 1.0);
}
)",
          std::string(kHeader) + R"(
in vec2 vUv;
uniform sampler2D uImage;
out vec4 color;
void main() { color = vec4(texture(uImage, vUv).rgb, 1.0); }
)"};
}

Source sky() {
  return {"ciel", std::string(kHeader) + R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uInvProj, uInvView;
out vec3 vDir;
void main() {
  vec2 ndc = aPos.xy * 2.0 - 1.0;
  vec4 ray = uInvProj * vec4(ndc, 1.0, 1.0);
  vDir = mat3(uInvView) * (ray.xyz / ray.w);  // direction dans le repère de la feuille
  gl_Position = vec4(ndc, 0.9999, 1.0);
}
)",
          std::string(kHeader) + R"(
in vec3 vDir;
uniform samplerCube uSky;
out vec4 color;
void main() {
  vec3 d = normalize(vDir);
  color = vec4(texture(uSky, vec3(d.x, d.z, -d.y)).rgb, 1.0);  // z (haut de la feuille) -> y du cubemap
}
)"};
}

Source sheet() {
  return {"feuille", sceneVertex(), std::string(kHeader) + kLighting + R"(
in vec3 vWorld, vNormal, vLocal;
in vec2 vUv;
uniform sampler2D uDecal;   // dessins posés sur la feuille (BGRA prémultiplié)
uniform int uPaper;         // 1 : feuille virtuelle (mode virtuel), 0 : seulement ombres + dessins
out vec4 color;
void main() {
  vec3 n = vec3(0.0, 0.0, 1.0);
  float shadow = shadowAt(vWorld, n);
  vec4 decal = texture(uDecal, vUv);  // ligne 0 de l'image = bord y = -H/2 de la feuille
  if (uPaper == 1) {
    vec3 paper = blinnPhong(vec3(0.96, 0.96, 0.94), vWorld, n, shadow);
    color = vec4(decal.rgb + (1.0 - decal.a) * paper, 1.0);
  } else {
    // Ombre portée sur la vraie feuille : noir transparent, puis les dessins par-dessus.
    float shade = (1.0 - shadow) * 0.55;
    color = vec4(decal.rgb, decal.a + (1.0 - decal.a) * shade);
  }
}
)"};
}

Source phong() {
  return {"phong", sceneVertex(), std::string(kHeader) + kLighting + R"(
in vec3 vWorld, vNormal, vLocal;
in vec2 vUv;
uniform sampler2D uTexture;
uniform int uUseTexture;
uniform vec3 uColor;
uniform float uAlpha;
out vec4 color;
void main() {
  vec3 base = uUseTexture == 1 ? texture(uTexture, vUv).rgb : uColor;
  vec3 n = normalize(vNormal);
  color = vec4(blinnPhong(base, vWorld, n, shadowAt(vWorld, n)), uAlpha);
}
)"};
}

Source wall() {
  return {"murs", sceneVertex(), std::string(kHeader) + kLighting + R"(
in vec3 vWorld, vNormal, vLocal;
in vec2 vUv;
uniform vec3 uColor, uColorTop, uDetail;
uniform vec3 uSize;   // dimensions du mur (mm) : motifs à l'échelle quel que soit le mur
uniform int uPattern; // 0 brique, 1 trampoline, 2 métal à pics, 3 bois (enceinte), 4 pointe
out vec4 color;
float lineMask(float x, float w) { float f = abs(fract(x) - 0.5); return smoothstep(0.5 - w, 0.5 - w * 0.4, f); }
void main() {
  vec3 mm = vLocal * uSize;            // position sur le mur en mm (origine au centre)
  vec3 ln = normalize(vLocal);
  bool top = abs(vLocal.z) > 0.499;
  vec3 base = top ? uColorTop : uColor;
  float along = mm.x, up = mm.z + uSize.z * 0.5;
  if (uPattern == 0 && !top) {          // briques 10 x 4 mm, rangées décalées
    float row = floor(up / 4.0);
    float m = max(lineMask(up / 4.0, 0.08), lineMask(along / 10.0 + 0.5 * mod(row, 2.0), 0.04));
    base = mix(base, uDetail, m);
  } else if (uPattern == 1) {           // ressort : zigzag blanc sur jaune
    float z = abs(fract(along / 6.0) - 0.5) * 2.0;
    float d = abs(up / max(uSize.z, 1.0) - (0.25 + 0.5 * z));
    if (!top) base = mix(base, uDetail, 1.0 - smoothstep(0.05, 0.1, d));
  } else if (uPattern == 2) {           // tôle : rivets
    vec2 g = fract(vec2(along / 8.0, up / 5.0)) - 0.5;
    base = mix(base, uDetail, 1.0 - smoothstep(0.12, 0.18, length(g)));
  } else if (uPattern == 3) {           // planches de bois
    float grain = 0.5 + 0.5 * sin(along * 0.9 + 3.0 * sin(up * 0.7));
    base *= 0.88 + 0.12 * grain;
    if (!top) base = mix(base, uDetail, lineMask(up / 4.0, 0.05));
  } else if (uPattern == 4) {           // pointe : métal, extrémité rougie
    base = mix(base, vec3(0.75, 0.05, 0.05), smoothstep(0.65, 0.9, vLocal.x));
  }
  vec3 n = normalize(vNormal);
  color = vec4(blinnPhong(base, vWorld, n, shadowAt(vWorld, n)), 1.0);
}
)"};
}

Source fire() {
  return {"feu", sceneVertex(), std::string(kHeader) + R"(
in vec3 vWorld, vNormal, vLocal;
in vec2 vUv;
uniform float uTime, uIntensity;
uniform vec3 uEye;
out vec4 color;
float hash(vec3 p) { return fract(sin(dot(p, vec3(12.9898, 78.233, 37.719))) * 43758.5453); }
float noise(vec3 p) {
  vec3 i = floor(p), f = fract(p);
  f = f * f * (3.0 - 2.0 * f);
  return mix(mix(mix(hash(i), hash(i + vec3(1, 0, 0)), f.x), mix(hash(i + vec3(0, 1, 0)), hash(i + vec3(1, 1, 0)), f.x), f.y),
             mix(mix(hash(i + vec3(0, 0, 1)), hash(i + vec3(1, 0, 1)), f.x), mix(hash(i + vec3(0, 1, 1)), hash(i + vec3(1, 1, 1)), f.x), f.y), f.z);
}
void main() {
  vec3 v = normalize(uEye - vWorld);
  float facing = abs(dot(normalize(vNormal), v));          // centre brûlant, bord qui s'estompe
  float flame = noise(vLocal * 3.0 + vec3(0.0, 0.0, -uTime * 6.0));
  float heat = clamp(facing * 1.2 + 0.35 * flame - 0.2, 0.0, 1.0);
  vec3 c = mix(vec3(0.9, 0.15, 0.0), vec3(1.0, 0.85, 0.3), heat);
  c = mix(c, vec3(1.0, 1.0, 0.85), smoothstep(0.85, 1.0, heat));
  color = vec4(c * uIntensity * (0.4 + 0.8 * facing), 1.0);  // ajouté à l'image (mélange additif)
}
)"};
}

}  // namespace reva::gl::shaders

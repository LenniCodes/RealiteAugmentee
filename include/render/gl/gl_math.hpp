#ifndef RENDER_GL_GL_MATH_HPP
#define RENDER_GL_GL_MATH_HPP

/// @file
/// Passage des conventions OpenCV aux conventions OpenGL (sans contexte OpenGL : testable).
///
/// - OpenCV : caméra x à droite, y vers le bas, z vers l'avant ; pixel (0, 0) = centre du pixel
///   en haut à gauche ; matrices rangées ligne par ligne.
/// - OpenGL : caméra x à droite, y vers le haut, z vers l'arrière (on regarde vers -z) ; NDC
///   [-1, 1]^3 ; pixel (0, 0) = coin bas gauche ; matrices rangées colonne par colonne.

#include "core/cv_geometry.hpp"
#include "core/types.hpp"

#include <array>

namespace reva::gl {

using Mat4 = cv::Matx44f;
using Vec3f = cv::Vec3f;

/// Matrice de vue OpenGL depuis la pose OpenCV (rvec, tvec) d'un objet devant la caméra :
/// R = Rodrigues(rvec), [R | t] passe du repère de l'objet au repère caméra OpenCV, puis
/// diag(1, -1, -1) retourne y et z pour obtenir le repère caméra OpenGL.
Mat4 viewFromPose(const cv::Mat& rvec, const cv::Mat& tvec);

/// Projection perspective OpenGL équivalente à la matrice intrinsèque K (fx, fy, cx, cy) pour une
/// image w x h, entre les plans `near` et `far` (mêmes unités que tvec). Le décalage d'un
/// demi-pixel (centre des pixels OpenCV vs coin OpenGL) est pris en compte. L'image produite est
/// à l'endroit après lecture par glReadPixels puis retournement vertical (cv::flip(img, img, 0)).
Mat4 projectionFromIntrinsics(const cv::Mat& K, cv::Size size, float near, float far);

/// Projection orthographique et perspective classiques (carte d'ombre, ciel).
Mat4 ortho(float left, float right, float bottom, float top, float near, float far);
Mat4 perspective(float fovyRad, float aspect, float near, float far);
/// Vue d'une caméra placée en `eye` qui regarde `target`.
Mat4 lookAt(Vec3f eye, Vec3f target, Vec3f up);

/// Matrices de modèle élémentaires.
Mat4 translation(float x, float y, float z);
Mat4 scaling(float sx, float sy, float sz);
Mat4 rotationZ(float rad);
/// Rotation qui amène l'axe +z sur `dir` (cylindres, membres de Larry).
Mat4 alignZ(Vec3f dir);
/// Partie 3x3 en 4x4.
Mat4 fromRotation(const cv::Matx33f& R);

/// Rangement colonne par colonne attendu par glUniformMatrix4fv(..., GL_FALSE, ...) :
/// c'est la transposée de la matrice OpenCV (rangée ligne par ligne).
std::array<float, 16> toColumnMajor(const Mat4& m);

/// Coefficients de distorsion (k1, k2, p1, p2, k3) de `cam.dist`, complétés par des zéros.
std::array<float, 5> distortionCoeffs(const CameraParams& cam);

/// Réplique, côté CPU, de la projection faite dans les vertex shaders : point du repère de la
/// feuille -> pixel (convention OpenCV), distorsion de l'objectif comprise. Sert aux tests (doit
/// coïncider avec cv::projectPoints).
cv::Point2f projectLikeShader(const CameraParams& cam, const Mat4& view, cv::Size size, cv::Point3f p);

}  // namespace reva::gl

#endif

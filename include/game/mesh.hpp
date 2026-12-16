#ifndef GAME_MESH_HPP
#define GAME_MESH_HPP

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace reva {

/// Maillage triangulé chargé depuis un .obj exporté de Blender (couleurs plates par matériau, Kd du .mtl).
struct Mesh {
  struct Tri {
    int v[3];  // indices dans vertices
    int mat;   // indice dans materials
  };
  std::vector<cv::Point3d> vertices;  // dans le repère de la feuille : mm, Z vers le haut
  std::vector<Tri> tris;
  std::vector<cv::Scalar> materials;  // BGR 0..255 ; l'indice 0 est un gris par défaut

  bool empty() const { return tris.empty(); }

  /// Distance du sommet le plus éloigné de l'origine (sert à ajuster automatiquement la taille).
  double boundingRadius() const {
    double r2 = 0;
    for (const cv::Point3d& v : vertices) r2 = std::max(r2, v.dot(v));
    return std::sqrt(r2);
  }

  /// Réoriente le modèle (repère de Blender -> celui du jeu).
  void rotate(const cv::Matx33d& r) {
    for (cv::Point3d& v : vertices) v = r * v;
  }

  /// Charge un .obj (et son .mtl s'il existe). `scale` convertit les unités Blender en mm.
  /// Renvoie un maillage vide si le fichier est introuvable.
  static Mesh loadObj(const std::string& path, double scale = 1.0);
};

}  // namespace reva

#endif

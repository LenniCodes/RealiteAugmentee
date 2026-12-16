#include "game/mesh.hpp"

#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>

namespace reva {

namespace {

std::string dirOf(const std::string& path) {
  const auto p = path.find_last_of("/\\");
  return p == std::string::npos ? std::string() : path.substr(0, p + 1);
}

/// Lit les matériaux du .mtl : on ne garde que la couleur diffuse (Kd).
void loadMtl(const std::string& path, std::map<std::string, int>& ids, std::vector<cv::Scalar>& mats) {
  std::ifstream in(path);
  std::string line, cur;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "newmtl") {
      ss >> cur;
      ids[cur] = int(mats.size());
      mats.emplace_back(180, 180, 180);
    } else if (key == "Kd" && !cur.empty()) {
      double r, g, b;
      if (ss >> r >> g >> b) mats.back() = cv::Scalar(b * 255, g * 255, r * 255);  // RGB -> BGR
    }
  }
}

/// Indice OBJ (base 1, négatif = relatif à la fin) -> indice C++ (base 0).
int resolve(int i, size_t n) { return i < 0 ? int(n) + i : i - 1; }

}  // namespace

Mesh Mesh::loadObj(const std::string& path, double scale) {
  Mesh m;
  std::ifstream in(path);
  if (!in) return m;

  m.materials.emplace_back(180, 180, 180);  // matériau 0 : gris par défaut
  std::map<std::string, int> matIds;
  int curMat = 0;

  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ss(line);
    std::string key;
    ss >> key;
    if (key == "v") {
      double x, y, z;
      if (ss >> x >> y >> z) m.vertices.emplace_back(x * scale, y * scale, z * scale);
    } else if (key == "mtllib") {
      std::string file;
      ss >> file;
      loadMtl(dirOf(path) + file, matIds, m.materials);
    } else if (key == "usemtl") {
      std::string name;
      ss >> name;
      auto it = matIds.find(name);
      curMat = it == matIds.end() ? 0 : it->second;
    } else if (key == "f") {
      std::vector<int> idx;
      std::string tok;
      while (ss >> tok) {
        int vi = 0;
        if (std::sscanf(tok.c_str(), "%d", &vi) == 1) idx.push_back(resolve(vi, m.vertices.size()));
      }
      // Polygone quelconque -> éventail de triangles (au cas où l'export n'était pas triangulé).
      for (size_t k = 1; k + 1 < idx.size(); ++k) m.tris.push_back({{idx[0], idx[k], idx[k + 1]}, curMat});
    }
  }

  // Sécurité : on jette les triangles qui pointent hors du tableau de sommets.
  const int n = int(m.vertices.size());
  std::vector<Tri> ok;
  for (const Tri& t : m.tris)
    if (t.v[0] >= 0 && t.v[1] >= 0 && t.v[2] >= 0 && t.v[0] < n && t.v[1] < n && t.v[2] < n) ok.push_back(t);
  m.tris.swap(ok);
  return m;
}

}  // namespace reva

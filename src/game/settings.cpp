#include "game/settings.hpp"

#include "core/errors.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace reva {

PhysicsParams GameSettings::apply(const PhysicsParams& base) const {
  PhysicsParams p = base;
  p.gravity *= sensitivity;
  p.damping *= friction;
  p.maxSpeed *= speed;
  p.wallRestitution = std::min(0.95, p.wallRestitution * bounce);
  p.borderRestitution = std::min(0.95, p.borderRestitution * bounce);
  p.bouncyRestitution *= bounce;
  return p;
}

const std::vector<std::string>& GameSettings::presetNames() {
  static const std::vector<std::string> names = {"doux", "normal", "nerveux"};
  return names;
}

GameSettings GameSettings::fromPreset(const std::string& name) {
  GameSettings s;
  s.preset = name;
  if (name == "doux") {
    s.sensitivity = 0.75, s.friction = 1.5, s.speed = 0.8, s.bounce = 0.8;
  } else if (name == "nerveux") {
    s.sensitivity = 1.35, s.friction = 0.7, s.speed = 1.25, s.bounce = 1.2;
  } else if (name != "normal") {
    throw ConfigError("Prereglage inconnu : '" + name + "' (doux, normal ou nerveux)");
  }
  return s;
}

GameSettings GameSettings::next() const {
  const std::vector<std::string>& names = presetNames();
  auto it = std::find(names.begin(), names.end(), preset);
  const std::string following = it == names.end() || it + 1 == names.end() ? names.front() : *(it + 1);
  GameSettings s = GameSettings::fromPreset(following);
  s.openGl = openGl;
  s.showPerf = showPerf;
  return s;
}

void GameSettings::save(const std::string& path) const {
  std::error_code ec;
  std::filesystem::create_directories(std::filesystem::path(path).parent_path(), ec);
  cv::FileStorage fs(path, cv::FileStorage::WRITE);
  if (!fs.isOpened()) throw ConfigError("Impossible d'ecrire les reglages dans " + path);
  fs << "preset" << preset << "sensitivity" << sensitivity << "friction" << friction << "speed" << speed << "bounce"
     << bounce << "opengl" << int(openGl) << "show_perf" << int(showPerf);
}

GameSettings GameSettings::load(const std::string& path) {
  if (!std::filesystem::exists(path)) return GameSettings();
  cv::FileStorage fs;
  try {
    fs.open(path, cv::FileStorage::READ);
  } catch (const cv::Exception& e) {
    throw ConfigError("Reglages illisibles (" + path + ") : " + e.what());
  }
  if (!fs.isOpened()) throw ConfigError("Reglages illisibles : " + path);
  GameSettings s;
  auto num = [&](const char* key, double& v) {
    if (fs[key].empty()) return;
    v = double(fs[key]);
    if (!(v >= 0.2 && v <= 5.0))
      throw ConfigError(std::string("Reglage '") + key + "' hors limites dans " + path + " (entre 0.2 et 5)");
  };
  if (!fs["preset"].empty()) s.preset = std::string(fs["preset"]);
  num("sensitivity", s.sensitivity);
  num("friction", s.friction);
  num("speed", s.speed);
  num("bounce", s.bounce);
  if (!fs["opengl"].empty()) s.openGl = int(fs["opengl"]) != 0;
  if (!fs["show_perf"].empty()) s.showPerf = int(fs["show_perf"]) != 0;
  const std::vector<std::string>& names = presetNames();
  if (s.preset != "perso" && std::find(names.begin(), names.end(), s.preset) == names.end())
    throw ConfigError("Prereglage inconnu dans " + path + " : '" + s.preset + "'");
  // Un préréglage connu mais des valeurs modifiées à la main : c'est un réglage perso.
  if (s.preset != "perso") {
    const GameSettings ref = GameSettings::fromPreset(s.preset);
    auto differs = [](double a, double b) { return std::abs(a - b) > 1e-6; };
    if (differs(ref.sensitivity, s.sensitivity) || differs(ref.friction, s.friction) || differs(ref.speed, s.speed) ||
        differs(ref.bounce, s.bounce))
      s.preset = "perso";
  }
  return s;
}

}  // namespace reva

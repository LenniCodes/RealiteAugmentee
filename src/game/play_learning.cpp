#include "game/play_learning.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace reva {

namespace {
constexpr int kFormatVersion = 2;
constexpr double kSpread = 1.0;     ///< un passage touche aussi les cases voisines (rayon, en cases)
constexpr double kPrior = 2.0;      ///< passages "fictifs" au taux moyen : prudence quand on a peu vu
constexpr double kRateWeight = 2.0; ///< effet du taux de victoire de la case sur le coût
constexpr double kShareWeight = 1.2;///< effet de la part des victoires passant par la case
constexpr double kDeathWeight = 3.0;///< effet du taux de mort par passage
}  // namespace

PlayLearner::PlayLearner(cv::Size2d sheet, double cell)
    : sheet_(sheet), cell_(cell),
      grid_(int(std::ceil(sheet.width / cell)), int(std::ceil(sheet.height / cell))) {
  for (LevelData& d : levels_) {
    d.visits = cv::Mat::zeros(grid_, CV_32F);
    d.winVisits = cv::Mat::zeros(grid_, CV_32F);
    d.deaths = cv::Mat::zeros(grid_, CV_32F);
  }
}

PlayLearner::LevelData& PlayLearner::data(int level) { return levels_[std::clamp(level, 1, kLevelCount) - 1]; }
const PlayLearner::LevelData& PlayLearner::data(int level) const {
  return levels_[std::clamp(level, 1, kLevelCount) - 1];
}

int PlayLearner::runs(int level) const { return data(level).runs; }
int PlayLearner::wins(int level) const { return data(level).wins; }

cv::Point PlayLearner::cellOf(Vec2 p) const {
  return {std::clamp(int(std::floor((p[0] + sheet_.width / 2) / cell_)), 0, grid_.width - 1),
          std::clamp(int(std::floor((p[1] + sheet_.height / 2) / cell_)), 0, grid_.height - 1)};
}

void PlayLearner::splat(cv::Mat& m, Vec2 p, double weight, double radiusCells) const {
  const cv::Point c = cellOf(p);
  const int r = int(std::ceil(2 * radiusCells));
  for (int y = std::max(0, c.y - r); y <= std::min(grid_.height - 1, c.y + r); ++y)
    for (int x = std::max(0, c.x - r); x <= std::min(grid_.width - 1, c.x + r); ++x) {
      const double d2 = double((x - c.x) * (x - c.x) + (y - c.y) * (y - c.y));
      m.at<float>(y, x) += float(weight * std::exp(-d2 / (2 * radiusCells * radiusCells)));
    }
}

cv::Mat PlayLearner::footprint(const std::vector<Vec2>& trail) const {
  cv::Mat m = cv::Mat::zeros(grid_, CV_32F);
  const int r = int(std::ceil(2 * kSpread));
  // Entre deux points du trajet (Bobby rapide : jusqu'à 3 cases tous les 0,1 s), on ajoute des
  // points intermédiaires pour ne pas laisser de trous.
  std::vector<Vec2> pts;
  for (size_t i = 0; i < trail.size(); ++i) {
    if (i > 0) {
      const Vec2 a = trail[i - 1], b = trail[i];
      const int steps = int(cv::norm(b - a) / (cell_ / 2));
      for (int k = 1; k < steps; ++k) pts.push_back(a + (b - a) * (double(k) / steps));
    }
    pts.push_back(trail[i]);
  }
  for (const Vec2& p : pts) {
    const cv::Point c = cellOf(p);
    for (int y = std::max(0, c.y - r); y <= std::min(grid_.height - 1, c.y + r); ++y)
      for (int x = std::max(0, c.x - r); x <= std::min(grid_.width - 1, c.x + r); ++x) {
        const double d2 = double((x - c.x) * (x - c.x) + (y - c.y) * (y - c.y));
        float& v = m.at<float>(y, x);
        v = std::max(v, float(std::exp(-d2 / (2 * kSpread * kSpread))));  // max : une fois par partie
      }
  }
  return m;
}

void PlayLearner::record(const RunRecord& run) {
  LevelData& d = data(run.level);
  d.runs++;
  // Oubli : les parties précédentes pèsent un peu moins à chaque nouvelle.
  d.runsW *= kForget;
  d.winsW *= kForget;
  d.visits *= kForget;
  d.winVisits *= kForget;
  d.deaths *= kForget;

  if (run.trail.empty()) return;
  d.runsW += 1.0;
  d.visits += footprint(run.trail);
  if (run.won) {
    d.wins++;
    // Une victoire rapide vaut plus qu'une victoire laborieuse (0,5 à 1).
    const double quality = 0.5 + 0.5 / (1.0 + run.time / 30.0);
    d.winsW += quality;
    // Même empreinte que les passages (sinon le début d'un trajet gagnant paraîtrait perdant).
    d.winVisits += footprint(run.trail) * quality;
  } else if (run.cause.find("feu") != std::string::npos || run.cause.find("pics") != std::string::npos) {
    splat(d.deaths, run.trail.back(), 1.0, 1.5);  // endroit où Bobby a été tué
  }
}

double PlayLearner::cost(int level, Vec2 p) const {
  const LevelData& d = data(level);
  const cv::Point c = cellOf(p);
  const double visits = d.visits.at<float>(c);
  const double winVisits = d.winVisits.at<float>(c);
  // Taux de victoire du niveau (avec une partie gagnée et une perdue fictives : 50 % au départ).
  const double rate = (d.winsW + 1.0) / (d.runsW + 2.0);
  // Taux des parties passées par ici, ramené vers la moyenne quand on y est peu passé.
  const double here = (winVisits + kPrior * rate) / (visits + kPrior);
  // Part des victoires (pondérées) qui passent par ici.
  const double share = d.winsW > 0 ? std::min(1.0, winVisits / d.winsW) : 0.0;
  // Taux de mort par passage.
  const double deathRate = std::min(1.0, d.deaths.at<float>(c) / (visits + 1.0));
  double f = std::exp(-kRateWeight * (here - rate)) * std::exp(-kShareWeight * share) * (1.0 + kDeathWeight * deathRate);
  if (inSafeCorner(p, sheet_)) f *= 0.85;  // les coins refuges sont de bons points de passage
  return std::clamp(f, 0.3, 4.0);
}

CostMap PlayLearner::costMap(int level) const {
  // Copie des cartes : la fonction reste valable même si l'apprentissage continue entre-temps.
  PlayLearner snapshot = *this;
  for (LevelData& d : snapshot.levels_) {  // copies profondes (cv::Mat partage ses données)
    d.visits = d.visits.clone();
    d.winVisits = d.winVisits.clone();
    d.deaths = d.deaths.clone();
  }
  return [snapshot, level](Vec2 p) { return snapshot.cost(level, p); };
}

std::vector<Vec2> PlayLearner::advisedPath(int level, Vec2 start, const std::vector<Wall>& walls,
                                           double clearance) const {
  return findPath(start, Vec2(0, 0), walls, sheet_, clearance, 5.0, costMap(level));
}

bool PlayLearner::save(const std::string& path) const {
  cv::FileStorage fs(path, cv::FileStorage::WRITE);
  if (!fs.isOpened()) return false;
  fs << "version" << kFormatVersion;
  fs << "cell" << cell_ << "grid_w" << grid_.width << "grid_h" << grid_.height;
  fs << "larry_skill" << larrySkill;
  fs << "larry_memory" << cv::Mat(1, int(larryMemory.size()), CV_64F, const_cast<double*>(larryMemory.data()));
  for (int l = 1; l <= kLevelCount; ++l) {
    const LevelData& d = data(l);
    fs << ("level" + std::to_string(l)) << "{" << "runs" << d.runs << "wins" << d.wins << "runs_w" << d.runsW
       << "wins_w" << d.winsW << "visits" << d.visits << "win_visits" << d.winVisits << "deaths" << d.deaths << "}";
  }
  return true;
}

bool PlayLearner::load(const std::string& path) {
  cv::FileStorage fs;
  try {
    if (!fs.open(path, cv::FileStorage::READ)) return false;
  } catch (const cv::Exception&) {
    return false;
  }
  if (int(fs["grid_w"]) != grid_.width || int(fs["grid_h"]) != grid_.height) return false;
  PlayLearner loaded(sheet_, cell_);
  loaded.larrySkill = double(fs["larry_skill"]);
  cv::Mat mem;
  fs["larry_memory"] >> mem;
  if (mem.total() == loaded.larryMemory.size())
    for (size_t i = 0; i < mem.total(); ++i) loaded.larryMemory[i] = mem.at<double>(int(i));

  if (fs["version"].empty() || int(fs["version"]) < kFormatVersion) {
    // Ancienne version : ses cartes ne se convertissent pas (elles ne gardaient que la fin des
    // victoires). On garde ce que Larry a retenu, on réapprend le terrain, et on garde une copie.
    fs.release();
    std::error_code ec;
    std::filesystem::copy_file(path, path + ".v1", std::filesystem::copy_options::skip_existing, ec);
    loaded.migrated_ = true;
    *this = loaded;
    return true;
  }
  auto readMap = [&](const cv::FileNode& n, cv::Mat& out) {
    cv::Mat m;
    n >> m;
    if (m.size() == grid_ && m.type() == CV_32F) out = m;
  };
  for (int l = 1; l <= kLevelCount; ++l) {
    cv::FileNode n = fs["level" + std::to_string(l)];
    if (n.empty()) continue;
    LevelData& d = loaded.data(l);
    d.runs = int(n["runs"]);
    d.wins = int(n["wins"]);
    d.runsW = double(n["runs_w"]);
    d.winsW = double(n["wins_w"]);
    readMap(n["visits"], d.visits);
    readMap(n["win_visits"], d.winVisits);
    readMap(n["deaths"], d.deaths);
  }
  *this = loaded;
  return true;
}

}  // namespace reva

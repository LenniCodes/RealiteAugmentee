#include "game/pause_menu.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>

namespace {
// Codes de cv::waitKeyEx pour les flèches (GTK sous Linux, puis Windows).
bool isUp(int k) { return k == 65362 || k == 2490368 || k == 'z' || k == 'w'; }
bool isDown(int k) { return k == 65364 || k == 2621440 || k == 's'; }
bool isEnter(int k) { return k == 13 || k == 10 || k == 65293 || k == 65421 || k == ' '; }
}  // namespace

PauseMenu::PauseMenu()
    : items_{{"Reprendre", Action::Resume},       {"Recommencer le niveau", Action::Restart},
             {"Niveau 1", Action::Level1},        {"Niveau 2", Action::Level2},
             {"Niveau 3", Action::Level3},        {"Quitter", Action::Quit}} {}

void PauseMenu::open(bool restartFirst) {
  open_ = true;
  selected_ = restartFirst ? 1 : 0;
}

PauseMenu::Action PauseMenu::choose(int i) {
  if (i < 0 || i >= int(items_.size())) return Action::None;
  open_ = false;
  return items_[i].action;
}

PauseMenu::Action PauseMenu::onKey(int key) {
  if (!open_ || key < 0) return Action::None;
  const int n = int(items_.size());
  if (isUp(key)) selected_ = (selected_ + n - 1) % n;
  else if (isDown(key)) selected_ = (selected_ + 1) % n;
  else if (isEnter(key)) return choose(selected_);
  else if ((key & 0xFF) == 27 || key == 'p') return choose(0);  // Échap : reprendre
  else if (key == 'r') return choose(1);
  else if (key >= '1' && key <= '3') return choose(2 + key - '1');
  else if (key == 'q') return choose(n - 1);
  return Action::None;
}

PauseMenu::Action PauseMenu::onMouse(int event, cv::Point p) {
  if (!open_) return Action::None;
  int i = itemAt(p);
  if (i >= 0) selected_ = i;
  if (event == cv::EVENT_LBUTTONUP && i >= 0) return choose(i);
  return Action::None;
}

std::vector<cv::Rect> PauseMenu::layout(cv::Size img) const {
  // Proportionnel à la hauteur de l'image : lisible en 640x360 comme en 1280x720.
  const int h = std::max(22, img.height / 13), gap = std::max(4, h / 5);
  const int w = std::min(img.width - 20, h * 9);
  const int total = int(items_.size()) * h + (int(items_.size()) - 1) * gap;
  const int x = (img.width - w) / 2, y0 = (img.height - total) / 2 + h / 2;
  std::vector<cv::Rect> r;
  for (int i = 0; i < int(items_.size()); ++i) r.emplace_back(x, y0 + i * (h + gap), w, h);
  return r;
}

int PauseMenu::itemAt(cv::Point p) const {
  std::vector<cv::Rect> r = layout(lastSize_);
  for (int i = 0; i < int(r.size()); ++i)
    if (r[i].contains(p)) return i;
  return -1;
}

void PauseMenu::draw(cv::Mat& img, const std::string& title) {
  lastSize_ = img.size();
  cv::Mat dark;
  cv::addWeighted(img, 0.35, cv::Mat::zeros(img.size(), img.type()), 0.65, 0, dark);
  dark.copyTo(img);

  std::vector<cv::Rect> r = layout(img.size());
  const double scale = r[0].height / 40.0;
  const int th = std::max(1, int(scale * 2));
  auto centered = [&](const std::string& s, cv::Point c, double sc, cv::Scalar color, int t) {
    int base = 0;
    cv::Size sz = cv::getTextSize(s, cv::FONT_HERSHEY_DUPLEX, sc, t, &base);
    cv::putText(img, s, c + cv::Point(-sz.width / 2, sz.height / 2), cv::FONT_HERSHEY_DUPLEX, sc, color, t, cv::LINE_AA);
  };

  centered(title, {img.cols / 2, r[0].y - r[0].height}, scale * 1.2, cv::Scalar(80, 80, 255), th + 1);
  for (int i = 0; i < int(items_.size()); ++i) {
    const bool sel = i == selected_;
    cv::rectangle(img, r[i], sel ? cv::Scalar(40, 40, 200) : cv::Scalar(60, 60, 60), cv::FILLED);
    cv::rectangle(img, r[i], sel ? cv::Scalar(255, 255, 255) : cv::Scalar(150, 150, 150), sel ? 2 : 1, cv::LINE_AA);
    centered(items_[i].label, (r[i].tl() + r[i].br()) / 2, scale, cv::Scalar(255, 255, 255), th);
  }
  const std::string hint = "fleches + Entree, ou clic   -   Echap : reprendre";
  centered(hint, {img.cols / 2, r.back().br().y + r[0].height}, scale * 0.55, cv::Scalar(200, 200, 200), 1);
}

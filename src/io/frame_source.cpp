#include "io/frame_source.hpp"

#include <opencv2/imgcodecs.hpp>

#include <cctype>
#ifdef __linux__
#include <unistd.h>
#endif

namespace reva {

namespace {

/// "droidcam" ou "droidcam:PORT" -> commande qui lit le flux MJPEG de DroidCam.
/// Le port est relié au PC par `adb forward tcp:PORT tcp:PORT` (localhost de Windows) ; sous WSL2
/// on passe donc par le curl.exe de Windows, qui voit ce localhost.
std::string droidcamCommand(const std::string& path) {
  std::string port = path.size() > 9 ? path.substr(9) : "4747";
  std::string base = "http://127.0.0.1:" + port;
  std::string curl = "curl";
#ifdef __linux__
  if (access("/mnt/c/Windows/System32/curl.exe", X_OK) == 0) curl = "/mnt/c/Windows/System32/curl.exe";
#endif
  // DroidCam n'accepte qu'un client : si une partie précédente est restée "connectée" (jeu fermé
  // brutalement), il répond "DroidCam busy". On reprend donc toujours la main avec /override
  // (sans effet quand personne n'est connecté) avant de lire le flux.
  return curl + " -s -m 3 -o /dev/null " + base + "/override; sleep 1; exec " + curl + " -s -N " + base + "/video";
}

}  // namespace

bool FrameSource::open(const std::string& path, cv::Size camSize) {
  if (path.empty()) return false;
  if (path.rfind("droidcam", 0) == 0) return open("cmd:" + droidcamCommand(path), camSize);
  if (path.rfind("cmd:", 0) == 0) {
    live_ = true;
    pipe_ = std::make_unique<MjpegPipe>();
    if (pipe_->open(path.substr(4))) return true;
    pipe_.reset();
    return false;
  }
  bool isNumber = !path.empty() && path.find_first_not_of("0123456789") == std::string::npos;
  if (isNumber) {
    live_ = true;
#ifdef __linux__
    // V4L2 direct : plus fiable que GStreamer pour régler format et résolution.
    if (!cap_.open(std::stoi(path), cv::CAP_V4L2) && !cap_.open(std::stoi(path))) return false;
#else
    if (!cap_.open(std::stoi(path))) return false;
#endif
    // MJPG : les webcams USB ne donnent souvent le 720p à 30 fps qu'en MJPG (le YUYV sature l'USB).
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    if (camSize.area() > 0) {
      cap_.set(cv::CAP_PROP_FRAME_WIDTH, camSize.width);
      cap_.set(cv::CAP_PROP_FRAME_HEIGHT, camSize.height);
    }
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);  // toujours l'image la plus récente (moins de latence)
    return true;
  }

  // Flux réseau : temps réel, on ne "rembobine" pas.
  if (path.find("://") != std::string::npos) {
    live_ = true;
    return cap_.open(path);
  }

  std::string ext;
  std::size_t dot = path.find_last_of('.');
  if (dot != std::string::npos && dot + 1 < path.size()) ext = path.substr(dot + 1);
  for (auto& c : ext) c = char(std::tolower(static_cast<unsigned char>(c)));

  if (ext == "jpg" || ext == "jpeg" || ext == "png" || ext == "bmp") {
    still_ = cv::imread(path);
    return !still_.empty();
  }

  live_ = false;
  return cap_.open(path);
}

void FrameSource::open(std::function<bool(cv::Mat&)> next) {
  close();
  next_ = std::move(next);
  live_ = true;
}

void FrameSource::close() {
  next_ = nullptr;
  pipe_.reset();
  cap_.release();
  still_.release();
  live_ = false;
}

bool FrameSource::read(cv::Mat& frame) {
  if (next_) return next_(frame);
  if (pipe_) return pipe_->read(frame);
  if (!still_.empty()) {
    frame = still_.clone();
    return true;
  }
  if (cap_.read(frame)) return true;
  if (live_) return false;
  cap_.set(cv::CAP_PROP_POS_FRAMES, 0);
  return cap_.read(frame);
}

cv::Size FrameSource::size() const {
  if (next_) return {};
  if (pipe_) return pipe_->size();
  if (!still_.empty()) return still_.size();
  return {int(cap_.get(cv::CAP_PROP_FRAME_WIDTH)), int(cap_.get(cv::CAP_PROP_FRAME_HEIGHT))};
}

double FrameSource::fps() const {
  if (pipe_ || next_) return 0.0;  // flux en direct : on suit l'horloge
  return still_.empty() ? cap_.get(cv::CAP_PROP_FPS) : 0.0;
}

bool FrameSource::live() const {
  return live_;
}

}  // namespace reva

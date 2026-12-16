#ifndef IO_FRAME_SOURCE_HPP
#define IO_FRAME_SOURCE_HPP

#include "io/mjpeg_pipe.hpp"

#include <opencv2/videoio.hpp>
#include <functional>
#include <memory>
#include <string>

namespace reva {

class FrameSource {
 public:
  /// `path` : fichier vidéo, image fixe, index de webcam ("0", "1"...), flux réseau
  /// ("http://...", "rtsp://..."), flux MJPEG sur la sortie d'une commande ("cmd:<commande>"),
  /// ou "droidcam[:port]" : caméra du casque (appli DroidCam, port relié au PC par `adb forward`).
  /// `camSize` : résolution demandée à une webcam (0x0 = celle par défaut).
  bool open(const std::string& path, cv::Size camSize = cv::Size());
  /// Source en direct fournie par une fonction qui attend la prochaine image (ex. images envoyées
  /// par la page du casque). Elle renvoie faux quand il n'y en aura plus.
  void open(std::function<bool(cv::Mat&)> next);
  void close();
  bool read(cv::Mat& frame);
  cv::Size size() const;
  double fps() const;
  bool live() const;

 private:
  cv::VideoCapture cap_;
  std::unique_ptr<MjpegPipe> pipe_;
  std::function<bool(cv::Mat&)> next_;
  cv::Mat still_;
  bool live_ = false;
};

}  // namespace reva

#endif

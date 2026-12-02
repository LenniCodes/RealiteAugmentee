#ifndef IO_FRAME_SOURCE_HPP
#define IO_FRAME_SOURCE_HPP

#include <opencv2/videoio.hpp>
#include <string>

class FrameSource {
 public:
  /// `path` : fichier vidéo, image fixe, index de webcam ("0", "1"...) ou flux réseau
  /// ("http://...", "rtsp://..."). `camSize` : résolution demandée à une webcam (0x0 = celle par défaut).
  bool open(const std::string& path, cv::Size camSize = cv::Size());
  void close();
  bool read(cv::Mat& frame);
  cv::Size size() const;
  double fps() const;
  bool live() const;

 private:
  cv::VideoCapture cap_;
  cv::Mat still_;
  bool live_ = false;
};

#endif

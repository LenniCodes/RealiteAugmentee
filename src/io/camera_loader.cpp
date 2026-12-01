#include "io/camera_loader.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

bool loadCameraParams(const std::string& path, CameraParams& cam, cv::Size frameSize) {
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    std::cerr << "Impossible d'ouvrir " << path << std::endl;
    return false;
  }

  fs["camera_matrix"] >> cam.K;
  fs["distortion_coefficients"] >> cam.dist;
  if (cam.K.empty()) return false;
  if (cam.dist.empty()) cam.dist = cv::Mat::zeros(1, 5, CV_64F);
  cam.K.convertTo(cam.K, CV_64F);
  cam.dist.convertTo(cam.dist, CV_64F);

  if (frameSize.area() > 0) {
    double calibW = 2.0 * cam.K.at<double>(0, 2);
    double calibH = 2.0 * cam.K.at<double>(1, 2);
    double w = frameSize.width, h = frameSize.height;
    if (std::abs(w - calibW) > 0.5 || std::abs(h - calibH) > 0.5) {
      // Mise à l'échelle UNIFORME (même facteur pour fx et fy). Avec deux facteurs différents
      // (ex. 640x480 pour un YAML 1280x720), la caméra serait "étirée" et toutes les poses fausses.
      // Si le rapport largeur/hauteur change (webcam 4:3), on suppose que la focale suit le plus
      // grand côté : approximation, une calibration de la webcam reste préférable.
      bool sameAspect = std::abs(w / h - calibW / calibH) < 0.01;
      double s = sameAspect ? w / calibW : std::max(w, h) / std::max(calibW, calibH);
      cam.K.at<double>(0, 0) *= s;
      cam.K.at<double>(1, 1) *= s;
      cam.K.at<double>(0, 2) = w / 2.0;
      cam.K.at<double>(1, 2) = h / 2.0;
      if (!sameAspect)
        std::cerr << "Attention : " << path << " est prevu pour " << calibW << "x" << calibH << ", la source fait "
                  << w << "x" << h << " -> K approximee (calibrer la camera pour plus de precision)\n";
    }
  }
  return true;
}

#include "io/webcam.hpp"

#include <iostream>

namespace {

/// Trame tronquée : seules les premières lignes sont arrivées (le décodeur recopie la dernière
/// ligne reçue, ou laisse des zéros). Une vraie image n'a jamais deux lignes éloignées strictement
/// identiques (bruit du capteur).
bool looksTruncated(const cv::Mat& f) {
  if (f.rows < 8) return false;
  return cv::norm(f.row(f.rows / 2), f.row(f.rows - 1), cv::NORM_L1) == 0.0;
}

/// Lit quelques images après la chauffe de la caméra ; true si la plupart sont tronquées.
bool streamTruncated(FrameSource& in, cv::Mat& frame) {
  int truncated = 0, n = 0;
  for (int i = 0; i < 15; ++i) {
    if (!in.read(frame) || frame.empty()) continue;
    if (i < 5) continue;  // premières images souvent noires
    n++;
    truncated += looksTruncated(frame);
  }
  return n > 0 && truncated * 2 > n;
}

}  // namespace

bool isCameraIndex(const std::string& s) {
  return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

bool openSource(FrameSource& in, const std::string& src, cv::Size& size, cv::Mat& first) {
  if (!in.open(src, size)) {
    std::cerr << "Impossible d'ouvrir la source : " << src << std::endl;
    if (isCameraIndex(src))
      std::cerr << "Webcam introuvable. Sous WSL2, la webcam doit etre attachee a Linux avec usbipd "
                   "(voir le README, section Webcam en direct) : ls /dev/video* doit la lister.\n";
    return false;
  }

  const cv::Size fallback(640, 360);  // 16:9 comme le YAML : K est juste divisé par 2
  if (in.live() && isCameraIndex(src) && streamTruncated(in, first) && size.area() > fallback.area()) {
    std::cerr << "Images tronquees en " << size << " (bande passante USB insuffisante, frequent sous "
                 "WSL2/usbipd) : passage en " << fallback << ".\n";
    in.close();
    size = fallback;
    if (!in.open(src, size)) {
      std::cerr << "Impossible de rouvrir la webcam " << src << std::endl;
      return false;
    }
    if (streamTruncated(in, first)) std::cerr << "Toujours des images tronquees : essayer --size 320x240.\n";
  }

  if (!in.read(first) || first.empty()) {
    std::cerr << "Aucune image recue de " << src << std::endl;
    return false;
  }
  if (in.live() && first.size() != size)
    std::cerr << "La webcam donne " << first.size() << " au lieu de " << size << " demande\n";
  return true;
}

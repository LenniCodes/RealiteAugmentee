#ifndef IO_WEBCAM_HPP
#define IO_WEBCAM_HPP

#include "io/frame_source.hpp"

#include <opencv2/core.hpp>
#include <string>

/// true si `s` est un index de webcam ("0", "1"...).
bool isCameraIndex(const std::string& s);

/// Ouvre une source et lit sa première image. Pour une webcam, demande `size` ; si les images
/// arrivent tronquées (bande passante USB insuffisante, fréquent sous WSL2/usbipd), repasse en
/// 640x360 et met `size` à jour. Affiche les erreurs sur std::cerr.
bool openSource(FrameSource& in, const std::string& src, cv::Size& size, cv::Mat& first);

#endif

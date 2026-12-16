#ifndef IO_WEBCAM_HPP
#define IO_WEBCAM_HPP

#include "io/frame_source.hpp"

#include <opencv2/core.hpp>
#include <string>

namespace reva {

/// true si `s` est un index de webcam ("0", "1"...).
bool isCameraIndex(const std::string& s);

/// Ouvre une source et lit sa première image. Pour une webcam, demande `size` ; si les images
/// arrivent tronquées (bande passante USB insuffisante, fréquent sous WSL2/usbipd), repasse en
/// 640x360 et met `size` à jour.
/// @throws SourceError si la source ne s'ouvre pas ou ne donne aucune image (message avec la
/// marche à suivre, ex. usbipd pour une webcam sous WSL2).
void openSource(FrameSource& in, const std::string& src, cv::Size& size, cv::Mat& first);

}  // namespace reva

#endif

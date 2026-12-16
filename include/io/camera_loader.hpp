#ifndef IO_CAMERA_LOADER_HPP
#define IO_CAMERA_LOADER_HPP

#include "core/types.hpp"

#include <string>

namespace reva {

/// Lit K et les coefficients de distorsion (YAML OpenCV : camera_matrix, distortion_coefficients).
/// Si `frameSize` diffère de la résolution de calibration, K est remise à l'échelle.
/// @throws CalibrationError si le fichier est absent, illisible ou sans matrice K 3x3 valide.
CameraParams loadCameraParams(const std::string& path, cv::Size frameSize = cv::Size());

}  // namespace reva

#endif

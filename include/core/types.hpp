#ifndef CORE_TYPES_HPP
#define CORE_TYPES_HPP

#include <opencv2/core.hpp>
#include <vector>

namespace reva {

struct CameraParams {
  cv::Mat K;
  cv::Mat dist;
};

struct TrackerParams {
  int procWidth = 960;
  double roiMargin = 0.25;
  double minAreaFrac = 0.02;
  int openKernel = 5;
  bool subPix = true;
  double maxReprojErr = 6.0;
  // Validation : erreur de reprojection max en fraction de la diagonale du quad. Relative, elle
  // ne dépend ni de la résolution ni de la distance : une vraie A4 donne ~0.3-1.5 %, un
  // rectangle d'une autre forme (fenêtre, écran) plus de 3 %.
  double acquireReprojFrac = 0.02;  ///< premier accrochage (strict : évite les faux départs)
  double trackReprojFrac = 0.035;   ///< en suivi (le quad est déjà proche du précédent)
  int fullScanEvery = 15;           ///< en suivi, recherche plein cadre toutes les N images (0 = jamais)
  int maxCoastFrames = 8;
  double filterMinCutoff = 1.2;
  double filterBeta = 0.01;
};

using Quad = std::vector<cv::Point2f>;

enum class TrackState { Lost, Coasting, Tracking };

}  // namespace reva

#endif

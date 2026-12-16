#ifndef TRACKING_SHEET_TRACKER_HPP
#define TRACKING_SHEET_TRACKER_HPP

#include "core/types.hpp"
#include "tracking/one_euro_filter.hpp"
#include "vision/sheet_detector.hpp"

#include <array>
#include <vector>

namespace reva {

class SheetTracker {
 public:
  SheetTracker(const CameraParams& cam, const TrackerParams& p = TrackerParams());

  bool process(const cv::Mat& frame, double dt);
  void reset();

  bool hasPose() const { return state_ != TrackState::Lost && !rvec_.empty() && !tvec_.empty(); }
  TrackState state() const { return state_; }
  const cv::Mat& rvec() const { return rvec_; }
  const cv::Mat& tvec() const { return tvec_; }
  const Quad& smoothCorners() const { return smooth_; }
  const Quad& rawCorners() const { return raw_; }  ///< coins détectés avant lissage
  double reprojErr() const { return reprojErr_; }
  const cv::Rect& searchRoi() const { return detector_.searchRoi(); }
  const cv::Mat& debugMask() const { return detector_.debugMask(); }
  /// Nombre d'accrochages depuis le début (la feuille est trouvée après avoir été perdue) : quand il
  /// change, la pose vient peut-être d'un autre objet, le jeu doit recalibrer « à plat ».
  int acquisitions() const { return acquisitions_; }

  /// Une feuille blanche : intérieur clair et uniforme, nettement plus clair que son pourtour.
  /// Rejette les rectangles du décor de forme A4 (fenêtre, écran, tableau, porte).
  /// `maxStd` : écart-type max du gris à l'intérieur (plus tolérant une fois la feuille suivie).
  static bool looksLikeBlankSheet(const cv::Mat& gray, const Quad& q, double maxStd = 38.0);

 private:
  CameraParams cam_;
  TrackerParams params_;
  SheetDetector detector_;
  std::array<OneEuroFilter, 8> filters_;
  Quad raw_;
  Quad smooth_;
  Quad pred_;
  cv::Mat prevGray_;
  cv::Mat gray_;
  cv::Mat rvec_;
  cv::Mat tvec_;
  TrackState state_ = TrackState::Lost;
  int coast_ = 0;
  int sinceFullScan_ = 0;  ///< images depuis la dernière recherche plein cadre
  double reprojErr_ = 1e9;
  int acquisitions_ = 0;
  Quad pending_;        ///< candidat d'accrochage, à confirmer sur plusieurs images
  int pendingCount_ = 0;
  static constexpr int kConfirmFrames = 3;
};

}  // namespace reva

#endif

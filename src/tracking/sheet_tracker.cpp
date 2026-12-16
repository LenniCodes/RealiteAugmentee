#include "tracking/sheet_tracker.hpp"

#include <cmath>

#include "core/cv_geometry.hpp"
#include "core/quad_utils.hpp"
#include "geometry/pose_estimator.hpp"
#include "vision/edge_refiner.hpp"

#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace reva {

namespace {

bool validRect(const cv::Rect& r, int cols, int rows) {
  return r.x >= 0 && r.y >= 0 && r.width > 0 && r.height > 0 &&
         r.x + r.width <= cols && r.y + r.height <= rows;
}

bool flowQuad(const cv::Mat& prev, const cv::Mat& cur, const Quad& quad, Quad& out) {
  if (quad.size() != 4) return false;
  const cv::Rect full(0, 0, cur.cols, cur.rows);
  const cv::Rect b = cv::boundingRect(quad);
  const cv::Rect crop = cv::Rect(b.x - b.width / 2, b.y - b.height / 2, b.width * 2, b.height * 2) & full;
  if (!validRect(crop, cur.cols, cur.rows) || crop.width < 64 || crop.height < 64) return false;

  const cv::Point2f off(float(crop.x), float(crop.y));
  std::vector<cv::Point2f> p0(4), fwd, bwd;
  for (int i = 0; i < 4; ++i) p0[i] = quad[i] - off;
  const cv::Mat A = prev(crop), B = cur(crop);
  std::vector<uchar> st1, st2;
  std::vector<float> e1, e2;
  const cv::Size win(21, 21);
  cv::calcOpticalFlowPyrLK(A, B, p0, fwd, st1, e1, win, 2);
  if (fwd.size() != 4 || st1.size() != 4) return false;
  cv::calcOpticalFlowPyrLK(B, A, fwd, bwd, st2, e2, win, 2);
  if (bwd.size() != 4 || st2.size() != 4) return false;
  for (int i = 0; i < 4; ++i) if (!st1[i] || !st2[i] || cv::norm(bwd[i] - p0[i]) > 2.0) return false;

  const double a0 = polyArea(p0), a1 = polyArea(fwd);
  double move = 0;
  for (int i = 0; i < 4; ++i) move += cv::norm(fwd[i] - p0[i]) / 4;
  if (!cv::isContourConvex(fwd) || a1 < 0.5 * a0 || a1 > 2.0 * a0 || move > 0.6 * std::sqrt(a0))
    return false;

  out.resize(4);
  for (int i = 0; i < 4; ++i) out[i] = fwd[i] + off;
  return true;
}

/// Quad agrandi (f > 1) ou réduit (f < 1) autour de son centre, en points entiers.
std::vector<cv::Point> scaledQuad(const Quad& q, double f) {
  cv::Point2f c(0, 0);
  for (const auto& p : q) c += p;
  c *= 1.0f / float(q.size());
  std::vector<cv::Point> out;
  for (const auto& p : q) out.emplace_back(cvRound(c.x + (p.x - c.x) * f), cvRound(c.y + (p.y - c.y) * f));
  return out;
}

}  // namespace

bool SheetTracker::looksLikeBlankSheet(const cv::Mat& gray, const Quad& q, double maxStd) {
  if (q.size() != 4 || gray.empty()) return false;
  cv::Mat in = cv::Mat::zeros(gray.size(), CV_8U), out = cv::Mat::zeros(gray.size(), CV_8U);
  // Intérieur sans les bords (les doigts qui tiennent la feuille y sont souvent).
  cv::fillConvexPoly(in, scaledQuad(q, 0.7), cv::Scalar(255));
  cv::fillConvexPoly(out, scaledQuad(q, 1.3), cv::Scalar(255));
  cv::fillConvexPoly(out, scaledQuad(q, 1.08), cv::Scalar(0));
  if (cv::countNonZero(in) < 100) return false;
  cv::Scalar mi, sdi;
  cv::meanStdDev(gray, mi, sdi, in);
  // Une feuille vierge : uniforme, même avec une ombre ou un dégradé de lumière. Un écran, un
  // tableau, une fenêtre sur la rue ont du contenu.
  if (sdi[0] > maxStd) return false;
  if (cv::countNonZero(out) < 100) return true;  // pourtour hors de l'image : on ne peut pas comparer
  return mi[0] > cv::mean(gray, out)[0] + 10.0;
}

SheetTracker::SheetTracker(const CameraParams& cam, const TrackerParams& p)
    : cam_(cam), params_(p), detector_(cam, p) {
  for (auto& f : filters_) f = OneEuroFilter(p.filterMinCutoff, p.filterBeta);
}

void SheetTracker::reset() {
  state_ = TrackState::Lost;
  coast_ = 0;
  sinceFullScan_ = 0;
  raw_.clear();
  smooth_.clear();
  pred_.clear();
  prevGray_.release();
  for (auto& f : filters_) f.reset();
  rvec_.release();
  tvec_.release();
  reprojErr_ = 1e9;
  pending_.clear();
  pendingCount_ = 0;
}

bool SheetTracker::process(const cv::Mat& frame, double dt) {
  if (frame.channels() == 3) cv::cvtColor(frame, gray_, cv::COLOR_BGR2GRAY);
  else gray_ = frame;

  pred_.clear();
  if (state_ != TrackState::Lost && raw_.size() == 4) pred_ = raw_;

  Quad det;
  bool found = detector_.detect(gray_, pred_, state_ != TrackState::Lost, det);

  if (!found && state_ != TrackState::Lost && coast_ < params_.maxCoastFrames && !prevGray_.empty() &&
      prevGray_.size() == gray_.size()) {
    Quad fq;
    if (flowQuad(prevGray_, gray_, raw_, fq)) {
      Quad q = fq;
      if (refineQuad(gray_, q, 8)) {
        det = q;
        pred_ = fq;
        found = true;
      }
    }
  }

  // Garde-fou contre un mauvais accrochage (ex. une fenêtre du décor) : en suivi, la recherche ne
  // regarde qu'autour de l'objet suivi. De temps en temps, on cherche dans toute l'image ; si une
  // A4 valide nettement plus grande est ailleurs, on repart sur elle comme pour un accrochage.
  if (found && state_ == TrackState::Tracking && params_.fullScanEvery > 0 &&
      ++sinceFullScan_ >= params_.fullScanEvery) {
    sinceFullScan_ = 0;
    Quad alt;
    const double area = polyArea(det);
    // Ce qu'on suit n'est (plus) pas une feuille blanche : on lâche, une vraie feuille ailleurs
    // dans l'image sera accrochée tout de suite.
    const bool wrong = !looksLikeBlankSheet(gray_, det, 50.0);
    if (detector_.detect(gray_, Quad(), true, alt) && quadDist(alt, det) > 0.5 * std::sqrt(area) &&
        (polyArea(alt) > 1.5 * area || wrong) && looksLikeBlankSheet(gray_, alt)) {
      reset();
      det = alt;
      found = true;
    } else if (wrong) {
      reset();
      found = false;
    }
  }

  cv::Mat rv, tv;
  double err = 1e9;
  if (found) {
    Quad cand;
    if (state_ == TrackState::Lost) {
      found = bestA4Order(det, cam_, cand, rv, tv, err) && err < params_.acquireReprojFrac * quadDiag(cand) &&
              looksLikeBlankSheet(gray_, cand);
      // Premier accrochage confirmé sur quelques images de suite, au même endroit : un reflet ou
      // un rectangle entrevu ne lance pas la partie.
      if (found) {
        const bool same = pending_.size() == 4 && quadDist(det, pending_) < 0.15 * std::sqrt(polyArea(det));
        pendingCount_ = same ? pendingCount_ + 1 : 1;
        pending_ = det;
        if (pendingCount_ < kConfirmFrames) found = false;
      } else {
        pendingCount_ = 0;
        pending_.clear();
      }
    } else {
      cand = alignToReference(sortClockwise(det), raw_);
      found = estimatePose(cand, cam_, rv, tv, &err) && err < params_.trackReprojFrac * quadDiag(cand);
      if (found && pred_.size() == 4) {
        double jump = 0.0;
        for (int i = 0; i < 4; ++i) jump += cv::norm(cand[i] - pred_[i]) / 4.0;
        found = jump < 0.6 * std::sqrt(polyArea(cand));
      }
    }
    if (found) det = cand;
  }

  if (found) {
    if (state_ == TrackState::Lost) for (auto& f : filters_) f.reset();
    raw_ = det;
    gray_.copyTo(prevGray_);
    smooth_.resize(4);
    for (int i = 0; i < 4; ++i) {
      smooth_[i].x = float(filters_[2 * i].filter(raw_[i].x, dt));
      smooth_[i].y = float(filters_[2 * i + 1].filter(raw_[i].y, dt));
    }
    cv::Mat rv2, tv2;
    double e2 = 0.0;
    if (estimatePose(smooth_, cam_, rv2, tv2, &e2)) {
      rvec_ = rv2;
      tvec_ = tv2;
    } else {
      rvec_ = rv;
      tvec_ = tv;
    }
    reprojErr_ = err;
    if (state_ == TrackState::Lost) {
      ++acquisitions_;
      pending_.clear();
      pendingCount_ = 0;
    }
    state_ = TrackState::Tracking;
    coast_ = 0;
  } else if (state_ == TrackState::Lost) {
    // Pas encore confirmé : on garde le candidat en attente (pas de reset()).
  } else if (++coast_ <= params_.maxCoastFrames) {
    state_ = TrackState::Coasting;
  } else {
    reset();
  }
  return hasPose();
}

}  // namespace reva

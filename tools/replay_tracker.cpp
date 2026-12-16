// Rejoue une vidéo dans le suivi de la feuille, sans affichage, et dit où il décroche.
// Sert à régler la détection hors ligne sur un enregistrement (BobbyGame --record).
//   replay_tracker video.avi camera.yaml [--fx F] [--dump dossier]
// Affiche : part d'images suivies / en coasting / perdues, épisodes de perte, sauts du contour,
// et une estimation de la focale de la caméra tirée des feuilles vues en perspective.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "core/errors.hpp"
#include "geometry/pose_estimator.hpp"
#include "io/camera_loader.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

using namespace reva;

namespace {

/// Focale (px) d'après l'homographie feuille -> image, centre optique au milieu, pixels carrés.
/// Les colonnes h1, h2 de K^-1 H doivent être orthogonales et de même norme : deux équations
/// linéaires en x = 1/f². Renvoie a, b de "a·x + b = 0" pour les cumuler sur plusieurs images.
void focalEquations(const Quad& q, cv::Size img, std::vector<double>& a, std::vector<double>& b) {
  std::vector<cv::Point3f> obj3 = a4ObjectPoints();
  std::vector<cv::Point2f> obj, pts;
  for (const auto& p : obj3) obj.emplace_back(p.x, p.y);
  for (const auto& p : q) pts.emplace_back(p.x - img.width / 2.f, p.y - img.height / 2.f);
  cv::Mat H = cv::findHomography(obj, pts);
  if (H.empty()) return;
  auto h = [&](int r, int c) { return H.at<double>(r, c); };
  // Orthogonalité : (h11 h12 + h21 h22) x + h31 h32 = 0
  a.push_back(h(0, 0) * h(0, 1) + h(1, 0) * h(1, 1));
  b.push_back(h(2, 0) * h(2, 1));
  // Même norme : (h11² + h21² - h12² - h22²) x + (h31² - h32²) = 0
  a.push_back(h(0, 0) * h(0, 0) + h(1, 0) * h(1, 0) - h(0, 1) * h(0, 1) - h(1, 1) * h(1, 1));
  b.push_back(h(2, 0) * h(2, 0) - h(2, 1) * h(2, 1));
}

}  // namespace

int main(int argc, char* argv[]) {
  if (argc < 3) {
    std::cerr << "Usage : " << argv[0] << " video.avi camera.yaml [--fx F] [--dump dossier]\n";
    return 1;
  }
  std::string video = argv[1], yaml = argv[2], dump;
  double fx = 0;
  TrackerParams tp;
  for (int i = 3; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--fx" && i + 1 < argc) fx = std::atof(argv[++i]);
    else if (a == "--mincutoff" && i + 1 < argc) tp.filterMinCutoff = std::atof(argv[++i]);
    else if (a == "--beta" && i + 1 < argc) tp.filterBeta = std::atof(argv[++i]);
    else if (a == "--dump" && i + 1 < argc) dump = argv[++i];
  }

  cv::VideoCapture cap(video);
  cv::Mat frame;
  if (!cap.read(frame)) {
    std::cerr << "Video illisible : " << video << "\n";
    return 1;
  }
  CameraParams cam;
  try {
    cam = loadCameraParams(yaml, frame.size());
  } catch (const CalibrationError& e) {
    std::cerr << e.what() << "\n";
    return 1;
  }
  if (fx > 0) {
    cam.K.at<double>(0, 0) = cam.K.at<double>(1, 1) = fx;
  }
  std::printf("Image %dx%d, fx = %.1f\n", frame.cols, frame.rows, cam.K.at<double>(0, 0));
  if (!dump.empty()) std::filesystem::create_directories(dump);

  SheetTracker tracker(cam, tp);
  std::printf("Lissage : minCutoff %.2f, beta %.4f\n", tp.filterMinCutoff, tp.filterBeta);
  std::vector<double> lags, jitters;  // retard lissé/brut ; tremblement (2e différence du lissé)
  Quad q1, q2;                        // contours lissés des deux images précédentes
  int n = 0, counts[3] = {0, 0, 0}, lostEpisodes = 0, jumps = 0, dumped = 0;
  TrackState prev = TrackState::Lost;
  Quad prevQ;
  std::vector<double> errs, eqA, eqB;
  std::vector<int> lostStarts, lostRuns;
  int lostRun = 0;
  do {
    tracker.process(frame, 1.0 / 30);
    TrackState s = tracker.state();
    counts[int(s)]++;
    if (s == TrackState::Lost && prev != TrackState::Lost && n > 0) {
      lostEpisodes++;
      lostStarts.push_back(n);
    }
    if (tracker.hasPose()) {
      errs.push_back(tracker.reprojErr());
      const Quad& q = tracker.smoothCorners();
      const Quad& raw = tracker.rawCorners();
      if (s == TrackState::Tracking && raw.size() == 4 && q.size() == 4) {
        double lag = 0;
        for (int k = 0; k < 4; ++k) lag += cv::norm(q[k] - raw[k]) / 4;
        lags.push_back(lag);
        if (q1.size() == 4 && q2.size() == 4) {
          double j = 0;
          for (int k = 0; k < 4; ++k) j += cv::norm(q[k] - 2 * q1[k] + q2[k]) / 4;
          jitters.push_back(j);
        }
        q2 = q1;
        q1 = q;
      } else {
        q1.clear();
        q2.clear();
      }
      if (!prevQ.empty() && prevQ.size() == q.size() && prev == TrackState::Tracking && s == TrackState::Tracking) {
        double d = 0;
        for (size_t k = 0; k < q.size(); ++k) d += cv::norm(q[k] - prevQ[k]);
        if (d / q.size() > 25.0) {  // un coin qui saute de 25 px en une image : contour qui "bug"
          jumps++;
          if (!dump.empty() && dumped < 40) {
            cv::Mat v = frame.clone();
            drawSheetOutline(v, q);
            cv::imwrite(dump + cv::format("/jump_%05d.jpg", n), v);
            dumped++;
          }
        }
      }
      prevQ = q;
      if (!dump.empty() && n % 150 == 0) {  // échantillon du contour suivi
        cv::Mat v = frame.clone();
        drawSheetOutline(v, q);
        cv::imwrite(dump + cv::format("/track_%05d.jpg", n), v);
      }
      if (s == TrackState::Tracking && n % 5 == 0) focalEquations(q, frame.size(), eqA, eqB);
    } else {
      prevQ.clear();
    }
    if (!dump.empty() && s == TrackState::Lost && prev != TrackState::Lost && dumped < 40) {
      cv::imwrite(dump + cv::format("/lost_%05d.jpg", n), frame);
      dumped++;
    }
    // Pendant une perte : une image toutes les 2 s, pour voir si la feuille était visible.
    if (!dump.empty() && s == TrackState::Lost && n % 60 == 0) cv::imwrite(dump + cv::format("/during_%05d.jpg", n), frame);
    if (s == TrackState::Lost) lostRun++;
    else if (lostRun) {
      lostRuns.push_back(lostRun);
      lostRun = 0;
    }
    prev = s;
    n++;
  } while (cap.read(frame));

  std::printf("Images : %d\n", n);
  std::printf("  suivi %.1f %% | coasting %.1f %% | perdu %.1f %%\n", 100.0 * counts[2] / n, 100.0 * counts[1] / n,
              100.0 * counts[0] / n);
  std::printf("  pertes : %d episodes ; sauts du contour (> 25 px) : %d\n", lostEpisodes, jumps);
  if (!errs.empty()) {
    std::sort(errs.begin(), errs.end());
    std::printf("  erreur de reprojection : mediane %.2f px, 90e centile %.2f px\n", errs[errs.size() / 2],
                errs[errs.size() * 9 / 10]);
  }
  auto pct = [](std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, size_t(p * v.size()))];
  };
  std::printf("  retard du contour lisse : mediane %.2f px, 90e %.2f px, 99e %.2f px\n", pct(lags, 0.5),
              pct(lags, 0.9), pct(lags, 0.99));
  std::printf("  tremblement du contour : mediane %.2f px, 90e %.2f px\n", pct(jitters, 0.5), pct(jitters, 0.9));
  // Focale : moindres carrés robustes sur les équations des images bien en perspective.
  std::vector<double> fs;
  for (size_t i = 0; i + 1 < eqA.size(); i += 2) {
    double sa = eqA[i] * eqA[i] + eqA[i + 1] * eqA[i + 1];
    if (sa <= 0) continue;
    double x = -(eqA[i] * eqB[i] + eqA[i + 1] * eqB[i + 1]) / sa;
    if (x > 0) fs.push_back(1.0 / std::sqrt(x));
  }
  if (fs.size() >= 5) {
    std::sort(fs.begin(), fs.end());
    std::printf("  focale estimee (%zu images) : mediane %.0f px [quartiles %.0f - %.0f]\n", fs.size(),
                fs[fs.size() / 2], fs[fs.size() / 4], fs[fs.size() * 3 / 4]);
  }
  if (lostRun) lostRuns.push_back(lostRun);
  if (!lostRuns.empty()) {
    std::printf("  durees des pertes (images) :");
    for (int r : lostRuns) std::printf(" %d", r);
    std::printf("\n");
  }
  if (!lostStarts.empty()) {
    std::printf("  debuts de perte (image) :");
    for (size_t i = 0; i < lostStarts.size() && i < 30; ++i) std::printf(" %d", lostStarts[i]);
    std::printf("\n");
  }
  return 0;
}

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "io/camera_loader.hpp"
#include "io/frame_source.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

namespace {

void usage(const char* prog) {
  std::cout << "Usage : " << prog << " [source] [camera.yaml] [options]\n"
            << "  source        video, image, index de webcam (0, 1...) ou flux (http://...)\n"
            << "                defaut : ../input.mp4\n"
            << "  camera.yaml   parametres de la camera (defaut : ../input_camera.yaml)\n"
            << "Options :\n"
            << "  --webcam [N]  webcam N en direct (defaut 0), equivalent a source = N\n"
            << "  --size WxH    resolution demandee a la webcam (defaut 1280x720, celle du YAML)\n"
            << "  --record F    enregistre les images brutes dans F (.avi, MJPG) pour les rejouer\n"
            << "Touches : q/Echap quitter, espace pause, d debug, r reset, s capture d'ecran\n";
}

bool isIndex(const std::string& s) {
  return !s.empty() && s.find_first_not_of("0123456789") == std::string::npos;
}

/// Trame tronquée : seules les premières lignes sont arrivées (le décodeur recopie la dernière
/// ligne reçue, ou laisse des zéros). Arrive avec une webcam passée à WSL2 par usbipd en haute
/// résolution. Une vraie image n'a jamais deux lignes éloignées strictement identiques (bruit).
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

/// Statistiques de la session : pour juger la détection en direct.
struct LiveStats {
  int frames = 0, tracking = 0, coasting = 0, lost = 0;
  double sumMs = 0.0, maxMs = 0.0;

  void add(TrackState s, double ms) {
    frames++;
    sumMs += ms;
    maxMs = std::max(maxMs, ms);
    if (s == TrackState::Tracking) tracking++;
    else if (s == TrackState::Coasting) coasting++;
    else lost++;
  }
  void print() const {
    if (frames == 0) return;
    std::printf("%d images : suivi %.1f%%, coasting %.1f%%, perdu %.1f%%, algo %.2f ms (max %.1f)\n", frames,
                100.0 * tracking / frames, 100.0 * coasting / frames, 100.0 * lost / frames, sumMs / frames, maxMs);
  }
};

}  // namespace

int main(int argc, char* argv[]) {
  std::string src = "../input.mp4";
  std::string camPath = "../input_camera.yaml";
  cv::Size camSize(1280, 720);
  std::string recordPath;
  int positional = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--webcam") {
      src = (i + 1 < argc && isIndex(argv[i + 1])) ? argv[++i] : "0";
      positional = std::max(positional, 1);  // la source est donnée : le positionnel suivant est le YAML
    } else if (a == "--record" && i + 1 < argc) {
      recordPath = argv[++i];
    } else if (a == "--size" && i + 1 < argc) {
      int w = 0, h = 0;
      if (std::sscanf(argv[++i], "%dx%d", &w, &h) != 2 || w <= 0 || h <= 0) {
        std::cerr << "--size attend LxH, par exemple 1280x720\n";
        return 1;
      }
      camSize = {w, h};
    } else if (positional == 0) {
      src = a;
      positional++;
    } else if (positional == 1) {
      camPath = a;
      positional++;
    } else {
      usage(argv[0]);
      return 1;
    }
  }

  FrameSource in;
  if (!in.open(src, camSize)) {
    std::cerr << "Impossible d'ouvrir la source : " << src << std::endl;
    if (isIndex(src))
      std::cerr << "Webcam introuvable. Sous WSL2, la webcam doit etre attachee a Linux avec usbipd "
                   "(voir le README, section Webcam en direct) : ls /dev/video* doit la lister.\n";
    return 1;
  }

  // Webcam : on lit des images pour connaître la résolution réellement obtenue
  // (la caméra peut refuser celle demandée) et vérifier qu'elles arrivent entières.
  cv::Mat frame;
  const cv::Size fallback(640, 360);  // 16:9 comme le YAML : K est juste divisé par 2
  if (in.live() && isIndex(src) && streamTruncated(in, frame) && camSize.area() > fallback.area()) {
    std::cerr << "Images tronquees en " << camSize << " (bande passante USB insuffisante, frequent sous "
                 "WSL2/usbipd) : passage en " << fallback << ".\n";
    in.close();
    camSize = fallback;
    if (!in.open(src, camSize)) {
      std::cerr << "Impossible de rouvrir la webcam " << src << std::endl;
      return 1;
    }
    if (streamTruncated(in, frame))
      std::cerr << "Toujours des images tronquees : essayer --size 320x240.\n";
  }
  if (!in.read(frame) || frame.empty()) {
    std::cerr << "Aucune image recue de " << src << std::endl;
    return 1;
  }
  if (in.live() && frame.size() != camSize)
    std::cerr << "La webcam donne " << frame.size() << " au lieu de " << camSize << " demande\n";

  CameraParams cam;
  if (!loadCameraParams(camPath, cam, frame.size())) return 1;
  std::cout << "Source " << src << " " << frame.size() << "\nK =\n" << cam.K
            << "\ndist = " << cam.dist << std::endl;

  SheetTracker tracker(cam);
  LiveStats stats;

  // Enregistrement des images brutes : permet de rejouer exactement une session difficile.
  cv::VideoWriter recorder;
  if (!recordPath.empty()) {
    double recFps = in.fps() > 0 ? in.fps() : 30.0;
    if (!recorder.open(recordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), recFps, frame.size())) {
      std::cerr << "Impossible d'enregistrer dans " << recordPath << std::endl;
      return 1;
    }
    std::cout << "Enregistrement dans " << recordPath << std::endl;
  }
  double srcFps = in.fps();
  int delay = (!in.live() && srcFps > 0) ? std::max(1, int(1000.0 / srcFps)) : 1;
  bool showDebug = false, paused = false, haveFrame = true;
  double avgMs = 0.0, avgFps = 0.0;
  int shots = 0;
  auto last = std::chrono::steady_clock::now();

  while (true) {
    if (!paused && !haveFrame && !in.read(frame)) break;
    haveFrame = false;

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    double sceneDt = (!in.live() && srcFps > 0) ? 1.0 / srcFps : dt;

    auto t0 = std::chrono::steady_clock::now();
    tracker.process(frame, sceneDt);
    double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    avgMs = 0.9 * avgMs + 0.1 * ms;
    if (dt > 0) avgFps = 0.9 * avgFps + 0.1 * (1.0 / dt);
    if (!paused) {
      stats.add(tracker.state(), ms);
      if (recorder.isOpened()) recorder.write(frame);
    }

    cv::Mat view = frame.clone();
    if (tracker.hasPose()) {
      drawCube(view, cam, tracker.rvec(), tracker.tvec(), 100.f);
      drawSheetOutline(view, tracker.smoothCorners());
    }
    drawHud(view, tracker.state(), avgMs, avgFps, tracker.reprojErr());
    cv::putText(view, "q: quitter  espace: pause  d: debug  r: reset  s: capture", {10, view.rows - 15},
                cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 255, 255}, 1, cv::LINE_AA);

    if (showDebug) {
      cv::rectangle(view, tracker.searchRoi(), {255, 0, 255}, 1);
      if (!tracker.debugMask().empty()) cv::imshow("masque (zone de recherche)", tracker.debugMask());
    }
    cv::imshow("ReVA", view);

    int key = cv::waitKey(delay);
    if (key == 27 || key == 'q') break;
    if (key == ' ') paused = !paused;
    if (key == 'd') {
      showDebug = !showDebug;
      if (!showDebug) cv::destroyWindow("masque (zone de recherche)");
    }
    if (key == 'r') tracker.reset();
    if (key == 's') {
      // Capture : vue annotée + image brute (pour rejouer un cas difficile plus tard).
      std::filesystem::create_directories("captures");
      std::string base = cv::format("captures/capture_%03d", shots++);
      cv::imwrite(base + "_vue.png", view);
      cv::imwrite(base + "_brute.png", frame);
      std::cout << "Capture : " << base << "_{vue,brute}.png" << std::endl;
    }
  }
  stats.print();
  return 0;
}

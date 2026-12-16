// Prototype de réalité augmentée : suivi d'une feuille A4 et cube 3D posé dessus.
// Rendu OpenGL (cube éclairé en Blinn-Phong, ombre portée, anti-crénelage, fond caméra ou monde
// virtuel) ou OpenCV (fil de fer projeté par cv::projectPoints).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <memory>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "core/cv_geometry.hpp"
#include "core/config.hpp"
#include "core/errors.hpp"
#include "io/camera_loader.hpp"
#include "io/frame_source.hpp"
#include "io/webcam.hpp"
#include "render/gl/scene_renderer.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

using namespace reva;

namespace {

void usage(const char* prog) {
  std::cout << "Usage : " << prog << " [source] [camera.yaml] [options]\n"
            << "  source        video, image, index de webcam (0, 1...) ou flux (http://...)\n"
            << "                defaut : " << config::kDefaultVideo << "\n"
            << "  camera.yaml   parametres de la camera (defaut : " << config::kDefaultCameraYaml << ")\n"
            << "Options :\n"
            << "  --webcam [N]  webcam N en direct (defaut 0), equivalent a source = N\n"
            << "  --size WxH    resolution demandee a la webcam (defaut 1280x720, celle du YAML)\n"
            << "  --record F    enregistre les images brutes dans F (.avi, MJPG) pour les rejouer\n"
            << "  --record-render F  enregistre l'image rendue (lue par glReadPixels) dans F (.avi)\n"
            << "  --opencv      rendu OpenCV au lieu d'OpenGL\n"
            << "Touches : q/Echap quitter, espace pause, d debug, r reset, s capture d'ecran,\n"
            << "          g rendu OpenGL/OpenCV, v realite augmentee / monde virtuel (OpenGL)\n";
}

/// Statistiques de la session : pour juger la détection en direct.
struct LiveStats {
  int frames = 0, tracking = 0, coasting = 0, lost = 0;
  double sumMs = 0.0, maxMs = 0.0, sumRenderMs = 0.0;

  void add(TrackState s, double ms, double renderMs) {
    frames++;
    sumMs += ms;
    sumRenderMs += renderMs;
    maxMs = std::max(maxMs, ms);
    if (s == TrackState::Tracking) tracking++;
    else if (s == TrackState::Coasting) coasting++;
    else lost++;
  }
  void print() const {
    if (frames == 0) return;
    std::printf("%d images : suivi %.1f%%, coasting %.1f%%, perdu %.1f%%, algo %.2f ms (max %.1f), rendu %.2f ms\n",
                frames, 100.0 * tracking / frames, 100.0 * coasting / frames, 100.0 * lost / frames, sumMs / frames,
                maxMs, sumRenderMs / frames);
  }
};

/// Scène OpenGL du prototype : cube de `size` mm posé au centre de la feuille et repère x, y, z.
std::vector<gl::DrawItem> cubeScene(float size) {
  std::vector<gl::DrawItem> items;
  gl::DrawItem cube;
  cube.geometry = gl::Geometry::Box;
  cube.model = gl::translation(0, 0, size / 2) * gl::scaling(size, size, size);
  cube.color = cv::Vec3f(0.85f, 0.25f, 0.2f);
  cube.material = gl::Material{{0.35f, 0.35f, 0.35f}, {0.8f, 0.8f, 0.8f}, {0.6f, 0.6f, 0.6f}, 48.f};
  items.push_back(cube);
  const cv::Vec3f axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int i = 0; i < 3; ++i) {
    gl::DrawItem a;
    a.geometry = gl::Geometry::Cylinder;
    a.model = gl::alignZ(axes[i]) * gl::scaling(2.f, 2.f, size * 1.3f);
    a.color = axes[i];
    a.material = gl::Material{{0.6f, 0.6f, 0.6f}, {0.6f, 0.6f, 0.6f}, {0.3f, 0.3f, 0.3f}, 32.f};
    items.push_back(a);
  }
  return items;
}

/// Dessins posés sur la feuille (mode OpenGL) : bord et coins aux couleurs du suivi.
gl::SheetLayer sheetLayer() {
  gl::SheetLayer l;
  l.sizeMm = config::kSheetSize;
  const float s = config::kDecalPxPerMm;
  l.decalBgra = cv::Mat(int(config::kSheetHeightMm * s), int(config::kSheetWidthMm * s), CV_8UC4, cv::Scalar::all(0));
  const cv::Scalar colors[4] = {{0, 0, 255, 255}, {0, 200, 0, 255}, {255, 80, 0, 255}, {0, 220, 255, 255}};
  const cv::Point corners[4] = {{0, 0}, {l.decalBgra.cols - 1, 0}, {l.decalBgra.cols - 1, l.decalBgra.rows - 1},
                                {0, l.decalBgra.rows - 1}};
  cv::rectangle(l.decalBgra, cv::Rect(0, 0, l.decalBgra.cols, l.decalBgra.rows), cv::Scalar(0, 160, 0, 255), 4);
  for (int i = 0; i < 4; ++i) cv::circle(l.decalBgra, corners[i], int(14 * s), colors[i], cv::FILLED, cv::LINE_AA);
  return l;
}

int run(int argc, char* argv[]) {
  std::string src = config::kDefaultVideo;
  std::string camPath = config::kDefaultCameraYaml;
  cv::Size camSize(1280, 720);
  std::string recordPath, renderRecordPath;
  bool wantGl = true;
  int positional = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--webcam") {
      src = (i + 1 < argc && isCameraIndex(argv[i + 1])) ? argv[++i] : "0";
      positional = std::max(positional, 1);  // la source est donnée : le positionnel suivant est le YAML
    } else if (a == "--record" && i + 1 < argc) {
      recordPath = argv[++i];
    } else if (a == "--record-render" && i + 1 < argc) {
      renderRecordPath = argv[++i];
    } else if (a == "--opencv") {
      wantGl = false;
    } else if (a == "--size" && i + 1 < argc) {
      int w = 0, h = 0;
      if (std::sscanf(argv[++i], "%dx%d", &w, &h) != 2 || w <= 0 || h <= 0)
        throw ConfigError("--size attend LxH, par exemple 1280x720");
      camSize = {w, h};
    } else if (positional == 0) {
      src = a;
      positional++;
    } else if (positional == 1) {
      camPath = a;
      positional++;
    } else {
      usage(argv[0]);
      throw ConfigError("argument en trop : " + a);
    }
  }

  // Webcam : on lit des images pour connaître la résolution réellement obtenue
  // (la caméra peut refuser celle demandée) et vérifier qu'elles arrivent entières.
  FrameSource in;
  cv::Mat frame;
  openSource(in, src, camSize, frame);

  const CameraParams cam = loadCameraParams(camPath, frame.size());
  std::cout << "Source " << src << " " << frame.size() << "\nK =\n" << cam.K << "\ndist = " << cam.dist << std::endl;

  SheetTracker tracker(cam);
  LiveStats stats;

  // Rendu OpenGL si disponible (sinon on garde le fil de fer OpenCV).
  std::unique_ptr<gl::SceneRenderer> glr;
  if (wantGl) {
    try {
      glr = std::make_unique<gl::SceneRenderer>();
      std::cout << "Rendu OpenGL : " << glr->description() << std::endl;
    } catch (const RenderError& e) {
      std::cerr << e.what() << "\n-> rendu OpenCV\n";
    }
  }
  const std::vector<gl::DrawItem> cube = cubeScene(100.f);
  const gl::SheetLayer layer = sheetLayer();
  bool virtualBg = false;

  // Enregistrements : images brutes (pour rejouer une session difficile) et image rendue.
  const double recFps = in.fps() > 0 ? in.fps() : 30.0;
  cv::VideoWriter recorder, renderRecorder;
  if (!recordPath.empty()) {
    if (!recorder.open(recordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), recFps, frame.size()))
      throw ConfigError("Impossible d'enregistrer dans " + recordPath);
    std::cout << "Enregistrement des images brutes dans " << recordPath << std::endl;
  }
  if (!renderRecordPath.empty()) {
    if (!renderRecorder.open(renderRecordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), recFps, frame.size()))
      throw ConfigError("Impossible d'enregistrer dans " + renderRecordPath);
    std::cout << "Enregistrement du rendu dans " << renderRecordPath << std::endl;
  }
  double srcFps = in.fps();
  int delay = (!in.live() && srcFps > 0) ? std::max(1, int(1000.0 / srcFps)) : 1;
  bool showDebug = false, paused = false, haveFrame = true;
  double avgMs = 0.0, avgFps = 0.0, avgRenderMs = 0.0, clock = 0.0;
  int shots = 0;
  auto last = std::chrono::steady_clock::now();

  while (true) {
    if (!paused && !haveFrame && !in.read(frame)) break;
    haveFrame = false;

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    double sceneDt = (!in.live() && srcFps > 0) ? 1.0 / srcFps : dt;
    clock += sceneDt;

    auto t0 = std::chrono::steady_clock::now();
    tracker.process(frame, sceneDt);
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    avgMs = 0.9 * avgMs + 0.1 * ms;
    if (dt > 0) avgFps = 0.9 * avgFps + 0.1 * (1.0 / dt);

    const auto r0 = std::chrono::steady_clock::now();
    cv::Mat view = frame.clone();
    if (tracker.hasPose()) drawSheetOutline(view, tracker.smoothCorners());
    if (glr) {
      gl::FrameInput fi;
      fi.camera = view;
      fi.cam = &cam;
      if (tracker.hasPose()) {
        fi.rvec = tracker.rvec();
        fi.tvec = tracker.tvec();
      }
      fi.background = virtualBg ? gl::Background::Virtual : gl::Background::Camera;
      fi.time = clock;
      cv::Mat out;
      glr->render(fi, cube, &layer, out);  // glReadPixels : image rendue dans `out`
      view = out;
    } else if (tracker.hasPose()) {
      drawCube(view, cam, tracker.rvec(), tracker.tvec(), 100.f);
    }
    const double renderMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - r0).count();
    avgRenderMs = 0.9 * avgRenderMs + 0.1 * renderMs;
    if (!paused) {
      stats.add(tracker.state(), ms, renderMs);
      if (recorder.isOpened()) recorder.write(frame);
      if (renderRecorder.isOpened()) renderRecorder.write(view);
    }

    drawHud(view, tracker.state(), avgMs, avgFps, tracker.reprojErr());
    cv::putText(view,
                cv::format("rendu %s %s %.1f ms", glr ? "OpenGL" : "OpenCV",
                           glr ? (virtualBg ? "(monde virtuel)" : "(realite augmentee)") : "", avgRenderMs),
                {10, 58}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 255}, 2, cv::LINE_AA);
    cv::putText(view, "q: quitter  espace: pause  d: debug  r: reset  s: capture  g: OpenGL/OpenCV  v: AR/VR",
                {10, view.rows - 15}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 255, 255}, 1, cv::LINE_AA);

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
    if (key == 'v') virtualBg = !virtualBg;
    if (key == 'g') {
      if (glr) {
        glr.reset();
      } else {
        try {
          glr = std::make_unique<gl::SceneRenderer>();
        } catch (const RenderError& e) {
          std::cerr << e.what() << "\n";
        }
      }
    }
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

}  // namespace

int main(int argc, char* argv[]) {
  try {
    return run(argc, argv);
  } catch (const Error& e) {  // erreurs du projet : message clair, code de sortie 1
    std::cerr << "Erreur : " << e.what() << std::endl;
    return 1;
  } catch (const cv::Exception& e) {
    std::cerr << "Erreur OpenCV : " << e.what() << std::endl;
    return 2;
  }
}

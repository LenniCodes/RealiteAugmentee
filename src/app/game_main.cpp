// Bobby the evil ball : jeu de réalité mixte. On incline la feuille pour faire rouler Bobby
// et écraser Larry, qui se protège en construisant des murs autour de lui.
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include "game/game.hpp"
#include "game/game_renderer.hpp"
#include "game/tilt.hpp"
#include "io/camera_loader.hpp"
#include "io/frame_source.hpp"
#include "io/webcam.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

namespace {

void usage(const char* prog) {
  std::cout << "Usage : " << prog << " [source] [camera.yaml] [--size LxH] [--assets dossier]\n"
            << "  source        webcam (0, 1...), video ou flux (defaut : 0, la webcam)\n"
            << "  camera.yaml   parametres de la camera (defaut : ../input_camera.yaml)\n"
            << "  --assets D    dossier des assets (defaut : ../assets ; bobby.png remplace la boule generee)\n"
            << "Touches : q quitter, espace recommencer le niveau, 1/2/3 choisir le niveau,\n"
            << "          c recalibrer 'a plat', i inverser l'inclinaison, d contour de la feuille,\n"
            << "          r relancer la detection, s capture d'ecran\n";
}

}  // namespace

int main(int argc, char* argv[]) {
  std::string src = "0", camPath = "../input_camera.yaml", assets = "../assets";
  cv::Size camSize(1280, 720);
  int positional = 0;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--assets" && i + 1 < argc) {
      assets = argv[++i];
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
  cv::Mat frame;
  if (!openSource(in, src, camSize, frame)) return 1;
  CameraParams cam;
  if (!loadCameraParams(camPath, cam, frame.size())) return 1;

  SheetTracker tracker(cam);
  Game game;
  TiltGravity tilt;
  GameRenderer renderer(assets);
  const double srcFps = in.fps();
  const int delay = (!in.live() && srcFps > 0) ? std::max(1, int(1000.0 / srcFps)) : 1;
  bool showOutline = false, haveFrame = true;
  double invert = 1.0, clock = 0.0;
  int shots = 0;
  auto last = std::chrono::steady_clock::now();

  while (true) {
    if (!haveFrame && !in.read(frame)) break;
    haveFrame = false;
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (!in.live() && srcFps > 0) dt = 1.0 / srcFps;  // vidéo : temps de la scène
    clock += dt;

    tracker.process(frame, dt);
    const bool havePose = tracker.hasPose();
    // Pendant le compte à rebours, la pose courante devient la position "à plat".
    if (havePose && game.phase() == GamePhase::Ready) tilt.calibrate(tracker.rvec());
    Vec2 accel = havePose ? invert * tilt.accel(tracker.rvec(), game.physics().gravity) : Vec2(0, 0);
    game.update(dt, accel, havePose);

    cv::Mat view = frame.clone();
    if (havePose) {
      if (showOutline) drawSheetOutline(view, tracker.smoothCorners());
      renderer.drawScene(view, cam, tracker.rvec(), tracker.tvec(), game, clock);
    }
    renderer.drawHud(view, game, havePose, accel);
    cv::imshow("Bobby the evil ball", view);

    int key = cv::waitKey(delay);
    if (key == 27 || key == 'q') break;
    if (key == ' ') game.startLevel(game.level());
    if (key >= '1' && key <= '0' + kLevelCount) game.startLevel(key - '0');
    if (key == 'c' && havePose) tilt.calibrate(tracker.rvec());
    if (key == 'i') invert = -invert;
    if (key == 'd') showOutline = !showOutline;
    if (key == 'r') tracker.reset();
    if (key == 's') {
      std::filesystem::create_directories("captures");
      std::string path = cv::format("captures/bobby_%03d.png", shots++);
      cv::imwrite(path, view);
      std::cout << "Capture : " << path << std::endl;
    }
  }
  return 0;
}

// Rend des images du jeu à partir d'une vidéo enregistrée (sans fenêtre ni caméra) : pour vérifier
// le rendu OpenGL et OpenCV et mesurer leurs temps. Usage :
//   render_snapshot video.avi camera.yaml dossier [niveau] [image]
// Écrit dossier/{ar_gl,vr_gl,ar_cv}.png et affiche les temps moyens.
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "core/config.hpp"
#include "core/errors.hpp"
#include "game/game.hpp"
#include "game/game_renderer.hpp"
#include "io/camera_loader.hpp"
#include "tracking/sheet_tracker.hpp"

using namespace reva;

int main(int argc, char* argv[]) {
  if (argc < 4) {
    std::cerr << "Usage : " << argv[0] << " video.avi camera.yaml dossier [niveau] [image]\n";
    return 1;
  }
  try {
    const std::string out = argv[3];
    const int level = argc > 4 ? std::atoi(argv[4]) : 6;
    const int target = argc > 5 ? std::atoi(argv[5]) : 300;
    std::filesystem::create_directories(out);
    cv::VideoCapture cap(argv[1]);
    cv::Mat frame;
    if (!cap.read(frame)) throw SourceError(std::string("Video illisible : ") + argv[1]);
    const CameraParams cam = loadCameraParams(argv[2], frame.size());
    SheetTracker tracker(cam);
    Game game(PhysicsParams(), config::kSheetSize);
    game.startLevel(level);
    GameRenderer glRenderer("assets"), cvRenderer("assets");
    glRenderer.enableOpenGl();
    std::cout << "OpenGL : " << glRenderer.openGlDescription() << "\n";

    // Le jeu avance (Larry construit, Bobby roule un peu) pendant qu'on suit la feuille.
    int n = 0, timed = 0;
    double glMs = 0, vrMs = 0, cvMs = 0;
    for (; n < target + 60 && cap.read(frame); ++n) {
      tracker.process(frame, 1 / 30.0);
      game.update(1 / 30.0, Vec2(150, 80), tracker.hasPose());
      if (!tracker.hasPose() || n < target) continue;
      auto timeIt = [&](bool gl, bool vr, double& acc, const char* name) {
        GameRenderer& renderer = gl ? glRenderer : cvRenderer;
        renderer.setVirtualBackground(vr);
        cv::Mat img = frame.clone();
        const auto t0 = std::chrono::steady_clock::now();
        renderer.drawScene(img, cam, tracker.rvec(), tracker.tvec(), game, n / 30.0);
        acc += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (timed == 0) cv::imwrite(out + "/" + name + ".png", img);
      };
      timeIt(true, false, glMs, "ar_gl");
      timeIt(true, true, vrMs, "vr_gl");
      timeIt(false, false, cvMs, "ar_cv");
      ++timed;
    }
    if (timed == 0) throw SourceError("Feuille jamais detectee dans la video");
    std::printf("%d images : OpenGL AR %.2f ms, OpenGL VR %.2f ms, OpenCV %.2f ms par image\n", timed, glMs / timed,
                vrMs / timed, cvMs / timed);
  } catch (const Error& e) {
    std::cerr << "Erreur : " << e.what() << "\n";
    return 1;
  }
  return 0;
}

// Bobby the evil ball : jeu de réalité mixte. On incline la feuille pour faire rouler Bobby
// et écraser Larry, qui se protège en construisant des murs autour de lui.
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <iostream>
#include <thread>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include "audio/audio_output.hpp"
#include "audio/browser_audio_output.hpp"
#include "audio/game_sounds.hpp"
#include "audio/synth.hpp"
#include "game/game.hpp"
#include "game/game_renderer.hpp"
#include "game/pause_menu.hpp"
#include "game/tilt.hpp"
#include "io/camera_loader.hpp"
#include "io/frame_source.hpp"
#include "io/mjpeg_server.hpp"
#include "io/webcam.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

namespace {

void usage(const char* prog) {
  std::cout << "Usage : " << prog << " [source] [camera.yaml] [--size LxH] [--assets dossier] [--mute]\n"
            << "  source        webcam (0, 1...), video ou flux (defaut : 0, la webcam)\n"
            << "  camera.yaml   parametres de la camera (defaut : ../input_camera.yaml)\n"
            << "  --assets D    dossier des assets (defaut : ../assets ; bobby.png remplace la boule generee,\n"
            << "                D/sounds/*.wav les bruitages et les repliques)\n"
            << "  --mute        sans le son\n"
            << "  --record F    enregistre les images brutes de la camera (F.avi)\n"
            << "  --head        camera portee sur la tete : suivi plus reactif (auto avec droidcam)\n"
            << "  --head-delay MS  retard de la camera sur l'orientation du casque (defaut 150 ms)\n"
            << "  --serve PORT  joue dans un navigateur (casque : adb reverse) : http://localhost:PORT,\n"
            << "                image + son du jeu ; le son ne sort plus du PC sauf avec --pc-sound\n"
            << "  --sound-test  joue chaque bruitage et chaque replique, puis quitte\n"
            << "Touches : Echap/p/clic menu pause, q quitter, espace recommencer le niveau, 1/2/3 niveau,\n"
            << "          c recalibrer 'a plat', i inverser l'inclinaison, d contour de la feuille,\n"
            << "          a voir ce que pense Larry (trajectoire prevue, chemin A*, visee),\n"
            << "          r relancer la detection, m couper/remettre le son, s capture d'ecran\n";
}

volatile std::sig_atomic_t gStop = 0;
void onStopSignal(int) { gStop = 1; }

/// Pont entre le callback souris d'OpenCV et la boucle du jeu.
struct MenuMouse {
  PauseMenu* menu;
  PauseMenu::Action pending = PauseMenu::Action::None;
  bool clicked = false;  ///< clic alors que le menu était fermé
  PauseMenu::Action take() {
    PauseMenu::Action a = pending;
    pending = PauseMenu::Action::None;
    return a;
  }
};

void onMenuMouse(int event, int x, int y, int, void* user) {
  auto* m = static_cast<MenuMouse*>(user);
  if (!m->menu->isOpen()) {
    if (event == cv::EVENT_LBUTTONUP) m->clicked = true;
    return;
  }
  PauseMenu::Action a = m->menu->onMouse(event, {x, y});
  if (a != PauseMenu::Action::None) m->pending = a;
}

/// Fait entendre chaque bruitage puis chaque réplique, pour vérifier la sortie son.
int soundTest(const std::string& dir) {
  std::unique_ptr<AudioOutput> audio = openAudioOutput();
  if (!audio->available()) return 1;
  const char* names[kSfxCount] = {"mur normal", "enceinte", "trampoline", "mur a pics",
                                  "Larry rebond", "Larry ecrase", "mur pose", "boule de feu",
                                  "boule de feu eteinte"};
  auto playFor = [&](const Sound& s, const std::string& label) {
    if (!s) return;
    std::cout << "  " << label << cv::format(" (%.1f s)", double(s->size()) / kSampleRate) << std::endl;
    audio->play(s, 1.0f);
    std::this_thread::sleep_for(std::chrono::milliseconds(int(1000.0 * s->size() / kSampleRate) + 350));
  };
  for (int i = 0; i < kSfxCount; ++i) {
    Sound file = loadWav(dir + "/" + sfxFileName(Sfx(i)));
    playFor(file ? file : std::make_shared<const std::vector<float>>(synthesize(Sfx(i))), names[i]);
  }
  NullAudioOutput silent;
  GameSounds voices(silent, dir);
  for (const char* v : {"level1", "level2", "level3", "crushed", "lost", "victory"})
    playFor(voices.voice(v), std::string("replique ") + v);
  return 0;
}

}  // namespace

int main(int argc, char* argv[]) {
  std::string src = "0", camPath = "../input_camera.yaml", assets = "../assets";
  cv::Size camSize(1280, 720);
  int positional = 0;
  bool muted = false, testSound = false;
  int servePort = 0;
  bool pcSound = false, headMode = false, usingWorldTilt = false;
  double headDelay = 0.15;  // retard de l'image caméra sur l'orientation du casque (s)
  std::string recordPath;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--sound-test") {
      testSound = true;
    } else if (a == "--serve" && i + 1 < argc) {
      servePort = std::atoi(argv[++i]);
    } else if (a == "--record" && i + 1 < argc) {
      recordPath = argv[++i];
    } else if (a == "--head-delay" && i + 1 < argc) {
      headDelay = std::atof(argv[++i]) / 1000.0;
    } else if (a == "--head") {
      headMode = true;
    } else if (a == "--pc-sound") {
      pcSound = true;
    } else if (a == "--mute") {
      muted = true;
    } else if (a == "--assets" && i + 1 < argc) {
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

  if (testSound) return soundTest(assets + "/sounds");

  FrameSource in;
  cv::Mat frame;
  if (!openSource(in, src, camSize, frame)) return 1;
  CameraParams cam;
  if (!loadCameraParams(camPath, cam, frame.size())) return 1;

  // Enregistrement des images brutes de la caméra (pour rejouer et régler la détection hors ligne).
  cv::VideoWriter recorder;
  if (!recordPath.empty()) {
    if (recorder.open(recordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0, frame.size()))
      std::cout << "Enregistrement de la camera : " << recordPath << "\n";
    else
      std::cerr << "Impossible d'enregistrer dans " << recordPath << "\n";
  }

  // Caméra portée sur la tête (casque) : chaque mouvement de tête déplace toute l'image. Le lissage
  // par défaut, réglé pour une caméra fixe, ferait alors traîner le contour derrière la feuille
  // (jusqu'à 11 px mesurés sur un enregistrement du casque) : on le rend plus réactif (2,5 px).
  TrackerParams tp;
  const bool headCamera = src.rfind("droidcam", 0) == 0 || src.rfind("cmd:", 0) == 0 || headMode;
  if (headCamera) {
    tp.filterMinCutoff = 2.5;
    tp.filterBeta = 0.2;
  }
  SheetTracker tracker(cam, tp);
  Game game;
  TiltGravity tilt;
  GameRenderer renderer(assets);
  // Diffusion du jeu (image + son) vers une page web : celle du casque.
  std::unique_ptr<MjpegServer> server;
  if (servePort > 0) {
    server = std::make_unique<MjpegServer>(servePort);
    if (server->start()) {
      std::ifstream page(assets + "/web/index.html", std::ios::binary);
      std::vector<unsigned char> html((std::istreambuf_iterator<char>(page)), std::istreambuf_iterator<char>());
      if (!html.empty()) server->setFile("index.html", "text/html; charset=utf-8", std::move(html));
      std::cout << "Diffusion du jeu : http://localhost:" << servePort << "  (casque : adb reverse tcp:" << servePort
                << " tcp:" << servePort << ")\n";
    } else {
      server.reset();
    }
  }

  // Son : dans le casque quand on diffuse (+ PC avec --pc-sound), sinon sur le PC.
  NullAudioOutput silent;
  std::unique_ptr<AudioOutput> pcAudio, headAudio, both;
  AudioOutput* audio = &silent;
  if (!muted) {
    if (server) headAudio = std::make_unique<BrowserAudioOutput>(*server);
    if (!server || pcSound) pcAudio = openAudioOutput();
    if (headAudio && pcAudio) audio = (both = std::make_unique<TeeAudioOutput>(*pcAudio, *headAudio)).get();
    else if (headAudio) audio = headAudio.get();
    else if (pcAudio) audio = pcAudio.get();
  }
  GameSounds sounds(*audio, assets + "/sounds");
  if (audio->available())
    std::cout << "Son actif" << (headAudio ? " dans le casque" : "") << " (" << sounds.voiceCount()
              << " repliques trouvees dans " << assets << "/sounds)\n";
  const double srcFps = in.fps();
  const int delay = (!in.live() && srcFps > 0) ? std::max(1, int(1000.0 / srcFps)) : 1;
  bool showOutline = false, haveFrame = true;
  double invert = 1.0, clock = 0.0;
  int shots = 0;
  auto last = std::chrono::steady_clock::now();

  // Menu pause : Échap, p ou clic dans la fenêtre ; s'ouvre aussi tout seul après une défaite.
  const std::string window = "Bobby the evil ball";
  cv::namedWindow(window, cv::WINDOW_AUTOSIZE);
  PauseMenu menu;
  MenuMouse mouse{&menu};
  cv::setMouseCallback(window, onMenuMouse, &mouse);
  std::string menuTitle = "PAUSE";

  // Ctrl-C / arrêt : on sort proprement de la boucle (l'enregistrement .avi est alors bien fermé).
  std::signal(SIGINT, onStopSignal);
  std::signal(SIGTERM, onStopSignal);

  while (!gStop) {
    if (!haveFrame && !in.read(frame)) break;
    haveFrame = false;
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (!in.live() && srcFps > 0) dt = 1.0 / srcFps;  // vidéo : temps de la scène
    clock += dt;

    if (recorder.isOpened()) recorder.write(frame);
    tracker.process(frame, dt);
    const bool havePose = tracker.hasPose();
    // Pendant le compte à rebours, la pose courante devient la position "à plat".
    // Caméra sur la tête : la pose de la feuille est ramenée dans le repère de la pièce grâce à
    // l'orientation du casque, pour qu'un mouvement de tête ne fasse pas rouler Bobby.
    cv::Mat tiltRvec = tracker.rvec();
    cv::Vec4d headQ;
    const bool worldTilt = havePose && server && server->headOrientation(headDelay, headQ);
    if (worldTilt) tiltRvec = sheetPoseInWorld(tracker.rvec(), worldFromHeadCamera(headQ));
    if (havePose && worldTilt != usingWorldTilt) {
      // Changement de repère : l'ancienne pose "à plat" n'a plus de sens, on reprend la pose actuelle.
      usingWorldTilt = worldTilt;
      tilt.calibrate(tiltRvec);
      std::cout << (worldTilt ? "Inclinaison : orientation du casque utilisee (la tete peut bouger)\n"
                              : "Inclinaison : relative a la camera (pas d'orientation du casque)\n");
    }
    if (havePose && game.phase() == GamePhase::Ready) tilt.calibrate(tiltRvec);
    Vec2 accel = havePose ? invert * tilt.accel(tiltRvec, game.physics().gravity) : Vec2(0, 0);
    if (!menu.isOpen()) {  // menu ouvert : la partie est figée
      game.update(dt, accel, havePose);
      std::vector<GameEvent> events = game.takeEvents();
      for (const GameEvent& e : events)
        // Dans le casque, pas de clavier pour fermer le menu : le niveau recommence tout seul.
        if (e.kind == GameEvent::Kind::Lost && !server) {
          menu.open(true);
          menuTitle = "PERDU : " + game.lostReason();
        }
      if (!muted) sounds.handle(events, clock);
    } else if (!muted) {
      sounds.handle({}, clock);  // la réplique de défaite continue pendant le menu
    }

    cv::Mat view = frame.clone();
    if (havePose) {
      if (showOutline) drawSheetOutline(view, tracker.smoothCorners());
      renderer.drawScene(view, cam, tracker.rvec(), tracker.tvec(), game, clock);
    }
    renderer.drawHud(view, game, havePose, accel);
    if (menu.isOpen()) menu.draw(view, menuTitle);
    cv::imshow(window, view);
    if (server) server->publish(view);

    const int keyEx = cv::waitKeyEx(delay);
    // Commandes du casque (gestes envoyés par la page) : recommencer au niveau 1.
    if (server)
      for (const std::string& c : server->takeCommands())
        if (c == "restart") {
          menu.close();
          game.startLevel(1);
          std::cout << "Casque : on recommence au niveau 1\n";
        }
    PauseMenu::Action action = mouse.take();
    if (menu.isOpen()) {
      if (action == PauseMenu::Action::None) action = menu.onKey(keyEx);
      switch (action) {
        case PauseMenu::Action::Restart: game.startLevel(game.level()); break;
        case PauseMenu::Action::Level1: game.startLevel(1); break;
        case PauseMenu::Action::Level2: game.startLevel(2); break;
        case PauseMenu::Action::Level3: game.startLevel(3); break;
        case PauseMenu::Action::Quit: return 0;
        case PauseMenu::Action::Resume:
          // Reprendre après une défaite = recommencer (la partie perdue ne peut pas continuer).
          if (game.phase() == GamePhase::Lost) game.startLevel(game.level());
          break;
        case PauseMenu::Action::None: break;
      }
      last = std::chrono::steady_clock::now();  // le temps passé dans le menu ne compte pas
      continue;
    }
    if (mouse.clicked) {  // clic dans la fenêtre : ouvre le menu
      mouse.clicked = false;
      menuTitle = "PAUSE";
      menu.open();
      continue;
    }
    const int key = keyEx < 0 ? -1 : (keyEx & 0xFF);
    if (key == 27 || key == 'p') {
      menuTitle = "PAUSE";
      menu.open();
      continue;
    }
    if (key == 'q') break;
    if (key == ' ') game.startLevel(game.level());
    if (key >= '1' && key <= '0' + kLevelCount) game.startLevel(key - '0');
    if (key == 'c' && havePose) tilt.calibrate(tiltRvec);
    if (key == 'i') invert = -invert;
    if (key == 'd') showOutline = !showOutline;
    if (key == 'a') renderer.setShowThoughts(!renderer.showThoughts());
    if (key == 'r') tracker.reset();
    if (key == 'm') {
      muted = !muted;
      if (muted) audio->stopAll();
    }
    if (key == 's') {
      std::filesystem::create_directories("captures");
      std::string path = cv::format("captures/bobby_%03d.png", shots++);
      cv::imwrite(path, view);
      std::cout << "Capture : " << path << std::endl;
    }
  }
  return 0;
}

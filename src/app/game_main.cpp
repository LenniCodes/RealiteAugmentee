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
#include "game/play_learning.hpp"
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
            << "  source        webcam (0, 1...), video ou flux (defaut : 0, la webcam) ;\n"
            << "                casque : camera du casque filmee par la page (--serve, 8090 par defaut)\n"
            << "  camera.yaml   parametres de la camera (defaut : ../input_camera.yaml)\n"
            << "  --assets D    dossier des assets (defaut : ../assets ; bobby.png remplace la boule generee,\n"
            << "                D/sounds/*.wav les bruitages et les repliques)\n"
            << "  --mute        sans le son\n"
            << "  --record F    enregistre les images brutes de la camera (F.avi)\n"
            << "  --data F      parties apprises (chemin conseille, memoire de Larry)\n"
            << "                (defaut : dossier des assets/../data/bobby_learning.yml)\n"
            << "  --head        camera portee sur la tete : suivi plus reactif (auto avec droidcam)\n"
            << "  --head-delay MS  retard de la camera sur l'orientation du casque (defaut 150 ms)\n"
            << "  --serve PORT  joue dans un navigateur (casque : adb reverse) : http://localhost:PORT,\n"
            << "                image + son du jeu ; le son ne sort plus du PC sauf avec --pc-sound\n"
            << "  --sound-test  joue chaque bruitage et chaque replique, puis quitte\n"
            << "Touches : Echap/p/clic menu pause, q quitter, espace recommencer le niveau, 1 a 6 niveau,\n"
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
  for (const char* v : {"level1", "level2", "level3", "crushed", "lost"})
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
  std::string recordPath, dataPath;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--sound-test") {
      testSound = true;
    } else if (a == "--serve" && i + 1 < argc) {
      servePort = std::atoi(argv[++i]);
    } else if (a == "--record" && i + 1 < argc) {
      recordPath = argv[++i];
    } else if (a == "--data" && i + 1 < argc) {
      dataPath = argv[++i];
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

  // Diffusion du jeu (image + son) vers une page web : celle du casque. Démarrée avant la caméra :
  // avec la source "casque", c'est cette page qui filme.
  const bool pageCamera = src == "casque";
  if (pageCamera && servePort <= 0) servePort = 8090;
  std::unique_ptr<MjpegServer> server;
  if (servePort > 0) {
    server = std::make_unique<MjpegServer>(servePort);
    if (server->start()) {
      // Page du casque : tous les fichiers de assets/web (index.html, world.js...).
      std::error_code ec;
      for (const auto& entry : std::filesystem::directory_iterator(assets + "/web", ec)) {
        if (!entry.is_regular_file()) continue;
        const std::string name = entry.path().filename().string(), ext = entry.path().extension().string();
        const std::string type = ext == ".html" ? "text/html; charset=utf-8"
                                 : ext == ".js" ? "text/javascript; charset=utf-8"
                                 : ext == ".css" ? "text/css; charset=utf-8"
                                                 : "application/octet-stream";
        std::ifstream f(entry.path(), std::ios::binary);
        std::vector<unsigned char> data((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (!data.empty()) server->setFile(name, type, std::move(data));
      }
      std::cout << "Diffusion du jeu : http://localhost:" << servePort << "  (casque : adb reverse tcp:" << servePort
                << " tcp:" << servePort << ")\n";
    } else {
      server.reset();
      if (pageCamera) return 1;
    }
  }

  FrameSource in;
  cv::Mat frame;
  if (pageCamera) {
    // Caméra du casque lue par la page (getUserMedia) : elle marche aussi en immersif, où le
    // casque coupe la caméra des applis en arrière-plan (DroidCam).
    MjpegServer* s = server.get();
    in.open([s](cv::Mat& f) {
      for (int waited = 0; !gStop; ++waited) {
        if (s->waitCameraFrame(f, 1.0)) return true;
        if (waited % 5 == 4) std::cout << "En attente de la camera du casque (ouvrir la page dans le casque)..." << std::endl;
      }
      return false;
    });
    std::signal(SIGINT, onStopSignal);
    std::signal(SIGTERM, onStopSignal);
    if (!in.read(frame)) return 1;
    std::cout << "Camera du casque : " << frame.size() << " (envoyee par la page)\n";
  } else if (!openSource(in, src, camSize, frame)) {
    return 1;
  }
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
  const bool headCamera = src.rfind("droidcam", 0) == 0 || src.rfind("cmd:", 0) == 0 || pageCamera || headMode;
  if (headCamera) {
    tp.filterMinCutoff = 2.5;
    tp.filterBeta = 0.2;
  }
  SheetTracker tracker(cam, tp);
  Game game;
  TiltGravity tilt;
  GameRenderer renderer(assets);

  // Apprentissage : parties des joueurs (chemin conseillé) et ce que Larry a retenu d'eux.
  if (dataPath.empty()) dataPath = assets + "/../data/bobby_learning.yml";
  PlayLearner learner(game.sheet());
  if (learner.load(dataPath)) {
    game.ai().setAttacks(learner.larryMemory);
    game.ai().setSkill(learner.larrySkill);
    int total = 0;
    for (int l = 1; l <= kLevelCount; ++l) total += learner.runs(l);
    std::cout << "Apprentissage : " << total << " partie(s) deja jouee(s) (" << dataPath << ")\n";
    if (learner.migratedFromV1())
      std::cout << "Apprentissage : ancien format -> memoire de Larry gardee, terrain a reapprendre (copie : "
                << dataPath << ".v1)\n";
  }
  // Début de niveau : chemin conseillé appris des parties, et Larry prévoit avec les mêmes données.
  auto prepareLevel = [&](int level) {
    const double clearance = Ball().radius + game.physics().wallThickness / 2 + 1.0;
    renderer.setGuide(learner.advisedPath(level, game.startPosition(), game.borders(), clearance), learner.runs(level));
    game.ai().setRouteCost(learner.runs(level) > 0 ? learner.costMap(level) : CostMap{});
  };
  auto learnFrom = [&](const RunRecord& run) {
    learner.record(run);
    learner.larryMemory = game.ai().attacks();
    learner.larrySkill = game.ai().skill();
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(dataPath).parent_path(), ec);
    if (!learner.save(dataPath)) std::cerr << "Impossible d'enregistrer l'apprentissage dans " << dataPath << "\n";
  };
  bool menuButtonHover = false;
  double hoverAge = 1e9;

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

  // Recommencer (menu, touches, casque) relance aussi la détection : si le suivi s'était accroché à
  // autre chose que la feuille, on repart de zéro au lieu d'attendre qu'il la lâche.
  int lastAcquisition = tracker.acquisitions();
  int sentLevel = 0;
  double levelSentAt = 0.0;
  auto restartLevel = [&](int level) {
    tracker.reset();
    game.startLevel(level);
  };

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
    // Feuille retrouvée après l'avoir perdue (ou autre chose accroché puis lâché) : la partie se
    // fige 2 s et on recalibre « à plat », au lieu de jouer avec l'ancienne calibration.
    if (tracker.acquisitions() != lastAcquisition) {
      lastAcquisition = tracker.acquisitions();
      game.holdForRecalibration();
    }
    if (havePose && game.calibrating()) tilt.calibrate(tiltRvec);
    Vec2 accel = havePose ? invert * tilt.accel(tiltRvec, game.physics().gravity) : Vec2(0, 0);
    if (!menu.isOpen()) {  // menu ouvert : la partie est figée
      game.update(dt, accel, havePose);
      std::vector<GameEvent> events = game.takeEvents();
      for (const GameEvent& e : events) {
        if (e.kind == GameEvent::Kind::LevelStart) prepareLevel(e.level);
        // Dans le casque, le niveau recommence tout seul (le menu reste sur le bouton MENU).
        if (e.kind == GameEvent::Kind::Lost && !server) {
          menu.open(true);
          menuTitle = "PERDU : " + game.lostReason();
        }
      }
      RunRecord run;
      if (game.takeFinishedRun(run)) learnFrom(run);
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
    else if (server) GameRenderer::drawMenuButton(view, menuButtonHover);
    cv::imshow(window, view);
    if (server) {
      server->publish(view);
      // Le niveau, pour le monde virtuel autour du joueur dans le casque. Répété toutes les 2 s :
      // une page qui arrive (ou se recharge) l'apprend vite.
      if (game.level() != sentLevel || clock - levelSentAt > 2.0) {
        server->sendEvent("level " + std::to_string(game.level()));
        sentLevel = game.level();
        levelSentAt = clock;
      }
    }

    const int keyEx = cv::waitKeyEx(delay);
    // Commandes du casque : la page envoie où pointe la main (ou la manette) dans l'image, et
    // les pincements (ou gâchettes) comme des clics.
    PauseMenu::Action headAction = PauseMenu::Action::None;
    hoverAge += dt;
    if (server)
      for (const std::string& c : server->takeCommands()) {
        cv::Point p;
        if (c == "restart") {
          menu.close();
          restartLevel(1);
          std::cout << "Casque : on recommence au niveau 1\n";
        } else if (MjpegServer::parsePointCommand(c, "hover", p)) {
          hoverAge = 0.0;
          menuButtonHover = GameRenderer::menuButton(view.size()).contains(p);
          menu.onMouse(cv::EVENT_MOUSEMOVE, p);
        } else if (MjpegServer::parsePointCommand(c, "click", p)) {
          if (menu.isOpen()) {
            headAction = menu.onMouse(cv::EVENT_LBUTTONUP, p);
          } else if (GameRenderer::menuButton(view.size()).contains(p)) {
            menuTitle = "PAUSE";
            menu.open();
          }
        }
      }
    if (hoverAge > 0.4) menuButtonHover = false;  // la main ne vise plus l'image
    PauseMenu::Action action = mouse.take();
    if (action == PauseMenu::Action::None) action = headAction;
    if (menu.isOpen()) {
      if (action == PauseMenu::Action::None) action = menu.onKey(keyEx);
      if (const int lvl = PauseMenu::levelOf(action)) restartLevel(lvl);
      switch (action) {
        case PauseMenu::Action::Restart:
          restartLevel(game.level());
          std::cout << "Niveau " << game.level() << " recommence (detection de la feuille relancee)\n";
          break;
        case PauseMenu::Action::Quit: return 0;
        case PauseMenu::Action::Resume:
          // Reprendre après une défaite = recommencer (la partie perdue ne peut pas continuer).
          if (game.phase() == GamePhase::Lost) restartLevel(game.level());
          break;
        default: break;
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
    if (key == ' ') restartLevel(game.level());
    if (key >= '1' && key <= '0' + kLevelCount) restartLevel(key - '0');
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

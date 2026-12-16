// Bobby the evil ball : jeu de réalité mixte. On incline la feuille pour faire rouler Bobby
// et écraser Larry, qui se protège en construisant des murs autour de lui.
#include <algorithm>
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
#include <opencv2/imgproc.hpp>

#include "audio/audio_output.hpp"
#include "audio/browser_audio_output.hpp"
#include "audio/game_sounds.hpp"
#include "audio/synth.hpp"
#include "core/config.hpp"
#include "core/errors.hpp"
#include "game/framing.hpp"
#include "game/game.hpp"
#include "game/game_renderer.hpp"
#include "game/pause_menu.hpp"
#include "game/play_learning.hpp"
#include "game/settings.hpp"
#include "game/tilt.hpp"
#include "io/camera_loader.hpp"
#include "io/frame_source.hpp"
#include "io/mjpeg_server.hpp"
#include "io/webcam.hpp"
#include "render/overlay.hpp"
#include "tracking/sheet_tracker.hpp"

using namespace reva;

namespace {

void usage(const char* prog) {
  std::cout << "Usage : " << prog << " [source] [camera.yaml] [--size LxH] [--assets dossier] [--mute]\n"
            << "  source        webcam (0, 1...), video ou flux (defaut : 0, la webcam) ;\n"
            << "                casque : camera du casque filmee par la page (--serve, 8090 par defaut)\n"
            << "  camera.yaml   parametres de la camera (defaut : " << config::kDefaultCameraYaml << ")\n"
            << "  --assets D    dossier des assets (defaut : celui du projet ; bobby.png remplace la boule generee,\n"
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
            << "          r relancer la detection, m couper/remettre le son, s capture d'ecran,\n"
            << "          v monde virtuel / realite augmentee, g rendu OpenGL / OpenCV,\n"
            << "          e reglages (doux, normal, nerveux), f performances (img/s, ms)\n"
            << "  --record-render F  enregistre l'image du jeu (lue par glReadPixels) dans F (.avi)\n"
            << "  --opencv      rendu OpenCV (sans carte graphique)\n"
            << "  --settings F  fichier des reglages (defaut : dossier des assets/../data/bobby_settings.yml)\n";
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

/// Mesure des performances, moyennée (lissage exponentiel) : images/s, temps du suivi de la
/// feuille et du rendu par image. Affichée en bas à gauche de la fenêtre du PC (touche f).
struct PerfMeter {
  double fps = 0.0, trackMs = 0.0, renderMs = 0.0;
  void add(double dt, double track, double render) {
    const double a = fps > 0 ? 0.1 : 1.0;
    if (dt > 1e-6) fps += a * (1.0 / dt - fps);
    trackMs += a * (track - trackMs);
    renderMs += a * (render - renderMs);
  }
  void draw(cv::Mat& img) const {
    const std::string s = cv::format("%.0f img/s  suivi %.1f ms  rendu %.1f ms", fps, trackMs, renderMs);
    const cv::Point at(8, img.rows - 8);
    cv::putText(img, s, at, cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 0, 0), 3, cv::LINE_AA);
    cv::putText(img, s, at, cv::FONT_HERSHEY_SIMPLEX, 0.45, fps >= 25 ? cv::Scalar(120, 255, 120) : cv::Scalar(80, 160, 255), 1,
                cv::LINE_AA);
  }
};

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

int run(int argc, char* argv[]) {
  std::string src = "0", camPath = config::kDefaultCameraYaml, assets = config::kDefaultAssets;
  cv::Size camSize(1280, 720);
  int positional = 0;
  bool muted = false, testSound = false, forceOpenCv = false;
  int servePort = 0;
  bool pcSound = false, headMode = false, usingWorldTilt = false;
  double headDelay = config::kDefaultHeadDelayS;  // retard de l'image caméra sur l'orientation du casque (s)
  std::string recordPath, renderRecordPath, dataPath, settingsPath;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "-h" || a == "--help") { usage(argv[0]); return 0; }
    if (a == "--sound-test") {
      testSound = true;
    } else if (a == "--serve" && i + 1 < argc) {
      servePort = std::atoi(argv[++i]);
    } else if (a == "--record" && i + 1 < argc) {
      recordPath = argv[++i];
    } else if (a == "--record-render" && i + 1 < argc) {
      renderRecordPath = argv[++i];
    } else if (a == "--opencv") {
      forceOpenCv = true;
    } else if (a == "--settings" && i + 1 < argc) {
      settingsPath = argv[++i];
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

  if (testSound) return soundTest(assets + "/sounds");

  // Diffusion du jeu (image + son) vers une page web : celle du casque. Démarrée avant la caméra :
  // avec la source "casque", c'est cette page qui filme.
  const bool pageCamera = src == "casque";
  if (pageCamera && servePort <= 0) servePort = config::kDefaultServePort;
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
      if (pageCamera) throw NetworkError(cv::format("Port %d deja utilise : le casque ne peut pas se connecter", servePort));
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
    if (!in.read(frame)) return 0;  // arrêté avant la première image
    std::cout << "Camera du casque : " << frame.size() << " (envoyee par la page)\n";
  } else {
    openSource(in, src, camSize, frame);
  }
  const CameraParams cam = loadCameraParams(camPath, frame.size());

  // Enregistrements : images brutes de la caméra (pour rejouer et régler la détection hors ligne)
  // et image du jeu telle qu'affichée (lue sur la carte graphique par glReadPixels).
  cv::VideoWriter recorder, renderRecorder;
  if (!recordPath.empty()) {
    if (!recorder.open(recordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0, frame.size()))
      throw ConfigError("Impossible d'enregistrer dans " + recordPath);
    std::cout << "Enregistrement de la camera : " << recordPath << "\n";
  }
  if (!renderRecordPath.empty()) {
    if (!renderRecorder.open(renderRecordPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0, frame.size()))
      throw ConfigError("Impossible d'enregistrer dans " + renderRecordPath);
    std::cout << "Enregistrement du rendu : " << renderRecordPath << "\n";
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
  // Réglages du joueur (préréglage, rendu), sauvegardés à chaque changement.
  if (settingsPath.empty()) settingsPath = assets + config::kSettingsFile;
  GameSettings settings;
  try {
    settings = GameSettings::load(settingsPath);
  } catch (const ConfigError& e) {
    std::cerr << e.what() << "\n-> reglages par defaut\n";
  }
  const PhysicsParams basePhysics;
  Game game(settings.apply(basePhysics), config::kSheetSize);
  TiltGravity tilt;
  GameRenderer renderer(assets);
  auto useOpenGl = [&](bool on) {
    if (!on) {
      renderer.disableOpenGl();
      return;
    }
    try {
      renderer.enableOpenGl();
      std::cout << "Rendu OpenGL : " << renderer.openGlDescription() << "\n";
    } catch (const RenderError& e) {
      std::cerr << e.what() << "\n-> rendu OpenCV\n";
    }
  };
  useOpenGl(settings.openGl && !forceOpenCv);
  auto saveSettings = [&] {
    try {
      settings.save(settingsPath);
    } catch (const ConfigError& e) {
      std::cerr << e.what() << "\n";
    }
  };

  // Apprentissage : parties des joueurs (chemin conseillé) et ce que Larry a retenu d'eux.
  if (dataPath.empty()) dataPath = assets + config::kLearningFile;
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
  // Monde virtuel : mode choisi au menu ou avec `v`. Dans le casque, la page montre son monde
  // autour du terrain tant qu'elle est en immersif (commande key_on) ; sur le PC (rendu OpenGL),
  // le fond caméra est remplacé par un ciel et une table virtuelle. Réalité augmentée par défaut
  // sur le PC seul, monde virtuel dans le casque.
  bool virtualWorld = server != nullptr;
  double keyUntil = -1.0;
  PerfMeter perf;
  bool showPerf = settings.showPerf;
  menu.setWorldMode(virtualWorld);
  auto refreshMenuLabels = [&] {
    menu.setLabel(PauseMenu::Action::ToggleRenderer, renderer.openGl() ? "Rendu : OpenGL" : "Rendu : OpenCV");
    menu.setLabel(PauseMenu::Action::CyclePreset, "Reglages : " + settings.preset);
  };
  refreshMenuLabels();
  auto toggleWorld = [&] {
    virtualWorld = !virtualWorld;
    menu.setWorldMode(virtualWorld);
    sentLevel = 0;  // prévient la page tout de suite
    std::cout << (virtualWorld ? "Mode : monde virtuel\n" : "Mode : realite augmentee\n");
  };
  auto toggleRenderer = [&] {
    useOpenGl(!renderer.openGl());
    settings.openGl = renderer.openGl();
    saveSettings();
    refreshMenuLabels();
    std::cout << (renderer.openGl() ? "Rendu OpenGL\n" : "Rendu OpenCV\n");
  };
  auto cyclePreset = [&] {
    settings = settings.next();
    game.setPhysics(settings.apply(basePhysics));
    saveSettings();
    refreshMenuLabels();
    std::cout << cv::format("Reglages '%s' : sensibilite x%.2f, frottement x%.2f, vitesse x%.2f, rebond x%.2f\n",
                            settings.preset.c_str(), settings.sensitivity, settings.friction, settings.speed,
                            settings.bounce);
  };
  Framing framing;  // où est (ou était, si elle est perdue) la feuille dans le champ de la caméra
  auto restartLevel = [&](int level) {
    framing = Framing{};
    tracker.reset();
    game.startLevel(level);
  };

  // Diagnostic dans le terminal toutes les 5 s : cadence de la boucle et temps d'attente de la caméra.
  int diagFrames = 0;
  double diagWait = 0.0, diagTrack = 0.0, diagRender = 0.0, diagStart = 0.0;
  while (!gStop) {
    const auto waitStart = std::chrono::steady_clock::now();
    if (!haveFrame && !in.read(frame)) break;
    diagWait += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - waitStart).count();
    haveFrame = false;
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - last).count();
    last = now;
    if (!in.live() && srcFps > 0) dt = 1.0 / srcFps;  // vidéo : temps de la scène
    clock += dt;

    if (recorder.isOpened()) recorder.write(frame);
    const auto trackStart = std::chrono::steady_clock::now();
    tracker.process(frame, dt);
    const double trackMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - trackStart).count();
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

    const auto renderStart = std::chrono::steady_clock::now();
    // Mode virtuel dans le casque : hors du terrain, l'image envoyée est « transparente » (magenta)
    // et la page y montre le monde virtuel. Sauf quand on cherche la feuille (pas de pose) ou que
    // le menu est ouvert : on voit alors toute la pièce.
    const bool pageShowsWorld = server && clock < keyUntil;
    const bool keyed = pageShowsWorld && virtualWorld && havePose && !menu.isOpen();
    // Sur le PC (ou un navigateur sans immersif), le monde virtuel est dessiné par OpenGL.
    renderer.setVirtualBackground(virtualWorld && !pageShowsWorld);
    cv::Mat view = frame.clone();
    if (havePose) {
      if (showOutline) drawSheetOutline(view, tracker.smoothCorners());
      renderer.drawScene(view, cam, tracker.rvec(), tracker.tvec(), game, clock);
    }
    // Repères de cadrage : bords du champ de la caméra (invisibles avec le monde virtuel autour),
    // cible au centre quand on place la feuille, flèche quand elle va sortir ou vient de sortir.
    if (havePose) framing = analyzeFraming(tracker.smoothCorners(), view.size());
    const bool placing = game.calibrating() || !havePose;
    auto drawGuide = [&](cv::Mat& img) {
      if (!menu.isOpen()) drawFramingGuide(img, framing, havePose, placing, server != nullptr, clock);
    };
    cv::Mat headView;
    if (keyed) {
      headView = view.clone();
      GameRenderer::keyOutsidePlayArea(headView, cam, tracker.rvec(), tracker.tvec(), game.sheet());
      drawGuide(headView);
      renderer.drawHud(headView, game, havePose, accel);
      GameRenderer::drawMenuButton(headView, menuButtonHover);
    }
    drawGuide(view);
    renderer.drawHud(view, game, havePose, accel);
    if (menu.isOpen()) menu.draw(view, menuTitle);
    else if (server) GameRenderer::drawMenuButton(view, menuButtonHover);
    if (server) {
      server->publish(keyed ? headView : view);
      // Le niveau et le mode, pour le monde virtuel autour du joueur dans le casque. Répétés
      // toutes les 2 s : une page qui arrive (ou se recharge) les apprend vite.
      if (game.level() != sentLevel || clock - levelSentAt > 2.0) {
        server->sendEvent("level " + std::to_string(game.level()));
        server->sendEvent(std::string("world ") + (virtualWorld ? "1" : "0"));
        sentLevel = game.level();
        levelSentAt = clock;
      }
    }
    if (renderRecorder.isOpened()) renderRecorder.write(view);  // image rendue (glReadPixels) + HUD
    // Performances (fenêtre du PC seulement) : images/s et temps de calcul par étape.
    const double renderMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - renderStart).count();
    perf.add(dt, trackMs, renderMs);
    ++diagFrames;
    diagTrack += trackMs;
    diagRender += renderMs;
    if (clock - diagStart >= 5.0 && in.live()) {
      std::cout << cv::format("Perf : %.1f img/s, attente camera %.0f ms, suivi %.1f ms, rendu %.1f ms (par image)\n",
                              diagFrames / (clock - diagStart), diagWait / diagFrames, diagTrack / diagFrames,
                              diagRender / diagFrames)
                << std::flush;
      diagFrames = 0;
      diagWait = diagTrack = diagRender = 0.0;
      diagStart = clock;
    }
    if (showPerf) perf.draw(view);
    cv::imshow(window, view);

    const int keyEx = cv::waitKeyEx(delay);
    // Commandes du casque : la page envoie où pointe la main (ou la manette) dans l'image, et
    // les pincements (ou gâchettes) comme des clics.
    PauseMenu::Action headAction = PauseMenu::Action::None;
    hoverAge += dt;
    if (server)
      for (const std::string& c : server->takeCommands()) {
        cv::Point p;
        if (c == "key_on") {  // la page est en immersif et montre le monde virtuel
          keyUntil = clock + 3.0;
        } else if (c == "restart") {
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
    // Un clic (souris ou casque) a déjà fermé le menu quand on arrive ici : son action compte quand même.
    if (menu.isOpen() || action != PauseMenu::Action::None) {
      if (action == PauseMenu::Action::None) action = menu.onKey(keyEx);
      if (const int lvl = PauseMenu::levelOf(action)) {
        restartLevel(lvl);
        std::cout << "Menu : niveau " << lvl << std::endl;
      }
      switch (action) {
        case PauseMenu::Action::Restart:
          restartLevel(game.level());
          std::cout << "Niveau " << game.level() << " recommence (detection de la feuille relancee)" << std::endl;
          break;
        case PauseMenu::Action::ToggleWorld: toggleWorld(); break;
        case PauseMenu::Action::ToggleRenderer: toggleRenderer(); break;
        case PauseMenu::Action::CyclePreset: cyclePreset(); break;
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
    if (key == 'v') toggleWorld();
    if (key == 'g') toggleRenderer();
    if (key == 'e') cyclePreset();
    if (key == 'f') {
      showPerf = !showPerf;
      settings.showPerf = showPerf;
      saveSettings();
    }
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

int main(int argc, char* argv[]) {
  try {
    return run(argc, argv);
  } catch (const Error& e) {  // erreurs du projet (source, calibration, réseau...) : message clair
    std::cerr << "Erreur : " << e.what() << std::endl;
    return 1;
  } catch (const cv::Exception& e) {
    std::cerr << "Erreur OpenCV : " << e.what() << std::endl;
    return 2;
  }
}

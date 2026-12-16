// Tests des règles du jeu, sans caméra ni affichage. Lancer : ctest (ou ./test_game).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <thread>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include "core/cv_geometry.hpp"
#include "audio/game_sounds.hpp"
#include "audio/sound.hpp"
#include "audio/synth.hpp"
#include "core/config.hpp"
#include "core/errors.hpp"
#include "game/framing.hpp"
#include "game/game.hpp"
#include "game/mesh.hpp"
#include "game/settings.hpp"
#include "io/camera_loader.hpp"
#include "render/gl/gl_math.hpp"
#include "render/gl/scene_renderer.hpp"
#include "game/game_renderer.hpp"
#include "game/larry_builder.hpp"
#include "game/pause_menu.hpp"
#include "game/play_learning.hpp"
#include "io/mjpeg_pipe.hpp"
#include "io/mjpeg_server.hpp"
#include "tracking/sheet_tracker.hpp"
#include <opencv2/imgproc.hpp>

#include <opencv2/imgcodecs.hpp>
#include "game/physics.hpp"
#include "game/tilt.hpp"

using namespace reva;

namespace {

int failures = 0;

void check(bool ok, const std::string& what) {
  std::printf("[%s] %s\n", ok ? " OK " : "ECHEC", what.c_str());
  if (!ok) failures++;
}

/// Fait tourner le jeu `seconds` secondes (pas de 1/30 s, comme la webcam), feuille suivie.
void run(Game& g, double seconds, Vec2 accel) {
  for (double t = 0; t < seconds; t += 1.0 / 30) g.update(1.0 / 30, accel, true);
}

/// Passe le compte à rebours.
void skipReady(Game& g) { run(g, Game::kReadyTime + 0.05, Vec2(0, 0)); }

/// Accélération qui pousse Bobby vers Larry (au centre de la feuille).
Vec2 towardLarry(const Game& g, double a) { return -g.ball().pos / cv::norm(g.ball().pos) * a; }

LevelConfig noWalls() {
  LevelConfig c = levelConfig(1);
  c.buildPeriod = 1e9;
  c.reactRadius = 0.0;
  c.maxBarricades = 0;
  return c;
}

void testTilt() {
  cv::Mat r0 = cv::Mat_<double>({3, 1}, {0.3, -0.2, 0.1});
  TiltGravity tilt;
  tilt.calibrate(r0);
  check(cv::norm(tilt.accel(r0, 1000)) < 1e-6, "inclinaison : pose de repos -> pas d'acceleration");

  // On abaisse le bord +X de la feuille de 10 degres : Bobby doit rouler vers +X.
  cv::Mat R0, Ry, R, r;
  cv::Rodrigues(r0, R0);
  double th = 10 * CV_PI / 180;
  Ry = cv::Mat_<double>({3, 3}, {std::cos(th), 0, std::sin(th), 0, 1, 0, -std::sin(th), 0, std::cos(th)});
  R = R0 * Ry;
  cv::Rodrigues(R, r);
  Vec2 a = tilt.accel(r, 1000);
  check(a[0] > 0 && std::abs(a[0] - 1000 * std::sin(th)) < 1.0 && std::abs(a[1]) < 1.0,
        cv::format("inclinaison : bord +X abaisse de 10 deg -> a = (%.0f, %.0f), attendu (%.0f, 0)", a[0], a[1],
                   1000 * std::sin(th)));
}

cv::Vec4d quatAxisAngle(cv::Vec3d axis, double angle) {
  axis /= cv::norm(axis);
  const double s = std::sin(angle / 2);
  return cv::Vec4d(axis[0] * s, axis[1] * s, axis[2] * s, std::cos(angle / 2));
}

void testHeadTilt() {
  // Tête droite : la caméra regarde devant (-Z du monde WebXR), son "bas" est le bas du monde.
  cv::Matx33d W0 = worldFromHeadCamera(cv::Vec4d(0, 0, 0, 1));
  cv::Vec3d fwd = W0 * cv::Vec3d(0, 0, 1), down = W0 * cv::Vec3d(0, 1, 0);
  check(cv::norm(fwd - cv::Vec3d(0, 0, -1)) < 1e-9 && cv::norm(down - cv::Vec3d(0, -1, 0)) < 1e-9,
        "casque : tete droite -> camera vers l'avant, bas = bas");
  // Tête baissée de 90° (rotation de -90° autour de X) : la caméra regarde le sol.
  cv::Matx33d Wd = worldFromHeadCamera(quatAxisAngle({1, 0, 0}, -CV_PI / 2));
  fwd = Wd * cv::Vec3d(0, 0, 1);
  check(cv::norm(fwd - cv::Vec3d(0, -1, 0)) < 1e-9, "casque : tete baissee -> camera vers le sol");

  // Feuille posée à plat sur la table, immobile ; la tête bouge : Bobby ne doit pas rouler.
  cv::Matx33d worldFromSheet(1, 0, 0, 0, 0, 1, 0, -1, 0);  // Z feuille = haut du monde
  auto camPose = [&](const cv::Vec4d& q) {
    cv::Mat r;
    cv::Rodrigues(cv::Mat(worldFromHeadCamera(q).t() * worldFromSheet), r);
    return std::make_pair(r, worldFromHeadCamera(q));
  };
  TiltGravity tilt;
  auto p0 = camPose(quatAxisAngle({1, 0.2, 0}, -1.2));
  tilt.calibrate(sheetPoseInWorld(p0.first, p0.second));
  double worst = 0;
  for (cv::Vec4d q : {quatAxisAngle({1, 0, 0}, -0.6), quatAxisAngle({0.3, 1, 0.4}, 0.8),
                      quatAxisAngle({0, 0, 1}, 0.5), quatAxisAngle({1, -0.5, 0.2}, -1.4)}) {
    auto p = camPose(q);
    worst = std::max(worst, cv::norm(tilt.accel(sheetPoseInWorld(p.first, p.second), 1000)));
  }
  check(worst < 1e-6, cv::format("casque : feuille immobile, tete qui bouge -> |a| max = %.2g", worst));

  // Sans l'orientation de la tête (repère caméra), le même mouvement aurait fait rouler Bobby.
  TiltGravity camTilt;
  camTilt.calibrate(p0.first);
  check(cv::norm(camTilt.accel(camPose(quatAxisAngle({1, 0, 0}, -0.6)).first, 1000)) > 100,
        "casque : sans orientation de la tete, un mouvement de tete fait rouler Bobby");

  // Historique des orientations reçues par le serveur.
  MjpegServer server(0);
  cv::Vec4d q;
  check(!server.headOrientation(0.1, q), "casque : aucune orientation recue -> pas d'orientation");
  server.pushHeadOrientation(cv::Vec4d(0, 0, 0, 1.2));
  check(server.headOrientation(0.0, q) && std::abs(cv::norm(q) - 1) < 1e-9 && std::abs(q[3] - 1) < 1e-9,
        "casque : orientation recue et normalisee");
  server.pushHeadOrientation(cv::Vec4d(0, 0, 0, 0));  // abîmée : ignorée
  check(server.headOrientation(0.0, q) && std::abs(q[3] - 1) < 1e-9, "casque : quaternion abime ignore");

  server.pushCommand("restart");
  server.pushCommand("../etc");  // refusée : caractères interdits
  std::vector<std::string> cmds = server.takeCommands();
  check(cmds.size() == 1 && cmds[0] == "restart" && server.takeCommands().empty(),
        "casque : commande 'restart' recue une seule fois, commande bizarre refusee");
  cv::Point pt;
  check(MjpegServer::parsePointCommand("click_120_45", "click", pt) && pt == cv::Point(120, 45) &&
            !MjpegServer::parsePointCommand("hover_1_2", "click", pt) &&
            !MjpegServer::parsePointCommand("click_1", "click", pt),
        "casque : commande de pointage click_X_Y lue");

  // Caméra du casque filmée par la page : images JPEG reçues sur /frame.
  size_t len = 0;
  check(MjpegServer::parseContentLength("POST /frame HTTP/1.1\r\nHost: x\r\ncontent-length:  1234\r\n", len) &&
            len == 1234 && !MjpegServer::parseContentLength("GET / HTTP/1.1\r\nHost: x\r\n", len),
        "casque : longueur du corps lue dans les en-tetes (Content-Length)");
  cv::Mat img(48, 64, CV_8UC3, cv::Scalar(30, 140, 220)), got;
  std::vector<unsigned char> jpeg;
  cv::imencode(".jpg", img, jpeg);
  check(!server.waitCameraFrame(got, 0.01), "camera du casque : rien recu -> pas d'image");
  server.pushCameraJpeg(jpeg);
  server.pushCameraJpeg(jpeg);  // deux d'un coup : une seule lecture (la plus récente)
  const bool first = server.waitCameraFrame(got, 0.1);
  check(first && got.size() == img.size() && cv::norm(got.at<cv::Vec3b>(10, 10), cv::Vec3b(30, 140, 220)) < 10 &&
            !server.waitCameraFrame(got, 0.01),
        "camera du casque : image JPEG decodee, la plus recente une seule fois");

  // Bout en bout : un POST /frame sur une vraie connexion, comme la page.
  MjpegServer live(18093);
  if (live.start()) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(18093);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bool sent = ::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
    const std::string head = "POST /frame HTTP/1.1\r\nHost: localhost\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                             std::to_string(jpeg.size()) + "\r\n\r\n";
    sent = sent && ::send(fd, head.data(), head.size(), 0) == ssize_t(head.size());
    // Corps envoyé en deux morceaux, comme sur un vrai réseau.
    const size_t half = jpeg.size() / 2;
    sent = sent && ::send(fd, jpeg.data(), half, 0) == ssize_t(half);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    sent = sent && ::send(fd, jpeg.data() + half, jpeg.size() - half, 0) == ssize_t(jpeg.size() - half);
    char reply[64] = {0};
    sent = sent && ::recv(fd, reply, sizeof(reply) - 1, 0) > 0;
    ::close(fd);
    check(sent && std::string(reply).find("204") != std::string::npos && live.waitCameraFrame(got, 1.0) &&
              got.size() == img.size(),
          "camera du casque : POST /frame recu en morceaux et decode");
  } else {
    std::printf("  (port 18093 pris : test /frame sur le reseau saute)\n");
  }
}

/// Enceinte seule (comme dans le jeu), pour les tests de l'IA.
std::vector<Wall> bordersOnly() { return Game().borders(); }

void testLarryAI() {
  const PhysicsParams p;
  const cv::Size2d sheet(297, 210);
  const std::vector<Wall> borders = bordersOnly();

  {  // A* : tout droit sans obstacle, contourne un mur, aucun chemin si Larry est enfermé.
    std::vector<Vec2> straight = findPath(Vec2(-100, 0), Vec2(0, 0), borders, sheet, 11.0);
    check(!straight.empty() && pathLength(straight) < 110, cv::format("A* : sans obstacle, chemin direct (%.0f mm)",
                                                                       pathLength(straight)));
    std::vector<Wall> walls = borders;
    Wall w;
    w.a = Vec2(-50, -40);
    w.b = Vec2(-50, 40);
    walls.push_back(w);
    std::vector<Vec2> around = findPath(Vec2(-100, 0), Vec2(0, 0), walls, sheet, 11.0);
    bool crosses = false;
    for (const Vec2& q : around) crosses |= std::abs(q[0] + 50) < 8 && std::abs(q[1]) < 40;
    check(!around.empty() && !crosses && pathLength(around) > 120,
          cv::format("A* : contourne un mur (%.0f mm)", pathLength(around)));
    LarryBuilder lb;
    std::vector<Wall> closed = borders;
    for (int s = 0; s < LarryBuilder::kSlots; ++s) closed.push_back(lb.makeWall(s, WallType::Normal));
    check(findPath(Vec2(-100, 0), Vec2(0, 0), closed, sheet, 11.0).empty(), "A* : Larry enferme -> aucun chemin");
  }

  {  // Prévision : la trajectoire simulée suit le vrai moteur physique.
    Ball b;
    b.pos = Vec2(-100, 50);
    b.vel = Vec2(80, 0);
    std::vector<Vec2> pred = predictTrajectory(b, Vec2(0, -300), borders, p, 1.0);
    Ball real = b;
    for (int i = 0; i < 240; ++i) stepBall(real, Vec2(0, -300), p.step, borders, p);
    check(pred.size() == 31 && cv::norm(pred.back() - real.pos) < 1e-6, "prevision : identique a la vraie physique");
  }

  {  // Tir anticipé : Bobby traverse devant Larry ; viser là où il VA être touche, viser là où il
     // EST rate.
    Ball b;
    b.pos = Vec2(-60, 90);
    b.vel = Vec2(220, 0);
    const double speed = 200, sample = 1.0 / 30;
    std::vector<Vec2> pred = predictTrajectory(b, Vec2(0, 0), borders, p, 2.0, sample);
    auto missDistance = [&](Vec2 aim) {  // la boule de feu vole en ligne droite depuis Larry
      Vec2 dir = aim / cv::norm(aim);
      double best = 1e9;
      for (size_t i = 0; i < pred.size(); ++i) best = std::min(best, cv::norm(dir * speed * (i * sample) - pred[i]));
      return best;
    };
    Vec2 aim;
    const bool ok = leadTarget(Vec2(0, 0), speed, pred, sample, aim);
    const double lead = missDistance(aim), naive = missDistance(b.pos);
    check(ok && lead < b.radius && naive > 2 * b.radius,
          cv::format("tir anticipe : rate de %.1f mm (visee directe : %.0f mm)", lead, naive));
  }

  {  // Anticipation : Bobby est en bas à droite mais file vers le haut ; Larry construit du côté
     // par où il VA arriver, pas du côté où il est.
    LarryAI ai(p, sheet);
    Ball b;
    b.pos = Vec2(60, -60);
    b.vel = Vec2(-120, 250);
    ai.think(b, Vec2(0, 0), borders, 1.0 / 30);
    const int naive = LarryBuilder().chooseSlot(b, {}, 12);
    const int smart = ai.chooseSlot(b, {}, 12);
    check(ai.thoughts().threat > 0 && naive == 5 && smart == 0,
          cv::format("anticipation : Larry construit cote %d (la ou Bobby arrive), pas %d", smart, naive));
  }

  {  // Mémoire : le joueur attaque souvent par le haut-gauche ; quand Bobby hésite, Larry renforce ce côté.
    LarryAI ai(p, sheet);
    Ball idle;
    idle.pos = Vec2(20, 90);
    ai.think(idle, Vec2(0, 0), borders, 1.0);
    const int before = ai.chooseSlot(idle, {}, 12);
    for (int i = 0; i < 60; ++i) {
      Ball atk;
      atk.pos = Vec2(std::cos(2.2), std::sin(2.2)) * 60.0;
      atk.vel = -atk.pos / 60.0 * 200.0;
      ai.think(atk, Vec2(0, 0), borders, 1.0 / 30);
    }
    ai.think(idle, Vec2(0, 0), borders, 1.0);
    const int after = ai.chooseSlot(idle, {}, 12);
    check(before == 1 && after == 2 && ai.attackWeight(2.2) > 0.8,
          cv::format("memoire : attaques par le haut-gauche -> cote %d au lieu de %d", after, before));
  }

  {  // Barricade : sur le chemin de Bobby, le rallonge, ne l'enferme pas, pas sur lui.
    LarryAI ai(p, sheet);
    Ball b;
    b.pos = Vec2(-120, 10);
    ai.think(b, Vec2(0, 0), borders, 1.0);
    const double before = pathLength(ai.thoughts().path);
    Wall w;
    const bool ok = ai.planBarricade(b, borders, w);
    std::vector<Wall> with = borders;
    with.push_back(w);
    std::vector<Vec2> after = findPath(b.pos, Vec2(0, 0), with, sheet, b.radius + p.wallThickness / 2 + 1);
    const double gap = cv::norm(b.pos - closestOnSegment(b.pos, w.a, w.b));
    check(ok && !after.empty() && pathLength(after) > before + 4 && gap > b.radius + 8,
          cv::format("barricade : chemin %.0f -> %.0f mm, Bobby toujours libre", before, pathLength(after)));
  }

  {  // Matériau : Bobby qui fonce -> plus de pics ; Bobby loin -> plus de trampolines.
    LevelConfig c = levelConfig(3);
    auto count = [&](const Ball& b, WallType t) {
      LarryAI ai(p, sheet);
      ai.think(b, Vec2(0, 0), borders, 1.0);
      int n = 0;
      for (int i = 0; i < 100; ++i) n += ai.chooseType(c, (i + 0.5) / 100) == t;
      return n;
    };
    Ball charging, far;
    charging.pos = Vec2(70, 0);
    charging.vel = Vec2(-280, 0);
    far.pos = Vec2(-120, 80);
    check(count(charging, WallType::Spiked) > count(far, WallType::Spiked) &&
              count(far, WallType::Bouncy) > count(charging, WallType::Bouncy),
          "materiau : pics contre une charge, trampolines quand Bobby est loin");
  }

  {  // Adaptation : victoires rapides -> Larry plus rapide ; défaites -> plus indulgent.
    LarryAI ai(p, sheet);
    const LevelConfig base = levelConfig(4);  // le premier niveau avec des boules de feu
    ai.onLevelEnd(true, 12.0);
    ai.onLevelEnd(true, 15.0);
    const LevelConfig hard = ai.adapt(base);
    const double strong = ai.skill();
    for (int i = 0; i < 6; ++i) ai.onLevelEnd(false, 30.0);
    const LevelConfig easy = ai.adapt(base);
    check(strong > 0.5 && hard.buildPeriod < base.buildPeriod && hard.fireballPeriod < base.fireballPeriod &&
              hard.fireballSpeed > base.fireballSpeed && hard.maxBarricades > base.maxBarricades,
          cv::format("adaptation : joueur fort (%.1f) -> mur toutes les %.1f s au lieu de %.0f", strong,
                     hard.buildPeriod, base.buildPeriod));
    check(ai.skill() < 0 && easy.buildPeriod > base.buildPeriod && easy.fireballSpeed < base.fireballSpeed,
          cv::format("adaptation : joueur en difficulte (%.1f) -> mur toutes les %.1f s", ai.skill(), easy.buildPeriod));
  }
}

/// Distance moyenne des points de `path` à la ligne brisée `ref`.
double meanDistance(const std::vector<Vec2>& path, const std::vector<Vec2>& ref) {
  double sum = 0;
  for (const Vec2& p : path) {
    double best = 1e9;
    for (size_t i = 1; i < ref.size(); ++i) best = std::min(best, cv::norm(p - closestOnSegment(p, ref[i - 1], ref[i])));
    sum += best;
  }
  return path.empty() ? 1e9 : sum / double(path.size());
}

void testLearning() {
  const Game g;
  const Vec2 start = g.startPosition();
  const std::vector<Wall> borders = g.borders();
  const double clearance = 11.0;

  {  // Partie terminée : le jeu donne le trajet de Bobby et le résultat.
    Game game;
    game.startLevel(noWalls());
    skipReady(game);
    for (int i = 0; i < 150 && game.phase() == GamePhase::Playing; ++i) run(game, 1.0 / 30, towardLarry(game, 1500));
    RunRecord r;
    const bool got = game.takeFinishedRun(r);
    RunRecord again;
    check(got && r.won && r.trail.size() > 3 && cv::norm(r.trail.front() - start) < 1e-9 && !game.takeFinishedRun(again),
          cv::format("apprentissage : partie gagnee enregistree (%d points de trajet)", int(r.trail.size())));
  }

  // Les joueurs gagnent en longeant le haut de la feuille puis en descendant sur Larry.
  std::vector<Vec2> route;
  for (double x = start[0]; x <= 0; x += 5) route.emplace_back(x, start[1]);
  for (double y = start[1]; y >= 0; y -= 5) route.emplace_back(0, y);
  PlayLearner learner;
  const std::vector<Vec2> before = learner.advisedPath(1, start, borders, clearance);
  for (int i = 0; i < 3; ++i) {
    RunRecord r;
    r.level = 1;
    r.won = true;
    r.time = 12;
    r.trail = route;
    learner.record(r);
  }
  const std::vector<Vec2> after = learner.advisedPath(1, start, borders, clearance);
  check(meanDistance(after, route) < 0.5 * meanDistance(before, route),
        cv::format("apprentissage : le chemin conseille suit les victoires (ecart %.0f mm, avant %.0f mm)",
                   meanDistance(after, route), meanDistance(before, route)));

  {  // Endroit où les joueurs meurent souvent : le chemin conseillé le contourne.
    PlayLearner l;
    const Vec2 trap = (start + Vec2(0, 0)) * 0.5;
    for (int i = 0; i < 4; ++i) {
      RunRecord r;
      r.level = 3;
      r.won = false;
      r.cause = "Bobby a pris une boule de feu";
      r.trail = {start, trap};
      l.record(r);
    }
    const std::vector<Vec2> plain = PlayLearner().advisedPath(3, start, borders, clearance);
    const std::vector<Vec2> safe = l.advisedPath(3, start, borders, clearance);
    auto closest = [&](const std::vector<Vec2>& p) {
      double d = 1e9;
      for (const Vec2& q : p) d = std::min(d, cv::norm(q - trap));
      return d;
    };
    check(closest(safe) > closest(plain) + 15,
          cv::format("apprentissage : evite l'endroit mortel (passe a %.0f mm au lieu de %.0f)", closest(safe),
                     closest(plain)));
  }

  // Deux routes possibles : par le haut (y du départ, puis descente sur Larry) ou par le côté
  // (x du départ jusqu'au milieu, puis vers Larry).
  std::vector<Vec2> side;
  for (double y = start[1]; y >= 0; y -= 5) side.emplace_back(start[0], y);
  for (double x = start[0]; x <= 0; x += 5) side.emplace_back(x, 0);
  auto play = [](PlayLearner& l, int level, const std::vector<Vec2>& trail, bool won) {
    RunRecord r;
    r.level = level;
    r.won = won;
    r.time = 12;
    r.cause = won ? "" : "Larry a construit 6 murs";
    r.trail = trail;
    l.record(r);
  };
  {  // Beaucoup de défaites par le côté, quelques victoires par le haut : on conseille le haut.
    PlayLearner l;
    for (int i = 0; i < 6; ++i) play(l, 2, side, false);
    for (int i = 0; i < 2; ++i) play(l, 2, route, true);
    const std::vector<Vec2> p = l.advisedPath(2, start, borders, clearance);
    check(meanDistance(p, route) < 0.5 * meanDistance(p, side),
          cv::format("apprentissage : route gagnante preferee a la route perdante (ecart %.0f mm contre %.0f mm)",
                     meanDistance(p, route), meanDistance(p, side)));
  }
  {  // Le joueur a changé de route : les vieilles parties s'effacent.
    PlayLearner l;
    for (int i = 0; i < 6; ++i) play(l, 1, side, true);
    for (int i = 0; i < 12; ++i) play(l, 1, route, true);
    const std::vector<Vec2> p = l.advisedPath(1, start, borders, clearance);
    check(meanDistance(p, route) < 0.5 * meanDistance(p, side),
          cv::format("apprentissage : suit la route recente (ecart %.0f mm, ancienne route %.0f mm)",
                     meanDistance(p, route), meanDistance(p, side)));
  }
  {  // Rester sur place ne compte pas plus que passer : pas de "bonne case" au départ.
    PlayLearner l;
    std::vector<Vec2> lingering(80, start);
    lingering.insert(lingering.end(), route.begin(), route.end());
    for (int i = 0; i < 3; ++i) play(l, 1, lingering, true);
    check(std::abs(l.cost(1, start) - l.cost(1, route[route.size() / 2])) < 0.15,
          cv::format("apprentissage : attendre au depart ne le rend pas plus attirant (%.2f contre %.2f)",
                     l.cost(1, start), l.cost(1, route[route.size() / 2])));
  }

  {  // Sauvegarde : tout revient à l'identique (cartes, compteurs, mémoire de Larry).
    learner.larrySkill = 0.4;
    learner.larryMemory[3] = 2.5;
    const std::string path = (std::filesystem::temp_directory_path() / "bobby_learning_test.yml").string();
    PlayLearner back;
    const bool ok = learner.save(path) && back.load(path);
    std::filesystem::remove(path);
    check(ok && back.runs(1) == 3 && back.wins(1) == 3 && std::abs(back.larrySkill - 0.4) < 1e-9 &&
              std::abs(back.larryMemory[3] - 2.5) < 1e-9 &&
              std::abs(back.cost(1, Vec2(0, 60)) - learner.cost(1, Vec2(0, 60))) < 1e-6,
          "apprentissage : sauvegarde puis relecture identiques");
    check(!PlayLearner().load(path), "apprentissage : fichier absent -> rien de charge");
  }
  {  // Ancien format (cartes bonnes/mauvaises cases) : mémoire de Larry gardée, terrain réappris.
    const std::string path = (std::filesystem::temp_directory_path() / "bobby_learning_v1.yml").string();
    std::filesystem::remove(path + ".v1");
    {
      cv::FileStorage fs(path, cv::FileStorage::WRITE);
      fs << "cell" << 10.0 << "grid_w" << 30 << "grid_h" << 21 << "larry_skill" << 0.6;
      fs << "larry_memory" << cv::Mat(1, LarryAI::kBins, CV_64F, cv::Scalar(0.5));
      fs << "level1" << "{" << "runs" << 9 << "wins" << 8 << "good" << cv::Mat(21, 30, CV_32F, cv::Scalar(1)) << "}";
    }
    PlayLearner old;
    const bool ok = old.load(path);
    const bool copied = std::filesystem::exists(path + ".v1");
    std::filesystem::remove(path);
    std::filesystem::remove(path + ".v1");
    check(ok && old.migratedFromV1() && copied && std::abs(old.larrySkill - 0.6) < 1e-9 &&
              std::abs(old.larryMemory[0] - 0.5) < 1e-9 && old.runs(1) == 0,
          "apprentissage : ancien fichier -> Larry garde sa memoire, copie .v1, terrain a reapprendre");
  }
}

void testPhysics() {
  PhysicsParams p;
  std::vector<Wall> walls(1);
  walls[0].a = Vec2(50, -40);
  walls[0].b = Vec2(50, 40);
  Ball b;
  b.pos = Vec2(0, 0);
  b.vel = Vec2(300, 0);
  for (int i = 0; i < 240; ++i) stepBall(b, Vec2(0, 0), p.step, walls, p);
  check(b.pos[0] < 50 - b.radius && b.vel[0] < 0, "mur normal : Bobby rebondit et reste devant le mur");

  walls[0].type = WallType::Bouncy;
  b = Ball();
  b.vel = Vec2(300, 0);
  double vIn = 0, vOut = 0;
  for (int i = 0; i < 240; ++i) {
    double before = b.vel[0];
    auto contacts = stepBall(b, Vec2(0, 0), p.step, walls, p);
    if (!contacts.empty()) { vIn = before; vOut = -b.vel[0]; }
  }
  check(vOut > vIn, cv::format("trampoline : Bobby repart plus vite (%.0f -> %.0f mm/s)", vIn, vOut));

  Ball f;
  f.pos = Vec2(149, 0);
  check(offSheet(f, cv::Size2d(297, 210)), "chute : centre hors de la feuille");
}

void testBuilder() {
  LarryBuilder lb(40);
  Ball b;
  b.pos = Vec2(100, 0);
  check(lb.chooseSlot(b, {}, 15) == 0, "construction : Bobby a droite -> mur cote 0 (droite)");
  b.pos = Vec2(-100, 0);
  check(lb.chooseSlot(b, {}, 15) == 3, "construction : Bobby a gauche -> mur cote 3 (gauche)");
  std::vector<Wall> walls = {lb.makeWall(3, WallType::Normal)};
  int s = lb.chooseSlot(b, walls, 15);
  check(s == 2 || s == 4, "construction : cote pris -> cote voisin le plus en face");
  Wall w = lb.makeWall(0, WallType::Normal);
  Vec2 mid = (w.a + w.b) * 0.5;
  check(std::abs(cv::norm(mid) - 40) < 1e-9 && std::abs(cv::norm(w.b - w.a) - 2 * 40 * std::tan(CV_PI / 6)) < 1e-9,
        "construction : murs = cotes d'un hexagone autour de Larry");
}

void testGame() {
  {  // Foncer sur Larry sans murs : écrasé, puis niveau 2.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    for (int i = 0; i < 150 && g.phase() == GamePhase::Playing; ++i) run(g, 1.0 / 30, towardLarry(g, 1500));
    check(g.phase() == GamePhase::LarryCrushed && !g.splats().empty(), "Bobby fonce sur Larry -> Larry ecrase (sang)");
    run(g, Game::kCrushedTime + 0.1, Vec2(0, 0));
    check(g.phase() == GamePhase::Ready && g.level() == 2, "apres Larry ecrase -> niveau 2");
  }
  {  // Trop lent : Bobby rebondit sur Larry sans l'écraser.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    bool crushed = false;
    for (int i = 0; i < 300; ++i) {
      run(g, 1.0 / 30, towardLarry(g, 60));
      crushed |= g.phase() == GamePhase::LarryCrushed;
    }
    check(!crushed, "Bobby trop lent -> rebondit sur Larry sans l'ecraser");
  }
  {  // Niveau 1 sans rien faire : un mur toutes les 9,1 s (10 s / 1,1), 6 murs -> perdu.
    Game g;
    g.startLevel(1);
    skipReady(g);
    run(g, 8.9, Vec2(0, 0));
    const size_t before = g.walls().size();
    run(g, 0.4, Vec2(0, 0));
    check(before == 0 && g.walls().size() == 1 && std::abs(levelConfig(1).buildPeriod - 10.0 / 1.1) < 1e-9,
          "niveau 1 : murs 10 % plus rapides -> un mur au bout de 9,1 s");
    run(g, 46.5, Vec2(0, 0));  // 6e mur à 54,5 s ; on regarde avant le redémarrage (3 s plus tard)
    check(g.phase() == GamePhase::Lost && g.lostReason().find("6 murs") != std::string::npos,
          "niveau 1 : 6 murs -> Larry protege, perdu");
    run(g, Game::kLostTime + 0.1, Vec2(0, 0));
    check(g.phase() == GamePhase::Ready && g.level() == 1 && g.walls().empty(), "perdu -> le niveau recommence");
  }
  {  // Niveau 1 : quand Bobby approche, Larry construit un mur entre eux.
    Game g;
    g.startLevel(1);
    skipReady(g);
    Vec2 start = g.ball().pos;
    for (int i = 0; i < 60 && g.walls().empty(); ++i) run(g, 1.0 / 30, towardLarry(g, 1500));
    bool facing = false;
    if (!g.walls().empty()) {
      Vec2 m = (g.walls()[0].a + g.walls()[0].b) * 0.5;
      facing = m.dot(start) / (cv::norm(m) * cv::norm(start)) > std::cos(CV_PI / 6 + 0.05);
    }
    check(facing, "niveau 1 : Bobby approche -> mur construit entre Larry et Bobby");
    for (int i = 0; i < 30; ++i) run(g, 1.0 / 30, towardLarry(g, 1500));  // on continue de foncer sur Larry
    check(g.phase() == GamePhase::Playing && cv::norm(g.ball().pos) > LarryBuilder().apothem(),
          "le mur protege Larry du choc (Bobby reste derriere)");
  }
  {  // Enceinte : on penche fort vers un coin, Bobby reste sur la feuille.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    run(g, 3.0, Vec2(-1000, 800));
    const Ball& b = g.ball();
    bool inside = std::abs(b.pos[0]) + b.radius <= g.sheet().width / 2 + 1e-6 &&
                  std::abs(b.pos[1]) + b.radius <= g.sheet().height / 2 + 1e-6;
    check(g.phase() == GamePhase::Playing && inside, "enceinte : penche vers le bord -> Bobby reste sur la feuille");
  }
  {  // Vitesse : feuille inclinée de 20°, Bobby reste contrôlable.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    double vmax = 0;
    Vec2 a = Vec2(1, 0) * g.physics().gravity * std::sin(20 * CV_PI / 180);
    for (int i = 0; i < 30; ++i) {
      run(g, 1.0 / 30, a);
      vmax = std::max(vmax, cv::norm(g.ball().vel));
    }
    check(vmax < 300, cv::format("vitesse : inclinaison 20 deg -> %.0f mm/s max (< 300)", vmax));
  }
  {  // Murs à pics.
    LevelConfig c = noWalls();
    c.buildPeriod = 0.3;
    c.spikedChance = 1.0;
    Game g;
    g.startLevel(c);
    skipReady(g);
    run(g, 0.7, Vec2(0, 0));  // deux murs à pics face à Bobby
    for (int i = 0; i < 90 && g.phase() == GamePhase::Playing; ++i) run(g, 1.0 / 30, towardLarry(g, 400));
    check(g.phase() == GamePhase::Lost && g.lostReason().find("pics") != std::string::npos,
          "mur a pics -> Bobby s'empale, perdu");
  }
  {  // Niveau 3 : boules de feu. Bobby qui traverse le haut de la feuille sans changer de direction est touché.
    LevelConfig c = noWalls();
    c.fireballPeriod = 0.8;
    c.fireballSpeed = 200;
    Game g;
    g.startLevel(c);
    skipReady(g);
    bool thrown = false;
    for (int i = 0; i < 150 && g.phase() == GamePhase::Playing; ++i) {
      run(g, 1.0 / 30, Vec2(250, 30));
      for (const GameEvent& e : g.takeEvents()) thrown |= e.kind == GameEvent::Kind::FireballThrown;
    }
    check(thrown && g.phase() == GamePhase::Lost && g.lostReason().find("feu") != std::string::npos,
          "boules de feu : Larry vise la ou Bobby va -> touche, perdu");
  }
  {  // Coin refuge : Bobby y reste 10 s, Larry n'y tire pas et Bobby ne prend rien.
    LevelConfig c = noWalls();
    c.fireballPeriod = 0.8;
    c.fireballSpeed = 200;
    Game g;
    g.startLevel(c);
    skipReady(g);
    int thrown = 0;
    for (int i = 0; i < 300; ++i) {
      run(g, 1.0 / 30, Vec2(-250, 250));  // poussé dans le coin de départ
      for (const GameEvent& e : g.takeEvents()) thrown += e.kind == GameEvent::Kind::FireballThrown;
    }
    check(inSafeCorner(g.ball().pos, g.sheet()) && g.phase() == GamePhase::Playing && thrown == 0,
          "coin refuge : Bobby a l'abri, Larry attend qu'il sorte pour tirer");
  }
  {  // Feuille perdue : le jeu se fige.
    Game g;
    g.startLevel(1);
    skipReady(g);
    Vec2 before = g.ball().pos;
    for (int i = 0; i < 60; ++i) g.update(1.0 / 30, Vec2(1500, 0), false);
    check(cv::norm(g.ball().pos - before) < 1e-9 && g.walls().empty(), "feuille perdue -> jeu en pause");
  }
}

/// Sortie son factice : note ce qu'on lui demande de jouer.
struct RecordingOutput : AudioOutput {
  std::vector<std::pair<Sound, float>> played;
  int stops = 0;
  void play(const Sound& s, float gain) override { played.push_back({s, gain}); }
  void stopAll() override { stops++; }
  bool available() const override { return true; }
};

int countKind(const std::vector<GameEvent>& ev, GameEvent::Kind k) {
  return int(std::count_if(ev.begin(), ev.end(), [k](const GameEvent& e) { return e.kind == k; }));
}

void testEvents() {
  using K = GameEvent::Kind;
  {  // Début de niveau : nouveau niveau, puis essai du même niveau.
    Game g;
    std::vector<GameEvent> ev = g.takeEvents();
    check(ev.size() == 1 && ev[0].kind == K::LevelStart && ev[0].level == 1 && !ev[0].retry,
          "evenements : debut de partie -> LevelStart niveau 1");
    check(g.takeEvents().empty(), "evenements : takeEvents vide la liste");
    g.startLevel(1);
    ev = g.takeEvents();
    check(ev.size() == 1 && ev[0].retry, "evenements : recommencer le niveau -> LevelStart retry");
    g.startLevel(2);
    ev = g.takeEvents();
    check(ev.size() == 1 && ev[0].level == 2 && !ev[0].retry, "evenements : niveau 2 -> LevelStart nouveau niveau");
  }
  {  // Chocs contre l'enceinte : matériau Border, vitesse au-dessus du seuil.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    g.takeEvents();
    std::vector<GameEvent> all;
    for (int i = 0; i < 90; ++i) {
      run(g, 1.0 / 30, Vec2(-1500, 0));
      for (const GameEvent& e : g.takeEvents()) all.push_back(e);
    }
    bool ok = countKind(all, K::WallHit) > 0;
    for (const GameEvent& e : all)
      if (e.kind == K::WallHit) ok &= e.wall == WallType::Border && e.strength >= Game::kMinHitSpeed;
    check(ok, cv::format("evenements : Bobby cogne l'enceinte -> %d choc(s) 'Border'", countKind(all, K::WallHit)));
  }
  {  // Larry pose un mur, puis on perd au 6e (sans barricades : elles aussi font un WallBuilt).
    Game g;
    LevelConfig c = levelConfig(1);
    c.maxBarricades = 0;
    g.startLevel(c);
    skipReady(g);
    std::vector<GameEvent> all;
    for (int i = 0; i < 65 * 30; ++i) {
      g.update(1.0 / 30, Vec2(0, 0), true);
      for (const GameEvent& e : g.takeEvents()) all.push_back(e);
      if (g.phase() == GamePhase::Lost) break;
    }
    check(countKind(all, K::WallBuilt) == 6 && countKind(all, K::Lost) == 1,
          "evenements : 6 murs poses -> 6 WallBuilt puis Lost");
  }
}

void testSounds() {
  // Chaque matériau a son propre bruitage, non vide et sans saturation.
  bool distinct = true, sane = true;
  std::vector<std::vector<float>> all;
  for (int i = 0; i < kSfxCount; ++i) {
    std::vector<float> s = synthesize(Sfx(i));
    float peak = 0;
    for (float v : s) peak = std::max(peak, std::abs(v));
    sane &= s.size() > 1000 && peak > 0.3f && peak <= 1.0f;
    for (const auto& o : all) distinct &= o != s;
    all.push_back(s);
  }
  check(sane && distinct, "son : 7 bruitages synthetises, differents et sans saturation");
  check(GameSounds::sfxForWall(WallType::Normal) == Sfx::WallNormal &&
            GameSounds::sfxForWall(WallType::Bouncy) == Sfx::WallBouncy &&
            GameSounds::sfxForWall(WallType::Spiked) == Sfx::WallSpiked &&
            GameSounds::sfxForWall(WallType::Border) == Sfx::WallBorder,
        "son : un bruit par materiau de mur");
  check(GameSounds::hitGain(30) < GameSounds::hitGain(150) && GameSounds::hitGain(1000) == 1.0f,
        "son : un choc plus rapide est plus fort");

  // Aller-retour .wav (16 bits) et rééchantillonnage.
  const std::string tmp = "/tmp/reva_test_sound.wav";
  std::vector<float> boing = synthesize(Sfx::WallBouncy);
  Sound back = saveWav(tmp, boing) ? loadWav(tmp) : nullptr;
  double err = 0;
  if (back && back->size() == boing.size())
    for (size_t i = 0; i < boing.size(); ++i) err = std::max(err, double(std::abs((*back)[i] - boing[i])));
  else
    err = 1;
  check(err < 1e-3, "son : .wav ecrit puis relu a l'identique");
  check(!loadWav("/tmp/fichier_qui_n_existe_pas.wav"), "son : fichier absent -> son vide");

  // GameSounds : réplique au nouveau niveau, pas à l'essai ; anti-rafale sur les chocs.
  std::vector<float> line(4410, 0.1f);
  saveWav("/tmp/voice_level2.wav", line);
  RecordingOutput out;
  GameSounds gs(out, "/tmp");
  GameEvent lv2{GameEvent::Kind::LevelStart};
  lv2.level = 2;
  gs.handle({lv2}, 0.0);
  check(out.played.size() == 1 && out.played[0].first->size() == line.size(), "son : niveau 2 -> sa replique");
  lv2.retry = true;
  gs.handle({lv2}, 1.0);
  check(out.played.size() == 1, "son : recommencer le niveau -> pas de replique");
  GameEvent hit{GameEvent::Kind::WallHit};
  hit.wall = WallType::Spiked;
  hit.strength = 200;
  gs.handle({hit, hit}, 2.0);
  gs.handle({hit}, 2.0 + GameSounds::kRepeatGap + 0.01);
  check(out.played.size() == 3, "son : meme choc en rafale -> joue une seule fois par 70 ms");
  std::remove("/tmp/voice_level2.wav");
  std::remove(tmp.c_str());

  // Enregistrement avec des blancs autour : ils sont retirés.
  std::vector<float> rec(kSampleRate, 0.0f);  // 1 s de silence...
  std::fill(rec.begin() + 20000, rec.begin() + 24410, 0.5f);  // ... avec 0,1 s de voix au milieu
  std::vector<float> trimmed = trimSilence(rec);
  check(std::abs(double(trimmed.size()) / kSampleRate - (0.1 + 2 * 0.08)) < 0.002,
        "son : silence retire autour de la voix");

  // Dialogue : voice_level1_bobby puis voice_level1_larry, mis bout à bout.
  const std::string dir = "/tmp/reva_test_voices";
  std::filesystem::create_directories(dir);
  std::vector<float> b(4410, 0.5f), l(8820, -0.4f);
  saveWav(dir + "/voice_level1_bobby.wav", b);
  saveWav(dir + "/voice_level1_larry.wav", l);
  saveWav(dir + "/voice_crushed.wav", b);
  RecordingOutput out2;
  GameSounds dialog(out2, dir);
  Sound d = dialog.voice("level1");
  const size_t gap = size_t(GameSounds::kDialogueGap * kSampleRate);
  check(d && d->size() == b.size() + gap + l.size() && (*d)[0] > 0 && d->back() < 0,
        "son : dialogue -> Bobby, un blanc, puis Larry");

  // File des répliques : Larry écrasé, puis le niveau suivant attend la fin de la réplique.
  GameEvent crushed{GameEvent::Kind::LarryCrushed};
  GameEvent next{GameEvent::Kind::LevelStart};
  next.level = 1;
  dialog.handle({crushed}, 0.0);  // splatch + réplique "crushed"
  dialog.handle({next}, 0.05);    // la réplique du niveau attend
  const size_t before = out2.played.size();
  dialog.handle({}, 0.1 + GameSounds::kVoiceGap + 0.01);  // "crushed" (0,1 s) est finie
  check(before == 2 && out2.played.size() == 3 && out2.played.back().first == d,
        "son : les repliques passent l'une apres l'autre");
  std::filesystem::remove_all(dir);
}

void testMenu() {
  using A = PauseMenu::Action;
  PauseMenu m;
  check(!m.isOpen() && m.onKey('\r') == A::None, "menu : ferme -> ignore les touches");
  m.open(true);
  check(m.isOpen() && m.selected() == 1, "menu : apres une defaite -> 'Recommencer le niveau' selectionne");
  check(m.onKey(13) == A::Restart && !m.isOpen(), "menu : Entree -> recommencer le niveau, menu ferme");
  m.open();
  m.onKey(65364);  // flèche bas
  m.onKey(65364);
  check(m.selected() == 2 && m.onKey(' ') == A::Level1, "menu : 2 x fleche bas + Espace -> niveau 1");
  m.open();
  m.onKey(65362);  // flèche haut depuis le premier : on boucle sur le dernier
  check(m.onKey(13) == A::Quit, "menu : fleche haut depuis le haut -> Quitter");
  m.open();
  check(m.onKey(27) == A::Resume, "menu : Echap -> reprendre");
  m.open();
  check(m.onKey('3') == A::Level3, "menu : touche 3 -> niveau 3");

  // Souris : un clic au centre du bouton "Recommencer".
  cv::Mat img(360, 640, CV_8UC3, cv::Scalar(30, 30, 30));
  m.open();
  m.draw(img, "PAUSE");
  cv::Rect r = m.layout(img.size())[1];
  cv::Point c = (r.tl() + r.br()) / 2;
  m.onMouse(cv::EVENT_MOUSEMOVE, c);
  check(m.selected() == 1, "menu : survol -> bouton selectionne");
  check(m.onMouse(cv::EVENT_LBUTTONUP, c) == A::Restart, "menu : clic sur 'Recommencer' -> recommencer");
  m.open();
  check(m.onMouse(cv::EVENT_LBUTTONUP, {2, 2}) == A::None && m.isOpen(), "menu : clic a cote -> rien");
  std::vector<cv::Rect> all = m.layout(img.size());
  bool inside = true;
  for (const cv::Rect& b : all) inside &= (b & cv::Rect(0, 0, img.cols, img.rows)) == b;
  check(inside, "menu : boutons dans l'image en 640x360");
  check(all[2].y == all[4].y && all[2].x < all[3].x && all[3].x < all[4].x && all[5].y > all[2].y &&
            all[5].y == all[7].y,
        "menu : niveaux 1-3 puis 4-6 sur deux lignes de 3 boutons");
  m.open();
  check(m.onKey('6') == A::Level6 && PauseMenu::levelOf(A::Level6) == 6 && PauseMenu::levelOf(A::Quit) == 0,
        "menu : touche 6 -> niveau 6");
  m.open();
  check(m.onKey('v') == A::ToggleWorld, "menu : touche v -> monde virtuel / realite augmentee");
  // Casque : le rayon de la main tremble, un clic juste à côté d'un bouton compte pour lui.
  m.open();
  const cv::Rect rr = all[1];
  check(m.onMouse(cv::EVENT_LBUTTONUP, {rr.x + rr.width / 2, rr.y + rr.height + 2}) == A::Restart,
        "menu : clic juste sous 'Recommencer' (entre deux boutons) -> recommencer");
}

void testFraming() {
  // Repères de cadrage : sens où ramener la feuille, consigne, et dessin.
  const cv::Size img(640, 480);
  auto quad = [](float x0, float y0, float x1, float y1) { return Quad{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; };
  const Framing ok = analyzeFraming(quad(200, 160, 440, 320), img);
  check(ok.known && ok.centered() && !ok.nearEdge && framingMessage(ok, true).empty(), "cadrage : feuille au centre -> rien a dire");
  const Framing left = analyzeFraming(quad(10, 160, 250, 320), img);
  check(left.nearEdge && left.push == cv::Point(1, 0) && !left.centered() &&
            framingMessage(left, true) == "Ramene la feuille vers la droite",
        "cadrage : feuille au bord gauche -> la ramener vers la droite");
  check(framingMessage(left, false) == "Feuille sortie a gauche : ramene-la", "cadrage : feuille perdue -> dit par ou elle est sortie");
  const Framing low = analyzeFraming(quad(200, 300, 440, 470), img);
  check(low.push == cv::Point(0, -1) && framingMessage(low, true) == "Ramene la feuille vers le haut",
        "cadrage : feuille en bas -> la remonter");
  const Framing big = analyzeFraming(quad(5, 60, 635, 420), img);
  check(big.tooClose && framingMessage(big, true) == "Eloigne un peu la feuille", "cadrage : feuille trop pres -> l'eloigner");
  check(framingMessage(Framing{}, false) == "Place la feuille dans le cadre", "cadrage : jamais vue -> la placer dans le cadre");
  cv::Mat before(img, CV_8UC3, cv::Scalar(40, 40, 40)), calm = before.clone(), warned = before.clone();
  drawFramingGuide(calm, ok, true, false, false, 0.0);
  drawFramingGuide(warned, left, true, false, true, 0.0);
  check(cv::norm(calm, before) == 0 && cv::norm(warned, before) > 0, "cadrage : rien par-dessus le jeu quand la feuille est bien placee");
}

void testWorldKey() {
  // Monde virtuel : hors du terrain l'image envoyée au casque est magenta, le terrain reste intact.
  const Game g;
  CameraParams cam;
  cam.K = cv::Mat_<double>({3, 3}, {500, 0, 320, 0, 500, 240, 0, 0, 1});
  cam.dist = cv::Mat::zeros(1, 5, CV_64F);
  const cv::Mat rvec = cv::Mat_<double>({3, 1}, {3.14159 * 0.9, 0, 0}), tvec = cv::Mat_<double>({3, 1}, {0, 0, 600});
  cv::Mat img(480, 640, CV_8UC3, cv::Scalar(90, 120, 60));
  GameRenderer::keyOutsidePlayArea(img, cam, rvec, tvec, g.sheet());
  std::vector<cv::Point2d> c;
  cv::projectPoints(std::vector<cv::Point3d>{{0, 0, 0}}, rvec, tvec, cam.K, cam.dist, c);
  const cv::Vec3b centre = img.at<cv::Vec3b>(cv::Point(c[0])), corner = img.at<cv::Vec3b>(2, 2);
  const cv::Scalar k = GameRenderer::keyColor();
  check(corner == cv::Vec3b(uchar(k[0]), uchar(k[1]), uchar(k[2])) && centre == cv::Vec3b(90, 120, 60),
        "monde virtuel : decor hors du terrain rendu transparent (magenta), terrain intact");
}

void testRecalibration() {
  {  // Compte à rebours : feuille perdue -> il repart de zéro (pas de calibration sur autre chose).
    Game g;
    run(g, 2.0, Vec2(0, 0));
    g.update(0.1, Vec2(0, 0), false);
    run(g, 2.0, Vec2(0, 0));
    const bool stillReady = g.phase() == GamePhase::Ready;
    run(g, 1.2, Vec2(0, 0));
    check(stillReady && g.phase() == GamePhase::Playing, "compte a rebours : feuille perdue -> il recommence a 3 s");
  }
  {  // Feuille retrouvée en jeu : tout se fige 2 s (recalibration), puis le jeu reprend.
    Game g;
    g.startLevel(noWalls());
    skipReady(g);
    g.holdForRecalibration();
    const Vec2 p0 = g.ball().pos;
    run(g, 1.5, Vec2(0, 600));
    const bool frozen = cv::norm(g.ball().pos - p0) < 1e-9 && g.calibrating();
    run(g, 1.0, Vec2(600, 0));
    check(frozen && !g.calibrating() && cv::norm(g.ball().pos - p0) > 5,
          "feuille retrouvee : jeu fige 2 s pour recalibrer, puis reprise");
    g.startLevel(1);
    g.holdForRecalibration();  // pendant le compte à rebours : rien de plus
    check(g.resumeIn() == 0 && g.calibrating(), "feuille retrouvee pendant le compte a rebours : pas de reprise en plus");
  }
  {  // Détection : une feuille blanche est acceptée, un rectangle avec du contenu (écran, tableau) non.
    cv::Mat img(480, 640, CV_8U, cv::Scalar(70));
    const Quad q = {{200, 120}, {460, 140}, {440, 330}, {190, 320}};
    std::vector<cv::Point> pts;
    for (const auto& p : q) pts.emplace_back(p);
    cv::Mat sheet = img.clone();
    cv::fillConvexPoly(sheet, pts, cv::Scalar(215));
    cv::Mat screen = img.clone();
    cv::fillConvexPoly(screen, pts, cv::Scalar(200));
    for (int i = 0; i < 12; ++i)  // contenu : bandes sombres
      cv::line(screen, {200, 140 + i * 15}, {450, 150 + i * 15}, cv::Scalar(20), 5);
    cv::Mat dark = img.clone();
    cv::fillConvexPoly(dark, pts, cv::Scalar(40));  // plus sombre que le décor
    check(SheetTracker::looksLikeBlankSheet(sheet, q) && !SheetTracker::looksLikeBlankSheet(screen, q) &&
              !SheetTracker::looksLikeBlankSheet(dark, q),
          "detection : feuille blanche acceptee, ecran ou rectangle sombre refuses");
  }
}

void testLevels() {
  const LevelConfig l3 = levelConfig(3), l4 = levelConfig(4), l5 = levelConfig(5), l6 = levelConfig(6);
  check(kLevelCount == 6 && l3.spikedChance > 0 && l3.fireballPeriod == 0 && l4.spikedChance > 0 &&
            l4.fireballPeriod > 0 && l4.larrySpeed == 0 && l5.fireballPeriod > 0 && l5.larrySpeed > 0 &&
            !l5.spikedBorders && l6.larrySpeed > 0 && l6.spikedBorders && !l4.spikedBorders,
        "niveaux : 3 pics, 4 + boules de feu, 5 + Larry se deplace, 6 + enceinte a pics");

  // Enceinte du niveau 6 : à pics partout sauf dans le coin refuge de départ.
  const Game g0;
  const std::vector<Wall> b6 = Game::makeBorders(g0.sheet(), g0.physics(), true);
  const Vec2 spawnCorner(-g0.sheet().width / 2, g0.sheet().height / 2);
  bool ok = true;
  for (const Wall& w : b6)
    for (double t : {0.05, 0.5, 0.95}) {
      const Vec2 q = w.a + t * (w.b - w.a);
      const bool safe = cv::norm(q - spawnCorner) < kSafeCornerRadius;
      ok = ok && w.outer && (safe ? w.type == WallType::Border : w.type == WallType::Spiked);
    }
  check(ok && b6.size() == 6, "niveau 6 : enceinte a pics, sauf autour du coin de depart");

  auto quiet = [](int level) {  // le niveau sans murs de Larry, barricades ni boules de feu
    LevelConfig c = levelConfig(level);
    c.buildPeriod = 1e9;
    c.reactRadius = 0;
    c.maxBarricades = 0;
    c.fireballPeriod = 0;
    return c;
  };
  {  // Niveau 6 : Bobby qui file contre le bord droit s'empale ; contre le haut du coin de départ, il rebondit.
    Game g;
    LevelConfig c = quiet(6);
    c.larrySpeed = 0;
    g.startLevel(c);
    skipReady(g);
    run(g, 1.0, Vec2(0, 600));  // vers le haut, dans le coin de départ
    const bool aliveAtSpawn = g.phase() == GamePhase::Playing;
    run(g, 4.0, Vec2(700, 0));  // vers la droite
    check(aliveAtSpawn && g.phase() == GamePhase::Lost && g.lostReason().find("pics") != std::string::npos,
          "niveau 6 : bord du coin de depart sans danger, bord a pics mortel");
  }
  {  // Niveau 5 : Larry s'éloigne de Bobby, et ses murs le suivent.
    Game g;
    LevelConfig c = quiet(5);
    c.buildPeriod = 1.0;
    g.startLevel(c);
    skipReady(g);
    run(g, 6.0, Vec2(0, 0));
    const Vec2 L = g.larryPosition();
    bool attached = !g.walls().empty();
    for (const Wall& w : g.walls())
      attached = attached && std::abs(cv::norm((w.a + w.b) * 0.5 - L) - g.physics().fortressRadius) < 1e-6;
    check(cv::norm(L) > 30 && cv::norm(L - g.ball().pos) > cv::norm(g.ball().pos) + 20 && attached,
          cv::format("niveau 5 : Larry se deplace loin de Bobby (%.0f, %.0f) avec ses %d murs", L[0], L[1],
                     int(g.walls().size())));
    // Larry déplacé (sans murs) : on l'écrase là où il est.
    Game k;
    k.startLevel(quiet(5));
    skipReady(k);
    run(k, 6.0, Vec2(0, 0));
    bool crushed = false;
    for (int i = 0; i < 300 && !crushed; ++i) {
      const Vec2 to = k.larryPosition() - k.ball().pos;
      run(k, 1.0 / 30, to / std::max(1e-9, cv::norm(to)) * 1500);
      crushed = k.phase() == GamePhase::LarryCrushed;
    }
    check(crushed && cv::norm(k.larryPosition()) > 30 && cv::norm(k.splats()[0].pos - k.larryPosition()) < 1e-9,
          "niveau 5 : Larry ecrase a sa nouvelle place (sang compris)");
  }
  {  // Larry va là où les joueurs ont du mal : un côté coûteux (appris) l'attire.
    PhysicsParams p;
    const cv::Size2d sheet(297, 210);
    Ball ball;
    ball.pos = Vec2(0, 80);
    const std::vector<Wall> borders = Game::makeBorders(sheet, p, false);
    LarryAI left(p, sheet), right(p, sheet);
    left.setRouteCost([](Vec2 q) { return q[0] < 0 ? 3.0 : 1.0; });
    right.setRouteCost([](Vec2 q) { return q[0] > 0 ? 3.0 : 1.0; });
    const Vec2 dl = left.chooseDestination(ball, {}, borders), dr = right.chooseDestination(ball, {}, borders);
    check(dl[0] < -20 && dr[0] > 20,
          cv::format("niveau 5 : Larry choisit le cote dur a atteindre d'apres les parties (%.0f / %.0f)", dl[0], dr[0]));
  }
}

void testMjpegParser() {
  const std::string a = std::string("\xFF\xD8") + "AAAA" + "\xFF\xD9";
  const std::string b = std::string("\xFF\xD8") + "BBBBBB" + "\xFF\xD9";
  std::string buf = "--frame\r\nContent-Type: image/jpeg\r\n\r\n" + a + "\r\n--frame\r\n\r\n" + b + "\r\n--fr";
  std::string got = MjpegPipe::extractLatestJpeg(buf);
  check(got == b, "flux MJPEG : deux images recues -> on garde la plus recente");
  buf += "ame\r\n\r\n" + std::string("\xFF\xD8") + "CC";
  got = MjpegPipe::extractLatestJpeg(buf);
  check(got.empty() && buf.rfind("\xFF\xD8", 0) == 0, "flux MJPEG : image incomplete -> gardee en attente");
  buf += std::string("CC") + "\xFF\xD9";
  got = MjpegPipe::extractLatestJpeg(buf);
  check(got == std::string("\xFF\xD8") + "CCCC" + "\xFF\xD9", "flux MJPEG : image completee au paquet suivant");

  // Vraie image encodée, coupée en petits morceaux comme sur le réseau.
  cv::Mat img(48, 64, CV_8UC3, cv::Scalar(10, 200, 30));
  std::vector<uchar> jpg;
  cv::imencode(".jpg", img, jpg);
  std::string stream = "--dcmjpeg\r\n\r\n" + std::string(jpg.begin(), jpg.end()) + "\r\n";
  std::string acc, last;
  for (size_t i = 0; i < stream.size(); i += 100) {
    acc += stream.substr(i, 100);
    std::string j = MjpegPipe::extractLatestJpeg(acc);
    if (!j.empty()) last = j;
  }
  cv::Mat back = cv::imdecode(std::vector<uchar>(last.begin(), last.end()), cv::IMREAD_COLOR);
  check(back.size() == img.size(), "flux MJPEG : image JPEG reconstituee depuis des morceaux");
}

}  // namespace

// ------------------------------------------------------------------ rendu OpenGL, réglages, erreurs

CameraParams testCamera(bool distorted) {
  CameraParams cam;
  cam.K = cv::Mat_<double>({3, 3}, {520, 0, 318.3, 0, 515, 243.7, 0, 0, 1});
  cam.dist = cv::Mat::zeros(1, 5, CV_64F);
  if (distorted) cam.dist = cv::Mat_<double>({1, 5}, {-0.21, 0.08, 0.0015, -0.001, -0.01});
  return cam;
}

void testGlMath() {
  // Matrices OpenCV -> OpenGL : un point projeté par uProj * uView (puis NDC -> pixel) tombe au
  // même endroit que cv::projectPoints, à une fraction de pixel près.
  const cv::Mat rvec = cv::Mat_<double>({3, 1}, {2.6, 0.3, -0.2}), tvec = cv::Mat_<double>({3, 1}, {20, -15, 520});
  const cv::Size size(640, 480);
  const std::vector<cv::Point3f> pts = {{0, 0, 0}, {148, 105, 0}, {-148, 105, 0}, {-100, -80, 40}, {60, -20, 13}};
  double worstPlain = 0, worstDist = 0;
  for (bool distorted : {false, true}) {
    const CameraParams cam = testCamera(distorted);
    std::vector<cv::Point2f> ref;
    cv::projectPoints(pts, rvec, tvec, cam.K, cam.dist, ref);
    const gl::Mat4 V = gl::viewFromPose(rvec, tvec), P = gl::projectionFromIntrinsics(cam.K, size, 10.f, 5000.f);
    for (size_t i = 0; i < pts.size(); ++i) {
      if (!distorted) {
        const cv::Vec4f c = P * V * cv::Vec4f(pts[i].x, pts[i].y, pts[i].z, 1.f);
        // NDC -> pixel OpenGL (coin bas gauche) -> pixel OpenCV (centre, y vers le bas).
        const float u = (c[0] / c[3] * 0.5f + 0.5f) * size.width - 0.5f;
        const float v = (0.5f - c[1] / c[3] * 0.5f) * size.height - 0.5f;
        worstPlain = std::max(worstPlain, double(cv::norm(cv::Point2f(u, v) - ref[i])));
        const float depth = c[2] / c[3];
        check(depth > -1.f && depth < 1.f, "matrices OpenGL : point devant la camera dans [near, far]");
      } else {
        const cv::Point2f p = gl::projectLikeShader(cam, V, size, pts[i]);
        worstDist = std::max(worstDist, double(cv::norm(p - ref[i])));
      }
    }
  }
  check(worstPlain < 0.05, cv::format("matrices OpenGL (K, Rodrigues, retournement y/z) = projectPoints (ecart %.3f px)", worstPlain));
  check(worstDist < 0.05, cv::format("projection des shaders avec distorsion = projectPoints (ecart %.3f px)", worstDist));
  // Rangement colonne par colonne = transposition.
  gl::Mat4 m = gl::Mat4::eye();
  m(0, 3) = 7.f;
  check(gl::toColumnMajor(m)[12] == 7.f && gl::toColumnMajor(m)[3] == 0.f, "matrices OpenGL : transposees (colonne par colonne)");
}

void testBobbyModel() {
  const Mesh m = Mesh::loadObj(std::string(config::kDefaultAssets) + "/bobby.obj");
  bool colored = !m.empty();
  for (const Mesh::Tri& t : m.tris) colored = colored && t.mat > 0;  // 0 : gris par defaut, .mtl absent
  check(colored, "modele de Bobby : charge, toutes ses faces ont une couleur du .mtl");
  check(std::abs(m.boundingRadius() - 1.07) < 0.05, "modele de Bobby : centre sur la boule, rayon ~1");
  check(Mesh::loadObj("/fichier/absent.obj").empty(), "modele absent -> maillage vide (boule texturee a la place)");
}

void testGlRender() {
  std::unique_ptr<gl::SceneRenderer> r;
  try {
    r = std::make_unique<gl::SceneRenderer>();
  } catch (const RenderError& e) {
    std::printf("[ -- ] rendu OpenGL indisponible ici, tests sautes : %s\n", e.what());
    return;
  }
  const CameraParams cam = testCamera(true);
  const cv::Mat rvec = cv::Mat_<double>({3, 1}, {2.9, 0.1, 0.05}), tvec = cv::Mat_<double>({3, 1}, {0, 0, 600});
  const cv::Scalar bg(140, 60, 150);  // violet : ne ressemble ni au ciel, ni à l'herbe, ni au bois
  const cv::Mat camera(480, 640, CV_8UC3, bg);
  // Cube rouge de 60 mm posé en (60, 40) sur la feuille.
  gl::DrawItem cube;
  cube.model = gl::translation(60, 40, 30) * gl::scaling(60, 60, 60);
  cube.color = cv::Vec3f(1, 0, 0);
  gl::FrameInput in;
  in.camera = camera;
  in.cam = &cam;
  in.rvec = rvec;
  in.tvec = tvec;
  cv::Mat out, out2;
  r->render(in, {cube}, nullptr, out);
  std::vector<cv::Point2f> c;
  cv::projectPoints(std::vector<cv::Point3f>{{60, 40, 60}, {-60, -40, 0}}, rvec, tvec, cam.K, cam.dist, c);
  const cv::Vec3b onCube = out.at<cv::Vec3b>(cv::Point(c[0])), mirror = out.at<cv::Vec3b>(cv::Point(c[1]));
  check(out.size() == camera.size() && onCube[2] > 100 && onCube[2] > 2 * onCube[1],
        "rendu OpenGL : cube rouge la ou projectPoints le place (lu par glReadPixels, a l'endroit)");
  check(cv::norm(cv::Vec3d(mirror) - cv::Vec3d(bg[0], bg[1], bg[2])) < 25, "rendu OpenGL : fond camera intact hors du cube");
  // Le même cube éclairé : la face du dessus et une face latérale n'ont pas la même teinte (Phong).
  r->render(in, {cube}, nullptr, out2);
  check(r->cameraTextureReallocations() == 1, "rendu OpenGL : texture camera reutilisee (glTexSubImage2D)");
  // Mode virtuel : le fond n'est plus l'image de la caméra.
  in.background = gl::Background::Virtual;
  r->render(in, {cube}, nullptr, out2);
  if (const char* dir = std::getenv("REVA_TEST_IMAGES")) {
    cv::imwrite(std::string(dir) + "/gl_ar.png", out);
    cv::imwrite(std::string(dir) + "/gl_vr.png", out2);
  }
  cv::Mat diff;
  cv::absdiff(out2, camera, diff);
  std::vector<cv::Mat> ch;
  cv::split(diff, ch);
  const cv::Mat maxDiff = cv::max(cv::max(ch[0], ch[1]), ch[2]);
  check(cv::countNonZero(maxDiff > 40) > 0.9 * double(maxDiff.total()),
        "rendu OpenGL : mode virtuel (ciel, prairie, table a la place de la camera)");
  // Ombre portée : le sol derrière le cube (à l'opposé de la lumière) est assombri sur la feuille,
  // le sol du côté de la lumière ne l'est pas.
  gl::SheetLayer layer{config::kSheetSize, cv::Mat(420, 594, CV_8UC4, cv::Scalar::all(0))};
  in.background = gl::Background::Camera;
  r->render(in, {cube}, &layer, out2);
  const cv::Vec3f away = -cv::normalize(r->lightPosition());
  const float k = 1.f / std::max(1e-3f, std::hypot(away[0], away[1]));
  const cv::Point3f behind(60 + away[0] * k * 70, 40 + away[1] * k * 70, 0), lit(60 - away[0] * k * 70, 40 - away[1] * k * 70, 0);
  cv::projectPoints(std::vector<cv::Point3f>{behind, lit}, rvec, tvec, cam.K, cam.dist, c);
  const cv::Vec3b shade = out2.at<cv::Vec3b>(cv::Point(c[0])), sunny = out2.at<cv::Vec3b>(cv::Point(c[1]));
  if (const char* dir = std::getenv("REVA_TEST_IMAGES")) {
    cv::Mat dbg = out2.clone();
    cv::circle(dbg, c[0], 4, {0, 255, 0});
    cv::circle(dbg, c[1], 4, {255, 255, 0});
    cv::imwrite(std::string(dir) + "/gl_shadow.png", dbg);
  }
  check(shade[2] < 0.7 * bg[2] && shade[2] > 0.2 * bg[2] && sunny[2] > 0.9 * bg[2],
        cv::format("rendu OpenGL : ombre portee du cube sur la feuille (%d dans l'ombre, %d au soleil, fond %d)", shade[2],
                   sunny[2], int(bg[2])));
}

void testSettings() {
  const std::string path = (std::filesystem::temp_directory_path() / "bobby_settings_test.yml").string();
  GameSettings s = GameSettings::fromPreset("nerveux");
  s.openGl = false;
  s.save(path);
  const GameSettings back = GameSettings::load(path);
  check(back.preset == "nerveux" && std::abs(back.sensitivity - 1.35) < 1e-9 && !back.openGl,
        "reglages : sauvegardes puis relus (prereglage, rendu)");
  const PhysicsParams base;
  check(std::abs(s.apply(base).gravity - base.gravity * 1.35) < 1e-9 && s.apply(base).damping < base.damping,
        "reglages : appliques a la physique (sensibilite, frottement)");
  check(GameSettings().next().preset == "nerveux" && GameSettings::fromPreset("nerveux").next().preset == "doux",
        "reglages : prereglage suivant (normal -> nerveux -> doux)");
  {
    std::FILE* f = std::fopen(path.c_str(), "w");
    std::fputs("%YAML:1.0\n---\npreset: normal\nsensitivity: 1.6\n", f);
    std::fclose(f);
  }
  check(GameSettings::load(path).preset == "perso", "reglages : valeurs modifiees a la main -> 'perso'");
  {
    std::FILE* f = std::fopen(path.c_str(), "w");
    std::fputs("%YAML:1.0\n---\npreset: normal\nsensitivity: 40\n", f);
    std::fclose(f);
  }
  bool thrown = false;
  try {
    GameSettings::load(path);
  } catch (const ConfigError&) {
    thrown = true;
  }
  check(thrown, "reglages : valeur hors limites -> ConfigError");
  thrown = false;
  try {
    loadCameraParams("/nexiste/pas.yaml");
  } catch (const CalibrationError& e) {
    thrown = std::string(e.what()).find("pas.yaml") != std::string::npos;
  }
  check(thrown, "calibration absente -> CalibrationError (avec le chemin)");
  PauseMenu m;
  m.open();
  check(m.onKey('g') == PauseMenu::Action::ToggleRenderer, "menu : touche g -> rendu OpenGL / OpenCV");
  m.open();
  check(m.onKey('e') == PauseMenu::Action::CyclePreset, "menu : touche e -> reglages suivants");
  m.open();
  check(m.onKey('q') == PauseMenu::Action::Quit, "menu : touche q -> quitter (toujours)");
}

int main() {
  testGlMath();
  testBobbyModel();
  testGlRender();
  testSettings();
  testFraming();
  testTilt();
  testHeadTilt();
  testLarryAI();
  testLearning();
  testPhysics();
  testBuilder();
  testGame();
  testEvents();
  testSounds();
  testMenu();
  testLevels();
  testRecalibration();
  testWorldKey();
  testMjpegParser();
  std::printf("%s (%d echec(s))\n", failures ? "ECHEC" : "Tous les tests passent", failures);
  return failures ? 1 : 0;
}

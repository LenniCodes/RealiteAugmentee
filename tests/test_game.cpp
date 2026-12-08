// Tests des règles du jeu, sans caméra ni affichage. Lancer : ctest (ou ./test_game).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include "audio/game_sounds.hpp"
#include "audio/sound.hpp"
#include "audio/synth.hpp"
#include "game/game.hpp"
#include "game/larry_builder.hpp"
#include "game/pause_menu.hpp"
#include "io/mjpeg_pipe.hpp"
#include "io/mjpeg_server.hpp"

#include <opencv2/imgcodecs.hpp>
#include "game/physics.hpp"
#include "game/tilt.hpp"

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
  cv::Mat r0 = (cv::Mat_<double>(3, 1) << 0.3, -0.2, 0.1);
  TiltGravity tilt;
  tilt.calibrate(r0);
  check(cv::norm(tilt.accel(r0, 1000)) < 1e-6, "inclinaison : pose de repos -> pas d'acceleration");

  // On abaisse le bord +X de la feuille de 10 degres : Bobby doit rouler vers +X.
  cv::Mat R0, Ry, R, r;
  cv::Rodrigues(r0, R0);
  double th = 10 * CV_PI / 180;
  Ry = (cv::Mat_<double>(3, 3) << std::cos(th), 0, std::sin(th), 0, 1, 0, -std::sin(th), 0, std::cos(th));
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
    const LevelConfig base = levelConfig(3);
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
  {  // Niveau 1 sans rien faire : un mur toutes les 10 s, 6 murs -> perdu.
    Game g;
    g.startLevel(1);
    skipReady(g);
    run(g, 10.5, Vec2(0, 0));
    check(g.walls().size() == 1, "niveau 1 : un mur au bout de 10 s");
    run(g, 50.0, Vec2(0, 0));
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
  {  // Niveau 3 : boules de feu. Bobby qui roule sans changer de direction finit touché.
    LevelConfig c = noWalls();
    c.fireballPeriod = 0.8;
    c.fireballSpeed = 200;
    Game g;
    g.startLevel(c);
    skipReady(g);
    bool thrown = false;
    for (int i = 0; i < 150 && g.phase() == GamePhase::Playing; ++i) {
      run(g, 1.0 / 30, Vec2(250, -120));
      for (const GameEvent& e : g.takeEvents()) thrown |= e.kind == GameEvent::Kind::FireballThrown;
    }
    check(thrown && g.phase() == GamePhase::Lost && g.lostReason().find("feu") != std::string::npos,
          "boules de feu : Larry vise la ou Bobby va -> touche, perdu");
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

int main() {
  testTilt();
  testHeadTilt();
  testLarryAI();
  testPhysics();
  testBuilder();
  testGame();
  testEvents();
  testSounds();
  testMenu();
  testMjpegParser();
  std::printf("%s (%d echec(s))\n", failures ? "ECHEC" : "Tous les tests passent", failures);
  return failures ? 1 : 0;
}

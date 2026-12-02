// Tests des règles du jeu, sans caméra ni affichage. Lancer : ctest (ou ./test_game).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#if CV_VERSION_MAJOR >= 5
#include <opencv2/3d.hpp>
#else
#include <opencv2/calib3d.hpp>
#endif

#include "game/game.hpp"
#include "game/larry_builder.hpp"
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
  {  // Evil Larry.
    LevelConfig c = noWalls();
    c.evilLarry = true;
    c.evilSpeed = 200;
    Game g;
    g.startLevel(c);
    skipReady(g);
    run(g, 2.0, Vec2(0, 0));  // moins que kLostTime : sinon le niveau a déjà recommencé
    check(g.phase() == GamePhase::Lost && g.lostReason().find("REVANCHE") != std::string::npos,
          "Evil Larry rattrape Bobby -> perdu");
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

}  // namespace

int main() {
  testTilt();
  testPhysics();
  testBuilder();
  testGame();
  std::printf("%s (%d echec(s))\n", failures ? "ECHEC" : "Tous les tests passent", failures);
  return failures ? 1 : 0;
}

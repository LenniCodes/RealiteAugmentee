#include "audio/synth.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace reva {

namespace {

constexpr double kTwoPi = 6.283185307179586;

/// Petit atelier de synthèse : on additionne des couches dans un tampon de durée fixe.
class Tape {
 public:
  explicit Tape(double seconds) : s_(size_t(seconds * kSampleRate), 0.0f) {}

  /// Sinus dont la fréquence suit `freq(t)` et l'amplitude `amp * exp(-decay * t)`.
  template <class F>
  void tone(F freq, double amp, double decay, double start = 0.0) {
    double phase = 0.0;
    for (size_t i = size_t(start * kSampleRate); i < s_.size(); ++i) {
      double t = double(i) / kSampleRate - start;
      phase += kTwoPi * freq(t) / kSampleRate;
      s_[i] += float(amp * std::exp(-decay * t) * std::sin(phase));
    }
  }
  void tone(double freq, double amp, double decay, double start = 0.0) {
    tone([freq](double) { return freq; }, amp, decay, start);
  }

  /// Bruit blanc passé dans un passe-bas à un pôle (`cutoff` Hz) : plus c'est bas, plus c'est sourd.
  void noise(double amp, double decay, double cutoff, double start = 0.0, unsigned seed = 1) {
    std::minstd_rand rng(seed);
    std::uniform_real_distribution<double> u(-1.0, 1.0);
    const double a = 1.0 - std::exp(-kTwoPi * cutoff / kSampleRate);
    double y = 0.0;
    for (size_t i = size_t(start * kSampleRate); i < s_.size(); ++i) {
      double t = double(i) / kSampleRate - start;
      y += a * (u(rng) - y);
      s_[i] += float(amp * std::exp(-decay * t) * y);
    }
  }

  /// Attaque de quelques ms (évite le "clic") et fondu final, puis normalisation à `peak`.
  std::vector<float> finish(double peak) {
    const size_t attack = std::min(s_.size(), size_t(0.002 * kSampleRate));
    const size_t fade = std::min(s_.size(), size_t(0.02 * kSampleRate));
    for (size_t i = 0; i < attack; ++i) s_[i] *= float(i) / attack;
    for (size_t i = 0; i < fade; ++i) s_[s_.size() - 1 - i] *= float(i) / fade;
    float m = 0.0f;
    for (float v : s_) m = std::max(m, std::abs(v));
    if (m > 0.0f)
      for (float& v : s_) v *= float(peak) / m;
    return std::move(s_);
  }

 private:
  std::vector<float> s_;
};

}  // namespace

std::vector<float> synthesize(Sfx s) {
  switch (s) {
    case Sfx::WallNormal: {  // brique : choc grave qui retombe + petit craquement
      Tape t(0.22);
      t.tone([](double x) { return 150.0 + 90.0 * std::exp(-40.0 * x); }, 1.0, 22.0);
      t.tone(330.0, 0.35, 45.0);
      t.noise(0.9, 60.0, 2500.0, 0.0, 7);
      return t.finish(0.9);
    }
    case Sfx::WallBorder: {  // enceinte : "pof" mat et court
      Tape t(0.14);
      t.tone([](double x) { return 95.0 + 40.0 * std::exp(-50.0 * x); }, 1.0, 32.0);
      t.noise(0.6, 70.0, 900.0, 0.0, 11);
      return t.finish(0.7);
    }
    case Sfx::WallBouncy: {  // trampoline : "boing" qui monte puis vibre
      Tape t(0.55);
      auto f = [](double x) {
        double sweep = 170.0 + 260.0 * (1.0 - std::exp(-30.0 * x));
        return sweep * (1.0 + 0.09 * std::sin(kTwoPi * 11.0 * x));
      };
      t.tone(f, 1.0, 5.5);
      t.tone([f](double x) { return 2.0 * f(x); }, 0.3, 8.0);
      t.noise(0.3, 90.0, 3000.0, 0.0, 3);
      return t.finish(0.85);
    }
    case Sfx::WallSpiked: {  // métal : partiels inharmoniques qui sonnent + attaque sèche
      Tape t(0.7);
      t.tone(523.0, 0.8, 7.0);
      t.tone(1307.0, 0.55, 10.0);
      t.tone(2091.0, 0.4, 14.0);
      t.tone(2963.0, 0.3, 20.0);
      t.tone(4210.0, 0.2, 30.0);
      t.noise(1.0, 80.0, 7000.0, 0.0, 5);
      return t.finish(0.9);
    }
    case Sfx::LarryBump: {  // Larry couine : "pouic" aigu qui monte
      Tape t(0.16);
      auto f = [](double x) { return 850.0 + 2600.0 * x; };
      t.tone(f, 1.0, 14.0);
      t.tone([f](double x) { return 3.0 * f(x); }, 0.25, 18.0);
      return t.finish(0.6);
    }
    case Sfx::LarryCrushed: {  // "splatch" : bruit mouillé qui s'assourdit + coup grave
      Tape t(0.6);
      t.noise(1.0, 6.0, 1800.0, 0.0, 13);
      t.noise(0.7, 9.0, 400.0, 0.03, 17);
      t.tone([](double x) { return 70.0 + 60.0 * std::exp(-25.0 * x); }, 0.9, 12.0);
      return t.finish(0.95);
    }
    case Sfx::WallBuilt: {  // Larry pose une brique : deux "tok" rapides
      Tape t(0.2);
      t.tone(620.0, 0.8, 55.0);
      t.noise(0.5, 120.0, 4000.0, 0.0, 19);
      t.tone(480.0, 0.7, 55.0, 0.07);
      t.noise(0.4, 120.0, 4000.0, 0.07, 23);
      return t.finish(0.55);
    }
    case Sfx::Fireball: {  // "fwoosh" : souffle qui gonfle puis s'éloigne + grondement
      Tape t(0.6);
      t.noise(1.0, 4.0, 1200.0, 0.0, 29);
      t.noise(0.5, 7.0, 300.0, 0.0, 31);
      t.tone([](double x) { return 90.0 + 50.0 * x; }, 0.4, 5.0);
      std::vector<float> s = t.finish(0.8);
      const size_t rise = size_t(0.12 * kSampleRate);  // le souffle monte au lieu de claquer
      for (size_t i = 0; i < rise && i < s.size(); ++i) s[i] *= float(i) / rise;
      return s;
    }
    case Sfx::FireballOut: {  // "pschhh" : grésillement aigu qui s'éteint
      Tape t(0.45);
      t.noise(1.0, 7.0, 6000.0, 0.0, 37);
      t.noise(0.4, 12.0, 700.0, 0.0, 41);
      return t.finish(0.6);
    }
  }
  return {};
}

}  // namespace reva

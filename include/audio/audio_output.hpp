#ifndef AUDIO_AUDIO_OUTPUT_HPP
#define AUDIO_AUDIO_OUTPUT_HPP

#include "audio/sound.hpp"

#include <memory>

namespace reva {

/// Sortie son : mélange les sons joués en même temps. Le jeu ne connaît que cette interface.
class AudioOutput {
 public:
  virtual ~AudioOutput() = default;
  /// Lance `s` à volume `gain` (0..1), par-dessus les sons déjà en cours.
  virtual void play(const Sound& s, float gain = 1.0f) = 0;
  /// Coupe tous les sons en cours.
  virtual void stopAll() = 0;
  /// La carte son est ouverte (sinon play() ne fait rien).
  virtual bool available() const = 0;
  /// Annonce un son qui sera joué plus tard (une sortie distante peut l'envoyer à l'avance).
  virtual void preload(const Sound&) {}
};

/// Joue sur deux sorties à la fois (ex. haut-parleurs du PC et casque).
class TeeAudioOutput : public AudioOutput {
 public:
  TeeAudioOutput(AudioOutput& a, AudioOutput& b) : a_(a), b_(b) {}
  void play(const Sound& s, float gain) override {
    a_.play(s, gain);
    b_.play(s, gain);
  }
  void stopAll() override {
    a_.stopAll();
    b_.stopAll();
  }
  bool available() const override { return a_.available() || b_.available(); }
  void preload(const Sound& s) override {
    a_.preload(s);
    b_.preload(s);
  }

 private:
  AudioOutput& a_;
  AudioOutput& b_;
};

/// Sortie muette : quand il n'y a pas de carte son, ou avec --mute.
class NullAudioOutput : public AudioOutput {
 public:
  void play(const Sound&, float) override {}
  void stopAll() override {}
  bool available() const override { return false; }
};

/// Ouvre la carte son (SDL2 si le projet a été compilé avec), sinon une sortie muette.
/// Sous WSL, le son passe par le serveur PulseAudio de WSLg jusqu'aux haut-parleurs Windows.
std::unique_ptr<AudioOutput> openAudioOutput();

}  // namespace reva

#endif

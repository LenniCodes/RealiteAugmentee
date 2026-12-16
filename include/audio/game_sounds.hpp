#ifndef AUDIO_GAME_SOUNDS_HPP
#define AUDIO_GAME_SOUNDS_HPP

#include "audio/audio_output.hpp"
#include "audio/sound.hpp"
#include "game/game.hpp"

#include <array>
#include <deque>
#include <map>
#include <string>
#include <vector>

namespace reva {

/// Fait entendre la partie : un bruit par choc selon le matériau du mur, et des répliques
/// (voicelines) de Bobby et Larry.
///
/// Fichiers lus dans `dir` (tous facultatifs) :
///   wall_normal.wav, wall_border.wav, wall_bouncy.wav, wall_spiked.wav,
///   larry_bump.wav, larry_crushed.wav, wall_built.wav   -> sinon bruitage synthétisé
///   voice_<nom>.wav, ou voice_<nom>_bobby.wav puis voice_<nom>_larry.wav (dialogue joué à la suite),
///   pour <nom> = level1, level2, level3 (début du niveau), crushed (Larry écrasé),
///   lost (défaite)                                            -> sinon silence
/// À la fin du dernier niveau, pas de réplique de victoire : la réplique « Larry écrasé » suffit.
///
/// Les répliques passent l'une après l'autre (jamais deux voix en même temps) ;
/// le silence au début et à la fin des enregistrements est retiré, et leur volume égalisé.
class GameSounds {
 public:
  GameSounds(AudioOutput& out, const std::string& dir);

  /// Joue les sons correspondant aux événements. À appeler à chaque image (même sans événement) :
  /// `now` (horloge du jeu, s) fait avancer la file des répliques et évite qu'un même bruit se
  /// répète en rafale quand Bobby frotte contre un mur.
  void handle(const std::vector<GameEvent>& events, double now);

  /// Son choisi pour un choc contre ce matériau.
  static Sfx sfxForWall(WallType t);
  /// Volume d'un choc : plus Bobby arrive vite, plus c'est fort.
  static float hitGain(double impactSpeed);

  int voiceCount() const { return int(voices_.size()); }  ///< répliques trouvées
  /// Réplique prête pour `name` (ex. "level1"), ou nullptr.
  Sound voice(const std::string& name) const;

  static constexpr double kRepeatGap = 0.07;   ///< délai min entre deux fois le même bruitage (s)
  static constexpr double kDialogueGap = 0.3;  ///< silence entre la phrase de Bobby et celle de Larry (s)
  static constexpr double kVoiceGap = 0.2;     ///< silence entre deux répliques de la file (s)

 private:
  void playSfx(Sfx s, float gain, double now);
  void queueVoice(const std::string& name);

  AudioOutput& out_;
  std::array<Sound, kSfxCount> sfx_;
  std::array<double, kSfxCount> lastPlayed_;
  std::map<std::string, Sound> voices_;
  std::deque<Sound> voiceQueue_;
  double voiceBusyUntil_ = -1e9;
};

}  // namespace reva

#endif

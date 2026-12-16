#include "audio/game_sounds.hpp"

#include "audio/synth.hpp"

#include <algorithm>

namespace reva {

namespace {

/// Prépare un enregistrement : sans blancs autour, volume égalisé.
std::vector<float> prepareVoice(const Sound& s) {
  // Volume d'abord : le seuil de silence devient relatif au pic, même pour un enregistrement faible.
  std::vector<float> v = *s;
  normalizePeak(v);
  return trimSilence(v);
}

/// voice_<name>.wav, ou le dialogue voice_<name>_bobby.wav + voice_<name>_larry.wav.
Sound loadVoice(const std::string& base, const std::string& name) {
  if (Sound single = loadWav(base + "voice_" + name + ".wav")) {
    return std::make_shared<const std::vector<float>>(prepareVoice(single));
  }
  Sound bobby = loadWav(base + "voice_" + name + "_bobby.wav");
  Sound larry = loadWav(base + "voice_" + name + "_larry.wav");
  if (!bobby && !larry) return nullptr;
  std::vector<float> out;
  if (bobby) out = prepareVoice(bobby);
  if (larry) {
    if (!out.empty()) out.insert(out.end(), size_t(GameSounds::kDialogueGap * kSampleRate), 0.0f);
    std::vector<float> l = prepareVoice(larry);
    out.insert(out.end(), l.begin(), l.end());
  }
  return out.empty() ? nullptr : std::make_shared<const std::vector<float>>(std::move(out));
}

}  // namespace

GameSounds::GameSounds(AudioOutput& out, const std::string& dir) : out_(out) {
  const std::string base = dir.empty() ? "" : dir + "/";
  for (int i = 0; i < kSfxCount; ++i) {
    Sfx s = Sfx(i);
    Sound file = loadWav(base + sfxFileName(s));
    sfx_[i] = file ? file : std::make_shared<const std::vector<float>>(synthesize(s));
    lastPlayed_[i] = -1e9;
  }
  for (std::string name : {"level1", "level2", "level3", "crushed", "lost"}) {
    if (Sound v = loadVoice(base, name)) voices_[name] = v;
  }
  for (const Sound& s : sfx_) out_.preload(s);
  for (const auto& v : voices_) out_.preload(v.second);
}

Sound GameSounds::voice(const std::string& name) const {
  auto it = voices_.find(name);
  return it == voices_.end() ? nullptr : it->second;
}

Sfx GameSounds::sfxForWall(WallType t) {
  switch (t) {
    case WallType::Bouncy: return Sfx::WallBouncy;
    case WallType::Spiked: return Sfx::WallSpiked;
    case WallType::Border: return Sfx::WallBorder;
    case WallType::Normal: break;
  }
  return Sfx::WallNormal;
}

float GameSounds::hitGain(double impactSpeed) {
  // 30 mm/s (choc le plus léger) -> 0.25 ; 300 mm/s et plus -> plein volume.
  return float(std::clamp(impactSpeed / 300.0, 0.25, 1.0));
}

void GameSounds::playSfx(Sfx s, float gain, double now) {
  const int i = int(s);
  if (now - lastPlayed_[i] < kRepeatGap) return;
  lastPlayed_[i] = now;
  out_.play(sfx_[i], gain);
}

void GameSounds::queueVoice(const std::string& name) {
  Sound v = voice(name);
  if (!v) return;
  if (voiceQueue_.size() >= 2) voiceQueue_.pop_front();  // on enchaîne vite les niveaux : pas de retard qui s'accumule
  voiceQueue_.push_back(v);
}

void GameSounds::handle(const std::vector<GameEvent>& events, double now) {
  using K = GameEvent::Kind;
  for (const GameEvent& e : events) {
    switch (e.kind) {
      case K::LevelStart:
        // Réplique à chaque nouveau niveau ; pas quand on recommence le même (voice_lost l'a déjà dit).
        if (!e.retry) queueVoice("level" + std::to_string(e.level));
        break;
      case K::WallHit:
        playSfx(sfxForWall(e.wall), hitGain(e.strength), now);
        break;
      case K::LarryBump:
        playSfx(Sfx::LarryBump, hitGain(e.strength), now);
        break;
      case K::WallBuilt:
        playSfx(Sfx::WallBuilt, 0.8f, now);
        break;
      case K::FireballThrown:
        playSfx(Sfx::Fireball, 0.9f, now);
        break;
      case K::FireballOut:
        playSfx(Sfx::FireballOut, 0.7f, now);
        break;
      case K::LarryCrushed:
        playSfx(Sfx::LarryCrushed, 1.0f, now);
        queueVoice("crushed");
        break;
      case K::Lost:
        queueVoice("lost");
        break;
      case K::Victory:  // pas de réplique : celle de Larry écrasé vient d'être dite
        break;
    }
  }
  // Une seule voix à la fois : la suivante attend la fin de la précédente.
  if (!voiceQueue_.empty() && now >= voiceBusyUntil_) {
    Sound v = voiceQueue_.front();
    voiceQueue_.pop_front();
    out_.play(v, 1.0f);
    voiceBusyUntil_ = now + double(v->size()) / kSampleRate + kVoiceGap;
  }
}

}  // namespace reva

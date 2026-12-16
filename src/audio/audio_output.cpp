#include "audio/audio_output.hpp"

#include <iostream>

#ifdef REVA_HAVE_SDL2

#include <SDL2/SDL.h>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

namespace reva {

namespace {

/// Mixeur SDL2 : le callback audio additionne toutes les voix en cours.
class SdlAudioOutput : public AudioOutput {
 public:
  static constexpr size_t kMaxVoices = 24;

  SdlAudioOutput() {
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
      std::cerr << "Son : SDL_Init a echoue (" << SDL_GetError() << ")\n";
      return;
    }
    SDL_AudioSpec want{}, got{};
    want.freq = kSampleRate;
    want.format = AUDIO_F32SYS;
    want.channels = 1;
    want.samples = 512;  // ~12 ms : le choc s'entend au moment où Bobby touche le mur
    want.callback = &SdlAudioOutput::callback;
    want.userdata = this;
    dev_ = SDL_OpenAudioDevice(nullptr, 0, &want, &got, 0);
    if (!dev_) {
      std::cerr << "Son : pas de sortie audio (" << SDL_GetError() << ")\n";
      SDL_QuitSubSystem(SDL_INIT_AUDIO);
      return;
    }
    SDL_PauseAudioDevice(dev_, 0);
  }

  ~SdlAudioOutput() override {
    if (dev_) {
      SDL_CloseAudioDevice(dev_);
      SDL_QuitSubSystem(SDL_INIT_AUDIO);
    }
  }

  void play(const Sound& s, float gain) override {
    if (!dev_ || !s || s->empty()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (voices_.size() >= kMaxVoices) voices_.erase(voices_.begin());  // la plus ancienne laisse sa place
    voices_.push_back({s, 0, gain});
  }

  void stopAll() override {
    std::lock_guard<std::mutex> lock(mutex_);
    voices_.clear();
  }

  bool available() const override { return dev_ != 0; }

 private:
  struct Voice {
    Sound sound;
    size_t pos;
    float gain;
  };

  static void callback(void* user, Uint8* stream, int len) {
    auto* self = static_cast<SdlAudioOutput*>(user);
    float* out = reinterpret_cast<float*>(stream);
    const size_t n = size_t(len) / sizeof(float);
    std::fill(out, out + n, 0.0f);
    std::lock_guard<std::mutex> lock(self->mutex_);
    for (Voice& v : self->voices_) {
      const std::vector<float>& s = *v.sound;
      const size_t count = std::min(n, s.size() - v.pos);
      for (size_t i = 0; i < count; ++i) out[i] += v.gain * s[v.pos + i];
      v.pos += count;
    }
    self->voices_.erase(std::remove_if(self->voices_.begin(), self->voices_.end(),
                                       [](const Voice& v) { return v.pos >= v.sound->size(); }),
                        self->voices_.end());
    // Plusieurs sons forts en même temps : on adoucit au lieu de saturer.
    for (size_t i = 0; i < n; ++i) out[i] = std::tanh(0.9f * out[i]);
  }

  SDL_AudioDeviceID dev_ = 0;
  std::mutex mutex_;
  std::vector<Voice> voices_;
};

}  // namespace

std::unique_ptr<AudioOutput> openAudioOutput() {
  auto out = std::make_unique<SdlAudioOutput>();
  if (out->available()) return out;
  return std::make_unique<NullAudioOutput>();
}

#else

std::unique_ptr<AudioOutput> openAudioOutput() {
  std::cerr << "Son : projet compile sans SDL2 (sudo apt install libsdl2-dev), jeu muet\n";
  return std::make_unique<NullAudioOutput>();
}

#endif

}  // namespace reva

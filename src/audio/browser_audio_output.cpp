#include "audio/browser_audio_output.hpp"

#include <cstdio>

namespace reva {

int BrowserAudioOutput::idFor(const Sound& s) {
  if (!s) return -1;
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = ids_.find(s.get());
  if (it != ids_.end()) return it->second;
  const int id = int(ids_.size());
  ids_[s.get()] = id;
  server_.setFile("sound/" + std::to_string(id) + ".wav", "audio/wav", encodeWav(*s));
  // Liste des sons pour que la page les charge tous dès l'ouverture (pas de retard au premier choc).
  list_ += (id ? "," : "") + std::to_string(id);
  const std::string json = list_ + "]";
  server_.setFile("sounds.json", "application/json", std::vector<unsigned char>(json.begin(), json.end()));
  return id;
}

void BrowserAudioOutput::play(const Sound& s, float gain) {
  const int id = idFor(s);
  if (id < 0) return;
  char msg[48];
  std::snprintf(msg, sizeof(msg), "play %d %.2f", id, double(gain));
  server_.sendEvent(msg);
}

}  // namespace reva

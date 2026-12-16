#ifndef AUDIO_BROWSER_AUDIO_OUTPUT_HPP
#define AUDIO_BROWSER_AUDIO_OUTPUT_HPP

#include "audio/audio_output.hpp"
#include "io/mjpeg_server.hpp"

#include <map>
#include <mutex>

namespace reva {

/// Sortie son jouée par la page web du jeu (dans le casque) : chaque son est déposé sur le
/// serveur en .wav (/sound/<id>.wav, liste dans /sounds.json), puis la page reçoit sur /events
/// "play <id> <volume>" ou "stop" et le joue elle-même. Le son sort donc des haut-parleurs du casque.
class BrowserAudioOutput : public AudioOutput {
 public:
  explicit BrowserAudioOutput(MjpegServer& server) : server_(server) {}

  void preload(const Sound& s) override { idFor(s); }
  void play(const Sound& s, float gain) override;
  void stopAll() override { server_.sendEvent("stop"); }
  bool available() const override { return true; }

 private:
  int idFor(const Sound& s);  ///< numéro du son, déposé sur le serveur la première fois

  MjpegServer& server_;
  std::mutex mutex_;
  std::map<const void*, int> ids_;
  std::string list_ = "[";
};

}  // namespace reva

#endif

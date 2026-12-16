#ifndef IO_MJPEG_PIPE_HPP
#define IO_MJPEG_PIPE_HPP

#include <opencv2/core.hpp>

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

namespace reva {

/// Lit un flux MJPEG sur la sortie d'une commande (ex. `curl.exe -s -N http://127.0.0.1:4747/video`).
/// Sert quand OpenCV ne peut pas joindre le flux lui-même : sous WSL2, le localhost de Windows
/// (où `adb forward` ouvre le port du casque) n'est pas celui de Linux, mais Linux peut lancer
/// curl.exe de Windows et lire ce qu'il reçoit.
/// Les images sont décodées dans un thread : read() rend toujours la plus récente (pas de retard
/// qui s'accumule si le jeu est plus lent que la caméra).
class MjpegPipe {
 public:
  ~MjpegPipe();
  bool open(const std::string& command);
  void close();
  /// Attend une image plus récente que la précédente (au plus `timeoutMs`). Faux si le flux est coupé.
  bool read(cv::Mat& frame, int timeoutMs = 8000);
  cv::Size size() const;

  /// Extrait les images JPEG complètes de `buf` (marqueurs FFD8 ... FFD9), retire du tampon ce qui
  /// a été lu et renvoie la dernière image complète (vide s'il n'y en a pas).
  static std::string extractLatestJpeg(std::string& buf);

 private:
  void loop();

  int fd_ = -1;
  int pid_ = -1;
  std::thread thread_;
  std::atomic<bool> running_{false};
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  cv::Mat latest_;
  unsigned long id_ = 0, readId_ = 0;
};

}  // namespace reva

#endif

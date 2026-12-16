#ifndef IO_MJPEG_SERVER_HPP
#define IO_MJPEG_SERVER_HPP

#include <opencv2/core.hpp>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace reva {

/// Petit serveur HTTP du jeu, pour le jouer depuis un navigateur (celui du casque, avec
/// `adb reverse tcp:PORT tcp:PORT` puis http://localhost:PORT) :
///   /stream     images du jeu en direct (MJPEG)
///   /events     événements en direct (Server-Sent Events), ex. les sons à jouer
///   /pose       orientation de la tête (page -> jeu)
///   /cmd        commande de la page (gestes du joueur), ex. /cmd?c=restart
///   /frame      image de la caméra du casque (page -> jeu, POST d'un JPEG)
///   /<nom>      fichiers déposés avec setFile() ; "/" sert "index.html"
class MjpegServer {
 public:
  explicit MjpegServer(int port, int jpegQuality = 80);
  ~MjpegServer();
  MjpegServer(const MjpegServer&) = delete;
  MjpegServer& operator=(const MjpegServer&) = delete;

  /// Ouvre le port. Faux si déjà pris.
  bool start();
  /// Envoie une nouvelle image à tous les spectateurs (encodage JPEG ici, envoi dans leurs threads).
  void publish(const cv::Mat& bgr);
  /// Rend un fichier disponible à l'adresse /<name>.
  void setFile(const std::string& name, const std::string& contentType, std::vector<unsigned char> data);
  /// Envoie une ligne de texte à toutes les pages abonnées à /events.
  void sendEvent(const std::string& text);

  int port() const { return port_; }
  int clients() const { return clients_; }

  /// Orientation de la tête envoyée par la page (/pose?q=x,y,z,w : quaternion WebXR, repère
  /// 'local' à Y vertical), telle qu'elle était il y a `delay` secondes. Faux si la page n'en a
  /// pas envoyé récemment.
  bool headOrientation(double delay, cv::Vec4d& q) const;
  /// Enregistre une orientation (fait par /pose ; public pour les tests).
  void pushHeadOrientation(const cv::Vec4d& q);

  /// Commandes envoyées par la page (/cmd?c=<mot>, ex. "restart"), depuis le dernier appel.
  std::vector<std::string> takeCommands();
  /// Ajoute une commande (fait par /cmd ; public pour les tests). Lettres, chiffres et _ seulement.
  void pushCommand(const std::string& c);
  /// Commande avec un point de l'image, ex. "click_120_45" : vrai si `cmd` = `verb`_X_Y.
  static bool parsePointCommand(const std::string& cmd, const std::string& verb, cv::Point& p);

  /// Image de la caméra du casque envoyée par la page (POST /frame, corps = JPEG) : attend la
  /// prochaine (au plus `timeout` s) et la décode. Les images arrivées entre deux appels sont
  /// sautées : on prend toujours la plus récente. Faux si rien n'est arrivé à temps.
  bool waitCameraFrame(cv::Mat& bgr, double timeout);
  /// Enregistre une image JPEG de la caméra (fait par /frame ; public pour les tests).
  void pushCameraJpeg(std::vector<unsigned char> jpeg);
  /// Longueur du corps annoncée dans les en-têtes HTTP (Content-Length, sans tenir compte de la casse).
  static bool parseContentLength(const std::string& headers, size_t& length);

 private:
  struct File {
    std::string type;
    std::shared_ptr<const std::vector<unsigned char>> data;
  };
  struct Worker {
    std::thread thread;
    std::shared_ptr<std::atomic<bool>> done;
  };
  void acceptLoop();
  void serve(int fd);
  void receiveFrame(int fd, const std::string& received);
  void serveStream(int fd);
  void serveEvents(int fd);

  int port_, quality_;
  int listenFd_ = -1;
  std::atomic<bool> running_{false};
  std::atomic<int> clients_{0};
  std::thread acceptThread_;
  std::vector<Worker> workers_;  ///< une connexion chacun ; ceux qui ont fini sont rejoints au fur et à mesure
  std::mutex workersMutex_;

  std::mutex frameMutex_;
  std::condition_variable frameCv_;
  std::shared_ptr<const std::vector<uchar>> jpeg_;
  unsigned long frameId_ = 0;

  std::mutex filesMutex_;
  std::map<std::string, File> files_;

  mutable std::mutex poseMutex_;
  std::deque<std::pair<double, cv::Vec4d>> poses_;  ///< (instant en s, quaternion), 2 s d'historique

  std::mutex commandsMutex_;
  std::vector<std::string> commands_;

  std::mutex cameraMutex_;
  std::condition_variable cameraCv_;
  std::vector<unsigned char> cameraJpeg_;
  unsigned long cameraId_ = 0, cameraTaken_ = 0;

  std::mutex eventsMutex_;
  std::condition_variable eventsCv_;
  std::deque<std::string> events_;
  unsigned long eventsEnd_ = 0;  ///< numéro de l'événement suivant (events_ garde les derniers)
};

}  // namespace reva

#endif

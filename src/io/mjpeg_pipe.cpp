#include "io/mjpeg_pipe.hpp"

#include <opencv2/imgcodecs.hpp>

#include <signal.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <vector>

namespace reva {

MjpegPipe::~MjpegPipe() { close(); }

bool MjpegPipe::open(const std::string& command) {
  close();
  int p[2];
  if (::pipe(p) != 0) return false;
  pid_ = ::fork();
  if (pid_ < 0) {
    ::close(p[0]);
    ::close(p[1]);
    return false;
  }
  if (pid_ == 0) {  // enfant : la commande écrit le flux dans le tuyau
    ::setpgid(0, 0);  // son propre groupe : close() arrête aussi ce qu'elle a lancé
    ::dup2(p[1], STDOUT_FILENO);
    ::close(p[0]);
    ::close(p[1]);
    ::execl("/bin/sh", "sh", "-c", command.c_str(), static_cast<char*>(nullptr));
    ::_exit(127);
  }
  ::close(p[1]);
  fd_ = p[0];
  running_ = true;
  thread_ = std::thread(&MjpegPipe::loop, this);
  return true;
}

void MjpegPipe::close() {
  running_ = false;
  if (pid_ > 0) {
    ::kill(-pid_, SIGTERM);
    ::kill(pid_, SIGTERM);
  }
  if (thread_.joinable()) thread_.join();  // la commande arrêtée, read() du thread rend 0
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  if (pid_ > 0) {
    ::waitpid(pid_, nullptr, 0);
    pid_ = -1;
  }
  cv_.notify_all();
}

std::string MjpegPipe::extractLatestJpeg(std::string& buf) {
  std::string latest;
  size_t pos = 0;
  while (true) {
    size_t soi = buf.find("\xFF\xD8", pos);
    if (soi == std::string::npos) {
      // Rien de commencé : on ne garde que le dernier octet (un FF peut être la moitié d'un marqueur).
      buf.erase(0, buf.empty() ? 0 : buf.size() - 1);
      return latest;
    }
    size_t eoi = buf.find("\xFF\xD9", soi + 2);
    if (eoi == std::string::npos) {
      buf.erase(0, soi);  // image en cours de réception : on la garde
      return latest;
    }
    latest = buf.substr(soi, eoi + 2 - soi);
    pos = eoi + 2;
  }
}

void MjpegPipe::loop() {
  std::string buf;
  std::vector<char> chunk(1 << 16);
  while (running_) {
    ssize_t n = ::read(fd_, chunk.data(), chunk.size());
    if (n <= 0) break;  // commande terminée ou tuyau fermé
    buf.append(chunk.data(), size_t(n));
    if (buf.size() > (32u << 20)) buf.clear();  // flux illisible : on repart de zéro
    std::string jpeg = extractLatestJpeg(buf);
    if (jpeg.empty()) continue;
    cv::Mat img = cv::imdecode(std::vector<uchar>(jpeg.begin(), jpeg.end()), cv::IMREAD_COLOR);
    if (img.empty()) continue;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_ = img;
      id_++;
    }
    cv_.notify_all();
  }
  running_ = false;
  cv_.notify_all();
}

bool MjpegPipe::read(cv::Mat& frame, int timeoutMs) {
  std::unique_lock<std::mutex> lock(mutex_);
  cv_.wait_for(lock, std::chrono::milliseconds(timeoutMs), [&] { return id_ != readId_ || !running_; });
  if (id_ == readId_) return false;
  readId_ = id_;
  frame = latest_.clone();
  return true;
}

cv::Size MjpegPipe::size() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_.size();
}

}  // namespace reva

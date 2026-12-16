#include "io/mjpeg_server.hpp"

#include <opencv2/imgcodecs.hpp>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>

#ifndef MSG_NOSIGNAL  // macOS : SO_NOSIGPIPE à la place (voir acceptLoop)
#define MSG_NOSIGNAL 0
#endif

namespace reva {

namespace {

/// Page de secours si aucune page n'a été déposée : le flux seul.
const char* kFallbackPage = R"(<!DOCTYPE html><html><head><meta charset="utf-8"><title>Bobby</title>
<style>html,body{margin:0;height:100%;background:#000}img{width:100%;height:100%;object-fit:contain}</style>
</head><body><img src="/stream"></body></html>)";

bool sendAll(int fd, const void* data, size_t len) {
  const char* p = static_cast<const char*>(data);
  while (len > 0) {
    ssize_t n = ::send(fd, p, len, MSG_NOSIGNAL);
    if (n <= 0) return false;
    p += n;
    len -= size_t(n);
  }
  return true;
}

bool sendStr(int fd, const std::string& s) { return sendAll(fd, s.data(), s.size()); }

constexpr size_t kMaxEvents = 64;

}  // namespace

MjpegServer::MjpegServer(int port, int jpegQuality) : port_(port), quality_(jpegQuality) {}

MjpegServer::~MjpegServer() {
  running_ = false;
  frameCv_.notify_all();
  eventsCv_.notify_all();
  cameraCv_.notify_all();
  if (acceptThread_.joinable()) acceptThread_.join();
  if (listenFd_ >= 0) ::close(listenFd_);
  std::lock_guard<std::mutex> lock(workersMutex_);
  for (Worker& w : workers_)
    if (w.thread.joinable()) w.thread.join();
}

bool MjpegServer::start() {
  listenFd_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listenFd_ < 0) return false;
  int yes = 1;
  ::setsockopt(listenFd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  // Cette machine seulement : le casque passe par le câble USB (adb reverse), et la caméra du joueur
  // ne doit pas être visible sur le réseau local. Évite aussi la question du pare-feu de macOS.
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(uint16_t(port_));
  if (::bind(listenFd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || ::listen(listenFd_, 16) != 0) {
    std::cerr << "Diffusion : port " << port_ << " indisponible (" << std::strerror(errno) << ")\n";
    ::close(listenFd_);
    listenFd_ = -1;
    return false;
  }
  running_ = true;
  acceptThread_ = std::thread(&MjpegServer::acceptLoop, this);
  return true;
}

void MjpegServer::publish(const cv::Mat& bgr) {
  if (!running_ || clients_ == 0) return;  // personne ne regarde : on n'encode pas
  auto buf = std::make_shared<std::vector<uchar>>();
  cv::imencode(".jpg", bgr, *buf, {cv::IMWRITE_JPEG_QUALITY, quality_});
  {
    std::lock_guard<std::mutex> lock(frameMutex_);
    jpeg_ = buf;
    frameId_++;
  }
  frameCv_.notify_all();
}

void MjpegServer::setFile(const std::string& name, const std::string& contentType,
                          std::vector<unsigned char> data) {
  std::lock_guard<std::mutex> lock(filesMutex_);
  files_[name] = {contentType, std::make_shared<const std::vector<unsigned char>>(std::move(data))};
}

void MjpegServer::sendEvent(const std::string& text) {
  {
    std::lock_guard<std::mutex> lock(eventsMutex_);
    events_.push_back(text);
    if (events_.size() > kMaxEvents) events_.pop_front();
    eventsEnd_++;
  }
  eventsCv_.notify_all();
}

namespace {
double nowSeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

void MjpegServer::pushHeadOrientation(const cv::Vec4d& q) {
  const double n = cv::norm(q);
  if (!(n > 0.5 && n < 1.5)) return;  // quaternion abîmé
  std::lock_guard<std::mutex> lock(poseMutex_);
  const double t = nowSeconds();
  poses_.emplace_back(t, q / n);
  while (!poses_.empty() && poses_.front().first < t - 2.0) poses_.pop_front();
}

bool MjpegServer::headOrientation(double delay, cv::Vec4d& q) const {
  std::lock_guard<std::mutex> lock(poseMutex_);
  const double t = nowSeconds();
  if (poses_.empty() || poses_.back().first < t - 0.5) return false;  // la page n'envoie plus rien
  // La plus proche de l'instant voulu : l'image de la caméra arrive avec du retard, il faut
  // l'orientation de la tête au moment où elle a été prise.
  const double target = t - delay;
  double best = 1e9;
  for (const auto& p : poses_) {
    const double d = std::abs(p.first - target);
    if (d < best) {
      best = d;
      q = p.second;
    }
  }
  return true;
}

void MjpegServer::pushCommand(const std::string& c) {
  if (c.empty() || c.size() > 32) return;
  for (char ch : c)
    if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '_') return;
  std::lock_guard<std::mutex> lock(commandsMutex_);
  if (commands_.size() < 64) commands_.push_back(c);
}

bool MjpegServer::parsePointCommand(const std::string& cmd, const std::string& verb, cv::Point& p) {
  if (cmd.rfind(verb + "_", 0) != 0) return false;
  int x = 0, y = 0;
  char tail = 0;
  if (std::sscanf(cmd.c_str() + verb.size(), "_%d_%d%c", &x, &y, &tail) != 2) return false;
  p = {x, y};
  return true;
}

std::vector<std::string> MjpegServer::takeCommands() {
  std::lock_guard<std::mutex> lock(commandsMutex_);
  std::vector<std::string> out;
  out.swap(commands_);
  return out;
}

void MjpegServer::acceptLoop() {
  while (running_) {
    // Attente bornée : sous macOS, fermer la prise ne réveille pas toujours accept().
    pollfd waiting{listenFd_, POLLIN, 0};
    if (::poll(&waiting, 1, 200) <= 0) continue;
    int fd = ::accept(listenFd_, nullptr, nullptr);
    if (fd < 0) continue;
    int yes = 1;
#ifdef SO_NOSIGPIPE
    ::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));  // page fermée : erreur, pas SIGPIPE
#endif
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));  // pas de retard sur les petits envois
    std::lock_guard<std::mutex> lock(workersMutex_);
    // La page envoie des dizaines de requêtes par seconde (images, orientation) : on rejoint les
    // connexions terminées, sinon leurs threads (et leur pile) s'accumuleraient.
    for (auto it = workers_.begin(); it != workers_.end();) {
      if (it->done->load()) {
        it->thread.join();
        it = workers_.erase(it);
      } else {
        ++it;
      }
    }
    auto done = std::make_shared<std::atomic<bool>>(false);
    workers_.push_back({std::thread([this, fd, done] {
                          serve(fd);
                          *done = true;
                        }),
                        done});
  }
}

bool MjpegServer::parseContentLength(const std::string& headers, size_t& length) {
  std::string lower(headers);
  for (char& c : lower) c = char(std::tolower(static_cast<unsigned char>(c)));
  const size_t at = lower.find("\ncontent-length:");
  if (at == std::string::npos) return false;
  const char* p = lower.c_str() + at + 16;
  while (*p == ' ' || *p == '\t') ++p;
  if (!std::isdigit(static_cast<unsigned char>(*p))) return false;
  length = std::strtoull(p, nullptr, 10);
  return true;
}

void MjpegServer::pushCameraJpeg(std::vector<unsigned char> jpeg) {
  {
    std::lock_guard<std::mutex> lock(cameraMutex_);
    cameraJpeg_ = std::move(jpeg);
    cameraId_++;
  }
  cameraCv_.notify_all();
}

bool MjpegServer::waitCameraFrame(cv::Mat& bgr, double timeout) {
  std::vector<unsigned char> jpeg;
  {
    std::unique_lock<std::mutex> lock(cameraMutex_);
    if (!cameraCv_.wait_for(lock, std::chrono::duration<double>(timeout),
                            [&] { return !running_ || cameraId_ != cameraTaken_; }) ||
        cameraId_ == cameraTaken_)
      return false;
    cameraTaken_ = cameraId_;
    jpeg = cameraJpeg_;
  }
  cv::Mat img = cv::imdecode(jpeg, cv::IMREAD_COLOR);
  if (img.empty()) return false;
  bgr = img;
  return true;
}

void MjpegServer::receiveFrame(int fd, const std::string& first) {
  constexpr size_t kMaxFrame = 8 << 20;
  std::string received = first;
  while (received.find("\r\n\r\n") == std::string::npos && received.size() < 16384) {  // en-têtes coupés
    char more[4096];
    ssize_t n = ::recv(fd, more, sizeof(more), 0);
    if (n <= 0) break;
    received.append(more, size_t(n));
  }
  const size_t headerEnd = received.find("\r\n\r\n");
  size_t length = 0;
  bool ok = headerEnd != std::string::npos && parseContentLength(received.substr(0, headerEnd + 2), length) &&
            length > 0 && length <= kMaxFrame;
  if (ok) {
    std::vector<unsigned char> body(received.begin() + long(headerEnd + 4), received.end());
    body.reserve(length);
    char buf[65536];
    while (body.size() < length) {
      ssize_t n = ::recv(fd, buf, std::min(sizeof(buf), length - body.size()), 0);
      if (n <= 0) break;
      body.insert(body.end(), buf, buf + n);
    }
    ok = body.size() == length;
    if (ok) pushCameraJpeg(std::move(body));
  }
  sendStr(fd, ok ? "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n"
                 : "HTTP/1.1 400 Bad Request\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
  ::close(fd);
}

void MjpegServer::serve(int fd) {
  char req[4096] = {0};
  ssize_t n = ::recv(fd, req, sizeof(req) - 1, 0);
  std::string path = "/";
  if (n > 0) {
    std::string r(req, size_t(n));
    size_t a = r.find(' '), b = r.find(' ', a + 1);
    if (a != std::string::npos && b != std::string::npos) path = r.substr(a + 1, b - a - 1);
  }
  const size_t qm = path.find('?');
  const std::string query = qm == std::string::npos ? "" : path.substr(qm + 1);
  path = path.substr(0, qm);

  if (path == "/frame") return receiveFrame(fd, n > 0 ? std::string(req, size_t(n)) : std::string());
  if (path == "/cmd") {
    if (query.rfind("c=", 0) == 0) pushCommand(query.substr(2, query.find('&') == std::string::npos
                                                                     ? std::string::npos
                                                                     : query.find('&') - 2));
    sendStr(fd, "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n");
    ::close(fd);
    return;
  }

  if (path == "/stream") return serveStream(fd);
  if (path == "/events") return serveEvents(fd);
  if (path == "/pose") {
    cv::Vec4d q;
    if (n > 0 && std::sscanf(req, "GET /pose?q=%lf,%lf,%lf,%lf", &q[0], &q[1], &q[2], &q[3]) == 4)
      pushHeadOrientation(q);
    sendStr(fd, "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n");
    ::close(fd);
    return;
  }

  std::string name = path == "/" ? "index.html" : path.substr(1);
  File file;
  {
    std::lock_guard<std::mutex> lock(filesMutex_);
    auto it = files_.find(name);
    if (it != files_.end()) file = it->second;
  }
  if (!file.data && name == "index.html")
    file = {"text/html; charset=utf-8",
            std::make_shared<const std::vector<unsigned char>>(kFallbackPage, kFallbackPage + std::strlen(kFallbackPage))};
  if (!file.data) {
    sendStr(fd, "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n");
  } else {
    sendStr(fd, "HTTP/1.1 200 OK\r\nContent-Type: " + file.type + "\r\nCache-Control: no-store\r\n"
                "Connection: close\r\nContent-Length: " + std::to_string(file.data->size()) + "\r\n\r\n");
    sendAll(fd, file.data->data(), file.data->size());
  }
  ::close(fd);
}

void MjpegServer::serveStream(int fd) {
  clients_++;
  bool ok = sendStr(fd, "HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                        "Cache-Control: no-store\r\nConnection: close\r\n\r\n");
  unsigned long seen = 0;
  while (ok && running_) {
    std::shared_ptr<const std::vector<uchar>> img;
    {
      std::unique_lock<std::mutex> lock(frameMutex_);
      frameCv_.wait_for(lock, std::chrono::seconds(1), [&] { return !running_ || frameId_ != seen; });
      if (!running_) break;
      if (frameId_ == seen) continue;  // pas de nouvelle image : on attend encore
      seen = frameId_;
      img = jpeg_;
    }
    ok = sendStr(fd, "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(img->size()) +
                         "\r\n\r\n") &&
         sendAll(fd, img->data(), img->size()) && sendStr(fd, "\r\n");
  }
  clients_--;
  ::close(fd);
}

void MjpegServer::serveEvents(int fd) {
  bool ok = sendStr(fd, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\n"
                        "Connection: keep-alive\r\n\r\n: ok\n\n");
  unsigned long next;
  {
    std::lock_guard<std::mutex> lock(eventsMutex_);
    next = eventsEnd_;  // une page qui arrive ne rejoue pas les vieux sons
  }
  while (ok && running_) {
    std::vector<std::string> batch;
    {
      std::unique_lock<std::mutex> lock(eventsMutex_);
      eventsCv_.wait_for(lock, std::chrono::seconds(10), [&] { return !running_ || eventsEnd_ != next; });
      if (!running_) break;
      const unsigned long first = eventsEnd_ - events_.size();
      if (next < first) next = first;  // page trop lente : on saute les plus vieux
      for (; next < eventsEnd_; ++next) batch.push_back(events_[next - first]);
    }
    if (batch.empty()) {
      ok = sendStr(fd, ": ping\n\n");  // garde la connexion ouverte
      continue;
    }
    for (const std::string& e : batch) ok = ok && sendStr(fd, "data: " + e + "\n\n");
  }
  ::close(fd);
}

}  // namespace reva

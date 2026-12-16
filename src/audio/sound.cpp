#include "audio/sound.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>

namespace reva {

std::string sfxFileName(Sfx s) {
  switch (s) {
    case Sfx::WallNormal: return "wall_normal.wav";
    case Sfx::WallBorder: return "wall_border.wav";
    case Sfx::WallBouncy: return "wall_bouncy.wav";
    case Sfx::WallSpiked: return "wall_spiked.wav";
    case Sfx::LarryBump: return "larry_bump.wav";
    case Sfx::LarryCrushed: return "larry_crushed.wav";
    case Sfx::WallBuilt: return "wall_built.wav";
    case Sfx::Fireball: return "fireball.wav";
    case Sfx::FireballOut: return "fireball_out.wav";
  }
  return "";
}

namespace {

uint32_t u32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24; }
uint16_t u16(const uint8_t* p) { return uint16_t(p[0] | p[1] << 8); }

/// Un échantillon brut -> flottant dans [-1, 1].
float decode(const uint8_t* p, int bits, bool isFloat) {
  if (isFloat) {
    float f;
    std::memcpy(&f, p, 4);
    return f;
  }
  switch (bits) {
    case 8: return (p[0] - 128) / 128.0f;
    case 16: return int16_t(u16(p)) / 32768.0f;
    case 24: return int32_t(uint32_t(p[0]) << 8 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 24) / 2147483648.0f;
    case 32: return int32_t(u32(p)) / 2147483648.0f;
  }
  return 0.0f;
}

}  // namespace

Sound loadWav(const std::string& path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return nullptr;
  std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  if (buf.size() < 12 || std::memcmp(buf.data(), "RIFF", 4) || std::memcmp(buf.data() + 8, "WAVE", 4)) return nullptr;

  int format = 0, channels = 0, rate = 0, bits = 0;
  const uint8_t* data = nullptr;
  size_t dataSize = 0;
  for (size_t pos = 12; pos + 8 <= buf.size();) {
    const uint8_t* chunk = buf.data() + pos;
    size_t size = u32(chunk + 4);
    size_t body = pos + 8;
    if (body + size > buf.size()) size = buf.size() - body;  // fichier tronqué : on garde ce qu'il y a
    if (!std::memcmp(chunk, "fmt ", 4) && size >= 16) {
      format = u16(chunk + 8);
      channels = u16(chunk + 10);
      rate = int(u32(chunk + 12));
      bits = u16(chunk + 22);
      if (format == 0xFFFE && size >= 26) format = u16(chunk + 32);  // WAVE_FORMAT_EXTENSIBLE
    } else if (!std::memcmp(chunk, "data", 4)) {
      data = buf.data() + body;
      dataSize = size;
    }
    pos = body + size + (size & 1);
  }
  const bool isFloat = format == 3 && bits == 32;
  if (!data || channels <= 0 || rate <= 0 || !(format == 1 || isFloat) ||
      !(bits == 8 || bits == 16 || bits == 24 || bits == 32))
    return nullptr;

  // Mono : moyenne des canaux.
  const size_t frameBytes = size_t(channels) * (bits / 8);
  const size_t frames = dataSize / frameBytes;
  std::vector<float> mono(frames);
  for (size_t i = 0; i < frames; ++i) {
    float sum = 0.0f;
    for (int c = 0; c < channels; ++c) sum += decode(data + i * frameBytes + c * (bits / 8), bits, isFloat);
    mono[i] = sum / channels;
  }
  if (rate == kSampleRate || mono.empty()) return std::make_shared<const std::vector<float>>(std::move(mono));

  // Rééchantillonnage linéaire (suffisant pour des voix et des bruitages).
  const double ratio = double(rate) / kSampleRate;
  const size_t outFrames = size_t(std::floor((frames - 1) / ratio)) + 1;
  std::vector<float> out(outFrames);
  for (size_t i = 0; i < outFrames; ++i) {
    double x = i * ratio;
    size_t k = std::min(size_t(x), frames - 1);
    double t = x - k;
    float b = k + 1 < frames ? mono[k + 1] : mono[k];
    out[i] = float((1.0 - t) * mono[k] + t * b);
  }
  return std::make_shared<const std::vector<float>>(std::move(out));
}

std::vector<float> trimSilence(const std::vector<float>& s, float threshold, double margin) {
  auto loud = [threshold](float v) { return std::abs(v) >= threshold; };
  auto first = std::find_if(s.begin(), s.end(), loud);
  if (first == s.end()) return {};
  auto last = std::find_if(s.rbegin(), s.rend(), loud).base();
  const long m = long(margin * kSampleRate);
  long a = std::max(0L, long(first - s.begin()) - m);
  long b = std::min(long(s.size()), long(last - s.begin()) + m);
  return std::vector<float>(s.begin() + a, s.begin() + b);
}

void normalizePeak(std::vector<float>& s, float peak) {
  float m = 0.0f;
  for (float v : s) m = std::max(m, std::abs(v));
  if (m <= 1e-6f) return;
  for (float& v : s) v *= peak / m;
}

std::vector<unsigned char> encodeWav(const std::vector<float>& samples) {
  std::vector<unsigned char> out;
  out.reserve(44 + samples.size() * 2);
  auto put = [&](const char* s) { out.insert(out.end(), s, s + 4); };
  auto put32 = [&](uint32_t v) { for (int i = 0; i < 4; ++i) out.push_back(uint8_t(v >> (8 * i))); };
  auto put16 = [&](uint16_t v) { out.push_back(uint8_t(v)); out.push_back(uint8_t(v >> 8)); };
  const uint32_t dataBytes = uint32_t(samples.size() * 2);
  put("RIFF");
  put32(36 + dataBytes);
  put("WAVE");
  put("fmt ");
  put32(16);
  put16(1);  // PCM
  put16(1);  // mono
  put32(kSampleRate);
  put32(kSampleRate * 2);
  put16(2);
  put16(16);
  put("data");
  put32(dataBytes);
  for (float s : samples) put16(uint16_t(int16_t(std::lround(std::clamp(s, -1.0f, 1.0f) * 32767.0f))));
  return out;
}

bool saveWav(const std::string& path, const std::vector<float>& samples) {
  std::ofstream f(path, std::ios::binary);
  if (!f) return false;
  std::vector<unsigned char> wav = encodeWav(samples);
  f.write(reinterpret_cast<const char*>(wav.data()), std::streamsize(wav.size()));
  return bool(f);
}

}  // namespace reva

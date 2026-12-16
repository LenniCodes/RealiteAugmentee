#ifndef AUDIO_SOUND_HPP
#define AUDIO_SOUND_HPP

#include <memory>
#include <string>
#include <vector>

namespace reva {

/// Tout le son du jeu est en mono, flottants dans [-1, 1], à cette fréquence.
constexpr int kSampleRate = 44100;

/// Un son prêt à jouer, partagé entre le chargeur et le mixeur.
using Sound = std::shared_ptr<const std::vector<float>>;

/// Bruitages du jeu. Chacun a une version synthétisée (synth.hpp), remplaçable par un .wav.
enum class Sfx {
  WallNormal,    ///< mur de Larry ordinaire : choc sourd de brique
  WallBorder,    ///< enceinte : bruit mat, plus doux
  WallBouncy,    ///< trampoline : "boing"
  WallSpiked,    ///< mur à pics : choc métallique
  LarryBump,     ///< Bobby rebondit sur Larry : couinement
  LarryCrushed,  ///< Larry écrasé : "splatch"
  WallBuilt,     ///< Larry pose un mur : "tok"
  Fireball,      ///< Larry lance une boule de feu : "fwoosh"
  FireballOut,   ///< une boule de feu s'éteint contre un mur : "pschhh"
};
constexpr int kSfxCount = 9;

/// Nom de fichier (sans dossier) qui remplace le bruitage synthétisé, par ex. "wall_bouncy.wav".
std::string sfxFileName(Sfx s);

/// Lit un .wav PCM 8/16/24/32 bits ou flottant 32 bits, mixe en mono et rééchantillonne à
/// kSampleRate. Renvoie un son vide si le fichier manque ou n'est pas lisible.
Sound loadWav(const std::string& path);

/// Écrit un son mono en .wav PCM 16 bits (pour exporter les bruitages synthétisés).
bool saveWav(const std::string& path, const std::vector<float>& samples);
/// Le même .wav, en mémoire (pour l'envoyer au casque).
std::vector<unsigned char> encodeWav(const std::vector<float>& samples);

/// Retire le silence au début et à la fin d'un enregistrement (sous `threshold`), en gardant
/// `margin` secondes autour de la voix.
std::vector<float> trimSilence(const std::vector<float>& s, float threshold = 0.02f, double margin = 0.08);

/// Met le pic du son à `peak` : des enregistrements faits à des distances différentes du micro
/// sortent au même volume.
void normalizePeak(std::vector<float>& s, float peak = 0.9f);

}  // namespace reva

#endif

#ifndef AUDIO_SYNTH_HPP
#define AUDIO_SYNTH_HPP

#include "audio/sound.hpp"

#include <vector>

namespace reva {

/// Fabrique un bruitage par synthèse (sinus, bruit filtré, enveloppes). Déterministe :
/// le même appel donne toujours les mêmes échantillons. Le jeu a donc du son sans aucun fichier.
std::vector<float> synthesize(Sfx s);

}  // namespace reva

#endif

#ifndef RENDER_GL_SHADERS_HPP
#define RENDER_GL_SHADERS_HPP

// Sources GLSL des programmes du rendu (interne à render/gl).

#include <string>

namespace reva::gl::shaders {

/// Un programme = un type de géométrie / de rendu.
struct Source {
  const char* name;
  std::string vertex, fragment;
};

Source depth();       ///< passe d'ombre : profondeur vue depuis la lumière
Source background();  ///< image de la caméra en fond (mode augmenté)
Source sky();         ///< ciel (cubemap) du mode virtuel
Source sheet();       ///< feuille : reçoit les ombres et les dessins posés à plat
Source phong();       ///< objets lisses ou texturés (Bobby, Larry, cube) : Blinn-Phong + ombres
Source wall();        ///< murs : motifs procéduraux (briques, ressorts, métal, bois) + Blinn-Phong
Source fire();        ///< boules de feu : émissif, flammes animées, mélange additif

}  // namespace reva::gl::shaders

#endif

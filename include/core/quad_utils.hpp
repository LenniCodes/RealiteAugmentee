#ifndef CORE_QUAD_UTILS_HPP
#define CORE_QUAD_UTILS_HPP

#include "core/types.hpp"

namespace reva {

double polyArea(const Quad& q);
double quadDist(const Quad& a, const Quad& b);
/// Plus grande diagonale d'un quad ordonné : sert d'échelle pour des seuils relatifs à sa taille.
double quadDiag(const Quad& q);
Quad sortClockwise(Quad pts);
Quad alignToReference(const Quad& candidate, const Quad& reference);

}  // namespace reva

#endif

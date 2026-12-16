#ifndef CORE_ERRORS_HPP
#define CORE_ERRORS_HPP

#include <stdexcept>
#include <string>

namespace reva {

/// Erreur du projet : toutes les erreurs dont on ne peut pas se remettre localement remontent
/// jusqu'au `main` sous cette forme (message en français, prêt à afficher). Les sous-classes
/// permettent de réagir selon la cause (ex. revenir au rendu OpenCV si OpenGL est absent).
class Error : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

/// Source d'images (webcam, vidéo, image, flux) impossible à ouvrir ou à lire.
class SourceError : public Error {
 public:
  using Error::Error;
};

/// Paramètres de la caméra (YAML de calibration) absents ou invalides.
class CalibrationError : public Error {
 public:
  using Error::Error;
};

/// Fichier de configuration ou option de ligne de commande invalide.
class ConfigError : public Error {
 public:
  using Error::Error;
};

/// Rendu OpenGL indisponible (pas de contexte, shader qui ne compile pas, framebuffer incomplet).
class RenderError : public Error {
 public:
  using Error::Error;
};

/// Réseau : port du serveur déjà pris, etc.
class NetworkError : public Error {
 public:
  using Error::Error;
};

}  // namespace reva

#endif

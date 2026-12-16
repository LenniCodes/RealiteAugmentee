#ifndef CORE_CV_GEOMETRY_HPP
#define CORE_CV_GEOMETRY_HPP

/// @file
/// Fonctions géométriques d'OpenCV (solvePnP, projectPoints, contours...), rangées dans un module
/// différent selon la version : calib3d et imgproc (4.x), 3d (5.0), geometry (5.1 et après).

#include <opencv2/core/version.hpp>
#include <opencv2/imgproc.hpp>

#if CV_VERSION_MAJOR < 5
#include <opencv2/calib3d.hpp>
#elif __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#else
#include <opencv2/3d.hpp>
#endif

#endif

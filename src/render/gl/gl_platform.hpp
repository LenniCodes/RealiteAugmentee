#ifndef RENDER_GL_GL_PLATFORM_HPP
#define RENDER_GL_GL_PLATFORM_HPP

/// @file
/// En-têtes OpenGL 3.3 selon le système : framework OpenGL sous macOS, Mesa / GLVND sous Linux.

#ifdef __APPLE__
#define GL_SILENCE_DEPRECATION 1  // Apple déconseille OpenGL depuis 10.14 mais le fournit toujours (4.1)
#include <OpenGL/gl3.h>
#include <OpenGL/gl3ext.h>
#else
#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>
#endif

// Extension très répandue, mais absente de certains en-têtes.
#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
#define GL_TEXTURE_MAX_ANISOTROPY_EXT 0x84FE
#endif
#ifndef GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
#define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
#endif

#endif

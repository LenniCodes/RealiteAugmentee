# Compiler et tester (Linux, macOS, Windows via WSL2) :
#   cmake -S . -B build && cmake --build build --parallel
#   ctest --test-dir build --output-on-failure
#   ./build/BobbyGame
cmake_minimum_required(VERSION 3.16)
project(CoursOpenCv LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Sans type précisé, CMake n'optimise pas : le suivi serait beaucoup trop lent.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Type de compilation" FORCE)
endif()

if(WIN32)
    message(FATAL_ERROR "Windows : compiler dans WSL2 (Ubuntu), voir « Installer et tester » dans README.md.")
endif()

# Commande à donner quand une bibliothèque manque.
if(APPLE)
    set(REVA_INSTALL_HINT "brew install cmake pkgconf opencv sdl2")
else()
    set(REVA_INSTALL_HINT "sudo apt install build-essential cmake pkg-config libopencv-dev libegl-dev libopengl-dev libgl-dev libsdl2-dev")
endif()

# ---------------------------------------------------------------- bibliothèques
find_package(Threads REQUIRED)
find_package(PkgConfig QUIET)

find_package(OpenCV QUIET)
if(NOT OpenCV_FOUND AND PkgConfig_FOUND)  # Nix, par exemple : seulement un fichier pkg-config
    pkg_check_modules(OPENCV4 QUIET IMPORTED_TARGET opencv4)
endif()
if(NOT OpenCV_FOUND AND NOT OPENCV4_FOUND)
    message(FATAL_ERROR "OpenCV introuvable. Installer les dépendances :\n  ${REVA_INSTALL_HINT}")
endif()

# OpenGL 3.3 sans fenêtre : CGL sous macOS (fourni par le système), EGL sous Linux.
if(APPLE)
    find_package(OpenGL REQUIRED)
    set(REVA_GL_LIBS OpenGL::GL)
else()
    set(OpenGL_GL_PREFERENCE GLVND)
    find_package(OpenGL QUIET COMPONENTS OpenGL EGL)
    if(NOT TARGET OpenGL::OpenGL OR NOT TARGET OpenGL::EGL)
        message(FATAL_ERROR "OpenGL / EGL introuvable. Installer les dépendances :\n  ${REVA_INSTALL_HINT}")
    endif()
    set(REVA_GL_LIBS OpenGL::OpenGL OpenGL::EGL)
endif()

# Son du jeu : SDL2 si disponible, sinon le jeu reste muet.
set(REVA_SDL2_LIB "")
if(PkgConfig_FOUND)
    pkg_check_modules(SDL2PC QUIET IMPORTED_TARGET sdl2)
    if(SDL2PC_FOUND)
        set(REVA_SDL2_LIB PkgConfig::SDL2PC)
    endif()
endif()
if(NOT REVA_SDL2_LIB)
    find_package(SDL2 CONFIG QUIET)
    if(TARGET SDL2::SDL2)
        set(REVA_SDL2_LIB SDL2::SDL2)
    endif()
endif()

# ---------------------------------------------------------------- code commun
# Vision, suivi, pose, entrées vidéo, rendu, jeu.
add_library(reva_core STATIC
    src/core/quad_utils.cpp
    src/io/camera_loader.cpp
    src/io/frame_source.cpp
    src/io/webcam.cpp
    src/io/mjpeg_server.cpp
    src/io/mjpeg_pipe.cpp
    src/geometry/pose_estimator.cpp
    src/vision/edge_refiner.cpp
    src/vision/sheet_detector.cpp
    src/tracking/one_euro_filter.cpp
    src/tracking/sheet_tracker.cpp
    src/render/overlay.cpp
    src/render/gl/gl_math.cpp
    src/render/gl/gl_objects.cpp
    src/render/gl/shaders.cpp
    src/render/gl/scene_renderer.cpp
    src/game/levels.cpp
    src/game/physics.cpp
    src/game/tilt.cpp
    src/game/larry_builder.cpp
    src/game/larry_ai.cpp
    src/game/play_learning.cpp
    src/game/mesh.cpp
    src/game/game.cpp
    src/game/sprites.cpp
    src/game/game_renderer.cpp
    src/game/game_renderer_gl.cpp
    src/game/settings.cpp
    src/game/pause_menu.cpp
    src/game/framing.cpp
    src/audio/sound.cpp
    src/audio/synth.cpp
    src/audio/game_sounds.cpp
    src/audio/audio_output.cpp
    src/audio/browser_audio_output.cpp
)
target_include_directories(reva_core PUBLIC include)
# Dossier du projet : les programmes trouvent assets/ et input_camera.yaml d'où qu'on les lance.
target_compile_definitions(reva_core PUBLIC REVA_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(reva_core PUBLIC ${REVA_GL_LIBS} Threads::Threads)
if(OpenCV_FOUND)
    target_include_directories(reva_core PUBLIC ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(reva_core PUBLIC ${OpenCV_LIBS})
    set(REVA_OPENCV_VERSION ${OpenCV_VERSION})
else()
    target_link_libraries(reva_core PUBLIC PkgConfig::OPENCV4)
    set(REVA_OPENCV_VERSION ${OPENCV4_VERSION})
endif()
if(REVA_SDL2_LIB)
    target_compile_definitions(reva_core PRIVATE REVA_HAVE_SDL2)
    target_link_libraries(reva_core PRIVATE ${REVA_SDL2_LIB})
    set(REVA_SOUND "SDL2")
else()
    set(REVA_SOUND "SDL2 introuvable, jeu muet")
endif()

# ---------------------------------------------------------------- programmes
# Suivi de la feuille + cube (partie AR)
add_executable(CoursOpenCv src/app/main.cpp)
target_link_libraries(CoursOpenCv PRIVATE reva_core)

# Jeu "Bobby the evil ball" (partie MR)
add_executable(BobbyGame src/app/game_main.cpp)
target_link_libraries(BobbyGame PRIVATE reva_core)

# Rejoue une vidéo dans le suivi de la feuille et mesure les décrochages (réglage hors ligne)
add_executable(replay_tracker tools/replay_tracker.cpp)
target_link_libraries(replay_tracker PRIVATE reva_core)

# Rend des images du jeu (OpenGL et OpenCV) depuis une vidéo, et mesure les temps de rendu
add_executable(render_snapshot tools/render_snapshot.cpp)
target_link_libraries(render_snapshot PRIVATE reva_core)

# Tests des règles du jeu (sans caméra) : ctest
enable_testing()
add_executable(test_game tests/test_game.cpp)
target_link_libraries(test_game PRIVATE reva_core)
add_test(NAME game_rules COMMAND test_game)

message(STATUS "ReVA : ${CMAKE_SYSTEM_NAME}, ${CMAKE_BUILD_TYPE}, OpenCV ${REVA_OPENCV_VERSION}, son : ${REVA_SOUND}")

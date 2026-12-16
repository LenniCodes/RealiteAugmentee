cmake_minimum_required(VERSION 3.5)
project(CoursOpenCv)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Code commun : vision, suivi, pose, entrées vidéo, rendu, jeu.
set(CORE_SRC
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

add_library(reva_core STATIC ${CORE_SRC})
target_include_directories(reva_core PUBLIC include)

# Rendu OpenGL 3.3 sans fenêtre (EGL) : sudo apt install libegl-dev libopengl-dev
set(OpenGL_GL_PREFERENCE GLVND)
find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
target_link_libraries(reva_core PUBLIC OpenGL::OpenGL OpenGL::EGL)

# Son du jeu : SDL2 si disponible (sudo apt install libsdl2-dev), sinon le jeu reste muet.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(SDL2 QUIET sdl2)
endif()
if(SDL2_FOUND)
    message(STATUS "Son : SDL2 ${SDL2_VERSION}")
    target_compile_definitions(reva_core PRIVATE REVA_HAVE_SDL2)
    target_include_directories(reva_core PRIVATE ${SDL2_INCLUDE_DIRS})
    target_link_directories(reva_core PUBLIC ${SDL2_LIBRARY_DIRS})
    target_link_libraries(reva_core PUBLIC ${SDL2_LIBRARIES})
else()
    message(STATUS "Son : SDL2 introuvable, jeu muet")
endif()

find_package(OpenCV QUIET)
if(OpenCV_FOUND)
    target_include_directories(reva_core PUBLIC ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(reva_core PUBLIC ${OpenCV_LIBS})
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(OPENCV4 REQUIRED opencv4)
    target_include_directories(reva_core PUBLIC ${OPENCV4_INCLUDE_DIRS})
    target_link_directories(reva_core PUBLIC ${OPENCV4_LIBRARY_DIRS})
    target_link_libraries(reva_core PUBLIC ${OPENCV4_LIBRARIES})
endif()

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

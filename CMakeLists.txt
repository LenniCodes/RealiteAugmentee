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
    src/geometry/pose_estimator.cpp
    src/vision/edge_refiner.cpp
    src/vision/sheet_detector.cpp
    src/tracking/one_euro_filter.cpp
    src/tracking/sheet_tracker.cpp
    src/render/overlay.cpp
    src/game/levels.cpp
    src/game/physics.cpp
    src/game/tilt.cpp
    src/game/larry_builder.cpp
    src/game/mesh.cpp
    src/game/game.cpp
    src/game/sprites.cpp
    src/game/game_renderer.cpp
)

add_library(reva_core STATIC ${CORE_SRC})
target_include_directories(reva_core PUBLIC include)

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

# Tests des règles du jeu (sans caméra) : ctest
enable_testing()
add_executable(test_game tests/test_game.cpp)
target_link_libraries(test_game PRIVATE reva_core)
add_test(NAME game_rules COMMAND test_game)

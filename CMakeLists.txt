cmake_minimum_required(VERSION 3.16)
project(nmb_bomb_3d LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(bomb_gen
    src/bomb_model.cpp
    src/main.cpp
)
target_include_directories(bomb_gen PRIVATE src)

if(MSVC)
    target_compile_options(bomb_gen PRIVATE /O2 /W4)
else()
    target_compile_options(bomb_gen PRIVATE -O3 -Wall -Wextra -Wpedantic -DNDEBUG)
endif()

option(BUILD_VIEWER "Build optional GLFW/OpenGL interactive viewer" OFF)
if(BUILD_VIEWER)
    find_package(OpenGL REQUIRED)
    find_package(glfw3 REQUIRED)
    add_executable(bomb_viewer
        src/bomb_model.cpp
        src/viewer_gl.cpp
    )
    target_include_directories(bomb_viewer PRIVATE src)
    target_link_libraries(bomb_viewer PRIVATE glfw OpenGL::GL)
endif()

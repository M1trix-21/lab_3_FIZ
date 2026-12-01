cmake_minimum_required(VERSION 3.20)
project(PhysicsLab3 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(SFML 3 REQUIRED COMPONENTS Graphics)

add_executable(PhysicsLab3
    src/main.cpp
    src/Collision.cpp
    src/Physics.cpp
    src/Simulation.cpp
    src/Scenes.cpp
    src/Interface.cpp
    src/Draw.cpp
)
target_include_directories(PhysicsLab3 PRIVATE include)
target_link_libraries(PhysicsLab3 PRIVATE SFML::Graphics)
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(PhysicsLab3 PRIVATE -Wall -Wextra -Wpedantic)
endif()


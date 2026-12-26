cmake_minimum_required(VERSION 3.16)
set(project "ProgramEprom")
project(${project})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
add_compile_options(-O3)

# racine du dépôt = parent du dossier de ce CMakeLists
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(SCSERVO_ROOT "${REPO_ROOT}/SCServo_Linux")
set(SCSERVO_LIB  "${SCSERVO_ROOT}/build/libSCServo.a")

if(NOT EXISTS "${SCSERVO_LIB}")
  message(FATAL_ERROR
    "libSCServo.a absente. Compile d'abord :\n"
    "  cmake -S ${SCSERVO_ROOT} -B ${SCSERVO_ROOT}/build && cmake --build ${SCSERVO_ROOT}/build -j")
endif()

file(GLOB hdrs *.h)          # <-- 'h' tout seul ne matchait rien
file(GLOB srs *.cpp)

add_executable(${project} ProgramEprom.cpp ${srs})
target_include_directories(${project} PRIVATE "${SCSERVO_ROOT}/include")
target_link_libraries(${project} PRIVATE "${SCSERVO_LIB}")

cmake_minimum_required(VERSION 3.16)
project(servo_monitor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

# ── Qt ──────────────────────────────────
find_package(Qt6 REQUIRED COMPONENTS Widgets)

# ── SCServo (chemin ABSOLU obligatoire) ─
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(SCSERVO_ROOT  "${REPO_ROOT}/SCServo_Linux")
set(SCSERVO_LIB   "${SCSERVO_ROOT}/build/libSCServo.a")

if(NOT EXISTS "${SCSERVO_LIB}")
  message(FATAL_ERROR
    "libSCServo.a introuvable. Compile la lib d'abord :\n"
    "  cmake -S ${SCSERVO_ROOT} -B ${SCSERVO_ROOT}/build\n"
    "  cmake --build ${SCSERVO_ROOT}/build -j")
endif()

# ── Target ──────────────────────────────
find_package(Threads REQUIRED)

add_executable(servo_monitor main.cpp)
target_include_directories(servo_monitor PRIVATE "${SCSERVO_ROOT}/include")
target_link_libraries(servo_monitor PRIVATE
    Qt6::Widgets
    "${SCSERVO_LIB}"
    Threads::Threads          # au lieu de "pthread"
)

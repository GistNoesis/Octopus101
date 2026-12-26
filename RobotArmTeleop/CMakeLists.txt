cmake_minimum_required(VERSION 3.16)
project(RobotArmTeleop LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets)
find_package(Threads REQUIRED)

get_filename_component(SCSERVO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../SCServo_Linux" ABSOLUTE)
set(SCSERVO_LIB "${SCSERVO_ROOT}/build/libSCServo.a")

if(NOT EXISTS "${SCSERVO_LIB}")
  message(FATAL_ERROR
    "libSCServo.a absente : cmake -S ${SCSERVO_ROOT} -B ${SCSERVO_ROOT}/build "
    "&& cmake --build ${SCSERVO_ROOT}/build -j")
endif()

add_executable(teleop teleop.cpp)
target_include_directories(teleop PRIVATE "${SCSERVO_ROOT}/include")
target_link_libraries(teleop PRIVATE
    Qt6::Widgets
    "${SCSERVO_LIB}"
    Threads::Threads
)

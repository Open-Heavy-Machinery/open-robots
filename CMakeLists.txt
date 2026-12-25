cmake_minimum_required(VERSION 3.20)
project(open-robots LANGUAGES C)

option(OR_WERROR "Treat warnings as errors" OFF)
option(OR_ODRIVE_CROSSCHECK "Download ODrive's published codec and compare ours with it" OFF)

# Plain ISO C11 without GNU extensions, as in open-tick: GCC then does not fuse
# a*b+c, so results differ between machines only for real reasons.
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/external/open-tick/CMakeLists.txt)
    message(FATAL_ERROR "open-tick is missing from external/open-tick. Run: git submodule update --init")
endif()
add_subdirectory(external/open-tick)

set(OR_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wconversion $<$<BOOL:${OR_WERROR}>:-Werror>)

# The drives: ISO C11, no operating system and no simulator.
add_library(odrive_s1 STATIC drives/odrive_s1/can_simple.c drives/odrive_s1/odrive_s1.c)
target_include_directories(odrive_s1 PUBLIC drives/odrive_s1)
target_link_libraries(odrive_s1 PUBLIC opentick::core m)
target_compile_options(odrive_s1 PRIVATE ${OR_WARNINGS})

# The reference controller: ISO C11, no operating system either.
add_library(or_reference STATIC controllers/reference.c)
target_include_directories(or_reference PUBLIC controllers robots/mecanum4)
target_link_libraries(or_reference PUBLIC odrive_s1)
target_compile_options(or_reference PRIVATE ${OR_WARNINGS})

if(TARGET opentick::host)
    add_executable(odrive-s1-sim apps/odrive_s1_sim.c)
    target_link_libraries(odrive-s1-sim PRIVATE odrive_s1 opentick::host)
    target_compile_options(odrive-s1-sim PRIVATE ${OR_WARNINGS})
    add_executable(mecanum4-sim apps/mecanum4_sim.c)
    target_compile_definitions(mecanum4-sim PRIVATE OR_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_executable(mecanum4-control apps/mecanum4_control.c)
    foreach(app mecanum4-sim mecanum4-control)
        target_link_libraries(${app} PRIVATE or_reference opentick::host)
        target_compile_options(${app} PRIVATE ${OR_WARNINGS})
    endforeach()
endif()

enable_testing()
foreach(t test_can_simple test_odrive_s1 test_controller)
    add_executable(${t} tests/${t}.c)
    target_link_libraries(${t} PRIVATE or_reference)
    target_compile_options(${t} PRIVATE ${OR_WARNINGS})
    add_test(NAME ${t} COMMAND ${t})
endforeach()
if(OR_ODRIVE_CROSSCHECK)
    enable_language(CXX)
    # ODriveArduino (MIT), pinned by commit and SHA-256.
    set(ref ${CMAKE_BINARY_DIR}/odrive-reference)
    set(url https://raw.githubusercontent.com/odriverobotics/ODriveArduino/f52eef5d72d65c64f4853b55fd31626dec52eafd/src)
    file(DOWNLOAD ${url}/can_helpers.hpp ${ref}/can_helpers.hpp
         EXPECTED_HASH SHA256=c9392761f829aad2e8110bcffa7e9f8d2c339c2efd9d3a6ca2d1327566edffd1)
    file(DOWNLOAD ${url}/can_simple_messages.hpp ${ref}/can_simple_messages.hpp
         EXPECTED_HASH SHA256=b66bfd9d2be819d4df3f11629c5f44fdb4cca0564bd8b3c211a23abc070ec947)
    file(DOWNLOAD ${url}/ODriveEnums.h ${ref}/ODriveEnums.h
         EXPECTED_HASH SHA256=80d227bdd871872d36fad19d5b0dd5f074669c46ff259419f34eb366382f27c3)
    add_executable(crosscheck_odrive tests/crosscheck_odrive.cpp)
    set_target_properties(crosscheck_odrive PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
    target_include_directories(crosscheck_odrive SYSTEM PRIVATE ${ref})
    target_link_libraries(crosscheck_odrive PRIVATE odrive_s1)
    add_test(NAME crosscheck_odrive COMMAND crosscheck_odrive)
endif()

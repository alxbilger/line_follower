cmake_minimum_required(VERSION 3.20)
project(line_follower LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

if(MSVC)
    add_compile_options(/W4 /permissive- /utf-8)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ---- Provided: simulated robot and test kit (do not modify) ----------------
add_library(sim STATIC
    sim/src/board.cpp sim/src/simulator.cpp sim/src/svg.cpp sim/src/track.cpp)
target_include_directories(sim PUBLIC sim/include firmware_api/include)

add_library(testkit STATIC testkit/src/alloc_tracker.cpp testkit/src/harness.cpp)
target_include_directories(testkit PUBLIC testkit/include)
target_link_libraries(testkit PUBLIC sim)

set(TEST_MAIN ${PROJECT_SOURCE_DIR}/testkit/src/test_main.cpp)
set(ACCEPTANCE_TESTS ${PROJECT_SOURCE_DIR}/acceptance/acceptance_tests.cpp)
set(RUN_TOOL ${PROJECT_SOURCE_DIR}/tools/run.cpp)

# ---- Legacy firmware: the original Arduino code, cloned into legacy/ --------
# arduino_compat/ provides Arduino.h on top of the simulated board.
if(EXISTS ${PROJECT_SOURCE_DIR}/legacy/src)
    file(GLOB LEGACY_SOURCES legacy/src/*.cpp)
    add_library(legacy_firmware OBJECT ${LEGACY_SOURCES} arduino_compat/legacy_firmware.cpp)
    target_include_directories(legacy_firmware PUBLIC legacy/include arduino_compat)
    target_link_libraries(legacy_firmware PUBLIC sim)
    target_compile_options(legacy_firmware PRIVATE $<IF:$<CXX_COMPILER_ID:MSVC>,/w,-w>)

    add_executable(run_legacy ${RUN_TOOL})
    target_link_libraries(run_legacy PRIVATE legacy_firmware testkit)
else()
    message(STATUS "legacy/ not found: clone it first (see README.md, task 1)")
endif()

# ---- Your firmware: every .cpp file under student/src/ -----------------------
file(GLOB_RECURSE STUDENT_SOURCES CONFIGURE_DEPENDS student/src/*.cpp)
add_library(student_firmware OBJECT ${STUDENT_SOURCES})
target_include_directories(student_firmware PUBLIC student/src)
target_link_libraries(student_firmware PUBLIC sim)

add_executable(acceptance_student ${ACCEPTANCE_TESTS} ${TEST_MAIN})
target_link_libraries(acceptance_student PRIVATE student_firmware testkit)

add_executable(run_student ${RUN_TOOL})
target_link_libraries(run_student PRIVATE student_firmware testkit)

# Your unit tests: every .cpp file under student/tests/
file(GLOB STUDENT_TESTS CONFIGURE_DEPENDS student/tests/*.cpp)
add_executable(student_tests ${STUDENT_TESTS} ${TEST_MAIN})
target_link_libraries(student_tests PRIVATE student_firmware testkit)

# ---- Memory lab --------------------------------------------------------------
add_executable(memory_lab_tests memory_lab/tests/memory_lab_tests.cpp ${TEST_MAIN})
target_include_directories(memory_lab_tests PRIVATE memory_lab)
target_link_libraries(memory_lab_tests PRIVATE testkit)

# ---- Teacher material (not given to students) --------------------------------
# cmake -S . -B build -DTEACHER_DIR=<path to the teacher folder>
if(TEACHER_DIR)
    add_subdirectory(${TEACHER_DIR} teacher)
endif()

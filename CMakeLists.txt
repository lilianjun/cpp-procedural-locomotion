cmake_minimum_required(VERSION 3.16)
project(cpp-procedural-locomotion CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

add_compile_options(-Wall -Wextra -Werror)

option(LOCO_SANITIZERS "Build with ASan+UBSan" ON)
if(LOCO_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

# Library: all translation units under src/ (CONFIGURE_DEPENDS picks up new
# files on the next build without editing this file).
file(GLOB_RECURSE LOCO_SOURCES CONFIGURE_DEPENDS src/*.cpp)
add_library(loco STATIC ${LOCO_SOURCES})
target_include_directories(loco PUBLIC include)

# Tests: one binary with every tests/test_*.cpp plus the helpers.
file(GLOB TEST_SOURCES CONFIGURE_DEPENDS tests/test_*.cpp tests/helpers/*.cpp)
add_executable(loco_tests tests/main.cpp ${TEST_SOURCES})
target_link_libraries(loco_tests PRIVATE loco)
target_include_directories(loco_tests PRIVATE tests include)

include(CTest)
add_test(NAME loco_tests COMMAND loco_tests)

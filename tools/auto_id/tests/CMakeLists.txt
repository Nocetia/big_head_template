cmake_minimum_required(VERSION 3.22)
project(auto_id_tests LANGUAGES CXX)

enable_testing()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(auto_id_test auto_id_test.cpp ../auto_id.cpp)
target_include_directories(auto_id_test PRIVATE ..)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(auto_id_test PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME auto_id_test COMMAND auto_id_test)

cmake_minimum_required(VERSION 3.22)
project(plcjs_8aov_host_tests C)
set(CMAKE_C_STANDARD 11)
enable_testing()

add_executable(test_aov test_aov.c
    ../Application/aov/aov_math.c
    ../Application/nvstore/nvstore.c)
target_include_directories(test_aov PRIVATE
    ../Application/aov ../Application/nvstore ../Application/board)
target_compile_options(test_aov PRIVATE -Wall -Wextra -UNDEBUG)
target_link_libraries(test_aov PRIVATE m)
add_test(NAME aov COMMAND test_aov)

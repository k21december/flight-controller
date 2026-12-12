cmake_minimum_required(VERSION 3.16)
project(aether_fc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(fc
    src/types.cpp
    src/pid.cpp
    src/ekf.cpp
    src/gps.cpp
    src/geodesy.cpp
    src/mixer.cpp
    src/controller.cpp
    src/flight.cpp
    src/icm42688.cpp
)
target_include_directories(fc PUBLIC ${CMAKE_SOURCE_DIR}/include)
target_compile_options(fc PRIVATE -Wall -Wextra -Werror -Wpedantic)

add_executable(fc_tests test/tests.cpp)
target_link_libraries(fc_tests PRIVATE fc)
target_compile_options(fc_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)

add_executable(fc_sim sim/simulate.cpp)
target_include_directories(fc_sim PRIVATE ${CMAKE_SOURCE_DIR}/sim)
target_link_libraries(fc_sim PRIVATE fc)
target_compile_options(fc_sim PRIVATE -Wall -Wextra -Werror -Wpedantic)

enable_testing()
add_test(NAME unit COMMAND fc_tests)
add_test(NAME sim COMMAND fc_sim --assert)
set_tests_properties(sim PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
add_test(NAME replay COMMAND ${CMAKE_COMMAND} -DSIM=$<TARGET_FILE:fc_sim> -P ${CMAKE_SOURCE_DIR}/test/replay_roundtrip.cmake)
set_tests_properties(replay PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

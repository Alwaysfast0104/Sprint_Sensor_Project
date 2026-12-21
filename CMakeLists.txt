cmake_minimum_required(VERSION 3.16)
project(Sprint_Sensor_Project LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(sprint_simulator src/SprintSimulator.cpp)
target_include_directories(sprint_simulator PUBLIC include)

add_executable(sprint_demo src/main.cpp)
target_link_libraries(sprint_demo PRIVATE sprint_simulator)

include(CTest)
if(BUILD_TESTING)
    add_executable(test_simulator tests/test_simulator.cpp)
    target_link_libraries(test_simulator PRIVATE sprint_simulator)
    add_test(NAME simulator COMMAND test_simulator)
endif()

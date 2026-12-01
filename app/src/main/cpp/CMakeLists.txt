cmake_minimum_required(VERSION 3.22)
project(stndsoft CXX)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-O2 -fvisibility=hidden -fno-exceptions -fno-rtti)

include(FetchContent)
FetchContent_Declare(dobby
    GIT_REPOSITORY https://github.com/jmpews/Dobby.git
    GIT_TAG master
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(dobby)

add_library(stndsoft SHARED main.cpp)
target_link_libraries(stndsoft dobby log android dl)

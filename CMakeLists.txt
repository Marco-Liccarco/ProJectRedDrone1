cmake_minimum_required(VERSION 3.10)
project(crsf)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# include directories
include_directories(${CMAKE_SOURCE_DIR}/include)
include_directories(${CMAKE_SOURCE_DIR}/external/json/include)
include_directories(${CMAKE_SOURCE_DIR}/external/serialib/lib)

# executable
add_executable(test_crsf
        src/main.cpp
        src/crsf.cpp
        external/serialib/lib/serialib.cpp  
)
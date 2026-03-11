cmake_minimum_required(VERSION 3.10)
project(crsf)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

include_directories(${CMAKE_SOURCE_DIR}/include)
link_directories(${CMAKE_SOURCE_DIR}/lib)

add_executable(test_crsf
	src/main.cpp
	src/crsf.cpp
)

include_directories(
	include
	external/json/include
)
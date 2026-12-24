cmake_minimum_required(VERSION 3.14)
project(anysoap VERSION 0.1.0 LANGUAGES CXX)

# ON when this repo is built directly, OFF when another project pulls it in
string(COMPARE EQUAL "${CMAKE_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}" ANYSOAP_TOP_LEVEL)
if(ANYSOAP_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE "Release")
endif()

option(ANYSOAP_BUILD_EXAMPLES "Build example programs (need alsa, fftw3)" ${ANYSOAP_TOP_LEVEL})
option(ANYSOAP_BUILD_TESTS "Build anysoap tests" ${ANYSOAP_TOP_LEVEL})
option(ANYSOAP_SANITIZE "Build with address/undefined sanitizers" OFF)

if(ANYSOAP_SANITIZE)
	# Applies to the anysoap library as well as the tests
	add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
	add_link_options(-fsanitize=address,undefined)
endif()

add_subdirectory(src)

if(ANYSOAP_BUILD_EXAMPLES)
	add_subdirectory(examples)
endif()

if(ANYSOAP_BUILD_TESTS)
	enable_testing()
	add_subdirectory(tests)
endif()

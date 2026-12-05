cmake_minimum_required(VERSION 3.10)

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE "Release")
endif()

project(anysoap)

option(ANYSOAP_BUILD_TESTS "Build anysoap tests" ON)
option(ANYSOAP_SANITIZE "Build with address/undefined sanitizers" OFF)

if(ANYSOAP_SANITIZE)
	# Applies to the anysoap library as well as the tests
	add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
	add_link_options(-fsanitize=address,undefined)
endif()

find_package(PkgConfig REQUIRED)
pkg_check_modules(SOAPYSDR REQUIRED SoapySDR)

add_subdirectory(anysoap)
add_subdirectory(app)

if(ANYSOAP_BUILD_TESTS)
	enable_testing()
	add_subdirectory(tests)
endif()

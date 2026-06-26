cmake_minimum_required(VERSION 3.10)

if(NOT CMAKE_BUILD_TYPE)
	set(CMAKE_BUILD_TYPE "Release")
endif()

project(anysoap)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SOAPYSDR REQUIRED SoapySDR)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)

add_subdirectory(anysoap)

add_executable(anysoap_app 
	main.cpp
)


target_link_libraries(anysoap_app PRIVATE anysoap ${SOAPYSDR_LIBRARIES} PkgConfig::FFTW3)

target_include_directories(anysoap_app PRIVATE ${SOAPYSDR_INCLUDE_DIRS})

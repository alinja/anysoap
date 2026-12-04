
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)
pkg_check_modules(ALSA REQUIRED alsa)

add_executable(anysoap_test 
	test.cpp
)
target_link_libraries(anysoap_test PRIVATE anysoap ${SOAPYSDR_LIBRARIES} PkgConfig::FFTW3)
target_include_directories(anysoap_test PRIVATE ${SOAPYSDR_INCLUDE_DIRS})

add_executable(anysoap_testtx 
	testtx.cpp
)
target_link_libraries(anysoap_testtx PRIVATE anysoap ${SOAPYSDR_LIBRARIES} PkgConfig::FFTW3)
target_include_directories(anysoap_testtx PRIVATE ${SOAPYSDR_INCLUDE_DIRS})


add_executable(anysoap_radio 
	AlsaThread.cpp
	FmDemodulator.cpp
	FmRadioMpxDecoder.cpp
	anysoap_radio.cpp
)
target_link_libraries(anysoap_radio PRIVATE anysoap ${SOAPYSDR_LIBRARIES} ${ALSA_LIBRARIES} PkgConfig::FFTW3)
target_include_directories(anysoap_radio PRIVATE ${SOAPYSDR_INCLUDE_DIRS} ${ALSA_INCLUDE_DIRS})
target_compile_options(anysoap_radio PRIVATE -g)
target_compile_options(anysoap_radio PRIVATE -Wall -Wextra -std=c++17 -O3)

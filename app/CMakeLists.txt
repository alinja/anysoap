
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)
pkg_check_modules(ALSA REQUIRED alsa)

add_executable(anysoap_test 
	test.cpp
)


target_link_libraries(anysoap_test PRIVATE anysoap ${SOAPYSDR_LIBRARIES} PkgConfig::FFTW3)

target_include_directories(anysoap_test PRIVATE ${SOAPYSDR_INCLUDE_DIRS})

add_executable(alsa 
	AlsaThread.cpp
	alsa.cpp
)

target_include_directories(alsa PRIVATE ${ALSA_INCLUDE_DIRS})
#target_link_libraries(alsa PRIVATE ${ALSA_LIBRARIES} Threads::Threads)
target_link_libraries(alsa PRIVATE ${ALSA_LIBRARIES})
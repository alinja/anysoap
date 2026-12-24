find_package(SoapySDR CONFIG REQUIRED)
find_package(Threads REQUIRED)

# Static by default, shared with -DBUILD_SHARED_LIBS=ON
add_library(anysoap
	Soapy.cpp
	TxThread.cpp
	RxThread.cpp
	HalfbandDecimator.cpp
	PolyDecimator.cpp
	IqCompensator.cpp
	IqModulator.cpp
	PolyInterpolator.cpp
	HalfbandInterpolator.cpp
)
add_library(anysoap::anysoap ALIAS anysoap)

target_compile_features(anysoap PUBLIC cxx_std_17)
target_compile_options(anysoap PRIVATE -Wall -Wextra -O3)
set_target_properties(anysoap PROPERTIES POSITION_INDEPENDENT_CODE ON)

target_include_directories(anysoap PUBLIC
	$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
	$<INSTALL_INTERFACE:include>)

# PUBLIC: our headers include SoapySDR and <thread>, so users need them too
target_link_libraries(anysoap PUBLIC SoapySDR Threads::Threads)

# --- install: makes find_package(anysoap) work ---
include(GNUInstallDirs)
install(TARGETS anysoap EXPORT anysoapTargets)
install(DIRECTORY ${PROJECT_SOURCE_DIR}/include/anysoap
	DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT anysoapTargets NAMESPACE anysoap::
	DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/anysoap)
install(FILES ${PROJECT_SOURCE_DIR}/cmake/anysoapConfig.cmake
	DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/anysoap)

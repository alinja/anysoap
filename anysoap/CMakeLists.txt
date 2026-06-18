
add_library(anysoap STATIC 
	Soapy.cpp
	RxThread.cpp
	HalfbandDecimator.cpp
#	HalfbandDecimatorD.cpp
	PolyDecimator.cpp
)

#target_compile_options(anysoap PRIVATE -g)
target_compile_options(anysoap PRIVATE -ffast-math -O3 -mavx2 -mprefer-vector-width=512)

target_include_directories(anysoap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(anysoap PRIVATE ${SOAPYSDR_LIBRARIES})
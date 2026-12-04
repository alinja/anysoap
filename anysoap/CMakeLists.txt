
add_library(anysoap STATIC 
	Soapy.cpp
	TxThread.cpp
	RxThread.cpp
	HalfbandDecimator.cpp
#	HalfbandDecimatorD.cpp
	PolyDecimator.cpp
	IqCompensator.cpp
	IqModulator.cpp
	PolyInterpolator.cpp
	HalfbandInterpolator.cpp
)

#target_compile_options(anysoap PRIVATE -g)
target_compile_options(anysoap PRIVATE -Wall -Wextra -std=c++17 -O3)

target_include_directories(anysoap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

target_link_libraries(anysoap PRIVATE ${SOAPYSDR_LIBRARIES})
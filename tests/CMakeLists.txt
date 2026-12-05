
add_executable(anysoap_tests
	TestMain.cpp
	support/FakeSdrDevice.cpp
	support/TestSignal.cpp
	test_rx_pipeline.cpp
	test_tx_pipeline.cpp
	test_lifecycle_soapy.cpp
	test_lifecycle_rx.cpp
	test_lifecycle_tx.cpp
	test_usage.cpp
)

target_link_libraries(anysoap_tests PRIVATE anysoap ${SOAPYSDR_LIBRARIES})
target_include_directories(anysoap_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
	${SOAPYSDR_INCLUDE_DIRS}
)
target_compile_options(anysoap_tests PRIVATE -Wall -Wextra -std=c++17)

# One CTest entry per test group. Groups are selected by name prefix (fnmatch pattern).
# Every test runs in its own process with a time limit, see TestMain.cpp.
add_test(NAME anysoap_rx COMMAND anysoap_tests "Rx_*")
add_test(NAME anysoap_tx COMMAND anysoap_tests "Tx_*")
add_test(NAME anysoap_lifecycle COMMAND anysoap_tests "Lifecycle_*")
add_test(NAME anysoap_usage COMMAND anysoap_tests "Usage_*")
set_tests_properties(anysoap_rx anysoap_tx anysoap_lifecycle anysoap_usage PROPERTIES TIMEOUT 120)

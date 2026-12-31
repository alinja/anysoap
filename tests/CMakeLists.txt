
add_executable(anysoap_tests
	TestMain.cpp
	test_public_header.cpp
	support/FakeSdrDevice.cpp
	support/TestSignal.cpp
	test_rx_pipeline.cpp
	test_tx_pipeline.cpp
	test_lifecycle_soapy.cpp
	test_lifecycle_rx.cpp
	test_lifecycle_tx.cpp
	test_errors.cpp
	test_usage.cpp
	test_filter_measure.cpp
	test_filter_rx_passband.cpp
	test_filter_rx_stopband.cpp
	test_filter_rx_clipping.cpp
	test_filter_rx_snr.cpp
	test_filter_tx_passband.cpp
	test_filter_tx_quality.cpp
	test_filter_tx_stages.cpp
	test_filter_tx_clipping.cpp
)

target_link_libraries(anysoap_tests PRIVATE anysoap::anysoap)
target_include_directories(anysoap_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_options(anysoap_tests PRIVATE -Wall -Wextra -std=c++17)

add_executable(anysoap_bench_filters
	bench_filters.cpp
)
target_link_libraries(anysoap_bench_filters PRIVATE anysoap::anysoap)
target_include_directories(anysoap_bench_filters PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_options(anysoap_bench_filters PRIVATE -Wall -Wextra -std=c++17)
# Older glibc versions need librt for clock_gettime() on some 32-bit targets.
if(UNIX AND NOT APPLE)
	find_library(ANYSOAP_RT_LIBRARY rt)
	if(ANYSOAP_RT_LIBRARY)
		target_link_libraries(anysoap_bench_filters PRIVATE ${ANYSOAP_RT_LIBRARY})
	endif()
endif()

# One CTest entry per test group. Groups are selected by name prefix (fnmatch pattern).
# Every test runs in its own process with a time limit, see TestMain.cpp.
add_test(NAME anysoap_rx COMMAND anysoap_tests "Rx_*")
add_test(NAME anysoap_tx COMMAND anysoap_tests "Tx_*")
add_test(NAME anysoap_lifecycle COMMAND anysoap_tests "Lifecycle_*")
add_test(NAME anysoap_errors COMMAND anysoap_tests "Error_*")
add_test(NAME anysoap_usage COMMAND anysoap_tests "Usage_*")
add_test(NAME anysoap_filter_measure COMMAND anysoap_tests --timeout 120 "Filter_MeasureToneSelfTest")
add_test(NAME anysoap_filter_measure_sinad COMMAND anysoap_tests --timeout 120 "Filter_MeasureSinadSelfTest")
add_test(NAME anysoap_filter_measure_spur COMMAND anysoap_tests --timeout 120 "Filter_MeasureSpurSelfTest")
# Filter sweeps run many tones per configuration, so each gets a longer per-test limit
add_test(NAME anysoap_filter_rx_passband COMMAND anysoap_tests --timeout 120 "Filter_Rx_Passband_*")
add_test(NAME anysoap_filter_rx_stopband_lower COMMAND anysoap_tests --timeout 120 "Filter_Rx_AliasRejection_Halfband" "Filter_Rx_AliasRejection_Polyphase" "Filter_Rx_AliasRejection_Auto")
add_test(NAME anysoap_filter_rx_stopband_integer COMMAND anysoap_tests --timeout 180 "Filter_Rx_AliasRejection_IntegerPolyphase" "Filter_Rx_AliasRejection_AutoHighRatio" "Filter_Rx_AliasRejection_HighRatio" "Filter_Rx_AliasRejection_HighRatioLarge")
add_test(NAME anysoap_filter_rx_clipping COMMAND anysoap_tests --timeout 120 "Filter_Rx_Clipping_*")
add_test(NAME anysoap_filter_rx_snr COMMAND anysoap_tests --timeout 120 "Filter_Rx_Snr_*")
add_test(NAME anysoap_filter_tx_passband COMMAND anysoap_tests --timeout 120 "Filter_Tx_Passband")
add_test(NAME anysoap_filter_tx_quality COMMAND anysoap_tests --timeout 300 "Filter_Tx_Quality")
add_test(NAME anysoap_filter_tx_stages COMMAND anysoap_tests --timeout 300 "Filter_Tx_HalfbandStage" "Filter_Tx_PolyStage")
add_test(NAME anysoap_filter_tx_clipping COMMAND anysoap_tests --timeout 120 "Filter_Tx_Clipping")
# Smoke only: verifies the portable benchmark builds and runs, without asserting speed.
add_test(NAME anysoap_bench_filters_poly_dec_smoke
	COMMAND anysoap_bench_filters --filter poly-dec --ratio 2.5 --block 256 --target-ms 5 --trials 1)
add_test(NAME anysoap_bench_filters_hb_dec_smoke
	COMMAND anysoap_bench_filters --filter hb-dec --hb-mode InFsDiv8_Att65dB --block 256 --target-ms 5 --trials 1)
add_test(NAME anysoap_bench_filters_poly_interp_smoke
	COMMAND anysoap_bench_filters --filter poly-interp --ratio 2.0 --block 256 --target-ms 5 --trials 1)
add_test(NAME anysoap_bench_filters_hb_interp_smoke
	COMMAND anysoap_bench_filters --filter hb-interp --hb-mode OutFsDiv64_Att70dB --block 256 --target-ms 5 --trials 1)
set_tests_properties(anysoap_rx anysoap_tx anysoap_lifecycle anysoap_errors anysoap_usage anysoap_filter_measure
	anysoap_filter_measure_sinad anysoap_filter_measure_spur anysoap_bench_filters_poly_dec_smoke anysoap_bench_filters_hb_dec_smoke
	anysoap_bench_filters_poly_interp_smoke anysoap_bench_filters_hb_interp_smoke PROPERTIES TIMEOUT 120)
set_tests_properties(anysoap_filter_rx_passband anysoap_filter_rx_stopband_lower anysoap_filter_rx_stopband_integer anysoap_filter_rx_clipping
	anysoap_filter_rx_snr anysoap_filter_tx_passband anysoap_filter_tx_quality anysoap_filter_tx_stages anysoap_filter_tx_clipping
	PROPERTIES TIMEOUT 600)

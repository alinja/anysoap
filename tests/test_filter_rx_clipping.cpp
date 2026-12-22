#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Rx_Clipping_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"a steady full-scale tone (amplitude 32767) does not wrap or saturate: output matches the same "
	"tone at amplitude 16383 scaled by 32767/16383 within 8 LSB across the usable band")
{
	for(const RxCase& c : halfband_cases()) {
		rx_clipping(c);
	}
}

TEST(Filter_Rx_Clipping_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"a steady full-scale tone (amplitude 32767) does not wrap or saturate: output matches the same "
	"tone at amplitude 16383 scaled by 32767/16383 within 8 LSB across the usable band")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_clipping(c);
	}
}

TEST(Filter_Rx_Clipping_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"a steady full-scale tone (amplitude 32767) does not wrap or saturate: output matches the same "
	"tone at amplitude 16383 scaled by 32767/16383 within 8 LSB across the usable band")
{
	for(const RxCase& c : auto_cases()) {
		rx_clipping(c);
	}
}

TEST(Filter_Rx_Clipping_IntegerPolyphase,
	"anysoap::RxThread::set_decimation_poly_i -> 2-phase PolyDecimator (full RX pipe, no halfband)",
	"a steady full-scale tone does not wrap or saturate for integer ratios 2..15")
{
	for(const RxCase& c : integer_polyphase_cases()) {
		rx_clipping(c);
	}
}

TEST(Filter_Rx_Clipping_HighRatio,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"a steady full-scale tone does not wrap or saturate in the whole high-ratio chain")
{
	for(const RxCase& c : high_ratio_cases()) {
		rx_clipping(c);
	}
}

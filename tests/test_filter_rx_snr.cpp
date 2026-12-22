#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Rx_Snr_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"a steady full-scale tone leaves in-band noise and distortion at least 90 dB below the tone at "
	"the edge, half and quarter of the usable band, for each ratio and bandwidth")
{
	for(const RxCase& c : halfband_cases()) {
		rx_snr(c, kSnrLimitDbHalfband);
	}
}

TEST(Filter_Rx_Snr_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"a steady full-scale tone leaves in-band noise and distortion at least 65 dB below the tone at "
	"the edge, half and quarter of the usable band, for integer and fractional ratios")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_snr(c, kSnrLimitDbPoly);
	}
}

TEST(Filter_Rx_Snr_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"a steady full-scale tone leaves in-band noise and distortion at least 90 dB below the tone at "
	"the edge, half and quarter of the usable band of the pipe set_decimation builds")
{
	for(const RxCase& c : auto_cases()) {
		rx_snr(c, kSnrLimitDbAuto);
	}
}

TEST(Filter_Rx_Snr_IntegerPolyphase,
	"anysoap::RxThread::set_decimation_poly_i -> 2-phase PolyDecimator (full RX pipe, no halfband)",
	"a steady full-scale tone leaves in-band noise and distortion at least 65 dB below the tone for integer ratios 2..15")
{
	for(const RxCase& c : integer_polyphase_cases()) {
		rx_snr(c, kSnrLimitDbPoly);
	}
}

TEST(Filter_Rx_Snr_HighRatio,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"a steady full-scale tone leaves in-band noise and distortion at least 65 dB below the tone in the whole high-ratio chain")
{
	for(const RxCase& c : high_ratio_cases()) {
		rx_snr(c, kSnrLimitDbAuto);
	}
}

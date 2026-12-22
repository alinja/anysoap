#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Rx_Passband_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"gain is flat within +-0.10 dB over the usable band +-fs_in/(2N), for tones of both signs, "
	"for each ratio and bandwidth; a swapped I/Q or wrong coefficients in a stage fail")
{
	for(const RxCase& c : halfband_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"gain is flat within +-0.10 dB over +-85% of the output Nyquist, for tones of both signs, "
	"for integer and fractional ratios")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"gain is flat within +-0.10 dB over the usable band of the pipe set_decimation builds "
	"(the narrower of the halfband and polyphase bands)")
{
	for(const RxCase& c : auto_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_IntegerPolyphase,
	"anysoap::RxThread::set_decimation_poly_i -> 2-phase PolyDecimator (full RX pipe, no halfband)",
	"gain is flat within +-0.20 dB over +-85% of the output Nyquist for integer ratios 2..15")
{
	for(const RxCase& c : integer_polyphase_cases()) {
		rx_passband(c);
	}
}

TEST(Filter_Rx_Passband_HighRatio,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"gain is flat within +-0.20 dB over the usable band of the whole high-ratio chain")
{
	for(const RxCase& c : high_ratio_cases()) {
		rx_passband(c);
	}
}

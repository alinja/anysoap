#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Tx_Passband,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"gain is flat within +-0.10 dB over +-85% of the input Nyquist, for tones of both signs, "
	"for integer and fractional ratios")
{
	for(double ratio : tx_filter_ratios()) {
		tx_passband(ratio);
	}
}

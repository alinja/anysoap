#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Tx_Quality,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"a steady full-scale tone leaves the strongest spur anywhere in the output band at least 65 dB "
	"below the tone (within 1 dB measurement allowance), in-band SNR at least 65 dB over the usable "
	"band and whole-band SNR at least 62 dB, for integer and fractional ratios")
{
	for(double ratio : tx_quality_ratios()) {
		tx_spur_snr(ratio);
	}
}

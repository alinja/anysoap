#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Tx_ImageRejection,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"every image of a tone in the usable band, wrapped modulo 1 into the output Nyquist interval, is at "
	"least 65 dB below the wanted tone, within 1 dB measurement allowance")
{
	for(double ratio : tx_filter_ratios()) {
		tx_images(ratio);
	}
}

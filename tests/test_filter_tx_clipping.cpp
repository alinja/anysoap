#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Tx_Clipping,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"a steady full-scale tone (amplitude 32767) does not wrap or saturate: output matches the same "
	"tone at amplitude 16383 scaled by 32767/16383 within 8 LSB across the usable band")
{
	for(double ratio : tx_filter_ratios()) {
		tx_clipping(ratio);
	}
}

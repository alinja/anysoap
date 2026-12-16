#include <cstdint>
#include <vector>

#include "support/Check.hpp"
#include "support/FilterSpecs.hpp"
#include "support/FilterSweep.hpp"
#include "support/Harness.hpp"

using namespace anysoap_test;

namespace {

const double kRatios[] = {2.0, 3.7, 5.01, 8.0, 9.71, 15.1, 39.7};

}

TEST(Filter_Tx_Passband,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"gain is flat within +-0.10 dB over +-85% of the input Nyquist, for tones of both signs, "
	"for integer and fractional ratios")
{
	for(double ratio : kRatios) {
		tx_passband(ratio);
	}
}

TEST(Filter_Tx_ImageRejection,
	"anysoap::TxThread::set_interpolation -> PolyInterpolator (full TX pipe)",
	"every image of a tone in the usable band, at (k + f)/ratio, is at least 55 dB below the wanted "
	"tone, within 1 dB measurement allowance")
{
	for(double ratio : kRatios) {
		tx_images(ratio);
	}
}

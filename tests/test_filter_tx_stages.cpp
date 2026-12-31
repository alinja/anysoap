#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Tx_HalfbandStage,
	"anysoap::HalfbandInterpolator::process_block (OutFsDiv64_Att70dB chain, no polyphase stage)",
	"a steady full-scale tone through chains of 1, 2, 3, 4, 5 and 6 stages leaves the strongest "
	"spur at least 69 dB below the tone, in-band SNR at least 90 dB and whole-band SNR at least "
	"64 dB")
{
	for(size_t stages : {size_t(1), size_t(2), size_t(3), size_t(4), size_t(5), size_t(6)}) {
		tx_halfband_stage(stages);
	}
}

TEST(Filter_Tx_PolyStage,
	"anysoap::PolyInterpolator::process_block (11 phase bits, no halfband stage)",
	"a steady full-scale tone leaves the strongest spur at least 65 dB below the tone (within 1 dB "
	"allowance), in-band SNR at least 65 dB and whole-band SNR at least 62 dB at the pipeline "
	"ratios up to 40")
{
	for(double ratio : tx_poly_stage_ratios()) {
		tx_poly_stage(ratio);
	}
}

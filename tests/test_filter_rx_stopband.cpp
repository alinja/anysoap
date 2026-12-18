#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Rx_AliasRejection_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"tones that fold into the usable band at the decimator are attenuated by the nominal dB of the "
	"weakest stage (DIV4 70, DIV8 65, DIV16 85, DIV32 55, DIV64 70), within 1 dB measurement allowance")
{
	for(const RxCase& c : halfband_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"tones that fold into +-85% of the output Nyquist are attenuated by at least 55 dB, within 1 dB "
	"measurement allowance")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"aliases into the usable band of the combined pipe are attenuated by the weaker of the halfband "
	"chain and the polyphase spec, within 1 dB measurement allowance")
{
	for(const RxCase& c : auto_cases()) {
		rx_alias(c);
	}
}

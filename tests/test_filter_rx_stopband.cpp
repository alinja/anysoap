#include "support/Check.hpp"
#include "support/FilterCases.hpp"
#include "support/FilterSweep.hpp"

using namespace anysoap_test;

TEST(Filter_Rx_AliasRejection_Halfband,
	"anysoap::RxThread::set_decimation_hb -> HalfbandDecimator chain (full RX pipe, no polyphase)",
	"tones that fold into the usable band at the decimator are attenuated by the nominal dB of the "
	"weakest stage (DIV4 70, DIV8 65, DIV16 85, DIV32 99, DIV64 70), capped at the 90 dB output floor, "
	"within 1 dB measurement allowance")
{
	for(const RxCase& c : halfband_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Polyphase,
	"anysoap::RxThread::set_decimation_poly -> PolyDecimator (full RX pipe, no halfband)",
	"tones that fold into +-85% of the output Nyquist are attenuated by at least 65 dB, within 1 dB "
	"measurement allowance")
{
	for(const RxCase& c : polyphase_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_Auto,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + PolyDecimator (full RX pipe)",
	"aliases into the usable band of the combined pipe are attenuated by the weaker of the halfband "
	"chain and the polyphase spec, within 1 dB measurement allowance; lower ratios only")
{
	// Lower ratios: poly0-only (hb=1) or small halfband chain (hb=2), no integer poly1 pre-stage.
	const std::vector<RxCase> cases = {
		rx_auto(4.0, 1, anysoap::UsableBw::InFsDiv16),
		rx_auto(7.13, 1, anysoap::UsableBw::InFsDiv16),
		rx_auto(10.0, 2, anysoap::UsableBw::InFsDiv16),
		rx_auto(10.0, 2, anysoap::UsableBw::InFsDiv4),
	};
	for(const RxCase& c : cases) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_AutoHighRatio,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"aliases into the usable band of the combined pipe are attenuated by the weaker of the halfband "
	"chain and the polyphase spec, within 1 dB measurement allowance; higher ratios only")
{
	// Higher ratios: halfband chain + integer poly1 pre-stage + fractional poly0.
	const std::vector<RxCase> cases = {
		rx_auto(25.0, 4, anysoap::UsableBw::InFsDiv16),
		rx_auto(31.7, 4, anysoap::UsableBw::InFsDiv64),
		rx_auto(64.0, 8, anysoap::UsableBw::InFsDiv32),
		rx_auto(110.0, 16, anysoap::UsableBw::InFsDiv32),
		rx_auto(233.7, 16, anysoap::UsableBw::InFsDiv64),
	};
	for(const RxCase& c : cases) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_IntegerPolyphase,
	"anysoap::RxThread::set_decimation_poly_i -> 2-phase PolyDecimator (full RX pipe, no halfband)",
	"tones that fold into +-85% of the output Nyquist are attenuated by at least 65 dB for integer ratios 2..15")
{
	for(const RxCase& c : integer_polyphase_cases()) {
		rx_alias(c);
	}
}

TEST(Filter_Rx_AliasRejection_HighRatio,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"aliases into the usable band of the whole high-ratio chain are attenuated by the weakest stage spec")
{
	const std::vector<RxCase> cases = high_ratio_cases();
	for(size_t i = 0; i + 1 < cases.size(); i++) {
		rx_alias(cases[i]);
	}
}

TEST(Filter_Rx_AliasRejection_HighRatioLarge,
	"anysoap::RxThread::set_decimation -> HalfbandDecimator chain + integer poly1 + fractional poly0",
	"aliases into the usable band of the largest high-ratio test chain are attenuated by the weakest "
	"stage spec")
{
	const std::vector<RxCase> cases = high_ratio_cases();
	REQUIRE(!cases.empty());
	rx_alias(cases.back());
}

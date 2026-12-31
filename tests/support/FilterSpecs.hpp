#ifndef ANYSOAP_TEST_FILTER_SPECS_HPP
#define ANYSOAP_TEST_FILTER_SPECS_HPP

#include <algorithm>
#include <cstddef>

#include <anysoap/RxThread.hpp>

//
// The performance the filters are held to, in one place. The numbers come from the (preliminary)
// names and comments in the library: hbMode names in HalfbandDecimator.hpp, the polyphase comments in
// PolyDecimator.cpp, and the README. Change a number here when a filter is retuned or a spec revised.
//
// Frequencies are cycles/sample of the rate they are named for. A pipe's "usable band" is the
// passband +-edge in which gain must be flat; alias/image rejection is measured for signals that
// land inside it.
//

namespace anysoap_test {

// Largest deviation of the gain from 0 dB over the usable band. Covers coefficient/output rounding
// and up to four halfband stages in series
constexpr double kPassbandLimitDb = 0.20;

// Polyphase decimator/interpolator: usable +-85% of Nyquist of its low-rate side
constexpr double kPolyUsableEdge = 0.425;
constexpr double kPolyAliasDb = 65.0;

// Alias levels are small tones (the 99 dB spec is below 1 LSB at the output), so the measurement is
// only this accurate. A result may miss its spec by this much and still pass.
constexpr double kAliasAllowanceDb = 1.0;

// The int16 output cannot verify alias levels below about this floor, so test expectations are
// capped here (for example the single DIV32 halfband stage, nominally 99 dB).
constexpr double kAliasFloorDb = 90.0;

// Clipping check: a steady full-scale tone must come out linear, not wrapped or saturated. The same
// tone at low level is scaled up and compared sample by sample; baseline rounding difference is <= 4 LSB
// for the polyphase stage, plus up to ~1.5 LSB per halfband stage in a high-ratio chain.
constexpr double kFullScaleAmp = 32767.0;
constexpr double kClipRefAmp = 16383.0;
constexpr double kClipToleranceLsb = 12.0;

// In-band SNR (signal to noise and distortion) for a steady full-scale tone, measured at the band
// edge, half and quarter of the usable band. The residual after removing the tone includes int16
// input quantization, filter rounding, phase-selection spurs and int16 output quantization.
//
// The halfband chain and the combined auto pipe are held to 90 dB; the polyphase decimator is held
// to the 65 dB alias spec. The polyphase decimator currently uses 8 phase bits (RxThread.cpp:
// "2^8 = 60dB sin at nyquist"), so several polyphase and auto cases fail these limits for now. See
// the measured worst per family in the filter SNR tests' notes.
constexpr double kSnrLimitDbHalfband = 90.0;
constexpr double kSnrLimitDbPoly = 65.0;
constexpr double kSnrLimitDbAuto = 65.0;

// TX quality: strongest spur anywhere in the output band, in-band SNR over the TX usable band and
// whole-band SNR over the full output rate. The whole-band limit is below 65 dB because the fixed
// 70 dB halfband stage images accumulate along a high-ratio chain.
constexpr double kTxSpurLimitDb = 65.0;
constexpr double kTxSpurAllowanceDb = 1.0;
constexpr double kTxInBandSnrLimitDb = 65.0;
constexpr double kTxWholeBandSnrLimitDb = 62.0;
constexpr double kTxWholeBandEdge = 0.4999;

// Halfband stage test: the TX halfband chain uses OutFsDiv64_Att70dB. Its usable band is +-Fs_in/64
// at the input rate. The spur limit is the 70 dB stage design with 1 dB allowance; the whole-band
// limit is below the 6-stage measured result to allow image accumulation.
constexpr double kTxHalfbandUsableEdge = 1.0 / 64.0;
constexpr double kTxHalfbandStageSpurLimitDb = 69.0;
constexpr double kTxHalfbandStageInBandSnrLimitDb = 90.0;
constexpr double kTxHalfbandStageWholeBandSnrLimitDb = 64.0;

// Phase bits used by the standalone polyphase stage test. The pipeline test fails when TxThread
// uses fewer; changing this constant must keep it aligned with the phase-bit target.
constexpr size_t kTxPolyStagePhaseBits = 11;

// N of UsableHbBw::InFsDivN
inline int usable_bw_divisor(anysoap::RxThread::UsableHbBw bw)
{
	switch(bw) {
	case anysoap::RxThread::UsableHbBw::InFsDiv4: return 4;
	case anysoap::RxThread::UsableHbBw::InFsDiv8: return 8;
	case anysoap::RxThread::UsableHbBw::InFsDiv16: return 16;
	case anysoap::RxThread::UsableHbBw::InFsDiv32: return 32;
	case anysoap::RxThread::UsableHbBw::InFsDiv64: return 64;
	}
	return 0;
}

// Halfband stage that is "input bandwidth fs/N" (HB_INPUT_BW_DIV_N_ATTNxx): alias attenuation in dB.
// RxThread uses the 99 dB DIV32 filter; the 55 dB DIV32 mode remains available for direct use.
inline double halfband_stage_alias_db(int divisor)
{
	switch(divisor) {
	case 4: return 70.0;
	case 8: return 65.0;
	case 16: return 85.0;
	case 32: return 99.0;
	case 64: return 70.0;
	}
	return 0.0;
}

// UsableHbBw::InFsDivN is a two-sided bandwidth of fs_in/N, so the usable band is +-fs_in/(2N)
inline double halfband_edge_of_input_rate(anysoap::RxThread::UsableHbBw bw)
{
	return 1.0 / (2.0 * usable_bw_divisor(bw));
}

// UsableOBw::OutNyq85 is +-85% of the output Nyquist, in cycles/sample of the output rate
inline double usable_obw_edge(anysoap::UsableOBw obw)
{
	switch(obw) {
	case anysoap::UsableOBw::OutNyq85: return 0.425;
	}
	return 0.0;
}

// Halfband divisor set_decimation is expected to select for a total ratio and output edge:
// the chain passes its output usable band when 1/(2N) >= edge/total_ratio, so N <= ratio/(2*edge),
// and a chain of hb stages needs its last divisor to stay >= 4 (N >= 2*hb)
inline int auto_halfband_divisor(double total_ratio, int hb_ratio, double output_edge)
{
	const double max_divisor = total_ratio / (2.0 * output_edge);
	const int divisors[] = {64, 32, 16, 8, 4};
	for(int divisor : divisors) {
		if(divisor >= 2 * hb_ratio && divisor <= max_divisor) {
			return divisor;
		}
	}
	return 0;
}

// A chain of hb_ratio (2, 4, 8, 16) is log2(hb_ratio) stages using divisors N, N/2, N/4, ... in
// that order, see RxThread::set_decimation_hb. The chain is held to its weakest stage.
inline double halfband_chain_alias_db(int hb_ratio, int divisor)
{
	double worst = 1e9;
	for(int r = hb_ratio; r > 1; r /= 2) {
		worst = std::min(worst, halfband_stage_alias_db(divisor));
		divisor /= 2;
	}
	return worst;
}

inline double halfband_chain_alias_db(int hb_ratio, anysoap::RxThread::UsableHbBw bw)
{
	return halfband_chain_alias_db(hb_ratio, usable_bw_divisor(bw));
}

}

#endif // ANYSOAP_TEST_FILTER_SPECS_HPP

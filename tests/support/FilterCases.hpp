#ifndef ANYSOAP_TEST_FILTER_CASES_HPP
#define ANYSOAP_TEST_FILTER_CASES_HPP

#include <vector>

#include "FilterSweep.hpp"

namespace anysoap_test {

// Single halfband configurations. Each hb ratio is the chain of stages for a RxThread::UsableHbBw, see set_decimation_hb
inline std::vector<RxCase> halfband_cases()
{
	return {
		rx_halfband(2, anysoap::RxThread::UsableHbBw::InFsDiv4),
		rx_halfband(2, anysoap::RxThread::UsableHbBw::InFsDiv8),
		rx_halfband(2, anysoap::RxThread::UsableHbBw::InFsDiv16),
		rx_halfband(2, anysoap::RxThread::UsableHbBw::InFsDiv32),
		rx_halfband(2, anysoap::RxThread::UsableHbBw::InFsDiv64),
		rx_halfband(4, anysoap::RxThread::UsableHbBw::InFsDiv8),
		rx_halfband(4, anysoap::RxThread::UsableHbBw::InFsDiv64),
		rx_halfband(8, anysoap::RxThread::UsableHbBw::InFsDiv16),
		rx_halfband(8, anysoap::RxThread::UsableHbBw::InFsDiv64),
		rx_halfband(16, anysoap::RxThread::UsableHbBw::InFsDiv32),
		rx_halfband(16, anysoap::RxThread::UsableHbBw::InFsDiv64),
	};
}

inline std::vector<RxCase> polyphase_cases()
{
	return {
		//rx_poly(1.01), // currently fails
		rx_poly(1.17),
		rx_poly(1.5),
		rx_poly(2.0),
		rx_poly(3.78),
		rx_poly(5.0),
		rx_poly(5.72),
		rx_poly(7.73),
		rx_poly(14.97),
	};
}

// Direct integer polyphase pre-stage, the 2-phase PolyDecimator used by set_decimation high ratios
inline std::vector<RxCase> integer_polyphase_cases()
{
	return {
		rx_poly_i(2),
		rx_poly_i(3),
		rx_poly_i(4),
		rx_poly_i(5),
		rx_poly_i(6),
		rx_poly_i(7),
		rx_poly_i(8),
		rx_poly_i(9),
		rx_poly_i(10),
		rx_poly_i(11),
		rx_poly_i(12),
		rx_poly_i(13),
		rx_poly_i(14),
		rx_poly_i(15),
	};
}

// set_decimation(ratio, obw): up to 15 polyphase only, above that halfband stages in front,
// selected from the output usable band. Ratios leaving more than 15 after the halfband chain
// use the integer pre-stage plus fractional stage.
inline std::vector<RxCase> auto_cases()
{
	return {
		rx_auto(4.0, 1, anysoap::UsableOBw::OutNyq85),
		rx_auto(7.13, 1, anysoap::UsableOBw::OutNyq85),
		rx_auto(10.0, 2, anysoap::UsableOBw::OutNyq85),
		rx_auto(25.0, 4, anysoap::UsableOBw::OutNyq85),
		rx_auto(31.7, 4, anysoap::UsableOBw::OutNyq85),
		rx_auto(64.0, 8, anysoap::UsableOBw::OutNyq85),
		rx_auto(110.0, 16, anysoap::UsableOBw::OutNyq85),
		rx_auto(233.7, 16, anysoap::UsableOBw::OutNyq85),
	};
}

// Whole chains that need both polyphase stages: halfband x integer poly1 x fractional poly0
inline std::vector<RxCase> high_ratio_cases()
{
	return {
		rx_auto(250.0, 16, anysoap::UsableOBw::OutNyq85), // residual 15.625 = 10 x 1.5625
		//rx_auto(337.0, 16, anysoap::UsableOBw::OutNyq85), // residual 21.0625 = 14 x 1.5045
		rx_auto(360.0, 16, anysoap::UsableOBw::OutNyq85), // residual 22.5 = 15 x 1.5
	};
}

inline std::vector<double> tx_filter_ratios()
{
	return {1.17, 2.0, 2.5, 3.0, 3.78, 5.01, 5.72, 7.73, 9.71, 15.1, 39.7, 111.7, 381.7, 1781.7};
}

inline std::vector<double> tx_quality_ratios()
{
	std::vector<double> r = tx_filter_ratios();
	//r.push_back(2.5);
	//r.push_back(3.0);
	return r;
}

// Direct polyphase stage configurations: the pipeline ratios up to 40, where no halfband stage is
// needed by set_interpolation().
inline std::vector<double> tx_poly_stage_ratios()
{
	return {1.17, 2.0, 2.5, 3.0, 3.78, 5.01, 5.72, 7.73, 9.71, 15.1, 39.7};
}

}

#endif // ANYSOAP_TEST_FILTER_CASES_HPP

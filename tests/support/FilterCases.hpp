#ifndef ANYSOAP_TEST_FILTER_CASES_HPP
#define ANYSOAP_TEST_FILTER_CASES_HPP

#include <vector>

#include "FilterSweep.hpp"

namespace anysoap_test {

// Single halfband configurations. Each hb ratio is the chain of stages for a UsableBw, see set_decimation_hb
inline std::vector<RxCase> halfband_cases()
{
	return {
		rx_halfband(2, anysoap::UsableBw::InFsDiv4),
		rx_halfband(2, anysoap::UsableBw::InFsDiv8),
		rx_halfband(2, anysoap::UsableBw::InFsDiv16),
		rx_halfband(2, anysoap::UsableBw::InFsDiv32),
		rx_halfband(2, anysoap::UsableBw::InFsDiv64),
		rx_halfband(4, anysoap::UsableBw::InFsDiv8),
		rx_halfband(4, anysoap::UsableBw::InFsDiv64),
		rx_halfband(8, anysoap::UsableBw::InFsDiv16),
		rx_halfband(8, anysoap::UsableBw::InFsDiv64),
		rx_halfband(16, anysoap::UsableBw::InFsDiv32),
		rx_halfband(16, anysoap::UsableBw::InFsDiv64),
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

// set_decimation(ratio, bw): up to 8 polyphase only, above that halfband stages (bw matters) in front
inline std::vector<RxCase> auto_cases()
{
	return {
		rx_auto(4.0, 1, anysoap::UsableBw::InFsDiv16),
		rx_auto(7.13, 1, anysoap::UsableBw::InFsDiv16),
		rx_auto(10.0, 2, anysoap::UsableBw::InFsDiv16),
		rx_auto(10.0, 2, anysoap::UsableBw::InFsDiv4),
		rx_auto(25.0, 4, anysoap::UsableBw::InFsDiv16),
		rx_auto(31.7, 4, anysoap::UsableBw::InFsDiv64),
		rx_auto(64.0, 8, anysoap::UsableBw::InFsDiv32),
		rx_auto(110.0, 16, anysoap::UsableBw::InFsDiv32),
		rx_auto(233.7, 16, anysoap::UsableBw::InFsDiv64),
		//rx_auto(337.0, 16, anysoap::UsableBw::InFsDiv64), // not yet supported
	};
}

inline std::vector<double> tx_filter_ratios()
{
	return {2.0, 3.7, 5.01, 8.0, 9.71, 15.1, 39.7};
}

}

#endif // ANYSOAP_TEST_FILTER_CASES_HPP

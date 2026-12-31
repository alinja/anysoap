#ifndef ANYSOAP_TEST_FILTER_SWEEP_HPP
#define ANYSOAP_TEST_FILTER_SWEEP_HPP

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "Check.hpp"
#include "FilterSpecs.hpp"
#include "Harness.hpp"
#include "TestSignal.hpp"

//
// Frequency-domain measurements of the full RX/TX data pipes (fake device -> Soapy -> RxThread/TxThread
// -> callback), one tone per run:
//
//   * passband: tones across the usable band, gain relative to the input tone
//   * alias (RX): tones that land in the usable band only by folding at the decimator; level relative
//     to the input tone
//   * image (TX): tone in the usable band; every image the interpolator leaves is measured against
//     the wanted tone
//
// A configuration is one line in a table (RxCase / an interpolation ratio). Measured numbers are always
// printed; the specs they are compared to are in FilterSpecs.hpp.
//
// Output sample of an RX pipe with total ratio R: a tone at f_in comes out at
// wrap(wrap(wrap(f_in*hb)*poly_i)*poly) where hb is the integer halfband ratio, poly_i an optional
// integer polyphase pre-stage and poly the fractional polyphase stage. The wraps matter because
// decimation folds the spectrum: a tone must be given in the principal range +-0.5 of the rate it
// enters a stage at, which is why alias tones are described by three zone numbers: k (fold of the
// fractional polyphase stage), m (fold of the integer polyphase stage) and j (fold of the halfband chain).
//

namespace anysoap_test {

constexpr size_t kFilterBlock = 4096;
constexpr double kToneAmp = 28000.0;   // -1.2 dBFS: best dynamic range for tiny alias tones, no overshoot
constexpr size_t kPassbandOut = 8192;  // measured output samples per run
constexpr size_t kAliasOut = 4096;
constexpr double kUnitQ28 = 268435456.0;

inline std::string fixed(double v, int prec, bool sign = false)
{
	std::ostringstream os;
	os << std::fixed << std::setprecision(prec);
	if(sign) {
		os << std::showpos;
	}
	os << v;
	return os.str();
}

// Fixed-width case/result columns shared by the passband and alias/image tests. The case line
// columns are case name, ratio and usable band; the result line columns are measured, limit,
// [allowance,] margin and result. The third case column (usable) starts where the third result
// column (allowance for alias/image, margin for passband) starts.
constexpr int kCaseNameWidth = 16;
constexpr int kRatioWidth = 10;
constexpr int kMeasuredWidth = 16;
constexpr int kLimitWidth = 10;
constexpr int kThirdWidth = 10;
constexpr int kMarginWidth = 10;

inline std::string case_line(const std::string& name, const std::string& ratio, const std::string& usable)
{
	std::ostringstream os;
	os << std::left << std::setw(kCaseNameWidth) << name << ' ' << std::setw(kRatioWidth) << ratio << ' ' << usable;
	return os.str();
}

inline std::string passband_note(double measured_db, double limit_db, double margin_db, bool ok)
{
	std::ostringstream os;
	os << std::left << std::setw(kMeasuredWidth) << (fixed(measured_db, 4) + " dB") << ' '
		<< std::setw(kLimitWidth) << ("<=" + fixed(limit_db, 2) + " dB") << ' '
		<< std::setw(kThirdWidth) << (fixed(margin_db, 4) + " dB") << ' '
		<< (ok ? "PASS" : "FAIL");
	return os.str();
}

inline std::string alias_note(double measured_db, double limit_db, double allowance_db, double margin_db,
	bool floor_limited, bool ok)
{
	std::ostringstream os;
	const std::string measured = std::string(floor_limited ? ">=" : "") + fixed(measured_db, 1) + " dB";
	os << std::left << std::setw(kMeasuredWidth) << measured << ' '
		<< std::setw(kLimitWidth) << (">=" + fixed(limit_db, 1) + " dB") << ' '
		<< std::setw(kThirdWidth) << (fixed(allowance_db, 1) + " dB") << ' '
		<< std::setw(kMarginWidth) << (fixed(margin_db, 1, margin_db > 0.0) + " dB") << ' '
		<< (ok ? "PASS" : "FAIL");
	return os.str();
}

// ---- RX ----

enum class RxKind { Halfband, Polyphase, IntegerPolyphase, Auto };

struct RxCase {
	std::string name;
	RxKind kind;
	double ratio;          // Polyphase/IntegerPolyphase: its ratio. Auto: total ratio asked for. Halfband: unused
	int hb;                // halfband ratio (1 = none); for Auto the one set_decimation is expected to pick
	anysoap::RxThread::UsableHbBw bw;  // input bandwidth for direct halfband cases
	anysoap::UsableOBw obw; // output bandwidth for Auto cases
};

inline RxCase rx_halfband(int hb, anysoap::RxThread::UsableHbBw bw)
{
	return RxCase{"HB x" + std::to_string(hb) + " DIV" + std::to_string(usable_bw_divisor(bw)),
		RxKind::Halfband, static_cast<double>(hb), hb, bw, anysoap::UsableOBw::OutNyq85};
}

inline RxCase rx_poly(double ratio)
{
	return RxCase{"Poly " + fixed(ratio, 2), RxKind::Polyphase, ratio, 1,
		anysoap::RxThread::UsableHbBw::InFsDiv16, anysoap::UsableOBw::OutNyq85};
}

inline RxCase rx_poly_i(int ratio)
{
	return RxCase{"PolyI " + std::to_string(ratio), RxKind::IntegerPolyphase, static_cast<double>(ratio), 1,
		anysoap::RxThread::UsableHbBw::InFsDiv16, anysoap::UsableOBw::OutNyq85};
}

inline RxCase rx_auto(double ratio, int hb, anysoap::UsableOBw obw)
{
	return RxCase{"Auto " + fixed(ratio, 0) + " 85%NYQ", RxKind::Auto, ratio, hb,
		anysoap::RxThread::UsableHbBw::InFsDiv16, obw};
}

// What a configured RX pipe is expected to be, derived from the case and the ratio the library returned
struct RxPlan {
	uint32_t q28 = 0;      // fractional polyphase ratio as returned by the library, 0 = no polyphase stage
	int hb = 1;
	int poly_i = 1;        // integer polyphase pre-stage ratio
	bool has_poly_i = false;
	double poly = 1.0;     // fractional polyphase stage ratio
	bool has_poly = false;
	double ratio = 1.0;    // total
	double edge = 0.5;     // usable band, cycles/sample of the output rate
	double alias_db = 0.0;
};

inline uint32_t configure_rx(const RxCase& c, anysoap::RxThread& rx)
{
	switch(c.kind) {
	case RxKind::Halfband:
		rx.set_decimation_hb(c.hb, c.bw);
		return 0;
	case RxKind::Polyphase: {
		const uint32_t q28 = static_cast<uint32_t>(kUnitQ28 * c.ratio);
		rx.set_decimation_poly(q28);
		return q28;
	}
	case RxKind::IntegerPolyphase:
		rx.set_decimation_poly_i(static_cast<int>(std::llround(c.ratio)));
		return 0;
	case RxKind::Auto:
		return rx.set_decimation(c.ratio, c.obw);
	}
	return 0;
}

inline RxPlan make_rx_plan(const RxCase& c, uint32_t q28)
{
	RxPlan p;
	p.q28 = q28;
	p.hb = c.kind == RxKind::Halfband || c.kind == RxKind::Auto ? c.hb : 1;
	p.has_poly = c.kind == RxKind::Polyphase || c.kind == RxKind::Auto;
	p.has_poly_i = c.kind == RxKind::IntegerPolyphase;

	if(c.kind == RxKind::Polyphase) {
		p.poly = q28 / kUnitQ28;
	} else if(c.kind == RxKind::IntegerPolyphase) {
		p.has_poly = false;
		p.poly_i = static_cast<int>(std::llround(c.ratio));
	} else if(c.kind == RxKind::Auto) {
		const double residual = c.ratio / p.hb;
		if(residual > 15.0) {
			// Same split rule as RxThread::set_decimation: largest integer <= 15 leaving poly0 >= 1.5
			int n = std::min(15, static_cast<int>(std::floor(residual / 1.5)));
			while(n > 1 && residual / n < 1.5) {
				n--;
			}
			const uint32_t poly0_q28 = static_cast<uint32_t>(std::llround(residual / n * kUnitQ28));
			p.has_poly_i = true;
			p.poly_i = n;
			p.poly = poly0_q28 / kUnitQ28;
		} else {
			p.poly = q28 / kUnitQ28;
		}
	}
	p.ratio = p.hb * p.poly_i * p.poly;

	p.alias_db = 1e9;
	if(p.hb > 1) {
		if(c.kind == RxKind::Auto) {
			const double output_edge = usable_obw_edge(c.obw);
			const int divisor = auto_halfband_divisor(c.ratio, p.hb, output_edge);
			REQUIRE(divisor != 0);
			p.edge = std::min(p.edge, output_edge);
			p.alias_db = std::min(p.alias_db, halfband_chain_alias_db(p.hb, divisor));
		} else {
			p.edge = std::min(p.edge, p.ratio * halfband_edge_of_input_rate(c.bw));
			p.alias_db = std::min(p.alias_db, halfband_chain_alias_db(p.hb, c.bw));
		}
	}
	if(p.has_poly || p.has_poly_i) {
		p.edge = std::min(p.edge, kPolyUsableEdge);
		p.alias_db = std::min(p.alias_db, kPolyAliasDb);
	}
	p.alias_db = std::min(p.alias_db, kAliasFloorDb);
	return p;
}

// Configures a pipe the way the test will, without running it
inline RxPlan plan_for(const RxCase& c)
{
	anysoap::RxThread rx(kFilterBlock);
	const uint32_t q28 = configure_rx(c, rx);
	const RxPlan p = make_rx_plan(c, q28);
	if(c.kind == RxKind::Auto) {
		// Both the halfband ratio and the polyphase ratio matter for the specs, so the case must match the library
		REQUIRE(std::fabs(p.ratio - c.ratio) <= 1e-6 * c.ratio);
		if(c.ratio / c.hb > 15.0) {
			// Two-stage configurations return the fractional polyphase ratio q28
			const double residual = c.ratio / c.hb;
			int n = std::min(15, static_cast<int>(std::floor(residual / 1.5)));
			while(n > 1 && residual / n < 1.5) {
				n--;
			}
			const uint32_t expected = static_cast<uint32_t>(std::llround((residual / n) * kUnitQ28));
			REQUIRE_EQ(q28, expected);
		}
	}
	return p;
}

struct ToneRun {
	double amp = 0.0;    // amplitude measured at the expected frequency
	double floor = 0.0;  // largest amplitude found at a few frequencies where nothing should be
};

// Sends a tone at f_in thru the configured pipe and measures what comes out at g (cycles/sample of the output)
inline ToneRun run_rx_tone(const RxCase& c, const RxPlan& plan, double f_in, double g, size_t n_out)
{
	size_t k_in = static_cast<size_t>(std::ceil((n_out + kSkipTransient + 16) * plan.ratio));
	k_in = (k_in + kFilterBlock - 1) / kFilterBlock * kFilterBlock;
	const std::vector<int16_t> input = tone_vector(k_in, f_in, kToneAmp);

	uint32_t q28 = 0;
	RxResult out = run_rx(input, kFilterBlock, [&](anysoap::RxThread& rx) { q28 = configure_rx(c, rx); });
	REQUIRE_EQ(q28, plan.q28);

	const size_t n = out.data.size() / 2;
	REQUIRE(std::fabs(static_cast<double>(n) - k_in / plan.ratio) <= 4.0); // the table agrees with the library
	REQUIRE(n >= kSkipTransient + n_out);

	const int16_t* iq = out.data.data() + 2 * kSkipTransient;
	ToneRun r;
	r.amp = measure_tone(iq, n_out, g).amp;
	const double probes[] = {0.10, -0.13, 0.31};
	for(double off : probes) {
		r.floor = std::max(r.floor, measure_tone(iq, n_out, wrap_freq(g + off)).amp);
	}
	return r;
}

inline void rx_passband(const RxCase& c)
{
	const RxPlan plan = plan_for(c);
	set_context(case_line(c.name, "R=" + fixed(plan.ratio, 3), "usable +-" + fixed(plan.edge, 4)));

	const double fractions[] = {-1.0, -0.8, -0.6, -0.4, -0.2, 0.2, 0.4, 0.6, 0.8, 1.0};
	double lo = 1e9;
	double hi = -1e9;
	for(double fr : fractions) {
		const double g = fr * plan.edge;
		const double f_in = g / plan.ratio;
		const ToneRun r = run_rx_tone(c, plan, f_in, g, kPassbandOut);
		const double gain_db = to_db(r.amp / kToneAmp);
		lo = std::min(lo, gain_db);
		hi = std::max(hi, gain_db);
		if(verbose()) {
			pass(cat("out ", fixed(g, 4, true), " (in ", fixed(f_in, 5, true), "): gain ", fixed(gain_db, 4, true), " dB"));
		}
	}
	const double worst_dev = std::max(hi, -lo);
	const double margin = kPassbandLimitDb - worst_dev;
	const bool ok = worst_dev <= kPassbandLimitDb;
	note(passband_note(worst_dev, kPassbandLimitDb, margin, ok));
	CHECK_LE(-lo, kPassbandLimitDb);
	CHECK_LE(hi, kPassbandLimitDb);
}

// Zone numbers worth trying for a fold by ratio n: the nearest ones and the farthest one
inline std::vector<int> zone_set(double n)
{
	std::set<int> z;
	const int far = static_cast<int>(std::floor(n / 2));
	for(int c : {1, 2, 3, far}) {
		if(c >= 1 && c <= std::ceil(n / 2)) {
			z.insert(c);
			z.insert(-c);
		}
	}
	return std::vector<int>(z.begin(), z.end());
}

struct AliasPoint {
	int k;          // fold of the fractional polyphase stage
	int m;          // fold of the integer polyphase stage
	int j;          // fold of the halfband chain
	double g;       // where it lands in the output, cycles/sample
	double f_in;    // the tone to send
};

// Input tones that come out at g in +-edge only because of aliasing: in-band content (k = m = j = 0)
// is the passband test. Each active stage is exercised on its own, pairwise at the nearest fold, and
// all three together when all are active.
inline std::vector<AliasPoint> alias_points(const RxPlan& plan)
{
	std::set<std::tuple<int, int, int>> zones; // (k, m, j)
	const std::vector<int> kz = plan.has_poly ? zone_set(plan.poly) : std::vector<int>();
	const std::vector<int> mz = plan.has_poly_i ? zone_set(plan.poly_i) : std::vector<int>();
	const std::vector<int> jz = plan.hb > 1 ? zone_set(plan.hb) : std::vector<int>();
	for(int k : kz) {
		zones.insert({k, 0, 0});
	}
	for(int m : mz) {
		zones.insert({0, m, 0});
	}
	for(int j : jz) {
		zones.insert({0, 0, j});
	}
	if(!kz.empty() && !mz.empty()) {
		for(int k : {-1, 1}) {
			for(int m : {-1, 1}) {
				zones.insert({k, m, 0});
			}
		}
	}
	if(!mz.empty() && !jz.empty()) {
		for(int m : {-1, 1}) {
			for(int j : {-1, 1}) {
				zones.insert({0, m, j});
			}
		}
	}
	if(!kz.empty() && !jz.empty()) {
		for(int k : {-1, 1}) {
			for(int j : {-1, 1}) {
				zones.insert({k, 0, j});
			}
		}
	}
	if(!kz.empty() && !mz.empty() && !jz.empty()) {
		for(int k : {-1, 1}) {
			for(int m : {-1, 1}) {
				for(int j : {-1, 1}) {
					zones.insert({k, m, j});
				}
			}
		}
	}

	const double poly0 = plan.has_poly ? plan.poly : 1.0;
	const double poly1 = plan.has_poly_i ? plan.poly_i : 1.0;
	const double fractions[] = {-1.0, -0.9, -0.8, -0.3, 0.0, 0.3, 0.8, 0.9, 1.0};
	std::vector<AliasPoint> points;
	for(const auto& z : zones) {
		const int k = std::get<0>(z);
		const int m = std::get<1>(z);
		const int j = std::get<2>(z);
		for(double fr : fractions) {
			const double g = fr * plan.edge;
			const double f_mid = (k + g) / poly0;
			if(std::fabs(f_mid) > 0.499) {
				continue;
			}
			const double f_hb = (m + f_mid) / poly1;
			if(std::fabs(f_hb) > 0.499) {
				continue;
			}
			const double f_in = (j + f_hb) / plan.hb;
			if(std::fabs(f_in) > 0.499) {
				continue;
			}
			points.push_back(AliasPoint{k, m, j, g, f_in});
		}
	}
	return points;
}

inline void rx_alias(const RxCase& c)
{
	const RxPlan plan = plan_for(c);
	set_context(case_line(c.name, "R=" + fixed(plan.ratio, 3), "usable +-" + fixed(plan.edge, 4)));

	const std::vector<AliasPoint> points = alias_points(plan);
	REQUIRE(!points.empty());

	double worst = 1e9;
	AliasPoint where{};
	bool floor_limited = false;
	for(const AliasPoint& p : points) {
		const ToneRun r = run_rx_tone(c, plan, p.f_in, p.g, kAliasOut);
		const bool limited = r.amp <= 0.0 || r.amp < 2.0 * r.floor;
		double attn = to_db(kToneAmp / r.amp);
		if(limited) {
			// Below the measurement floor only a lower bound is known. Cap it at the test floor so
			// an exact-zero output does not turn into an infinite (or sentinel) value.
			const double bound = r.floor > 0.0 ? to_db(kToneAmp / std::max(r.amp, r.floor)) : kAliasFloorDb;
			attn = std::min(bound, kAliasFloorDb);
		}
		if(verbose()) {
			pass(cat("k=", p.k, " m=", p.m, " j=", p.j, " lands at ", fixed(p.g, 4, true), " (in ", fixed(p.f_in, 5, true), "): ",
				limited ? ">= " : "", fixed(attn, 1), " dB", limited ? " (measurement floor)" : ""));
		}
		if(attn < worst) {
			worst = attn;
			where = p;
			floor_limited = limited;
		}
	}
	if(verbose()) {
		pass(cat("worst fold k=", where.k, " m=", where.m, " j=", where.j, " at ", fixed(where.g, 4, true), ", ",
			points.size(), " points"));
	}

	const double margin = worst - plan.alias_db;
	const bool ok = margin >= -kAliasAllowanceDb;
	note(alias_note(worst, plan.alias_db, kAliasAllowanceDb, margin, floor_limited, ok));
	CHECK_GE(worst, plan.alias_db - kAliasAllowanceDb);
}

// ---- TX ----

struct TxMeasure {
	double wanted = 0.0; // amplitude of the interpolated tone
};

// Swallows what the library prints to stdout while it configures, to keep the test output readable
struct QuietCout {
	std::ostringstream sink;
	std::streambuf* old;
	QuietCout() : old(std::cout.rdbuf(sink.rdbuf())) {}
	~QuietCout() { std::cout.rdbuf(old); }
};

// Interpolation ratio the library actually uses for a request, from the q28 it returns
inline double tx_actual_ratio(uint32_t total_q28)
{
	return kUnitQ28 / total_q28;
}

// set_interpolation() returns the polyphase ratio q28. The total ratio keeps the halfband
// factor, which is the factor between the polyphase q28 and the total q28 for the requested ratio.
inline double tx_total_ratio_for(double requested_ratio, uint32_t poly_q28)
{
	const uint32_t total_q28 = static_cast<uint32_t>(kUnitQ28 / requested_ratio);
	const uint32_t hb_ratio = poly_q28 / total_q28;
	return tx_actual_ratio(poly_q28 / hb_ratio);
}

inline double plan_tx_ratio(double ratio)
{
	anysoap::TxThread tx(kFilterBlock);
	uint32_t poly_q28 = 0;
	{
		QuietCout quiet;
		poly_q28 = tx.set_interpolation(ratio);
	}
	return tx_total_ratio_for(ratio, poly_q28);
}


// Runs a tone at f_in (cycles/sample of the TX input) thru a TX pipe interpolating by ratio and measures the wanted
// tone. The filter transient is in input samples, so its output length scales with the interpolation ratio.
inline TxMeasure run_tx_tone(double ratio, double f_in, double& actual_ratio)
{
	const size_t n_out = kPassbandOut;
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * ratio));
	const size_t target = skip + n_out + 64;
	uint32_t q28 = 0;
	TxSource source = TxSource::tone(f_in, kToneAmp);
	TxResult out = run_tx(source, kFilterBlock, [&](anysoap::TxThread& tx) {
		QuietCout quiet;
		q28 = tx.set_interpolation(ratio);
	}, target);
	actual_ratio = tx_total_ratio_for(ratio, q28);

	REQUIRE(out.capture.size() / 2 >= skip + n_out);
	const int16_t* iq = out.capture.data() + 2 * skip;

	const double wanted_f = wrap_freq(f_in / actual_ratio);
	TxMeasure m;
	m.wanted = measure_tone(iq, n_out, wanted_f).amp;
	return m;
}

inline void tx_passband(double ratio)
{
	const double planned = plan_tx_ratio(ratio);
	set_context(case_line("Interp " + fixed(ratio, 2), "R=" + fixed(planned, 3),
		"usable +-" + fixed(kPolyUsableEdge, 4)));

	const double fractions[] = {-1.0, -0.8, -0.6, -0.4, -0.2, 0.2, 0.4, 0.6, 0.8, 1.0};
	double lo = 1e9;
	double hi = -1e9;
	double actual = 0.0;
	for(double fr : fractions) {
		const double f_in = fr * kPolyUsableEdge;
		const TxMeasure m = run_tx_tone(ratio, f_in, actual);
		const double gain_db = to_db(m.wanted / kToneAmp);
		lo = std::min(lo, gain_db);
		hi = std::max(hi, gain_db);
		if(verbose()) {
			pass(cat("in ", fixed(f_in, 4, true), " (out ", fixed(f_in / actual, 5, true), "): gain ", fixed(gain_db, 4, true), " dB"));
		}
	}
	const double worst_dev = std::max(hi, -lo);
	const double margin = kPassbandLimitDb - worst_dev;
	const bool ok = worst_dev <= kPassbandLimitDb;
	note(passband_note(worst_dev, kPassbandLimitDb, margin, ok));
	CHECK_LE(-lo, kPassbandLimitDb);
	CHECK_LE(hi, kPassbandLimitDb);
}

// ---- TX quality: strongest spur, in-band SNR, whole-band SNR ----

// One output capture is shared by all three measurements.
struct TxCapture {
	std::vector<int16_t> iq;
	double ratio = 1.0; // actual interpolation ratio of the capture
};

// Power-of-two measurement length. At high ratios the usable output band is only a fraction of a
// bin wide unless the output window grows with the interpolation ratio.
inline size_t tx_meas_len(double ratio)
{
	size_t n = 8192;
	const double need = 40.0 * ratio;
	while(static_cast<double>(n) < need) {
		n <<= 1;
	}
	return n;
}

inline TxCapture run_tx_capture(double ratio, double f_in, double amp, size_t n_out)
{
	const double planned = plan_tx_ratio(ratio);
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * planned));
	const size_t target = skip + n_out + 64;
	uint32_t q28 = 0;
	TxSource source = TxSource::tone(f_in, amp);
	TxResult out = run_tx(source, kFilterBlock, [&](anysoap::TxThread& tx) {
		QuietCout quiet;
		q28 = tx.set_interpolation(ratio);
	}, target);
	const double actual = tx_total_ratio_for(ratio, q28);
	REQUIRE(out.capture.size() / 2 >= skip + n_out);
	std::vector<int16_t> iq(out.capture.begin() + 2 * skip, out.capture.begin() + 2 * (skip + n_out));
	return TxCapture{std::move(iq), actual};
}

struct TxQualityLimits {
	double spur_db;
	double spur_allowance_db;
	double inband_snr_db;
	double whole_snr_db;
};

constexpr double kTxQualityFractions[] = {-1.0, -0.85, -0.5, -0.12, 0.12, 0.5, 0.85, 1.0};

// Shared measurement loop for the full pipeline and the direct stage tests. capture(f_in, n_out)
// returns a settled n_out-sample output capture and the actual ratio of that configuration.
template <typename CaptureFn>
void tx_quality_tones(const std::string& name, double ratio, double input_edge, const TxQualityLimits& limits,
	CaptureFn capture)
{
	const size_t n_out = tx_meas_len(ratio);

	double worst_spur = 1e9; // rejection below the tone, positive dB
	double worst_spur_f = 0.0;
	double worst_spur_in = 0.0;
	double worst_inband = 1e9;
	double worst_inband_f = 0.0;
	double worst_inband_in = 0.0;
	double worst_whole = 1e9;
	double worst_whole_f = 0.0;
	double worst_whole_in = 0.0;
	double actual = ratio;

	for(double fr : kTxQualityFractions) {
		const double f_in = fr * input_edge;
		const TxCapture cap = capture(f_in, n_out);
		actual = cap.ratio;
		REQUIRE_EQ(cap.iq.size(), n_out * 2);

		const double f_out = f_in / actual;
		const double inband_edge = input_edge / actual;
		const int16_t* iq = cap.iq.data();
		const SpurMeasure spur = measure_worst_spur(iq, n_out, f_out);
		const SinadMeasure inband = measure_sinad(iq, n_out, f_out, inband_edge);
		const SinadMeasure whole = measure_sinad(iq, n_out, f_out, kTxWholeBandEdge);
		const double rejection = -spur.dbc;

		if(verbose()) {
			pass(cat("in ", fixed(f_in, 5, true), " (out ", fixed(f_out, 6, true), "): spur ",
				fixed(rejection, 1), " dB at out ", fixed(spur.freq, 5, true), ", in-band SNR ",
				fixed(inband.snr_db, 1), " dB, whole-band SNR ", fixed(whole.snr_db, 1), " dB"));
		}
		if(rejection < worst_spur) {
			worst_spur = rejection;
			worst_spur_f = spur.freq;
			worst_spur_in = f_in;
		}
		if(inband.snr_db < worst_inband) {
			worst_inband = inband.snr_db;
			worst_inband_f = inband.freq;
			worst_inband_in = f_in;
		}
		if(whole.snr_db < worst_whole) {
			worst_whole = whole.snr_db;
			worst_whole_f = whole.freq;
			worst_whole_in = f_in;
		}
	}

	const double required_spur = limits.spur_db - limits.spur_allowance_db;
	const bool ok = worst_spur >= required_spur && worst_inband >= limits.inband_snr_db
		&& worst_whole >= limits.whole_snr_db;
	note(cat("[", name, "] R=", fixed(actual, 3), " spur ", fixed(worst_spur, 1), " dB at in ",
		fixed(worst_spur_in, 5, true), "/out ", fixed(worst_spur_f, 5, true), ", in-band SNR ",
		fixed(worst_inband, 1), " dB at in ", fixed(worst_inband_in, 5, true), "/out ",
		fixed(worst_inband_f, 6, true), ", whole-band SNR ", fixed(worst_whole, 1), " dB at in ",
		fixed(worst_whole_in, 5, true), "/out ", fixed(worst_whole_f, 6, true), ", limits >= ",
		fixed(required_spur, 1), "/", fixed(limits.inband_snr_db, 0), "/", fixed(limits.whole_snr_db, 0),
		"  ", ok ? "ok" : "FAIL"));
	CHECK_GE(worst_spur, required_spur);
	CHECK_GE(worst_inband, limits.inband_snr_db);
	CHECK_GE(worst_whole, limits.whole_snr_db);
}

inline void tx_spur_snr(double ratio)
{
	const double planned = plan_tx_ratio(ratio);
	const std::string name = "Interp " + fixed(ratio, 2);
	const TxQualityLimits limits{kTxSpurLimitDb, kTxSpurAllowanceDb, kTxInBandSnrLimitDb, kTxWholeBandSnrLimitDb};
	set_context(cat(name, " (R=", fixed(planned, 3), ") -> usable +-", fixed(kPolyUsableEdge, 4),
		", limits spur>=", fixed(limits.spur_db - limits.spur_allowance_db, 1), " dB, in-band SNR>=",
		fixed(limits.inband_snr_db, 0), " dB, whole-band SNR>=", fixed(limits.whole_snr_db, 0), " dB"));
	tx_quality_tones(name, planned, kPolyUsableEdge, limits,
		[ratio](double f_in, size_t n_out) { return run_tx_capture(ratio, f_in, kFullScaleAmp, n_out); });
}

// ---- TX stage tests ----

constexpr size_t kTxStageBlock = 256;

inline std::vector<int16_t> run_halfband_stage_tone(size_t stages, double f_in, double amp, size_t n_out)
{
	const double ratio = std::ldexp(1.0, static_cast<int>(stages));
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * ratio));
	const size_t needed = skip + n_out;
	const size_t block_out = kTxStageBlock * (size_t(1) << stages);

	std::vector<anysoap::HalfbandInterpolator> chain(stages);
	for(anysoap::HalfbandInterpolator& hb : chain) {
		hb.set_mode(anysoap::HbModeI::OutFsDiv64_Att70dB);
	}

	std::vector<int16_t> input(kTxStageBlock * 2);
	std::vector<int16_t> cur;
	std::vector<int16_t> next;
	std::vector<int16_t> all;
	all.reserve((needed + block_out) * 2);
	double phase = 0.0;
	while(all.size() / 2 < needed) {
		make_tone(input.data(), kTxStageBlock, f_in, amp, phase);
		cur = input;
		for(anysoap::HalfbandInterpolator& hb : chain) {
			next.resize(cur.size() * 2);
			const size_t got = hb.process_block(cur.data(), cur.size() / 2, next.data());
			next.resize(got * 2);
			cur.swap(next);
		}
		all.insert(all.end(), cur.begin(), cur.end());
	}
	return std::vector<int16_t>(all.begin() + 2 * skip, all.begin() + 2 * (skip + n_out));
}

inline void tx_halfband_stage(size_t stages)
{
	const double ratio = std::ldexp(1.0, static_cast<int>(stages));
	const std::string name = "HB " + std::to_string(stages) + " stages";
	const TxQualityLimits limits{kTxHalfbandStageSpurLimitDb, 0.0,
		kTxHalfbandStageInBandSnrLimitDb, kTxHalfbandStageWholeBandSnrLimitDb};
	set_context(cat(name, " (R=", fixed(ratio, 0), ") -> usable +-", fixed(kTxHalfbandUsableEdge, 6),
		", limits spur>=", fixed(limits.spur_db, 0), " dB, in-band SNR>=", fixed(limits.inband_snr_db, 0),
		" dB, whole-band SNR>=", fixed(limits.whole_snr_db, 0), " dB"));
	tx_quality_tones(name, ratio, kTxHalfbandUsableEdge, limits,
		[stages, ratio](double f_in, size_t n_out) {
			return TxCapture{run_halfband_stage_tone(stages, f_in, kFullScaleAmp, n_out), ratio};
		});
}

inline std::vector<int16_t> run_poly_stage_tone(uint32_t q28, double f_in, double amp, size_t n_out)
{
	anysoap::PolyInterpolator poly(q28, kTxPolyStagePhaseBits);
	const double ratio = kUnitQ28 / q28;
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * ratio));
	const size_t needed = skip + n_out;

	std::vector<int16_t> input(kTxStageBlock * 2);
	std::vector<int16_t> out_buf;
	std::vector<int16_t> all;
	double phase = 0.0;
	while(all.size() / 2 < needed) {
		make_tone(input.data(), kTxStageBlock, f_in, amp, phase);
		const size_t cap = poly.max_output_samples(kTxStageBlock, q28);
		out_buf.resize(cap * 2);
		const size_t got = poly.process_block(input.data(), kTxStageBlock, out_buf.data());
		all.insert(all.end(), out_buf.begin(), out_buf.begin() + got * 2);
	}
	return std::vector<int16_t>(all.begin() + 2 * skip, all.begin() + 2 * (skip + n_out));
}

inline void tx_poly_stage(double ratio)
{
	const uint32_t q28 = static_cast<uint32_t>(kUnitQ28 / ratio);
	const double actual = kUnitQ28 / q28;
	const std::string name = "Poly " + fixed(ratio, 2) + " " + std::to_string(kTxPolyStagePhaseBits) + " bits";
	const TxQualityLimits limits{kTxSpurLimitDb, kTxSpurAllowanceDb, kTxInBandSnrLimitDb, kTxWholeBandSnrLimitDb};
	set_context(cat(name, " (R=", fixed(actual, 3), ") -> usable +-", fixed(kPolyUsableEdge, 4),
		", limits spur>=", fixed(limits.spur_db - limits.spur_allowance_db, 1), " dB, in-band SNR>=",
		fixed(limits.inband_snr_db, 0), " dB, whole-band SNR>=", fixed(limits.whole_snr_db, 0), " dB"));
	tx_quality_tones(name, actual, kPolyUsableEdge, limits,
		[q28, actual](double f_in, size_t n_out) {
			return TxCapture{run_poly_stage_tone(q28, f_in, kFullScaleAmp, n_out), actual};
		});
}

// ---- clipping ----

constexpr size_t kClipOut = 4096;

// The same tone at low and full amplitude runs through identical timing and phase, so the scaled low-level
// output is an exact linear reference. Wrap-around and hard saturation both differ from it.
struct ClipCompare {
	double max_diff = 0.0;
	double max_predicted = 0.0;  // measured low-level amplitude scaled to full scale
	double at_freq = 0.0;
	size_t violations = 0;       // samples outside kClipToleranceLsb
	size_t wrapped = 0;          // clearly wrapped samples
};

inline void clip_compare(const std::vector<int16_t>& full, const std::vector<int16_t>& ref, size_t skip, size_t n_out,
	double f_out, ClipCompare& result)
{
	REQUIRE(full.size() / 2 >= skip + n_out);
	REQUIRE(ref.size() / 2 >= skip + n_out);
	const double scale = kFullScaleAmp / kClipRefAmp;
	double ref_peak = 0.0;
	for(size_t i = 0; i < n_out; i++) {
		for(size_t ch = 0; ch < 2; ch++) {
			const size_t k = 2 * (skip + i) + ch;
			ref_peak = std::max(ref_peak, std::fabs(static_cast<double>(ref[k])));
			const double diff = std::fabs(static_cast<double>(full[k]) - ref[k] * scale);
			result.max_diff = std::max(result.max_diff, diff);
			if(diff > kClipToleranceLsb) {
				result.violations++;
			}
			if(diff > 1000.0) {
				result.wrapped++;
			}
		}
	}
	const double predicted = ref_peak * scale;
	if(predicted > result.max_predicted) {
		result.max_predicted = predicted;
		result.at_freq = f_out;
	}
}

inline std::vector<int16_t> run_rx_clip_tone(const RxCase& c, const RxPlan& plan, double f_in, double amp, size_t skip,
	size_t n_out)
{
	size_t k_in = static_cast<size_t>(std::ceil((skip + n_out + 16) * plan.ratio));
	k_in = (k_in + kFilterBlock - 1) / kFilterBlock * kFilterBlock;
	const std::vector<int16_t> input = tone_vector(k_in, f_in, amp);

	uint32_t q28 = 0;
	RxResult out = run_rx(input, kFilterBlock, [&](anysoap::RxThread& rx) { q28 = configure_rx(c, rx); });
	REQUIRE_EQ(q28, plan.q28);

	const size_t n = out.data.size() / 2;
	REQUIRE(std::fabs(static_cast<double>(n) - k_in / plan.ratio) <= 4.0);
	REQUIRE(n >= skip + n_out);
	return out.data;
}

const double kClipFractions[] = {-1.0, -0.9, -0.8, -0.6, -0.4, -0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 0.9, 1.0};

inline void rx_clipping(const RxCase& c)
{
	const RxPlan plan = plan_for(c);
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * plan.ratio));
	set_context(cat(c.name, " (R=", fixed(plan.ratio, 3), ") -> expect full-scale output within ",
		fixed(kClipToleranceLsb, 1), " LSB of the scaled low-level run"));

	ClipCompare r;
	for(double fr : kClipFractions) {
		const double g = fr * plan.edge;
		const double f_in = g / plan.ratio;
		const std::vector<int16_t> ref = run_rx_clip_tone(c, plan, f_in, kClipRefAmp, skip, kClipOut);
		const std::vector<int16_t> full = run_rx_clip_tone(c, plan, f_in, kFullScaleAmp, skip, kClipOut);
		clip_compare(full, ref, skip, kClipOut, g, r);
		if(verbose()) {
			pass(cat("out ", fixed(g, 4, true), " (in ", fixed(f_in, 5, true), "): max diff so far ",
				fixed(r.max_diff, 1), " LSB"));
		}
	}
	const bool ok = r.max_diff <= kClipToleranceLsb;
	note(cat("[", c.name, "] R=", fixed(plan.ratio, 3), " usable +-", fixed(plan.edge, 4),
		" of output rate: full-scale vs linear max diff ", fixed(r.max_diff, 1), " LSB (limit ",
		fixed(kClipToleranceLsb, 1), "), ", r.violations, " samples out of spec, ", r.wrapped, " wrapped, predicted peak ",
		fixed(r.max_predicted, 1), " (at out ", fixed(r.at_freq, 4, true), ")  ", ok ? "ok" : "FAIL"));
	CHECK_LE(r.max_diff, kClipToleranceLsb);
}

inline std::vector<int16_t> run_tx_clip_tone(double ratio, double f_in, double amp, size_t skip, size_t n_out,
	double& actual_ratio)
{
	const size_t target = skip + n_out + 64;
	uint32_t q28 = 0;
	TxSource source = TxSource::tone(f_in, amp);
	TxResult out = run_tx(source, kFilterBlock, [&](anysoap::TxThread& tx) {
		QuietCout quiet;
		q28 = tx.set_interpolation(ratio);
	}, target);
	actual_ratio = tx_total_ratio_for(ratio, q28);

	REQUIRE(out.capture.size() / 2 >= skip + n_out);
	return out.capture;
}

inline void tx_clipping(double ratio)
{
	const double planned = plan_tx_ratio(ratio);
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * planned));
	set_context(cat("Interp ", fixed(ratio, 2), " (R=", fixed(planned, 3), ") -> expect full-scale output within ",
		fixed(kClipToleranceLsb, 1), " LSB of the scaled low-level run"));

	ClipCompare r;
	double actual = 0.0;
	for(double fr : kClipFractions) {
		const double f_in = fr * kPolyUsableEdge;
		double ref_ratio = 0.0;
		const std::vector<int16_t> ref = run_tx_clip_tone(ratio, f_in, kClipRefAmp, skip, kClipOut, ref_ratio);
		const std::vector<int16_t> full = run_tx_clip_tone(ratio, f_in, kFullScaleAmp, skip, kClipOut, actual);
		REQUIRE(std::fabs(ref_ratio - actual) <= 1e-12 * actual);
		clip_compare(full, ref, skip, kClipOut, f_in / actual, r);
		if(verbose()) {
			pass(cat("in ", fixed(f_in, 4, true), " (out ", fixed(f_in / actual, 5, true), "): max diff so far ",
				fixed(r.max_diff, 1), " LSB"));
		}
	}
	const bool ok = r.max_diff <= kClipToleranceLsb;
	note(cat("[Interp ", fixed(ratio, 2), "] R=", fixed(actual, 3), " usable +-", fixed(kPolyUsableEdge, 3),
		" of input rate: full-scale vs linear max diff ", fixed(r.max_diff, 1), " LSB (limit ",
		fixed(kClipToleranceLsb, 1), "), ", r.violations, " samples out of spec, ", r.wrapped, " wrapped, predicted peak ",
		fixed(r.max_predicted, 1), " (at out ", fixed(r.at_freq, 5, true), ")  ", ok ? "ok" : "FAIL"));
	CHECK_LE(r.max_diff, kClipToleranceLsb);
}

// ---- SNR ----

constexpr size_t kSnrOut = 8192;
constexpr double kSnrToneAmp = 32767.0; // full scale: the clipping test guarantees no wrap

// Edge, half and quarter of the usable band, both signs. The edge is the worst case for the
// polyphase phase selection, whose error grows with frequency.
const double kSnrFractions[] = {-1.0, -0.5, -0.25, 0.25, 0.5, 1.0};

inline std::vector<int16_t> run_rx_snr_tone(const RxCase& c, const RxPlan& plan, double f_in, size_t skip, size_t n_out)
{
	size_t k_in = static_cast<size_t>(std::ceil((skip + n_out + 16) * plan.ratio));
	k_in = (k_in + kFilterBlock - 1) / kFilterBlock * kFilterBlock;
	const std::vector<int16_t> input = tone_vector(k_in, f_in, kSnrToneAmp);

	uint32_t q28 = 0;
	RxResult out = run_rx(input, kFilterBlock, [&](anysoap::RxThread& rx) { q28 = configure_rx(c, rx); });
	REQUIRE_EQ(q28, plan.q28);

	const size_t n = out.data.size() / 2;
	REQUIRE(std::fabs(static_cast<double>(n) - k_in / plan.ratio) <= 4.0);
	REQUIRE(n >= skip + n_out);
	return out.data;
}

inline void rx_snr(const RxCase& c, double limit_db)
{
	const RxPlan plan = plan_for(c);
	const size_t skip = kSkipTransient + static_cast<size_t>(std::ceil(32.0 * plan.ratio));
	set_context(cat(c.name, " (R=", fixed(plan.ratio, 3), ") -> expect in-band SNR at least ", fixed(limit_db, 0),
		" dB at edge, half and quarter of the usable band"));

	double worst = 1e9;
	double worst_f = 0.0;
	double worst_noise = 0.0;
	for(double fr : kSnrFractions) {
		const double g = fr * plan.edge;
		const double f_in = g / plan.ratio;
		const std::vector<int16_t> out = run_rx_snr_tone(c, plan, f_in, skip, kSnrOut);
		const SinadMeasure m = measure_sinad(out.data() + 2 * skip, kSnrOut, g, plan.edge);
		if(verbose()) {
			pass(cat("out ", fixed(g, 4, true), " (in ", fixed(f_in, 5, true), "): SNR ", fixed(m.snr_db, 1),
				" dB, noise ", fixed(m.noise_rms, 2), " LSB RMS"));
		}
		if(m.snr_db < worst) {
			worst = m.snr_db;
			worst_f = g;
			worst_noise = m.noise_rms;
		}
	}
	const bool ok = worst >= limit_db;
	note(cat("[", c.name, "] R=", fixed(plan.ratio, 3), " usable +-", fixed(plan.edge, 4),
		" of output rate: worst in-band SNR ", fixed(worst, 1), " dB at out ", fixed(worst_f, 4, true),
		" (noise ", fixed(worst_noise, 2), " LSB RMS), limit >= ", fixed(limit_db, 0), "  ", ok ? "ok" : "FAIL"));
	CHECK_GE(worst, limit_db);
}

}

#endif // ANYSOAP_TEST_FILTER_SWEEP_HPP

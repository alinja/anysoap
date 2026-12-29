#include "support/CpuTimer.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <anysoap/HalfbandDecimator.hpp>
#include <anysoap/HalfbandInterpolator.hpp>
#include <anysoap/PolyDecimator.hpp>
#include <anysoap/PolyInterpolator.hpp>

namespace {

enum class FilterKind {
	PolyDec,
	HbDec,
	PolyInterp,
	HbInterp,
};

struct HbDecModeEntry {
	const char* name;
	anysoap::HbMode mode;
};

struct HbInterpModeEntry {
	const char* name;
	anysoap::HbModeI mode;
};

const HbDecModeEntry kHbDecModes[] = {
	{"InFsDiv64_Att70dB", anysoap::HbMode::InFsDiv64_Att70dB},
	{"InFsDiv32_Att55dB", anysoap::HbMode::InFsDiv32_Att55dB},
	{"InFsDiv32_Att99dB", anysoap::HbMode::InFsDiv32_Att99dB},
	{"InFsDiv16_Att85dB", anysoap::HbMode::InFsDiv16_Att85dB},
	{"InFsDiv8_Att65dB", anysoap::HbMode::InFsDiv8_Att65dB},
	{"InFsDiv4_Att70dB", anysoap::HbMode::InFsDiv4_Att70dB},
};

const HbInterpModeEntry kHbInterpModes[] = {
	{"OutFsDiv64_Att70dB", anysoap::HbModeI::OutFsDiv64_Att70dB},
	{"OutFsDiv16_Att85dB", anysoap::HbModeI::OutFsDiv16_Att85dB},
};

const char* filter_name(FilterKind kind)
{
	switch(kind) {
	case FilterKind::PolyDec:
		return "poly-dec";
	case FilterKind::HbDec:
		return "hb-dec";
	case FilterKind::PolyInterp:
		return "poly-interp";
	case FilterKind::HbInterp:
		return "hb-interp";
	}
	return "unknown";
}

std::string format_q28(uint32_t ratio_q28)
{
	std::ostringstream out;
	out << "0x" << std::hex << std::setw(8) << std::setfill('0') << ratio_q28;
	return out.str();
}

bool parse_filter_kind(const std::string& text, FilterKind& kind)
{
	if(text == "poly-dec") {
		kind = FilterKind::PolyDec;
	} else if(text == "hb-dec") {
		kind = FilterKind::HbDec;
	} else if(text == "poly-interp") {
		kind = FilterKind::PolyInterp;
	} else if(text == "hb-interp") {
		kind = FilterKind::HbInterp;
	} else {
		return false;
	}
	return true;
}

struct Options {
	FilterKind filter = FilterKind::PolyDec;
	bool filter_from_cli = false;
	std::vector<double> ratios;
	bool ratios_from_cli = false;
	std::vector<std::string> hb_mode_names;
	bool hb_modes_from_cli = false;
	std::vector<anysoap::HbMode> hb_dec_modes;
	std::vector<anysoap::HbModeI> hb_interp_modes;
	size_t block = 4096;
	size_t phase_bits = 8;
	bool phase_bits_from_cli = false;
	double target_ms = 300.0;
	size_t trials = 3;
};

void print_usage(const char* prog)
{
	std::cout << "Usage: " << prog << " [options]\n"
		<< "  --filter TYPE      poly-dec (default), hb-dec, poly-interp, hb-interp\n"
		<< "  --ratio R          poly filter ratio(s), repeatable or comma-separated\n"
		<< "                     poly-dec: decimation ratio in [1, 15]\n"
		<< "                     poly-interp: upsampling factor in [1, 256]\n"
		<< "  --hb-mode MODE     halfband mode(s), repeatable or comma-separated\n"
		<< "                     hb-dec: InFsDiv64_Att70dB, InFsDiv32_Att55dB,\n"
		<< "                             InFsDiv32_Att99dB, InFsDiv16_Att85dB,\n"
		<< "                             InFsDiv8_Att65dB, InFsDiv4_Att70dB\n"
		<< "                     hb-interp: OutFsDiv64_Att70dB, OutFsDiv16_Att85dB\n"
		<< "  --block N          input block size in complex samples (default: 4096)\n"
		<< "  --phase-bits N     polyphase phase bits in [1, 16] (default: 8)\n"
		<< "  --target-ms MS     CPU time per trial in milliseconds (default: 300)\n"
		<< "  --trials N         number of timed trials (default: 3)\n"
		<< "  --help             print this message\n"
		<< "Defaults:\n"
		<< "  poly-dec ratios: 1.0,1.25,1.5,2.0,2.5,3.0,4.0,8.0,15.0\n"
		<< "  poly-interp ratios: 1.0,2.0,4.0,8.0\n"
		<< "  hb-dec modes: all listed modes\n"
		<< "  hb-interp modes: all listed modes\n";
}

bool parse_double(const std::string& text, double& out)
{
	if(text.empty()) {
		return false;
	}
	errno = 0;
	char* end = nullptr;
	const double value = std::strtod(text.c_str(), &end);
	if(errno == ERANGE || end == text.c_str() || *end != '\0' || !std::isfinite(value)) {
		return false;
	}
	out = value;
	return true;
}

bool parse_uint64(const std::string& text, uint64_t& out)
{
	if(text.empty() || text[0] == '-') {
		return false;
	}
	errno = 0;
	char* end = nullptr;
	const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
	if(errno == ERANGE || end == text.c_str() || *end != '\0') {
		return false;
	}
	out = static_cast<uint64_t>(value);
	return true;
}

bool parse_size(const std::string& text, size_t& out, uint64_t min_value, uint64_t max_value)
{
	uint64_t value = 0;
	if(!parse_uint64(text, value) || value < min_value || value > max_value
		|| value > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
		return false;
	}
	out = static_cast<size_t>(value);
	return true;
}

bool parse_double_list(const std::string& text, std::vector<double>& values)
{
	size_t start = 0;
	while(start <= text.size()) {
		const size_t comma = text.find(',', start);
		const size_t end = comma == std::string::npos ? text.size() : comma;
		const std::string token = text.substr(start, end - start);
		double value = 0.0;
		if(!parse_double(token, value) || value <= 0.0) {
			return false;
		}
		values.push_back(value);
		if(comma == std::string::npos) {
			break;
		}
		start = comma + 1;
	}
	return true;
}

bool parse_mode_list(const std::string& text, std::vector<std::string>& modes)
{
	size_t start = 0;
	while(start <= text.size()) {
		const size_t comma = text.find(',', start);
		const size_t end = comma == std::string::npos ? text.size() : comma;
		const std::string token = text.substr(start, end - start);
		if(token.empty()) {
			return false;
		}
		modes.push_back(token);
		if(comma == std::string::npos) {
			break;
		}
		start = comma + 1;
	}
	return true;
}

bool parse_args(int argc, char** argv, Options& opt)
{
	for(int i = 1; i < argc; ++i) {
		const std::string arg = argv[i];
		if(arg == "--help" || arg == "-h") {
			print_usage(argv[0]);
			std::exit(0);
		}

		const bool is_known = arg == "--filter" || arg == "--ratio" || arg == "--hb-mode"
			|| arg == "--block" || arg == "--phase-bits" || arg == "--target-ms"
			|| arg == "--trials";
		if(!is_known) {
			std::cerr << "error: unknown option " << arg << "\n";
			print_usage(argv[0]);
			return false;
		}
		if(i + 1 >= argc) {
			std::cerr << "error: " << arg << " needs a value\n";
			return false;
		}
		const std::string value = argv[++i];

		if(arg == "--filter") {
			if(opt.filter_from_cli) {
				std::cerr << "error: --filter specified more than once\n";
				return false;
			}
			if(!parse_filter_kind(value, opt.filter)) {
				std::cerr << "error: unknown --filter value " << value << "\n";
				return false;
			}
			opt.filter_from_cli = true;
		} else if(arg == "--ratio") {
			if(!opt.ratios_from_cli) {
				opt.ratios.clear();
				opt.ratios_from_cli = true;
			}
			if(!parse_double_list(value, opt.ratios)) {
				std::cerr << "error: --ratio must contain positive values\n";
				return false;
			}
		} else if(arg == "--hb-mode") {
			if(!opt.hb_modes_from_cli) {
				opt.hb_mode_names.clear();
				opt.hb_modes_from_cli = true;
			}
			if(!parse_mode_list(value, opt.hb_mode_names)) {
				std::cerr << "error: invalid --hb-mode list\n";
				return false;
			}
		} else if(arg == "--block") {
			// Worst-case halfband interpolation produces 4 * block int16 samples.
			const uint64_t max_block = static_cast<uint64_t>(
				std::numeric_limits<size_t>::max() / 4);
			if(!parse_size(value, opt.block, 1, max_block)) {
				std::cerr << "error: invalid --block value\n";
				return false;
			}
		} else if(arg == "--phase-bits") {
			if(!parse_size(value, opt.phase_bits, 1, 16)) {
				std::cerr << "error: invalid --phase-bits value\n";
				return false;
			}
			opt.phase_bits_from_cli = true;
		} else if(arg == "--target-ms") {
			if(!parse_double(value, opt.target_ms) || opt.target_ms <= 0.0
				|| opt.target_ms > 600000.0) {
				std::cerr << "error: invalid --target-ms value\n";
				return false;
			}
		} else if(arg == "--trials") {
			if(!parse_size(value, opt.trials, 1, 10000)) {
				std::cerr << "error: invalid --trials value\n";
				return false;
			}
		}
	}
	return true;
}

bool resolve_hb_modes(Options& opt)
{
	if(opt.hb_mode_names.empty()) {
		if(opt.filter == FilterKind::HbDec) {
			for(const HbDecModeEntry& entry : kHbDecModes) {
				opt.hb_dec_modes.push_back(entry.mode);
			}
		} else {
			for(const HbInterpModeEntry& entry : kHbInterpModes) {
				opt.hb_interp_modes.push_back(entry.mode);
			}
		}
		return true;
	}

	if(opt.filter == FilterKind::HbDec) {
		for(const std::string& name : opt.hb_mode_names) {
			bool found = false;
			for(const HbDecModeEntry& entry : kHbDecModes) {
				if(name == entry.name) {
					opt.hb_dec_modes.push_back(entry.mode);
					found = true;
					break;
				}
			}
			if(!found) {
				std::cerr << "error: invalid --hb-mode for hb-dec: " << name << "\n";
				return false;
			}
		}
	} else {
		for(const std::string& name : opt.hb_mode_names) {
			bool found = false;
			for(const HbInterpModeEntry& entry : kHbInterpModes) {
				if(name == entry.name) {
					opt.hb_interp_modes.push_back(entry.mode);
					found = true;
					break;
				}
			}
			if(!found) {
				std::cerr << "error: invalid --hb-mode for hb-interp: " << name << "\n";
				return false;
			}
		}
	}
	return true;
}

bool validate_options(Options& opt)
{
	const bool is_poly = opt.filter == FilterKind::PolyDec || opt.filter == FilterKind::PolyInterp;
	if(is_poly) {
		if(opt.hb_modes_from_cli) {
			std::cerr << "error: --hb-mode is only valid for halfband filters\n";
			return false;
		}
		if(!opt.ratios_from_cli) {
			if(opt.filter == FilterKind::PolyDec) {
				opt.ratios = {1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 8.0, 15.0};
			} else {
				opt.ratios = {1.0, 2.0, 4.0, 8.0};
			}
		}
		const double max_ratio = opt.filter == FilterKind::PolyDec ? 15.0 : 256.0;
		for(const double ratio : opt.ratios) {
			if(ratio < 1.0 || ratio > max_ratio) {
				std::cerr << "error: " << filter_name(opt.filter)
					<< " --ratio must be in [1, " << max_ratio << "]\n";
				return false;
			}
		}
	} else {
		if(opt.ratios_from_cli) {
			std::cerr << "error: --ratio is only valid for polyphase filters\n";
			return false;
		}
		if(opt.phase_bits_from_cli) {
			std::cerr << "error: --phase-bits is only valid for polyphase filters\n";
			return false;
		}
		if(!resolve_hb_modes(opt)) {
			return false;
		}
	}
	return true;
}

struct Measurement {
	uint64_t elapsed_ns = 0;
	uint64_t input_samples = 0;
	uint64_t output_samples = 0;
	double ns_per_input = 0.0;
	double ns_per_output = 0.0;
	double input_msps = 0.0;
	double output_msps = 0.0;
};

Measurement make_measurement(uint64_t elapsed_ns, uint64_t blocks, uint64_t output_samples,
	size_t block)
{
	Measurement m;
	m.elapsed_ns = elapsed_ns;
	m.input_samples = blocks * static_cast<uint64_t>(block);
	m.output_samples = output_samples;
	m.ns_per_input = m.input_samples
		? static_cast<double>(elapsed_ns) / static_cast<double>(m.input_samples) : 0.0;
	m.ns_per_output = m.output_samples
		? static_cast<double>(elapsed_ns) / static_cast<double>(m.output_samples) : 0.0;
	m.input_msps = elapsed_ns
		? static_cast<double>(m.input_samples) * 1000.0 / static_cast<double>(elapsed_ns) : 0.0;
	m.output_msps = elapsed_ns
		? static_cast<double>(m.output_samples) * 1000.0 / static_cast<double>(elapsed_ns) : 0.0;
	return m;
}

template <typename ProcessFn>
bool run_case(FilterKind filter_kind, const std::string& filter_fields, size_t block,
	size_t output_capacity, std::vector<int16_t>& input, const Options& opt,
	ProcessFn&& process)
{
	if(output_capacity == 0) {
		std::cerr << "error: output buffer capacity is zero\n";
		return false;
	}
	if(output_capacity > std::numeric_limits<size_t>::max() / 2) {
		std::cerr << "error: output buffer capacity overflows size_t\n";
		return false;
	}

	std::vector<int16_t> output(output_capacity * 2);

	// Warm up caches and the filter state without timing.
	constexpr size_t kWarmupBlocks = 8;
	for(size_t i = 0; i < kWarmupBlocks; ++i) {
		const size_t produced = process(input.data(), block, output.data());
		if(produced > output_capacity) {
			throw std::runtime_error("filter produced more outputs than the output capacity");
		}
	}

	const uint64_t target_ns = static_cast<uint64_t>(std::llround(opt.target_ms * 1e6));
	constexpr size_t kBatchBlocks = 16;

	std::cout << "config: filter=" << filter_name(filter_kind)
		<< " arch=" << anysoap_test::cpu_arch_label()
		<< " os=" << anysoap_test::os_label()
		<< " ptr_bits=" << (sizeof(void*) * 8)
		<< " " << filter_fields
		<< " block=" << block
		<< " target_ms=" << opt.target_ms
		<< " trials=" << opt.trials
		<< "\n";

	volatile int16_t sink = output[0];
	std::vector<Measurement> measurements;
	measurements.reserve(opt.trials);

	for(size_t trial = 0; trial < opt.trials; ++trial) {
		uint64_t start_ns = 0;
		if(!anysoap_test::process_cpu_time_ns(start_ns)) {
			std::cerr << "error: unable to read process CPU time\n";
			return false;
		}

		uint64_t blocks = 0;
		uint64_t output_samples = 0;
		uint64_t now_ns = start_ns;
		uint64_t elapsed_ns = 0;
		do {
			for(size_t j = 0; j < kBatchBlocks; ++j) {
				output_samples += process(input.data(), block, output.data());
				++blocks;
			}
			if(!anysoap_test::process_cpu_time_ns(now_ns)) {
				std::cerr << "error: unable to read process CPU time\n";
				return false;
			}
			elapsed_ns = now_ns >= start_ns ? now_ns - start_ns : 0;
		} while(elapsed_ns < target_ns);

		sink = static_cast<int16_t>(sink ^ output[0]);
		const Measurement m = make_measurement(elapsed_ns, blocks, output_samples, block);
		measurements.push_back(m);

		std::cout << "trial " << trial
			<< ": cpu_ms=" << static_cast<double>(m.elapsed_ns) / 1e6
			<< " input_samples=" << m.input_samples
			<< " output_samples=" << m.output_samples
			<< " ns/input=" << m.ns_per_input
			<< " ns/output=" << m.ns_per_output
			<< " input_MS/s=" << m.input_msps
			<< " output_MS/s=" << m.output_msps
			<< "\n";
	}

	std::sort(measurements.begin(), measurements.end(),
		[](const Measurement& a, const Measurement& b) {
			return a.ns_per_input < b.ns_per_input;
		});
	const Measurement& best = measurements.front();
	const Measurement& median = measurements[measurements.size() / 2];

	std::cout << "summary: best_ns/input=" << best.ns_per_input
		<< " best_ns/output=" << best.ns_per_output
		<< " best_input_MS/s=" << best.input_msps
		<< " best_output_MS/s=" << best.output_msps
		<< " median_ns/input=" << median.ns_per_input
		<< " median_input_MS/s=" << median.input_msps
		<< " sink=" << static_cast<int>(sink)
		<< "\n";
	return true;
}

bool run_poly_decimator(double ratio, const Options& opt, std::vector<int16_t>& input)
{
	constexpr double kQ28Unit = 268435456.0;
	const uint32_t ratio_q28 = static_cast<uint32_t>(std::llround(ratio * kQ28Unit));
	anysoap::PolyDecimator filter(ratio_q28, opt.phase_bits);

	std::ostringstream fields;
	fields << std::fixed << std::setprecision(3)
		<< "ratio=" << ratio
		<< " q28=" << format_q28(ratio_q28)
		<< " phase_bits=" << opt.phase_bits;

	return run_case(FilterKind::PolyDec, fields.str(), opt.block, opt.block, input, opt,
		[&](int16_t* in, size_t n, int16_t* out) {
			return filter.process_block(in, n, out);
		});
}

bool run_halfband_decimator(anysoap::HbMode mode, const Options& opt,
	std::vector<int16_t>& input)
{
	const char* mode_name = "unknown";
	for(const HbDecModeEntry& entry : kHbDecModes) {
		if(entry.mode == mode) {
			mode_name = entry.name;
			break;
		}
	}
	anysoap::HalfbandDecimator filter(mode);
	const std::string fields = std::string("mode=") + mode_name;

	return run_case(FilterKind::HbDec, fields, opt.block, opt.block, input, opt,
		[&](int16_t* in, size_t n, int16_t* out) {
			return filter.process_block(in, n, out);
		});
}

bool run_poly_interpolator(double factor, const Options& opt,
	std::vector<int16_t>& input)
{
	constexpr double kQ28Unit = 268435456.0;
	const uint32_t ratio_q28 = static_cast<uint32_t>(std::llround(kQ28Unit / factor));
	if(ratio_q28 == 0 || ratio_q28 > 0x10000000u) {
		std::cerr << "error: invalid poly-interp ratio conversion\n";
		return false;
	}
	const long double capacity_bound =
		(static_cast<long double>(opt.block) * kQ28Unit)
		/ static_cast<long double>(ratio_q28) + 2.0L;
	if(capacity_bound > static_cast<long double>(std::numeric_limits<size_t>::max() / 2)) {
		std::cerr << "error: poly-interp output exceeds addressable memory\n";
		return false;
	}

	anysoap::PolyInterpolator filter(ratio_q28, opt.phase_bits);
	const size_t capacity = filter.max_output_samples(opt.block, ratio_q28);

	std::ostringstream fields;
	fields << std::fixed << std::setprecision(3)
		<< "ratio=" << factor
		<< " q28=" << format_q28(ratio_q28)
		<< " phase_bits=" << opt.phase_bits;

	return run_case(FilterKind::PolyInterp, fields.str(), opt.block, capacity, input, opt,
		[&](int16_t* in, size_t n, int16_t* out) {
			return filter.process_block(in, n, out);
		});
}

bool run_halfband_interpolator(anysoap::HbModeI mode, const Options& opt,
	std::vector<int16_t>& input)
{
	const char* mode_name = "unknown";
	for(const HbInterpModeEntry& entry : kHbInterpModes) {
		if(entry.mode == mode) {
			mode_name = entry.name;
			break;
		}
	}
	anysoap::HalfbandInterpolator filter;
	filter.set_mode(mode);
	const std::string fields = std::string("mode=") + mode_name;

	return run_case(FilterKind::HbInterp, fields, opt.block, opt.block * 2, input, opt,
		[&](int16_t* in, size_t n, int16_t* out) {
			return filter.process_block(in, n, out);
		});
}

}

int main(int argc, char** argv)
{
	Options opt;
	if(!parse_args(argc, argv, opt) || !validate_options(opt)) {
		return 2;
	}

	try {
		std::cout << std::fixed << std::setprecision(3);
		std::vector<int16_t> input(opt.block * 2);
		uint32_t lcg = 0x12345678u;
		for(size_t i = 0; i < input.size(); ++i) {
			lcg = lcg * 1664525u + 1013904223u;
			input[i] = static_cast<int16_t>(lcg >> 16);
		}

		bool ok = true;
		if(opt.filter == FilterKind::PolyDec) {
			for(const double ratio : opt.ratios) {
				if(!run_poly_decimator(ratio, opt, input)) {
					ok = false;
					break;
				}
			}
		} else if(opt.filter == FilterKind::HbDec) {
			for(const anysoap::HbMode mode : opt.hb_dec_modes) {
				if(!run_halfband_decimator(mode, opt, input)) {
					ok = false;
					break;
				}
			}
		} else if(opt.filter == FilterKind::PolyInterp) {
			for(const double ratio : opt.ratios) {
				if(!run_poly_interpolator(ratio, opt, input)) {
					ok = false;
					break;
				}
			}
		} else {
			for(const anysoap::HbModeI mode : opt.hb_interp_modes) {
				if(!run_halfband_interpolator(mode, opt, input)) {
					ok = false;
					break;
				}
			}
		}
		return ok ? 0 : 1;
	} catch(const std::exception& ex) {
		std::cerr << "error: " << ex.what() << "\n";
		return 1;
	}
}

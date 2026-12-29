#include "support/CpuTimer.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <anysoap/PolyDecimator.hpp>

namespace {

struct Options {
	std::vector<double> ratios = {1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 8.0, 15.0};
	bool ratios_from_cli = false;
	size_t block = 4096;
	size_t phase_bits = 8;
	double target_ms = 300.0;
	size_t trials = 3;
};

void print_usage(const char* prog)
{
	std::cout << "Usage: " << prog << " [options]\n"
		<< "  --ratio R         decimation ratio(s) in [1, 15], repeatable or comma-separated\n"
		<< "                    (default: 1.0,1.25,1.5,2.0,2.5,3.0,4.0,8.0,15.0)\n"
		<< "  --block N         input block size in complex samples (default: 4096)\n"
		<< "  --phase-bits N    polyphase phase bits in [1, 16] (default: 8)\n"
		<< "  --target-ms MS    CPU time per trial in milliseconds (default: 300)\n"
		<< "  --trials N        number of timed trials (default: 3)\n"
		<< "  --help            print this message\n";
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

bool parse_ratio_list(const std::string& text, std::vector<double>& ratios)
{
	size_t start = 0;
	while(start <= text.size()) {
		const size_t comma = text.find(',', start);
		const size_t end = comma == std::string::npos ? text.size() : comma;
		const std::string token = text.substr(start, end - start);
		double ratio = 0.0;
		if(!parse_double(token, ratio) || ratio < 1.0 || ratio > 15.0) {
			return false;
		}
		ratios.push_back(ratio);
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

		const bool is_known = arg == "--ratio" || arg == "--block" || arg == "--phase-bits"
			|| arg == "--target-ms" || arg == "--trials";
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

		if(arg == "--ratio") {
			if(!opt.ratios_from_cli) {
				opt.ratios.clear();
				opt.ratios_from_cli = true;
			}
			if(!parse_ratio_list(value, opt.ratios)) {
				std::cerr << "error: --ratio must contain values in [1, 15]\n";
				return false;
			}
		} else if(arg == "--block") {
			const uint64_t max_block = static_cast<uint64_t>(
				std::numeric_limits<size_t>::max() / 2);
			if(!parse_size(value, opt.block, 1, max_block)) {
				std::cerr << "error: invalid --block value\n";
				return false;
			}
		} else if(arg == "--phase-bits") {
			if(!parse_size(value, opt.phase_bits, 1, 16)) {
				std::cerr << "error: invalid --phase-bits value\n";
				return false;
			}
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

bool run_ratio(double ratio, const Options& opt)
{
	constexpr double kQ28Unit = 268435456.0;
	const uint32_t ratio_q28 = static_cast<uint32_t>(std::llround(ratio * kQ28Unit));

	anysoap::PolyDecimator decimator(ratio_q28, opt.phase_bits);

	const size_t sample_count = opt.block * 2;
	std::vector<int16_t> input(sample_count);
	std::vector<int16_t> output(sample_count);

	// Deterministic non-zero input so the benchmark does not run on silence.
	uint32_t lcg = 0x12345678u;
	for(size_t i = 0; i < input.size(); ++i) {
		lcg = lcg * 1664525u + 1013904223u;
		input[i] = static_cast<int16_t>(lcg >> 16);
	}

	// Warm up caches and the polyphase state without timing.
	constexpr size_t kWarmupBlocks = 8;
	for(size_t i = 0; i < kWarmupBlocks; ++i) {
		const size_t produced = decimator.process_block(input.data(), opt.block, output.data());
		if(produced > opt.block) {
			throw std::runtime_error("PolyDecimator produced more outputs than inputs");
		}
	}

	const uint64_t target_ns = static_cast<uint64_t>(std::llround(opt.target_ms * 1e6));
	constexpr size_t kBatchBlocks = 16;

	std::cout << "config: arch=" << anysoap_test::cpu_arch_label()
		<< " os=" << anysoap_test::os_label()
		<< " ptr_bits=" << (sizeof(void*) * 8)
		<< " ratio=" << ratio
		<< " q28=0x" << std::hex << ratio_q28 << std::dec
		<< " block=" << opt.block
		<< " phase_bits=" << opt.phase_bits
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
				output_samples += decimator.process_block(input.data(), opt.block, output.data());
				++blocks;
			}
			if(!anysoap_test::process_cpu_time_ns(now_ns)) {
				std::cerr << "error: unable to read process CPU time\n";
				return false;
			}
			elapsed_ns = now_ns >= start_ns ? now_ns - start_ns : 0;
		} while(elapsed_ns < target_ns);

		sink = static_cast<int16_t>(sink ^ output[0]);
		const Measurement m = make_measurement(elapsed_ns, blocks, output_samples, opt.block);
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

}

int main(int argc, char** argv)
{
	Options opt;
	if(!parse_args(argc, argv, opt)) {
		return 2;
	}

	try {
		std::cout << std::fixed << std::setprecision(3);
		for(const double ratio : opt.ratios) {
			if(!run_ratio(ratio, opt)) {
				return 1;
			}
		}
	} catch(const std::exception& ex) {
		std::cerr << "error: " << ex.what() << "\n";
		return 1;
	}
	return 0;
}

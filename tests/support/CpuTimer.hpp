#ifndef ANYSOAP_TEST_CPU_TIMER_HPP
#define ANYSOAP_TEST_CPU_TIMER_HPP

// Request POSIX clock_gettime when compiling with strict -std=c++17.
#if !defined(_WIN32) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif

#include <cstdint>
#include <ctime>
#include <limits>

#if defined(_WIN32)
#include <windows.h>
#else
#include <time.h>
#endif

namespace anysoap_test {

// Process CPU time (not wall-clock) in nanoseconds. Uses the platform process CPU clock where
// available and falls back to std::clock(), so the same benchmark source builds and runs on x86,
// ARM32 and ARM64 targets.
inline bool process_cpu_time_ns(uint64_t& out_ns)
{
#if defined(_WIN32)
	FILETIME creation_time;
	FILETIME exit_time;
	FILETIME kernel_time;
	FILETIME user_time;
	if(GetProcessTimes(GetCurrentProcess(), &creation_time, &exit_time, &kernel_time, &user_time)) {
		ULARGE_INTEGER kernel;
		ULARGE_INTEGER user;
		kernel.LowPart = kernel_time.dwLowDateTime;
		kernel.HighPart = kernel_time.dwHighDateTime;
		user.LowPart = user_time.dwLowDateTime;
		user.HighPart = user_time.dwHighDateTime;
		const uint64_t hundred_ns = static_cast<uint64_t>(kernel.QuadPart)
			+ static_cast<uint64_t>(user.QuadPart);
		if(hundred_ns <= std::numeric_limits<uint64_t>::max() / 100ull) {
			out_ns = hundred_ns * 100ull;
			return true;
		}
	}
#elif defined(CLOCK_PROCESS_CPUTIME_ID)
	struct timespec ts;
	if(clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0) {
		out_ns = static_cast<uint64_t>(ts.tv_sec) * 1000000000ull
			+ static_cast<uint64_t>(ts.tv_nsec);
		return true;
	}
#endif

	const std::clock_t ticks = std::clock();
	if(ticks == static_cast<std::clock_t>(-1)) {
		return false;
	}
	const long double ns = (static_cast<long double>(ticks) * 1000000000.0L)
		/ static_cast<long double>(CLOCKS_PER_SEC);
	if(!(ns >= 0.0L) || ns >= static_cast<long double>(std::numeric_limits<uint64_t>::max())) {
		return false;
	}
	out_ns = static_cast<uint64_t>(ns);
	return true;
}

inline const char* cpu_arch_label()
{
#if defined(__x86_64__) || defined(_M_X64)
	return "x86_64";
#elif defined(__i386__) || defined(_M_IX86)
	return "x86";
#elif defined(__aarch64__) || defined(_M_ARM64)
	return "arm64";
#elif defined(__arm__) || defined(_M_ARM)
	return "arm32";
#else
	return "unknown";
#endif
}

inline const char* os_label()
{
#if defined(_WIN32)
	return "windows";
#elif defined(__APPLE__)
	return "macos";
#elif defined(__linux__)
	return "linux";
#else
	return "unix";
#endif
}

}

#endif // ANYSOAP_TEST_CPU_TIMER_HPP

#ifndef ANYSOAP_STREAM_STATS_HPP
#define ANYSOAP_STREAM_STATS_HPP
#include <cstdint>

namespace anysoap {

// Error/event counters kept by RxThread and TxThread. All counts are since the last successful start().
struct StreamStats {
	uint64_t overflows;  // code -4
	uint64_t underflows; // code -7
	uint64_t timeouts;   // code -1
	uint64_t errors;     // every other negative code
};

}

#endif // ANYSOAP_STREAM_STATS_HPP

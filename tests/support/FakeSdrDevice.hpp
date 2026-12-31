#ifndef ANYSOAP_TEST_FAKE_SDR_DEVICE_HPP
#define ANYSOAP_TEST_FAKE_SDR_DEVICE_HPP

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstddef>
#include <mutex>
#include <vector>

#include <SoapySDR/Device.hpp>

//
// In-process fake SoapySDR device, registered as driver "fake".
//
// Open it with anysoap::Soapy("driver=fake"). Behaviour is controlled thru the shared FakeSdrState,
// which tests should reset() before use. All state access is locked, because the RX/TX worker threads
// call readStream()/writeStream().
//
// RX has two sources:
//   * preloaded samples (rx_samples): handed out once, then reads time out like a device with no data
//   * an endless tone (rx_tone_enabled): every read is filled, paced by a short sleep
//
// TX: everything written is accepted and counted in tx_total. The first tx_capture_limit samples are
// stored in tx_capture. Once tx_pace_after samples were written, each write additionally sleeps ~1 ms
// (like backpressure from a real device) so a free-running TX thread cannot flood memory while the
// test is still reacting. Nothing is ever dropped, so counts stay exact.
//

namespace anysoap_test {

struct FakeSdrState {
	std::mutex mtx;
	std::condition_variable tx_cv;       // notified on every TX write
	std::condition_variable rx_cv;       // notified on every RX read that returned samples

	// RX
	std::vector<int16_t> rx_samples;     // interleaved CS16, preloaded by test
	size_t rx_pos = 0;                   // in samples
	size_t rx_max_request = 0;           // largest numElems asked of readStream, in samples
	size_t rx_read_calls = 0;            // number of readStream calls so far
	bool rx_tone_enabled = false;        // endless tone instead of the preloaded samples
	double rx_tone_f = 0.0;              // cycles/sample
	double rx_tone_amp = 0.0;
	double rx_tone_phase = 0.0;
	size_t rx_fail_on_call = 0;          // 1-based readStream call that returns rx_fail_code; 0 = never
	int rx_fail_code = 0;                // error returned by rx_fail_on_call

	// TX
	std::vector<int16_t> tx_capture;     // interleaved CS16, first tx_capture_limit samples
	size_t tx_capture_limit = SIZE_MAX;  // in samples
	size_t tx_total = 0;                 // all samples written, in samples
	size_t tx_pace_after = SIZE_MAX;     // in samples
	size_t tx_write_calls = 0;
	size_t tx_max_write = 0;             // largest single write, in samples

	int tx_ret_override = 0;             // >0: accept at most this many samples per write (partial);
	                                     // <0: return this error without writing; 0: accept all
	size_t tx_fail_on_call = 0;          // 1-based write call that returns tx_fail_code; 0 = never
	int tx_fail_code = 0;                // error returned by tx_fail_on_call

	// Stream metadata. Tests set the *_out values before a call and read the captured values
	// after the stream was stopped; access is guarded by mtx.
	int rx_activate_flags = 0;
	long long rx_activate_timeNs = 0;
	size_t rx_activate_numElems = 0;
	int tx_activate_flags = 0;
	long long tx_activate_timeNs = 0;
	size_t tx_activate_numElems = 0;
	int rx_deactivate_flags = 0;
	long long rx_deactivate_timeNs = 0;
	int tx_deactivate_flags = 0;
	long long tx_deactivate_timeNs = 0;
	int rx_read_flags_out = 0;           // flags readStream/acquireReadBuffer return
	long long rx_read_timeNs_out = 0;    // timestamp readStream/acquireReadBuffer return
	int tx_write_flags_in = 0;           // flags captured by the last writeStream call
	long long tx_write_timeNs_in = 0;    // timestamp captured by the last writeStream call
	int tx_write_flags_out = 0;          // flags writeStream writes back
	std::vector<int> tx_write_flags_calls;        // flags of every writeStream call
	std::vector<long long> tx_write_timeNs_calls; // timestamps of every writeStream call

	// Make activateStream() fail, as a device that cannot start streaming would
	std::atomic<bool> fail_activate_rx{false};
	std::atomic<bool> fail_activate_tx{false};

	std::atomic<int> rx_activations{0};
	std::atomic<int> rx_deactivations{0};
	std::atomic<int> tx_activations{0};
	std::atomic<int> tx_deactivations{0};
	std::atomic<bool> rx_closed{false};
	std::atomic<bool> tx_closed{false};

	void reset();

	// Forgets what TX captured and counted so far, e.g. between runs of the same test
	void clear_tx();

	// Waits until at least n complex samples were written to TX
	bool wait_for_tx_samples(size_t n, std::chrono::milliseconds timeout);

	// Waits until all preloaded RX samples were handed to the reader. The reader's current loop
	// iteration (processing + callback) completes before its thread can exit, so stopping the
	// RX thread after this returns guarantees everything was delivered.
	bool wait_for_rx_consumed(std::chrono::milliseconds timeout);
};

FakeSdrState& fake_state();

class FakeSdrDevice : public SoapySDR::Device {
public:
	FakeSdrDevice() = default;

	SoapySDR::Stream* setupStream(const int direction, const std::string& format,
		const std::vector<size_t>& channels = std::vector<size_t>(),
		const SoapySDR::Kwargs& args = SoapySDR::Kwargs()) override;
	void closeStream(SoapySDR::Stream* stream) override;
	size_t getStreamMTU(SoapySDR::Stream* stream) const override;
	int activateStream(SoapySDR::Stream* stream, const int flags = 0,
		const long long timeNs = 0, const size_t numElems = 0) override;
	int deactivateStream(SoapySDR::Stream* stream, const int flags = 0,
		const long long timeNs = 0) override;
	int readStream(SoapySDR::Stream* stream, void* const* buffs, const size_t numElems,
		int& flags, long long& timeNs, const long timeoutUs = 100000) override;
	int acquireReadBuffer(SoapySDR::Stream* stream, size_t& handle, const void** buffs,
		int& flags, long long& timeNs, const long timeoutUs = 100000) override;
	void releaseReadBuffer(SoapySDR::Stream* stream, const size_t handle) override;
	int writeStream(SoapySDR::Stream* stream, const void* const* buffs, const size_t numElems,
		int& flags, const long long timeNs = 0, const long timeoutUs = 100000) override;
};

}

#endif // ANYSOAP_TEST_FAKE_SDR_DEVICE_HPP

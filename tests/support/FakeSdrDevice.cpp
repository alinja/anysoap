#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

#include <SoapySDR/Registry.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Constants.h>

#include "FakeSdrDevice.hpp"
#include "TestSignal.hpp"

namespace anysoap_test {

void FakeSdrState::reset()
{
	std::lock_guard<std::mutex> lock(mtx);
	rx_samples.clear();
	rx_pos = 0;
	rx_max_request = 0;
	rx_read_calls = 0;
	rx_tone_enabled = false;
	rx_fail_on_call = 0;
	rx_fail_code = 0;
	rx_tone_f = 0.0;
	rx_tone_amp = 0.0;
	rx_tone_phase = 0.0;
	tx_capture.clear();
	tx_capture_limit = SIZE_MAX;
	tx_total = 0;
	tx_pace_after = SIZE_MAX;
	tx_write_calls = 0;
	tx_max_write = 0;
	tx_ret_override = 0;
	tx_fail_on_call = 0;
	tx_fail_code = 0;
	tx_write_flags_calls.clear();
	tx_write_timeNs_calls.clear();
	rx_activate_flags = 0;
	rx_activate_timeNs = 0;
	rx_activate_numElems = 0;
	tx_activate_flags = 0;
	tx_activate_timeNs = 0;
	tx_activate_numElems = 0;
	rx_deactivate_flags = 0;
	rx_deactivate_timeNs = 0;
	tx_deactivate_flags = 0;
	tx_deactivate_timeNs = 0;
	rx_read_flags_out = 0;
	rx_read_timeNs_out = 0;
	tx_write_flags_in = 0;
	tx_write_timeNs_in = 0;
	tx_write_flags_out = 0;
	fail_activate_rx = false;
	fail_activate_tx = false;
	rx_activations = 0;
	rx_deactivations = 0;
	tx_activations = 0;
	tx_deactivations = 0;
	rx_closed = false;
	tx_closed = false;
}

void FakeSdrState::clear_tx()
{
	std::lock_guard<std::mutex> lock(mtx);
	tx_capture.clear();
	tx_total = 0;
	tx_write_calls = 0;
	tx_max_write = 0;
	tx_write_flags_calls.clear();
	tx_write_timeNs_calls.clear();
}

bool FakeSdrState::wait_for_tx_samples(size_t n, std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mtx);
	return tx_cv.wait_for(lock, timeout, [&] { return tx_total >= n; });
}

bool FakeSdrState::wait_for_rx_consumed(std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mtx);
	return rx_cv.wait_for(lock, timeout, [&] { return rx_pos >= rx_samples.size() / 2; });
}

FakeSdrState& fake_state()
{
	static FakeSdrState state;
	return state;
}

}

namespace {

// SoapySDR::Stream is an opaque forward-declared type that is never dereferenced by the library,
// so the fake hands out pointers to its own struct disguised as Stream*
struct FakeStream {
	int direction;
	std::vector<int16_t> direct; // buffer for acquireReadBuffer()
};

FakeStream* to_fake(SoapySDR::Stream* stream)
{
	return reinterpret_cast<FakeStream*>(stream);
}

}

namespace anysoap_test {

SoapySDR::Stream* FakeSdrDevice::setupStream(const int direction, const std::string& format,
	const std::vector<size_t>&, const SoapySDR::Kwargs&)
{
	if(format != SOAPY_SDR_CS16) {
		return nullptr;
	}
	FakeStream* s = new FakeStream{direction, {}};
	return reinterpret_cast<SoapySDR::Stream*>(s);
}

void FakeSdrDevice::closeStream(SoapySDR::Stream* stream)
{
	FakeStream* s = to_fake(stream);
	if(!s) {
		return;
	}
	if(s->direction == SOAPY_SDR_RX) {
		fake_state().rx_closed = true;
	} else {
		fake_state().tx_closed = true;
	}
	delete s;
}

size_t FakeSdrDevice::getStreamMTU(SoapySDR::Stream*) const
{
	return 1024;
}

int FakeSdrDevice::activateStream(SoapySDR::Stream* stream, const int flags,
	const long long timeNs, const size_t numElems)
{
	FakeSdrState& st = fake_state();
	std::lock_guard<std::mutex> lock(st.mtx);
	if(to_fake(stream)->direction == SOAPY_SDR_RX) {
		st.rx_activate_flags = flags;
		st.rx_activate_timeNs = timeNs;
		st.rx_activate_numElems = numElems;
		if(st.fail_activate_rx) {
			return SOAPY_SDR_STREAM_ERROR;
		}
		st.rx_activations++;
	} else {
		st.tx_activate_flags = flags;
		st.tx_activate_timeNs = timeNs;
		st.tx_activate_numElems = numElems;
		if(st.fail_activate_tx) {
			return SOAPY_SDR_STREAM_ERROR;
		}
		st.tx_activations++;
	}
	return 0;
}

int FakeSdrDevice::deactivateStream(SoapySDR::Stream* stream, const int flags, const long long timeNs)
{
	FakeSdrState& st = fake_state();
	std::lock_guard<std::mutex> lock(st.mtx);
	if(to_fake(stream)->direction == SOAPY_SDR_RX) {
		st.rx_deactivate_flags = flags;
		st.rx_deactivate_timeNs = timeNs;
		st.rx_deactivations++;
	} else {
		st.tx_deactivate_flags = flags;
		st.tx_deactivate_timeNs = timeNs;
		st.tx_deactivations++;
	}
	return 0;
}

int FakeSdrDevice::readStream(SoapySDR::Stream*, void* const* buffs, const size_t numElems,
	int& flags, long long& timeNs, const long timeoutUs)
{
	FakeSdrState& st = fake_state();
	bool endless_tone = false;
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		st.rx_max_request = std::max(st.rx_max_request, numElems);
		st.rx_read_calls++;
		flags = st.rx_read_flags_out;
		timeNs = st.rx_read_timeNs_out;

		// Error injection: fail this read call without consuming samples or generating a tone
		if(st.rx_fail_on_call > 0 && st.rx_read_calls == st.rx_fail_on_call) {
			return st.rx_fail_code;
		}

		if(st.rx_tone_enabled) {
			make_tone(static_cast<int16_t*>(buffs[0]), numElems, st.rx_tone_f, st.rx_tone_amp, st.rx_tone_phase);
			endless_tone = true;
		} else {
			const size_t total = st.rx_samples.size() / 2;
			if(st.rx_pos < total) {
				const size_t n = std::min(numElems, total - st.rx_pos);
				std::memcpy(buffs[0], &st.rx_samples[st.rx_pos * 2], n * 2 * sizeof(int16_t));
				st.rx_pos += n;
				st.rx_cv.notify_all();
				return static_cast<int>(n);
			}
		}
	}

	if(endless_tone) {
		// Paced, so an endless source does not make the reader spin flat out
		std::this_thread::sleep_for(std::chrono::microseconds(100));
		return static_cast<int>(numElems);
	}

	// Out of samples: behave like a real device with no data, i.e. wait then time out.
	// Sleeping avoids the RX worker spinning hot on repeated timeouts.
	const long wait_us = std::min(timeoutUs, 1000L);
	std::this_thread::sleep_for(std::chrono::microseconds(wait_us));
	return SOAPY_SDR_TIMEOUT;
}

int FakeSdrDevice::acquireReadBuffer(SoapySDR::Stream* stream, size_t& handle,
	const void** buffs, int& flags, long long& timeNs, const long timeoutUs)
{
	FakeStream* s = to_fake(stream);
	if(!s || s->direction != SOAPY_SDR_RX) {
		return SOAPY_SDR_NOT_SUPPORTED;
	}

	// Direct buffers are served from a per-stream buffer filled by the normal read path
	const size_t numElems = 1024;
	s->direct.resize(numElems * 2);
	void* rbufs[1] = {s->direct.data()};
	const int ret = readStream(stream, rbufs, numElems, flags, timeNs, timeoutUs);
	if(ret < 0) {
		return ret;
	}
	handle = 0;
	buffs[0] = s->direct.data();
	return ret;
}

void FakeSdrDevice::releaseReadBuffer(SoapySDR::Stream*, const size_t)
{
}

int FakeSdrDevice::writeStream(SoapySDR::Stream*, const void* const* buffs, const size_t numElems,
	int& flags, const long long timeNs, const long)
{
	FakeSdrState& st = fake_state();
	size_t accepted = numElems;
	bool pace;
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		st.tx_write_flags_in = flags;
		st.tx_write_timeNs_in = timeNs;
		st.tx_write_flags_calls.push_back(flags);
		st.tx_write_timeNs_calls.push_back(timeNs);

		// Error injection: negative means fail every call, tx_fail_on_call fails one call
		if(st.tx_ret_override < 0) {
			return st.tx_ret_override;
		}
		if(st.tx_fail_on_call > 0
			&& st.tx_write_flags_calls.size() == st.tx_fail_on_call) {
			return st.tx_fail_code;
		}

		// Partial write injection: accept at most tx_ret_override samples
		if(st.tx_ret_override > 0) {
			accepted = std::min<size_t>(accepted, static_cast<size_t>(st.tx_ret_override));
		}

		flags = st.tx_write_flags_out;
		const int16_t* iq = static_cast<const int16_t*>(buffs[0]);
		const size_t have = st.tx_capture.size() / 2;
		const size_t store = st.tx_capture_limit > have ? std::min(accepted, st.tx_capture_limit - have) : 0;
		st.tx_capture.insert(st.tx_capture.end(), iq, iq + store * 2);
		st.tx_total += accepted;
		st.tx_write_calls++;
		st.tx_max_write = std::max(st.tx_max_write, accepted);
		pace = st.tx_total >= st.tx_pace_after;
	}
	st.tx_cv.notify_all();

	// Backpressure like a real device, but never drop data so counts stay exact
	if(pace) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return static_cast<int>(accepted);
}

}

namespace {

SoapySDR::KwargsList find_fake(const SoapySDR::Kwargs&)
{
	SoapySDR::Kwargs kw;
	kw["driver"] = "fake";
	return SoapySDR::KwargsList{kw};
}

SoapySDR::Device* make_fake(const SoapySDR::Kwargs&)
{
	return new anysoap_test::FakeSdrDevice();
}

// Registered at static init. Lives in the test executable (not a static lib), so it cannot be dropped by the linker.
SoapySDR::Registry g_fakeRegistry("fake", &find_fake, &make_fake, SOAPY_SDR_ABI_VERSION);

}

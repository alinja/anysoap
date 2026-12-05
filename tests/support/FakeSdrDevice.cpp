#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

#include <SoapySDR/Registry.hpp>
#include <SoapySDR/Formats.hpp>

#include "FakeSdrDevice.hpp"
#include "TestSignal.hpp"

namespace anysoap_test {

void FakeSdrState::reset()
{
	std::lock_guard<std::mutex> lock(mtx);
	rx_samples.clear();
	rx_pos = 0;
	rx_max_request = 0;
	rx_tone_enabled = false;
	rx_tone_f = 0.0;
	rx_tone_amp = 0.0;
	rx_tone_phase = 0.0;
	tx_capture.clear();
	tx_capture_limit = SIZE_MAX;
	tx_total = 0;
	tx_pace_after = SIZE_MAX;
	tx_write_calls = 0;
	tx_max_write = 0;
	rx_ret_override = 0;
	tx_ret_override = 0;
	fail_activate_rx = false;
	fail_activate_tx = false;
	rx_activations = 0;
	rx_deactivations = 0;
	tx_activations = 0;
	tx_deactivations = 0;
	rx_closed = false;
	tx_closed = false;
}

void FakeSdrState::clearTx()
{
	std::lock_guard<std::mutex> lock(mtx);
	tx_capture.clear();
	tx_total = 0;
	tx_write_calls = 0;
	tx_max_write = 0;
}

bool FakeSdrState::waitForTxSamples(size_t n, std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mtx);
	return tx_cv.wait_for(lock, timeout, [&] { return tx_total >= n; });
}

bool FakeSdrState::waitForRxConsumed(std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mtx);
	return rx_cv.wait_for(lock, timeout, [&] { return rx_pos >= rx_samples.size() / 2; });
}

FakeSdrState& fakeState()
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
};

FakeStream* toFake(SoapySDR::Stream* stream)
{
	return reinterpret_cast<FakeStream*>(stream);
}

}

namespace anysoap_test {

SoapySDR::Stream* FakeSdrDevice::setupStream(const int direction, const std::string& format,
	const std::vector<size_t>&, const SoapySDR::Kwargs&)
{
	if (format != SOAPY_SDR_CS16) {
		return nullptr;
	}
	FakeStream* s = new FakeStream{direction};
	return reinterpret_cast<SoapySDR::Stream*>(s);
}

void FakeSdrDevice::closeStream(SoapySDR::Stream* stream)
{
	FakeStream* s = toFake(stream);
	if (!s) {
		return;
	}
	if (s->direction == SOAPY_SDR_RX) {
		fakeState().rx_closed = true;
	} else {
		fakeState().tx_closed = true;
	}
	delete s;
}

size_t FakeSdrDevice::getStreamMTU(SoapySDR::Stream*) const
{
	return 1024;
}

int FakeSdrDevice::activateStream(SoapySDR::Stream* stream, const int, const long long, const size_t)
{
	FakeSdrState& st = fakeState();
	if (toFake(stream)->direction == SOAPY_SDR_RX) {
		if (st.fail_activate_rx) {
			return SOAPY_SDR_STREAM_ERROR;
		}
		st.rx_activations++;
	} else {
		if (st.fail_activate_tx) {
			return SOAPY_SDR_STREAM_ERROR;
		}
		st.tx_activations++;
	}
	return 0;
}

int FakeSdrDevice::deactivateStream(SoapySDR::Stream* stream, const int, const long long)
{
	if (toFake(stream)->direction == SOAPY_SDR_RX) {
		fakeState().rx_deactivations++;
	} else {
		fakeState().tx_deactivations++;
	}
	return 0;
}

int FakeSdrDevice::readStream(SoapySDR::Stream*, void* const* buffs, const size_t numElems,
	int&, long long&, const long timeoutUs)
{
	FakeSdrState& st = fakeState();
	bool endless_tone = false;
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		st.rx_max_request = std::max(st.rx_max_request, numElems);

		if (st.rx_tone_enabled) {
			makeTone(static_cast<int16_t*>(buffs[0]), numElems, st.rx_tone_f, st.rx_tone_amp, st.rx_tone_phase);
			endless_tone = true;
		} else {
			const size_t total = st.rx_samples.size() / 2;
			if (st.rx_pos < total) {
				const size_t n = std::min(numElems, total - st.rx_pos);
				std::memcpy(buffs[0], &st.rx_samples[st.rx_pos * 2], n * 2 * sizeof(int16_t));
				st.rx_pos += n;
				st.rx_cv.notify_all();
				return static_cast<int>(n);
			}
		}
	}

	if (endless_tone) {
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

int FakeSdrDevice::writeStream(SoapySDR::Stream*, const void* const* buffs, const size_t numElems,
	int&, const long long, const long)
{
	FakeSdrState& st = fakeState();
	bool pace;
	{
		std::lock_guard<std::mutex> lock(st.mtx);
		const int16_t* d = static_cast<const int16_t*>(buffs[0]);
		const size_t have = st.tx_capture.size() / 2;
		const size_t store = st.tx_capture_limit > have ? std::min(numElems, st.tx_capture_limit - have) : 0;
		st.tx_capture.insert(st.tx_capture.end(), d, d + store * 2);
		st.tx_total += numElems;
		st.tx_write_calls++;
		st.tx_max_write = std::max(st.tx_max_write, numElems);
		pace = st.tx_total >= st.tx_pace_after;
	}
	st.tx_cv.notify_all();

	// Backpressure like a real device, but never drop data so counts stay exact
	if (pace) {
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return static_cast<int>(numElems);
}

}

namespace {

SoapySDR::KwargsList findFake(const SoapySDR::Kwargs&)
{
	SoapySDR::Kwargs kw;
	kw["driver"] = "fake";
	return SoapySDR::KwargsList{kw};
}

SoapySDR::Device* makeFake(const SoapySDR::Kwargs&)
{
	return new anysoap_test::FakeSdrDevice();
}

// Registered at static init. Lives in the test executable (not a static lib), so it cannot be dropped by the linker.
SoapySDR::Registry g_fakeRegistry("fake", &findFake, &makeFake, SOAPY_SDR_ABI_VERSION);

}

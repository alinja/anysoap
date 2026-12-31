#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <SoapySDR/Constants.h>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

const size_t kBlock = 4096;
const double kTone = 0.05;
const double kAmp = 10000.0;

struct ErrorEvent {
	int code;
	std::string what;
};

void check_zero_stats(const anysoap::StreamStats& stats)
{
	CHECK_EQ(stats.overflows, uint64_t(0));
	CHECK_EQ(stats.underflows, uint64_t(0));
	CHECK_EQ(stats.timeouts, uint64_t(0));
	CHECK_EQ(stats.errors, uint64_t(0));
}

class RxRecorder : public anysoap::RxCallbackIf {
public:
	void anysoap_rx_callback(int16_t*, size_t n, int, long long) override
	{
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_data_samples += n;
			m_data_callbacks++;
		}
		m_cv.notify_all();
	}

	void anysoap_rx_error(int code, const char* what) override
	{
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_events.push_back(ErrorEvent{code, what ? what : ""});
		}
		m_cv.notify_all();
	}

	void begin_run()
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		m_events.clear();
		m_data_samples = 0;
		m_data_callbacks = 0;
	}

	bool wait_for_data_samples(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_data_samples >= n; });
	}

	bool wait_for_errors(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_events.size() >= n; });
	}

	size_t data_samples() const
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		return m_data_samples;
	}

	std::vector<ErrorEvent> events() const
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		return m_events;
	}

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	size_t m_data_samples = 0;
	size_t m_data_callbacks = 0;
	std::vector<ErrorEvent> m_events;
};

class TxRecorder : public anysoap::TxCallbackIf {
public:
	TxRecorder(double f, double amp) : m_f(f), m_amp(amp) {}

	size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) override
	{
		make_tone(iq, n, m_f, m_amp, m_phase);
		flags = 0;
		timeNs = 0;
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_calls++;
			m_samples += n;
		}
		m_cv.notify_all();
		return n;
	}

	void anysoap_tx_error(int code, const char* what) override
	{
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_events.push_back(ErrorEvent{code, what ? what : ""});
		}
		m_cv.notify_all();
	}

	void begin_run()
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		m_events.clear();
		m_calls = 0;
		m_samples = 0;
	}

	bool wait_for_calls(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_calls >= n; });
	}

	bool wait_for_errors(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_events.size() >= n; });
	}

	std::vector<ErrorEvent> events() const
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		return m_events;
	}

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	double m_f;
	double m_amp;
	double m_phase = 0.0; // only touched by the TX thread
	size_t m_calls = 0;
	size_t m_samples = 0;
	std::vector<ErrorEvent> m_events;
};

// Callbacks without an error override exercise the default printing implementation.
class RxDefaultCallback : public anysoap::RxCallbackIf {
public:
	void anysoap_rx_callback(int16_t*, size_t n, int, long long) override
	{
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_samples += n;
		}
		m_cv.notify_all();
	}

	bool wait_for_data_samples(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_samples >= n; });
	}

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	size_t m_samples = 0;
};

class RxSilentCallback : public RxDefaultCallback {
public:
	void anysoap_rx_error(int, const char*) override {}
};

class TxDefaultCallback : public anysoap::TxCallbackIf {
public:
	TxDefaultCallback(double f, double amp) : m_f(f), m_amp(amp) {}

	size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) override
	{
		make_tone(iq, n, m_f, m_amp, m_phase);
		flags = 0;
		timeNs = 0;
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_calls++;
		}
		m_cv.notify_all();
		return n;
	}

	bool wait_for_calls(size_t n, std::chrono::milliseconds timeout = kTimeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_calls >= n; });
	}

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	double m_f;
	double m_amp;
	double m_phase = 0.0; // only touched by the TX thread
	size_t m_calls = 0;
};

class TxSilentCallback : public TxDefaultCallback {
public:
	TxSilentCallback(double f, double amp) : TxDefaultCallback(f, amp) {}
	void anysoap_tx_error(int, const char*) override {}
};

class RxThrowingCallback : public RxRecorder {
public:
	void set_throw_nonstandard(bool yes) { m_throw_nonstandard = yes; }

	void anysoap_rx_error(int code, const char* what) override
	{
		RxRecorder::anysoap_rx_error(code, what);
		if(m_throw_nonstandard)
			throw 42;
		throw std::runtime_error("RX error callback failure");
	}

private:
	bool m_throw_nonstandard = false;
};

class TxThrowingCallback : public TxRecorder {
public:
	TxThrowingCallback(double f, double amp) : TxRecorder(f, amp) {}

	void anysoap_tx_error(int code, const char* what) override
	{
		TxRecorder::anysoap_tx_error(code, what);
		throw 42;
	}
};

class CerrCapture {
public:
	CerrCapture() : m_old(std::cerr.rdbuf(m_os.rdbuf())) {}
	~CerrCapture() { restore(); }

	void restore()
	{
		if(m_active) {
			std::cerr.rdbuf(m_old);
			m_active = false;
		}
	}

	std::string str() const { return m_os.str(); }

private:
	CerrCapture(const CerrCapture&) = delete;
	CerrCapture& operator=(const CerrCapture&) = delete;

	std::ostringstream m_os;
	std::streambuf* m_old;
	bool m_active = true;
};

std::string error_line(const char* prefix, int code)
{
	return std::string(prefix) + std::to_string(code) + ": "
		+ anysoap::Soapy::error_string(code) + "\n";
}

}

TEST(Error_RxStartWithoutSetup,
	"RxThread::start, Soapy::start_rx",
	"starting without setup_rx() throws std::runtime_error, leaves running/stats/last_error unchanged, "
	"and the thread starts normally once the stream is set up")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	anysoap::Soapy sdr("driver=fake");
	RxRecorder cb;
	anysoap::RxThread rx(kBlock);

	set_context("start() without setup_rx() -> expect std::runtime_error");
	CHECK(!rx.running());
	check_zero_stats(rx.stats());
	CHECK(rx.last_error().empty());
	CHECK_THROWS_AS(rx.start(&sdr, &cb), std::runtime_error);
	CHECK(!rx.running());
	check_zero_stats(rx.stats());
	CHECK(rx.last_error().empty());
	CHECK(cb.events().empty());
	CHECK_EQ(fake.rx_activations.load(), 0);
	CHECK(!sdr.is_rx_active());

	set_context("after setup_rx(), start() succeeds and streams");
	sdr.setup_rx();
	rx.start(&sdr, &cb);
	CHECK(rx.running());
	CHECK(cb.wait_for_data_samples(kBlock * 2));
	rx.stop();
	CHECK(!rx.running());
	CHECK(cb.events().empty());
}

TEST(Error_RxActivateRefused,
	"RxThread::start, Soapy::start_rx, FakeSdrDevice::activateStream",
	"a refused RX activation throws std::runtime_error, leaves the thread stopped, and a later "
	"start() succeeds once the device recovers")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.fail_activate_rx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxRecorder cb;
	anysoap::RxThread rx(kBlock);

	set_context("activateStream() fails -> start() throws std::runtime_error");
	CHECK_THROWS_AS(rx.start(&sdr, &cb), std::runtime_error);
	CHECK(!rx.running());
	check_zero_stats(rx.stats());
	CHECK(rx.last_error().empty());
	CHECK(cb.events().empty());
	CHECK_EQ(fake.rx_activations.load(), 0);
	CHECK(!sdr.is_rx_active());

	set_context("device recovers -> start() streams");
	fake.fail_activate_rx = false;
	rx.start(&sdr, &cb);
	CHECK(rx.running());
	CHECK(cb.wait_for_data_samples(kBlock * 2));
	rx.stop();
	CHECK(!rx.running());
	CHECK_EQ(fake.rx_activations.load(), 1);
	CHECK_EQ(fake.rx_deactivations.load(), 1);
}

TEST(Error_TxActivateRefused,
	"TxThread::start, Soapy::start_tx, FakeSdrDevice::activateStream",
	"a refused TX activation throws std::runtime_error, leaves the thread stopped, and a later "
	"start() succeeds once the device recovers")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	fake.fail_activate_tx = true;
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxRecorder cb(kTone, kAmp);
	anysoap::TxThread tx(kBlock);

	set_context("activateStream() fails -> start() throws std::runtime_error");
	CHECK_THROWS_AS(tx.start(&sdr, &cb), std::runtime_error);
	CHECK(!tx.running());
	check_zero_stats(tx.stats());
	CHECK(tx.last_error().empty());
	CHECK(cb.events().empty());
	CHECK_EQ(fake.tx_activations.load(), 0);
	CHECK(!sdr.is_tx_active());

	set_context("device recovers -> start() streams");
	fake.fail_activate_tx = false;
	tx.start(&sdr, &cb);
	CHECK(tx.running());
	CHECK(cb.wait_for_calls(2));
	tx.stop();
	CHECK(!tx.running());
	CHECK_EQ(fake.tx_activations.load(), 1);
	CHECK_EQ(fake.tx_deactivations.load(), 1);
}

TEST(Error_RxOverflowReported,
	"RxThread read error reporting",
	"an injected RX overflow is delivered once as code -4, counted in stats().overflows, and "
	"does not stop the worker")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.rx_fail_on_call = 3;
	fake.rx_fail_code = SOAPY_SDR_OVERFLOW;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxRecorder cb;
	anysoap::RxThread rx(kBlock);
	rx.start(&sdr, &cb);

	const bool got_error = cb.wait_for_errors(1);
	const bool continued = cb.wait_for_data_samples(kBlock * 3);
	CHECK(rx.running());
	rx.stop();

	CHECK(got_error);
	CHECK(continued);
	CHECK(rx.last_error().empty());
	const std::vector<ErrorEvent> events = cb.events();
	REQUIRE_EQ(events.size(), static_cast<size_t>(1));
	CHECK_EQ(events[0].code, static_cast<int>(SOAPY_SDR_OVERFLOW));
	CHECK_EQ(events[0].what,
		std::string(anysoap::Soapy::error_string(SOAPY_SDR_OVERFLOW)));
	const anysoap::StreamStats stats = rx.stats();
	CHECK_EQ(stats.overflows, uint64_t(1));
	CHECK_EQ(stats.underflows, uint64_t(0));
	CHECK_EQ(stats.timeouts, uint64_t(0));
	CHECK_EQ(stats.errors, uint64_t(0));
}

TEST(Error_RxTimeoutNotFatal,
	"RxThread timeout reporting",
	"an injected RX timeout is delivered as code -1, counted in stats().timeouts, and the "
	"worker keeps running and delivers subsequent samples")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.rx_fail_on_call = 3;
	fake.rx_fail_code = SOAPY_SDR_TIMEOUT;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxRecorder cb;
	anysoap::RxThread rx(kBlock);
	rx.start(&sdr, &cb);

	const bool got_error = cb.wait_for_errors(1);
	const bool continued = cb.wait_for_data_samples(kBlock * 3);
	CHECK(rx.running());
	rx.stop();

	CHECK(got_error);
	CHECK(continued);
	const std::vector<ErrorEvent> events = cb.events();
	REQUIRE_EQ(events.size(), static_cast<size_t>(1));
	CHECK_EQ(events[0].code, static_cast<int>(SOAPY_SDR_TIMEOUT));
	CHECK_EQ(events[0].what,
		std::string(anysoap::Soapy::error_string(SOAPY_SDR_TIMEOUT)));
	const anysoap::StreamStats stats = rx.stats();
	CHECK_EQ(stats.overflows, uint64_t(0));
	CHECK_EQ(stats.underflows, uint64_t(0));
	CHECK_EQ(stats.timeouts, uint64_t(1));
	CHECK_EQ(stats.errors, uint64_t(0));
}

TEST(Error_TxUnderflowReported,
	"TxThread write error reporting",
	"an injected TX underflow is delivered once as code -7, counted in stats().underflows, and "
	"does not stop the worker")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	fake.tx_fail_on_call = 3;
	fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxRecorder cb(kTone, kAmp);
	anysoap::TxThread tx(kBlock);
	tx.start(&sdr, &cb);

	const bool got_error = cb.wait_for_errors(1);
	const bool continued = cb.wait_for_calls(4);
	CHECK(tx.running());
	tx.stop();

	CHECK(got_error);
	CHECK(continued);
	CHECK(tx.last_error().empty());
	const std::vector<ErrorEvent> events = cb.events();
	REQUIRE_EQ(events.size(), static_cast<size_t>(1));
	CHECK_EQ(events[0].code, static_cast<int>(SOAPY_SDR_UNDERFLOW));
	CHECK_EQ(events[0].what,
		std::string(anysoap::Soapy::error_string(SOAPY_SDR_UNDERFLOW)));
	const anysoap::StreamStats stats = tx.stats();
	CHECK_EQ(stats.overflows, uint64_t(0));
	CHECK_EQ(stats.underflows, uint64_t(1));
	CHECK_EQ(stats.timeouts, uint64_t(0));
	CHECK_EQ(stats.errors, uint64_t(0));
}

TEST(Error_TxWriteError,
	"TxThread write error reporting",
	"an injected TX stream error is passed through as code -2, counted in stats().errors, and "
	"the worker keeps running")
{
	FakeSdrState& fake = fake_state();
	reset_fake_for_free_tx();
	fake.tx_fail_on_call = 3;
	fake.tx_fail_code = SOAPY_SDR_STREAM_ERROR;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();
	TxRecorder cb(kTone, kAmp);
	anysoap::TxThread tx(kBlock);
	tx.start(&sdr, &cb);

	const bool got_error = cb.wait_for_errors(1);
	const bool continued = cb.wait_for_calls(4);
	CHECK(tx.running());
	tx.stop();

	CHECK(got_error);
	CHECK(continued);
	const std::vector<ErrorEvent> events = cb.events();
	REQUIRE_EQ(events.size(), static_cast<size_t>(1));
	CHECK_EQ(events[0].code, static_cast<int>(SOAPY_SDR_STREAM_ERROR));
	CHECK_EQ(events[0].what,
		std::string(anysoap::Soapy::error_string(SOAPY_SDR_STREAM_ERROR)));
	const anysoap::StreamStats stats = tx.stats();
	CHECK_EQ(stats.overflows, uint64_t(0));
	CHECK_EQ(stats.underflows, uint64_t(0));
	CHECK_EQ(stats.timeouts, uint64_t(0));
	CHECK_EQ(stats.errors, uint64_t(1));
}

TEST(Error_WorkerStopped,
	"RxThread/TxThread worker exception reporting",
	"closing the device under a running thread delivers code 0, sets running() false, stores "
	"last_error(), and stop() still joins; a later start() on a new device succeeds")
{
	FakeSdrState& fake = fake_state();

	set_context("RX device closed while running");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxRecorder cb;
		anysoap::RxThread rx(kBlock);
		rx.start(&sdr, &cb);
		CHECK(cb.wait_for_data_samples(kBlock));

		sdr.close();

		const bool got_error = cb.wait_for_errors(1);
		CHECK(got_error);
		CHECK(!rx.running());
		CHECK(!rx.last_error().empty());
		check_zero_stats(rx.stats());
		const std::vector<ErrorEvent> events = cb.events();
		REQUIRE(!events.empty());
		CHECK_EQ(events.back().code, 0);
		CHECK_EQ(events.back().what, rx.last_error());

		rx.stop();
		CHECK(!rx.running());
		CHECK(!rx.last_error().empty()); // retained after stop()

		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr2("driver=fake");
		sdr2.setup_rx();
		cb.begin_run();
		rx.start(&sdr2, &cb);
		CHECK(rx.running());
		CHECK(rx.last_error().empty());
		CHECK(cb.wait_for_data_samples(kBlock));
		rx.stop();
	}

	set_context("TX device closed while running");
	{
		reset_fake_for_free_tx();
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		TxRecorder cb(kTone, kAmp);
		anysoap::TxThread tx(kBlock);
		tx.start(&sdr, &cb);
		CHECK(cb.wait_for_calls(1));
		CHECK(fake.wait_for_tx_samples(1, kTimeout));

		sdr.close();

		const bool got_error = cb.wait_for_errors(1);
		CHECK(got_error);
		CHECK(!tx.running());
		CHECK(!tx.last_error().empty());
		check_zero_stats(tx.stats());
		const std::vector<ErrorEvent> events = cb.events();
		REQUIRE(!events.empty());
		CHECK_EQ(events.back().code, 0);
		CHECK_EQ(events.back().what, tx.last_error());

		tx.stop();
		CHECK(!tx.last_error().empty());

		reset_fake_for_free_tx();
		anysoap::Soapy sdr2("driver=fake");
		sdr2.setup_tx();
		cb.begin_run();
		tx.start(&sdr2, &cb);
		CHECK(tx.running());
		CHECK(tx.last_error().empty());
		CHECK(cb.wait_for_calls(2));
		tx.stop();
	}
}

TEST(Error_CallbackThrows,
	"RxThread/TxThread error callback exception handling",
	"an exception thrown by the error callback is swallowed for stream errors and worker-stop "
	"reports, and the worker keeps running after a stream error")
{
	FakeSdrState& fake = fake_state();

	set_context("RX overflow callback throws std::runtime_error -> worker continues");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		fake.rx_fail_on_call = 3;
		fake.rx_fail_code = SOAPY_SDR_OVERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxThrowingCallback cb;
		anysoap::RxThread rx(kBlock);
		rx.start(&sdr, &cb);
		const bool got_error = cb.wait_for_errors(1);
		const bool continued = cb.wait_for_data_samples(kBlock * 3);
		CHECK(rx.running());
		rx.stop();
		CHECK(got_error);
		CHECK(continued);
		CHECK_EQ(rx.stats().overflows, uint64_t(1));
	}

	set_context("TX underflow callback throws a non-std exception -> worker continues");
	{
		reset_fake_for_free_tx();
		fake.tx_fail_on_call = 3;
		fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		TxThrowingCallback cb(kTone, kAmp);
		anysoap::TxThread tx(kBlock);
		tx.start(&sdr, &cb);
		const bool got_error = cb.wait_for_errors(1);
		const bool continued = cb.wait_for_calls(4);
		CHECK(tx.running());
		tx.stop();
		CHECK(got_error);
		CHECK(continued);
		CHECK_EQ(tx.stats().underflows, uint64_t(1));
	}

	set_context("RX worker-stop callback throws -> process survives and stop() joins");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxThrowingCallback cb;
		cb.set_throw_nonstandard(true); // non-std throw exercises catch(...)
		anysoap::RxThread rx(kBlock);
		rx.start(&sdr, &cb);
		CHECK(cb.wait_for_data_samples(kBlock));
		sdr.close();
		const bool got_error = cb.wait_for_errors(1);
		CHECK(got_error);
		CHECK(!rx.running());
		rx.stop();
		CHECK(!rx.last_error().empty());
	}
}

TEST(Error_StatsResetOnStart,
	"RxThread/TxThread stats reset",
	"error counters accumulate during a run and are reset by the next successful start()")
{
	FakeSdrState& fake = fake_state();

	set_context("RX overflow counted, then reset on restart");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		fake.rx_fail_on_call = 3;
		fake.rx_fail_code = SOAPY_SDR_OVERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxRecorder cb;
		anysoap::RxThread rx(kBlock);

		rx.start(&sdr, &cb);
		CHECK(cb.wait_for_errors(1));
		CHECK(cb.wait_for_data_samples(kBlock * 3));
		rx.stop();
		CHECK_EQ(rx.stats().overflows, uint64_t(1));

		cb.begin_run();
		rx.start(&sdr, &cb);
		check_zero_stats(rx.stats());
		CHECK(cb.wait_for_data_samples(kBlock));
		rx.stop();
		check_zero_stats(rx.stats());
	}

	set_context("TX underflow counted, then reset on restart");
	{
		reset_fake_for_free_tx();
		fake.tx_fail_on_call = 3;
		fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		TxRecorder cb(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		tx.start(&sdr, &cb);
		CHECK(cb.wait_for_errors(1));
		CHECK(cb.wait_for_calls(4));
		tx.stop();
		CHECK_EQ(tx.stats().underflows, uint64_t(1));

		cb.begin_run();
		tx.start(&sdr, &cb);
		check_zero_stats(tx.stats());
		CHECK(cb.wait_for_calls(2));
		tx.stop();
		check_zero_stats(tx.stats());
	}
}

TEST(Error_DefaultPrints,
	"RxCallbackIf default error handler",
	"a callback without an error override prints one line to stderr for an injected RX overflow")
{
	FakeSdrState& fake = fake_state();
	reset_fake_with_rx_tone(kTone, kAmp);
	fake.rx_fail_on_call = 3;
	fake.rx_fail_code = SOAPY_SDR_OVERFLOW;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	RxDefaultCallback cb;
	anysoap::RxThread rx(kBlock);

	CerrCapture capture;
	rx.start(&sdr, &cb);
	const bool got = cb.wait_for_data_samples(kBlock * 3);
	rx.stop();
	capture.restore();

	CHECK(got);
	CHECK_EQ(capture.str(), error_line("anysoap RX error ", SOAPY_SDR_OVERFLOW));
	CHECK_EQ(rx.stats().overflows, uint64_t(1));
}

TEST(Error_OverrideSilences,
	"RxCallbackIf/TxCallbackIf overridden error handler",
	"an empty error override writes nothing, while counters still count the errors")
{
	FakeSdrState& fake = fake_state();

	set_context("RX overflow with empty error override");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		fake.rx_fail_on_call = 3;
		fake.rx_fail_code = SOAPY_SDR_OVERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxSilentCallback cb;
		anysoap::RxThread rx(kBlock);

		CerrCapture capture;
		rx.start(&sdr, &cb);
		const bool got = cb.wait_for_data_samples(kBlock * 3);
		rx.stop();
		capture.restore();

		CHECK(got);
		CHECK(capture.str().empty());
		CHECK_EQ(rx.stats().overflows, uint64_t(1));
	}

	set_context("TX underflow with empty error override");
	{
		reset_fake_for_free_tx();
		fake.tx_fail_on_call = 3;
		fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		TxSilentCallback cb(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		CerrCapture capture;
		tx.start(&sdr, &cb);
		const bool got = cb.wait_for_calls(4);
		tx.stop();
		capture.restore();

		CHECK(got);
		CHECK(capture.str().empty());
		CHECK_EQ(tx.stats().underflows, uint64_t(1));
	}
}

TEST(Error_RxTimeoutQuiet,
	"RxCallbackIf/TxCallbackIf default timeout handling",
	"the default RX handler prints nothing for a timeout, while the default TX handler prints one "
	"line for a timeout")
{
	FakeSdrState& fake = fake_state();

	set_context("RX timeout with default handler -> no output");
	{
		reset_fake_with_rx_tone(kTone, kAmp);
		fake.rx_fail_on_call = 3;
		fake.rx_fail_code = SOAPY_SDR_TIMEOUT;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		RxDefaultCallback cb;
		anysoap::RxThread rx(kBlock);

		CerrCapture capture;
		rx.start(&sdr, &cb);
		const bool got = cb.wait_for_data_samples(kBlock * 3);
		rx.stop();
		capture.restore();

		CHECK(got);
		CHECK(capture.str().empty());
		CHECK_EQ(rx.stats().timeouts, uint64_t(1));
	}

	set_context("TX timeout with default handler -> one line");
	{
		reset_fake_for_free_tx();
		fake.tx_fail_on_call = 3;
		fake.tx_fail_code = SOAPY_SDR_TIMEOUT;
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_tx();
		TxDefaultCallback cb(kTone, kAmp);
		anysoap::TxThread tx(kBlock);

		CerrCapture capture;
		tx.start(&sdr, &cb);
		const bool got = cb.wait_for_calls(4);
		tx.stop();
		capture.restore();

		CHECK(got);
		CHECK_EQ(capture.str(), error_line("anysoap TX error ", SOAPY_SDR_TIMEOUT));
		CHECK_EQ(tx.stats().timeouts, uint64_t(1));
	}
}

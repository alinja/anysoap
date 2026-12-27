#ifndef ANYSOAP_TEST_PROBES_HPP
#define ANYSOAP_TEST_PROBES_HPP

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <vector>

#include <anysoap/RxThread.hpp>
#include <anysoap/TxThread.hpp>
#include "TestSignal.hpp"

//
// Light-weight callbacks for lifecycle tests, where streams run freely and only counts (and
// sometimes the first few samples) matter. begin_run() resets the counters and must only be called
// while the thread using the probe is stopped.
//

namespace anysoap_test {

// RX callback that counts deliveries and keeps only the first capture_limit samples
class RxProbe : public anysoap::RxCallbackIf {
public:
	void anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs) override
	{
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			const size_t have = m_head.size() / 2;
			if(have < m_capture_limit) {
				const size_t take = std::min(n, m_capture_limit - have);
				m_head.insert(m_head.end(), iq, iq + take * 2);
			}
			m_samples += n;
			m_callbacks++;
			m_last_flags = flags;
			m_last_time_ns = timeNs;
		}
		m_cv.notify_all();
	}

	void begin_run(size_t capture_limit = 0)
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		m_head.clear();
		m_capture_limit = capture_limit;
		m_samples = 0;
		m_callbacks = 0;
	}

	bool wait_for_samples(size_t n, std::chrono::milliseconds timeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_samples >= n; });
	}

	size_t samples() const { std::lock_guard<std::mutex> lock(m_mtx); return m_samples; }
	size_t callbacks() const { std::lock_guard<std::mutex> lock(m_mtx); return m_callbacks; }
	std::vector<int16_t> head() const { std::lock_guard<std::mutex> lock(m_mtx); return m_head; }
	int last_flags() const { std::lock_guard<std::mutex> lock(m_mtx); return m_last_flags; }
	long long last_time_ns() const { std::lock_guard<std::mutex> lock(m_mtx); return m_last_time_ns; }

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	std::vector<int16_t> m_head;
	size_t m_capture_limit = 0;
	size_t m_samples = 0;
	size_t m_callbacks = 0;
	int m_last_flags = 0;
	long long m_last_time_ns = 0;
};

// TX callback producing a phase-continuous tone, always returning what was requested, counting calls
class TxProbe : public anysoap::TxCallbackIf {
public:
	TxProbe(double f, double amp) : m_f(f), m_amp(amp) {}

	size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) override
	{
		make_tone(iq, n, m_f, m_amp, m_phase);
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_samples += n;
			m_calls++;
			m_last_requested = n;
			flags = m_tx_flags;
			timeNs = m_tx_time_ns;
		}
		m_cv.notify_all();
		return n;
	}

	void set_metadata(int flags, long long timeNs)
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		m_tx_flags = flags;
		m_tx_time_ns = timeNs;
	}

	void begin_run()
	{
		std::lock_guard<std::mutex> lock(m_mtx);
		m_samples = 0;
		m_calls = 0;
	}

	bool wait_for_samples(size_t n, std::chrono::milliseconds timeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_samples >= n; });
	}

	size_t samples() const { std::lock_guard<std::mutex> lock(m_mtx); return m_samples; }
	size_t calls() const { std::lock_guard<std::mutex> lock(m_mtx); return m_calls; }
	size_t last_requested() const { std::lock_guard<std::mutex> lock(m_mtx); return m_last_requested; }

private:
	mutable std::mutex m_mtx;
	std::condition_variable m_cv;
	double m_f;
	double m_amp;
	double m_phase = 0.0; // only touched by the TX thread
	size_t m_samples = 0;
	size_t m_calls = 0;
	size_t m_last_requested = 0;
	int m_tx_flags = 0;
	long long m_tx_time_ns = 0;
};

}

#endif // ANYSOAP_TEST_PROBES_HPP

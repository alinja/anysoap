#ifndef ANYSOAP_TEST_RX_COLLECTOR_HPP
#define ANYSOAP_TEST_RX_COLLECTOR_HPP

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <vector>

#include <anysoap/RxThread.hpp>

//
// RX callback that copies everything the RX thread delivers (the worker reuses its buffers) and
// records the length of every callback. data() and callback_lens() are only safe to read after the
// RX thread was stopped.
//

namespace anysoap_test {

class RxCollector : public anysoap::RxCallbackIf {
public:
	void anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs) override
	{
		(void)flags;
		(void)timeNs;
		{
			std::lock_guard<std::mutex> lock(m_mtx);
			m_data.insert(m_data.end(), iq, iq + n * 2);
			m_lens.push_back(n);
		}
		m_cv.notify_all();
	}

	// Waits until at least n complex samples were delivered
	bool wait_for(size_t n, std::chrono::milliseconds timeout)
	{
		std::unique_lock<std::mutex> lock(m_mtx);
		return m_cv.wait_for(lock, timeout, [&] { return m_data.size() / 2 >= n; });
	}

	const std::vector<int16_t>& data() const { return m_data; }
	const std::vector<size_t>& callback_lens() const { return m_lens; }

	size_t max_callback_len() const
	{
		return m_lens.empty() ? 0 : *std::max_element(m_lens.begin(), m_lens.end());
	}

private:
	std::mutex m_mtx;
	std::condition_variable m_cv;
	std::vector<int16_t> m_data;
	std::vector<size_t> m_lens;
};

}

#endif // ANYSOAP_TEST_RX_COLLECTOR_HPP

#ifndef ANYSOAP_TEST_TX_SOURCE_HPP
#define ANYSOAP_TEST_TX_SOURCE_HPP

#include <vector>

#include <anysoap/TxThread.hpp>
#include "TestSignal.hpp"

//
// TX callback generating either the deterministic pattern or a phase-continuous tone, always
// returning exactly the requested number of samples. Records every requested length, the total
// returned and everything produced. Accessors are only safe after the TX thread was stopped.
//

namespace anysoap_test {

class TxSource : public anysoap::TxCallbackIf {
public:
	enum class Mode { Pattern, Tone };

	static TxSource pattern() { return TxSource(Mode::Pattern, 0.0, 0.0); }
	static TxSource tone(double f, double amp) { return TxSource(Mode::Tone, f, amp); }

	size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs) override
	{
		(void)flags;
		(void)timeNs;
		if(m_mode == Mode::Pattern) {
			fill_pattern(iq, n, m_total);
		} else {
			make_tone(iq, n, m_f, m_amp, m_phase);
		}
		m_requests.push_back(n);
		m_data.insert(m_data.end(), iq, iq + n * 2);
		m_total += n;
		return n;
	}

	const std::vector<size_t>& requests() const { return m_requests; }
	size_t total_returned() const { return m_total; }
	const std::vector<int16_t>& data() const { return m_data; }

private:
	TxSource(Mode mode, double f, double amp) : m_mode(mode), m_f(f), m_amp(amp) {}

	Mode m_mode;
	double m_f;
	double m_amp;
	double m_phase = 0.0;
	size_t m_total = 0;
	std::vector<size_t> m_requests;
	std::vector<int16_t> m_data;
};

}

#endif // ANYSOAP_TEST_TX_SOURCE_HPP

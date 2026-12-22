#include <cstdint>
#include <functional>
#include <vector>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

const size_t kBlock = 4096;

}

// A configuration the library rejects is fine: it throws. What must not happen is that the
// rejected call leaves the thread half configured and crashes once streaming starts.
TEST(Usage_Rx_FailedSetterKeepsStreaming,
	"RxThread::set_decimation, set_decimation_hb rejecting an unsupported setup",
	"after a rejected decimation setup (it may throw, which is accepted) the thread still starts, "
	"streams and stops without crashing; the output rate after a rejection is not specified")
{
	struct Case {
		const char* what;
		std::function<void(anysoap::RxThread&)> reject;
	};
	const Case cases[] = {
		{"set_decimation(10), then set_decimation(2000): exceeds halfband 8 x integer 15 x fractional 15 "
			"at the default bandwidth",
			[](anysoap::RxThread& rx) { rx.set_decimation(2000); }},
		{"set_decimation(10), then set_decimation_hb(3): not a power of two",
			[](anysoap::RxThread& rx) { rx.set_decimation_hb(3, anysoap::UsableBw::InFsDiv16); }},
	};

	reset_fake_with_rx_tone(0.01, 10000.0);
	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();

	for(const Case& c : cases) {
		set_context(c.what);

		RxProbe probe;
		anysoap::RxThread rx(kBlock);
		CHECK_NO_THROW(rx.set_decimation(10)); // halfband stage + polyphase, a valid starting point
		attempt(c.what, [&] { c.reject(rx); });

		rx.start(&sdr, &probe);
		CHECK(probe.wait_for_samples(200, kTimeout));
		rx.stop();
	}
}

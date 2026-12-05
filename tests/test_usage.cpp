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
	"RxThread::SetDecimation, SetDecimationHb rejecting an unsupported setup",
	"after a rejected decimation setup (it may throw, which is accepted) the thread still starts, "
	"streams and stops without crashing; the output rate after a rejection is not specified")
{
	struct Case {
		const char* what;
		std::function<void(anysoap::RxThread&)> reject;
	};
	const Case cases[] = {
		{"SetDecimation(10), then SetDecimation(200): halfband by 16 unsupported at the default bandwidth",
			[](anysoap::RxThread& rx) { rx.SetDecimation(200); }},
		{"SetDecimation(10), then SetDecimationHb(3): not a power of two",
			[](anysoap::RxThread& rx) { rx.SetDecimationHb(3, anysoap::UsableBw::InFsDiv16); }},
	};

	resetFakeWithRxTone(0.01, 10000.0);
	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();

	for (const Case& c : cases) {
		setContext(c.what);

		RxProbe probe;
		anysoap::RxThread rx(kBlock);
		CHECK_NO_THROW(rx.SetDecimation(10)); // halfband stage + polyphase, a valid starting point
		attempt(c.what, [&] { c.reject(rx); });

		rx.Start(&sdr, &probe);
		CHECK(probe.waitForSamples(200, kTimeout));
		rx.Stop();
	}
}

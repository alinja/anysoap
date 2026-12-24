// Smallest anysoap receiver: any SoapySDR device, any output sample rate
#include <anysoap/RxThread.hpp>

#include <chrono>
#include <iostream>
#include <thread>

struct Printer : anysoap::RxCallbackIf {
	// iq: interleaved int16 I,Q. n: number of complex samples. Runs in the RX thread.
	void anysoap_rx_callback(int16_t* iq, size_t n, int, long long) override
	{
		std::cout << "got " << n << " samples, first " << iq[0] << "," << iq[1] << "\n";
	}
};

int main()
{
	const double fs = 2.4e6;     // device sample rate
	const double fs_out = 192e3; // rate you want

	try {
		anysoap::Soapy sdr("driver=rtlsdr");
		sdr.locked()->setFrequency(SOAPY_SDR_RX, 0, 100.0e6);
		sdr.locked()->setSampleRate(SOAPY_SDR_RX, 0, fs);
		sdr.setup_rx();

		Printer printer;
		anysoap::RxThread rx; // declared last, so it stops before printer and sdr go away
		rx.set_decimation(fs / fs_out);
		rx.start(&sdr, &printer);
		std::this_thread::sleep_for(std::chrono::seconds(2));
		rx.stop();
	} catch(const std::exception& e) {
		std::cerr << "error: " << e.what() << "\n";
		return 1;
	}
}

#include <iostream>
#include <fstream>
#include <cstdint>
#include <string>
#include <vector>
#include <cstdlib>
#include <cmath>
#include <chrono>
#include <csignal>
#include <thread>
#include <stdio.h>

#include <SoapySDR/Device.hpp>
#include <anysoap/anysoap.hpp>

static volatile std::sig_atomic_t g_stop = 0;
static void handle_sigint(int) { g_stop = 1; }

bool save_iq_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1) {

    std::ofstream out(filename);
    if(!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for(size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[2 * i];
        int16_t q_part = raw_data[2 * i + 1];
        out << i_part;
        if(q_part >= 0) {
            out << "+";
        }
        out << q_part << "i";

        if(columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if(i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if(columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

#include <fftw3.h>
static void fft_print(int16_t* iq, int n)
{
	fftw_complex* in  = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);
	fftw_complex* out = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);

	for(int i = 0; i < n; ++i) {
		in[i][0] = iq[i*2];
		in[i][1] = iq[i*2+1];
	}

	fftw_plan p_forward = fftw_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE);
	fftw_execute(p_forward);
	fftw_destroy_plan(p_forward);

	int binsize = 16;
	for(int i = 0; i < n; i+=binsize) {
		float ampl2 = 0;
		for(int j=0; j<binsize; j++) {
			int k = (i+n/2)%n + j;
			ampl2 += out[k][0]*out[k][0] + out[k][1]*out[k][1];
		}
		ampl2 /= binsize;
		float rms = sqrt(ampl2/n);
		float dbfsb = 20*log10(rms/(0x7fff));
		int bar = (80+dbfsb)/1;
		if( dbfsb < -100) dbfsb = -100;
		//std::cout << i << ": " << ampl2 << "\n";
		//std::cout << i << ": " << dbfsb << "\n";
		std::cout << i << ": " ;
		for(int j=0; j<bar; j++) {
			if(j%10==9)
				std::cout << "|";
			else
				std::cout << "*";
		}
		std::cout << "\n";
	}

	float sum = 0;
	for(int i=0; i<n; i++) {
		float ampl2 = out[i][0]*out[i][0] + out[i][1]*out[i][1];
		sum += ampl2/n;
	}
	float rms = sqrt(sum/n);
	float dbfs = 20*log10(rms/(0x7fff));
	std::cout << "FFTRms: " << rms << "\t" << dbfs << " dBfs" << std::endl;

	fftw_free(in);
	fftw_free(out);
}

static void sum_print(int16_t* iq, size_t n)
{
	int64_t sum = 0;
	for(size_t idx = 0; idx < n; idx++) {
		int16_t i = iq[idx*2];
		int16_t q = iq[idx*2+1];
		//std::cout << i << " " << q << std::endl;
		int64_t ampl2 = i*i + q*q;
		sum += ampl2;
	}

	//std::cout << "sum: " << sum << std::endl;
	double rms = sqrt(sum/n);
	double dbfs = 20*log10(rms/(0x7fff));
	std::cout << "Rms: " << rms << "\t" << dbfs << " dBfs" << std::endl;
}

class TestTxHandler : public anysoap::TxCallbackIf {
public:
	virtual size_t anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs);
};

// Callback generates samples for transmitting. These samples will be resampled to device rate by TxThread
size_t TestTxHandler::anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs)
{
	(void)flags;
	(void)timeNs;
	static int print_ctr=0;
	static size_t sample_ctr=0;
	static auto start_time = std::chrono::steady_clock::now();

	//std::this_thread::sleep_for(std::chrono::milliseconds(100));

	static constexpr double sample_rate_hz = 0.207e6; // keep in sync with main()
	static constexpr double amplitude = 20000.0;

	{
		static constexpr double fm_tone_hz = 1000.0;
		static constexpr double fm_deviation_hz = 0.2031 * sample_rate_hz; //non-simple ratio
		static constexpr double fm_offset_hz = 0.0 * 1000.0;

		static double carrier_phase = 0.0;
		static double tone_phase = -M_PI/2;
		for(size_t i=0; i<n; i++) {
			double modulation = std::sin(tone_phase);
			//double modulation = tone_phase/M_PI; //sawtooth
			const double inst_freq = fm_offset_hz + fm_deviation_hz * modulation;

			int16_t sin_val = static_cast<int16_t>(std::lround(amplitude * std::cos(carrier_phase)));
			int16_t cos_val = static_cast<int16_t>(std::lround(amplitude * std::sin(carrier_phase)));
			//sin_val += 128; cos_val += 128; // dc-compensate 8-bit  hackrf
			iq[i*2+0] = sin_val;
			iq[i*2+1] = cos_val;
			//iq[i*2+0] = sin_val + (int16_t)((cos_val&0xf) << 12)/8; //add prbs
			//iq[i*2+1] = cos_val + (int16_t)((sin_val&0xf) << 12)/8;

			carrier_phase += 2.0*M_PI*inst_freq/sample_rate_hz;
			tone_phase += 2.0*M_PI*fm_tone_hz/sample_rate_hz;
			if(carrier_phase > M_PI) carrier_phase -= 2.0*M_PI;
			if(carrier_phase < -M_PI) carrier_phase += 2.0*M_PI;
			if(tone_phase > M_PI) tone_phase -= 2.0*M_PI;
		}
	}

	sample_ctr += n;
	if(print_ctr++%16 == 0) {
		
		auto now = std::chrono::steady_clock::now();
		auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
		if(elapsed_ms > 200) {
			
			if(n>=512) {
				fft_print(iq, 512);
			}
			sum_print(iq, n);
			
			std::cout << "===== N=" << n << " " << elapsed_ms << "ms fs: " << (sample_ctr*0.001/elapsed_ms) << " MSPS" << std::endl;
			//read with f=dlmread('capt.txt'); freqz(f/2^15); stem(f)
			//save_iq_int16_to_octave("capt.txt", iq, n);

			start_time = now;
			sample_ctr = 0;
		}
	}
	return n;
}

int main(int argc, char *argv[])
{
	(void)argc;
	(void)argv;
	std::signal(SIGINT, handle_sigint);
	double fs = 2.0e6;

	try {
		// TestRxHandler does all the work generating transmitted samples while main thread sleeps
		TestTxHandler txCallBack = TestTxHandler();

		// Soapy object wraps the device, handling locking and stuff
		anysoap::Soapy sdr;
		//anysoap::Soapy sdr = anysoap::Soapy("driver=rtlsdr");
		//anysoap::Soapy sdr = anysoap::Soapy("driver=lime,oversample=2");

		// Configure thru locked access
		// Set Samplerate and BW so that hw filter attenuates aliases from outside sampling band low enough
		sdr.locked()->setSampleRate(SOAPY_SDR_TX, 0, fs);
		sdr.locked()->setBandwidth(SOAPY_SDR_TX, 0, 1.75e6); 
		sdr.locked()->setFrequency(SOAPY_SDR_TX, 0, 87.6e6);
		//sdr.locked()->setFrequency(SOAPY_SDR_TX, 0, 50.0e6);
		sdr.locked()->setGain(SOAPY_SDR_TX, 0, 45.0);
		SoapySDR::Kwargs streamArgs;
		streamArgs["buffers"] = "3";
		sdr.setup_tx(streamArgs);


		// Txthread organizes the sample processing in TX direction
		anysoap::TxThread tx = anysoap::TxThread(16*1024);
		//rx.set_compensator();
		//tx.set_interpolation(7.3700); //default UsableIBw::InNyq85, IBwSpec::Pass02Attn65

		//tx.set_interpolation(2.0/0.288); //default UsableIBw::InNyq85, IBwSpec::Pass02Attn65
		tx.set_interpolation(fs/0.207e6); //default UsableIBw::InNyq85, IBwSpec::Pass02Attn65
		//rx.set_decimation_hb(8, anysoap::RxThread::UsableHbBw::InFsDiv16); rx.set_decimation_poly(0x14070000);
		//rx.set_decimation_hb(4, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0x28700000);
		//rx.set_decimation_hb(2, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0x50300000);
		//rx.set_decimation_hb(1, anysoap::RxThread::UsableHbBw::InFsDiv8); rx.set_decimation_poly(0xa0700000);
		//tx.set_frequency_shift(50000.0/2.0e6);

		tx.start(&sdr, &txCallBack);

		// Wait for Ctrl-C and stop data flow
		while(!g_stop) {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
		}
	
		//sdr.stop_tx();
		tx.stop();
		const anysoap::StreamStats stats = tx.stats();
		std::cout << "TX stats: overflows=" << stats.overflows
			<< " underflows=" << stats.underflows
			<< " timeouts=" << stats.timeouts
			<< " errors=" << stats.errors << std::endl;
		sdr.close();
	}
	catch (const std::exception &ex) {
		std::cerr << "Exception: " << ex.what() << std::endl;
	}
	
	std::cout << "Done!" << std::endl;
	
	return EXIT_SUCCESS;
}

#include <iostream>
#include <fstream>
#include <cstdint>
#include <string>
#include <vector>
#include <cstdlib>
#include <chrono>
#include <stdio.h>

#include <SoapySDR/Device.hpp>

#include "Soapy.hpp"
#include "RxThread.hpp"
#include "PolyDecimator.hpp"

bool save_iq_int16_to_octave(const std::string& filename, const int16_t* raw_data, size_t n, size_t columns = 1) {

    std::ofstream out(filename);
    if (!out.is_open()) {
        return false;
    }

    size_t num_complex_samples = n;

    for (size_t i = 0; i < num_complex_samples; ++i) {
        int16_t i_part = raw_data[2 * i];
        int16_t q_part = raw_data[2 * i + 1];
        out << i_part;
        if (q_part >= 0) {
            out << "+";
        }
        out << q_part << "i";

        if (columns > 1 && (i + 1) % columns == 0) {
            out << "\n";
        } else if (i + 1 < num_complex_samples) {
            out << " ";
        }
    }

    if (columns == 1 || num_complex_samples % columns != 0) {
        out << "\n";
    }

    return true;
}

#include <fftw3.h>
static void fft_print(int16_t* d, int n)
{
	fftw_complex* in  = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);
	fftw_complex* out = (fftw_complex*) fftw_malloc(sizeof(fftw_complex) * n);

	for (int i = 0; i < n; ++i) {
		in[i][0] = d[i*2] / 32000.0;
		in[i][1] = d[i*2+1] / 32000.0;
	}

	fftw_plan p_forward = fftw_plan_dft_1d(n, in, out, FFTW_FORWARD, FFTW_MEASURE);
	fftw_execute(p_forward);

	int binsize = 16;
	for (int i = 0; i < n; i+=binsize) {
		float ampl2 = 0;
		for(int j=0; j<binsize; j++) {
			ampl2 += out[i][0]*out[i][0] + out[i][1]*out[i][1];
		}
		float dbfs = 10*log10(ampl2);
		int bar = (40+dbfs)/1;
		if( dbfs < -100) dbfs=-100;
		//std::cout << i << ": [" << out[i][0] << ", " << out[i][1] << "i]\n";
		//std::cout << i << ": " << ampl2 << "\n";
		//std::cout << i << ": " << dbfs << "\n";
		std::cout << i << ": " ;
		for(int j=0; j<bar; j++) {
			std::cout << "*";
		}
		std::cout << "\n";
	}

}
static void sum_print(int16_t* d, int n)
{
	int64_t sum = 0;
	for(int idx = 0; idx < n; idx++) {
		int16_t i = d[idx*2];
		int16_t q = d[idx*2+1];
		//std::cout << i << " " << q << std::endl;
		int64_t ampl2 = i*i + q*q;
		sum += ampl2;
	}

	//std::cout << "sum: " << sum << std::endl;
	double rms = sqrt(sum/n);
	double dbfs = 20*log10(rms/(0x7fff));
	std::cout << "Rms: " << rms << "\t" << dbfs << " dBfs" << std::endl;
}

class TestRxHandler : public anysoap::RxCallbackIf {
public:
	virtual void ReceiverCallbackFn(int16_t* d, int n);
};

void TestRxHandler::ReceiverCallbackFn(int16_t* d, int n)
{
	static int print_ctr=0;
	static int sample_ctr=0;
	static auto start_time = std::chrono::steady_clock::now();

	//std::this_thread::sleep_for(std::chrono::milliseconds(100));
	
	//std::cout << "Main Read " << n << " samples." << std::endl;
	sample_ctr += n;
	if(print_ctr++%64 == 0) {

		
		auto now = std::chrono::steady_clock::now();
		auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
		if(elapsed_ms > 500) {
			fft_print(d, 512);
			
			sum_print(d, 512);
			
			std::cout << "===== " << elapsed_ms << " fs: " << (sample_ctr*0.001/elapsed_ms) << " MSPS" << std::endl;
			//read with f=dlmread('capt.txt'); freqz(f/2^15); stem(f)
			save_iq_int16_to_octave("capt.txt", d, n);

			start_time = now;
			sample_ctr = 0;
		}
	}
}

int main(int argc, char *argv[])
{
	anysoap::Soapy soapy = anysoap::Soapy();
	soapy.AutoOpen();

	//soapy.AutoConfigRx();
	//Config thru locked access
	soapy.Sdr()->setSampleRate(SOAPY_SDR_RX, 0, 2.0e6);
	soapy.Sdr()->setBandwidth(SOAPY_SDR_RX, 0, 2.0e6);
	soapy.Sdr()->setFrequency(SOAPY_SDR_RX, 0, 92.6e6);
	soapy.Sdr()->setGain(SOAPY_SDR_RX, 0, 50.0);

	//TestRxHandler does all the work with received samples while main thread sleeps
	TestRxHandler rxhnd = TestRxHandler();
	anysoap::RxThread rx = anysoap::RxThread();
	//rx.SetDecimation(0x28300000, anysoap::BY4_BW1_8);
	rx.SetDecimation(0x50000000, anysoap::BY2_BW1_4);
	//rx.SetDecimation(0x50000000, anysoap::BY2_BW1_8_60DB);
	//rx.SetDecimation(0xa0000000, anysoap::BY1_NONE);
	//rx.SetDecimation(0xa0000000, anysoap::BY4_BW1_8);
	rx.Start(&soapy, &rxhnd);

	//std::this_thread::sleep_for(std::chrono::milliseconds(3000));
	getchar();
	
	rx.Stop();
	soapy.AutoClose();
	
	std::cout << "Done!" << std::endl;
	
	return EXIT_SUCCESS;
}

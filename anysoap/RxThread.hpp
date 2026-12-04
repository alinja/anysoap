#ifndef AS_RX_THREAD_HPP
#define AS_RX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "PolyInterpolator.hpp"
#include "HalfbandDecimator.hpp"
#include "IqCompensator.hpp"
#include "IqModulator.hpp"

//
// Organizes the RX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * DC compensation
// * IQ demodulation
// * Polyphase decimation with Halfband pre-filters
//

namespace anysoap {

class RxCallbackIf {
public:
	virtual ~RxCallbackIf() = default;
	virtual void AnysoapRxCallback(int16_t* d, int n) = 0;
};

typedef enum {
	INPUT_BW_DIV_4,
	INPUT_BW_DIV_8,
	INPUT_BW_DIV_16,
	INPUT_BW_DIV_32,
	INPUT_BW_DIV_64
} inputBandwidth;

class RxThread {
public:
	RxThread(int block_size = 1024*16);
	RxThread(const RxThread&) = delete;
	RxThread& operator=(const RxThread&) = delete;
	~RxThread();

	void SetCompensator(bool dc = true);
	void SetModulation(double freq_normalized);
	void SetDecimationHb(int ratio, inputBandwidth bw);
	void SetDecimationPoly(uint32_t decimationRatio_q28);
	uint32_t SetDecimation(double ratio, inputBandwidth bw=INPUT_BW_DIV_16);
	void TuneDecimation(uint32_t decimationRatio_q28);
	void Start(Soapy *soapy, RxCallbackIf* cb);
	void Stop();

private:
	void workerFunction();

	std::mutex _mtx;
	std::thread _worker;
	std::atomic<bool> _stop_flag;
	Soapy* _soapy;
	uint32_t _decimationRatio_q28;
	int _hbDecimateStages;
	int _readBlockSize;
	int _readTimeOut;
	
	int16_t* _dec_buffer1;
	int16_t* _dec_buffer0;

	IqModulator* _iq_mod;
	IqCompensator* _comp;
	HalfbandDecimator* _decH3;
	HalfbandDecimator* _decH2;
	HalfbandDecimator* _decH1;
	HalfbandDecimator* _decH0;
	PolyDecimator* _dec_poly1;
	PolyDecimator* _dec_poly0;
	PolyInterpolator* _test0;
	RxCallbackIf* _cb;
};

}

#endif // AS_RX_THREAD_HPP

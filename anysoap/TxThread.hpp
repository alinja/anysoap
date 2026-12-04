#ifndef AS_TX_THREAD_HPP
#define AS_TX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "HalfbandDecimator.hpp"
#include "IqCompensator.hpp"
#include "IqModulator.hpp"

//
// Organizes the TX processing pipeline 
//
// * Uses anysoap::Soapy object as an interface to a device.
// * Calls anysoap::RxCallbackIf object from the RX thread when data is ready. 
// * Is thread-safe using locking, and callback is called outside the lock.
//
// Processing available:
// * DC compensation
// * IQ demodulation
// * Polyphase interpolation with Halfband pre-filters
//
#include "RxThread.hpp"

namespace anysoap {

class TxCallbackIf {
public:
	virtual ~TxCallbackIf() = default;
	//virtual void ReceiverCallbackFn(int16_t* d, int n) = 0;
	virtual size_t AnysoapTxCallback(int16_t* d, int n) = 0;
};

/*typedef enum {
	INPUT_BW_DIV_4,
	INPUT_BW_DIV_8,
	INPUT_BW_DIV_16,
	INPUT_BW_DIV_32,
	INPUT_BW_DIV_64
} inputBandwidth;*/

class TxThread {
public:
	TxThread(int block_size = 1024*16);
	TxThread(const TxThread&) = delete;
	TxThread& operator=(const TxThread&) = delete;
	~TxThread();

	//void SetCompensator(bool dc = true);
	void SetModulation(double freq_normalized);
	//void SetDecimationHb(int ratio, inputBandwidth bw);
	void SetInterpolationPoly(uint32_t decimationRatio_q28);
	uint32_t SetInterpolation(double ratio, inputBandwidth bw=INPUT_BW_DIV_16);
	//void TuneDecimation(uint32_t decimationRatio_q28);
	void Start(Soapy *soapy, TxCallbackIf* cb);
	void Stop();

private:
	void workerFunction();

	std::mutex _mtx;
	std::thread _worker;
	std::atomic<bool> _stop_flag;
	Soapy* _soapy;
	uint32_t _decimationRatio_q28;
	int _hbDecimateStages;
	int _blockSize;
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
	PolyInterpolator* m_int_poly0;
	TxCallbackIf* _cb;
};

}

#endif // AS_TX_THREAD_HPP

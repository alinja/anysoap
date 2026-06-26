#ifndef AS_RX_THREAD_HPP
#define AS_RX_THREAD_HPP
#include <thread>
#include <atomic>

#include "Soapy.hpp"
#include "PolyDecimator.hpp"
#include "HalfbandDecimator.hpp"
//#include "HalfbandDecimatorD.hpp"

namespace anysoap {

class RxCallbackIf {
public:
	virtual ~RxCallbackIf() = default;
	virtual void ReceiverCallbackFn(int16_t* d, int n) = 0;
};

typedef enum {
	BY1_NONE,	
	BY2_BW1_4, // Decimate by 2, usable BW 1/4 of input nyquist, 70dB alias attn
	BY2_BW1_8,
	BY4_BW1_8,
	BY2_BW1_8_60DB,
	BY2_BW1_4_80DB,
	BY2_BW1_8_80DB
} halfbandMode;

class RxThread {
public:
	RxThread();
	~RxThread();

	void SetDecimation(uint32_t decimationRatio_q28, halfbandMode hbMode = BY1_NONE);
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
	//HalfbandDecimatorD<float> *_decH0;
	HalfbandDecimator* _decH0;
	HalfbandDecimator* _decH1;
	PolyDecimator* _dec;
	RxCallbackIf* _cb;
};

}

#endif // AS_RX_THREAD_HPP

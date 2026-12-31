# Anysoap SDR - adapt any SoapySDR device for any sample rate

Wrapper for soapysdr devices that provides arbitrary fractional resampling to wanted sample rate even if device only has coarsely selectable samplerates.

Goals:

* Easy to use
* Portable code, optimized for ddr integer fast mul atithmetics (raspberry/pc)
* Relatively modern C++17
* Professional quality resampling with explicit usable bandwidth and alias attenuation specs
* Both tx and rx with efficient halfband and polyphase filtering
* Anysoap is still work in progress, so API might change

## Build

Install dependencies:

```sh
sudo apt install libsoapysdr-dev              #anysoap lib
sudo apt install libasound2-dev libfftw3-dev  #examples
```

Anysoap library itself needs only soapy, but the built examples use alsa and fftw3.

```sh
mkdir build && cd build
cmake .. && make && ./examples/anysoap_radio
```

## Use in your code

Include `<anysoap/anysoap.hpp>` and in CMake:

```cmake
add_subdirectory(third_party/anysoap)   # or find_package(anysoap REQUIRED) after install
target_link_libraries(myapp PRIVATE anysoap::anysoap)
```

A complete minimal receiver is in [examples/minimal_rx.cpp](examples/minimal_rx.cpp).

Create device object using an optional device string and configure using the normal Soapy interface (via locked access):

```cpp
#include <anysoap/anysoap.hpp>

anysoap::Soapy sdr("driver=rtlsdr"); //or leave empty for default
sdr.locked()->setFrequency(SOAPY_SDR_RX, 0, rx_freq_hz);
sdr.locked()->setSampleRate(SOAPY_SDR_RX, 0, fs_hz);

SoapySDR::Kwargs streamArgs;
sdr.setup_rx(streamArgs);
```

Create RX thread object and configure decimation. Here we create a stream with 85% of the output Nyquist usable bandwidth, with default 65 dB alias attenuation:

```cpp
anysoap::RxThread rx = anysoap::RxThread();
rx.set_decimation(fs/fs_demod);
rx.start(&sdr, &rxCallBack);
```

The Callback object will receive calls in the RX thread. See for example examples/anysoap_radio.cpp for a more complete
example of how to produce a properly performing setup.

## API

Samples are interleaved `int16_t` I/Q pairs.  Invalid arguments and configurations throw an exception.

### `anysoap::Soapy`

| Method | Description |
| --- | --- |
| `Soapy(const std::string& args = "")` | Open the first matching SoapySDR device, or the one selected by the device string. |
| `Soapy(SoapySDR::Device* device)` | Take ownership of an already created device; `nullptr` opens nothing. |
| `locked()` | Return locked access to the underlying `SoapySDR::Device` for configuration calls through `->`. |
| `setup_rx()`, `setup_rx(SoapySDR::Kwargs)` | Create the RX stream, optionally with stream arguments. |
| `setup_tx()`, `setup_tx(SoapySDR::Kwargs)` | Create the TX stream, optionally with stream arguments. |
| `open(const std::string& args = "")`, `open(SoapySDR::Device* device)` | Open a device after construction. |
| `is_open()` | Return whether a device is currently open. |
| `close()` | Close the device and release its streams. |

### `anysoap::RxThread`

Filter ratios given as q28 are fixed-point values where `0x10000000` is 1.0 and `0x28000000` is 2.5. RX and TX will happen
in separate threads and their timing is driven by the sample rate from the device.

| Method | Description |
| --- | --- |
| `RxThread(size_t block_size = 1024*16)` | Construct an RX processing thread with the given input block size. |
| `start(Soapy* soapy, RxCallbackIf* cb)` | Start the RX worker thread and stream samples to the callback. Throws if the stream is not set up or cannot be activated. |
| `stop()` | Stop the worker thread and wait for it to finish. Configuration is retained and the thread can be restarted. |
| `stats()` | Return `StreamStats` counters (overflows, underflows, timeouts, errors) since the last successful `start()`. |
| `running()` | Return whether the worker is running; false after the worker exits or `stop()`. |
| `last_error()` | Return the exception text that ended the worker, empty if none; retained after `stop()`. |
| `set_decimation(double ratio, UsableOBw obw = OutNyq85, OBwSpec spec = Pass02Attn65)` | Configure decimation pipeline automatically for the total ratio and spec. Returns the fractional polyphase ratio in q28 for fine-tuning use. |
| `set_decimation_hb(int ratio, UsableHbBw bw)` | Configure the halfband chain directly for ratio 1, 2, 4, 8, or 16 and the specified usable bandwidth. |
| `set_decimation_poly_i(int ratio)` | Configure the integer pre-decimation stage (2..15); 0 or 1 disables it. |
| `set_decimation_poly(uint32_t ratio_q28)` | Configure the fractional polyphase stage; 0 or 1x (`0x10000000`) disables it. |
| `tune_decimation(uint32_t ratio_q28)` | Fine-tune the fractional polyphase ratio without rebuilding filters. |
| `set_compensator(bool dc = true)` | Enable or disable DC/IQ compensation. IQ compensation TODO|
| `set_frequency_shift(double shift_normalized)` | Apply a frequency shift at the input rate, normalized to the sample rate. |
| `clear_decimation()` | Release all configured RX processing stages and return to passthrough. |

### `anysoap::RxCallbackIf`

Callbacks run in the worker thread. They should not block for long, and the device and callback objects
must remain alive until the thread has been stopped.

| Method | Description |
| --- | --- |
| `anysoap_rx_callback(int16_t* iq, size_t n, int flags, long long timeNs)` | Called from the RX thread with `n` interleaved I/Q samples. `flags` and `timeNs` are the SoapySDR flags and timestamp of the first input sample in the block; `timeNs` is valid when `SOAPY_SDR_HAS_TIME` is set. |
| `anysoap_rx_error(int code, const char* what)` | Called from the RX thread on read errors and worker exit (`code == 0`, `what` is the exception text). The default prints one line to stderr, except for RX timeout `-1`; override it to handle errors or silence it. |

### `anysoap::TxThread`

TX thread is wip. Expect api to change.

| Method | Description |
| --- | --- |
| `TxThread(size_t block_size = 1024*16)` | Construct a TX processing thread with the given max output block size. |
| `start(Soapy* soapy, TxCallbackIf* cb)` | Start the TX worker thread. Throws if the stream is not set up or cannot be activated. |
| `stop()` | Stop the worker and wait for it to finish. Configuration is retained and the thread can be restarted. |
| `stats()` | Return `StreamStats` counters (overflows, underflows, timeouts, errors) since the last successful `start()`. |
| `running()` | Return whether the worker is running; false after the worker exits or `stop()`. |
| `last_error()` | Return the exception text that ended the worker, empty if none; retained after `stop()`. |
| `set_interpolation(double ratio, UsableIBw ibw = InNyq85, IBwSpec spec = Pass02Attn65)` | Configure interpolation pipeline automatically for the total ratio and spec. Returns the fractional polyphase ratio in q28 for fine-tuning use. |
| `set_interpolation_hb(int hb_ratio)` | Configure the halfband interpolation chain directly as a power-of-two factor; 1 disables it. |
| `set_interpolation_poly(uint32_t ratio_q28)` | Configure the polyphase interpolation stage directly; 0 or 1x (`0x10000000`) disables it. |
| `tune_interpolation(uint32_t ratio_q28)` | Fine-tune the polyphase ratio in q28 without rebuilding filters; rejects changes that would overflow the buffers. |
| `set_frequency_shift(double shift_normalized)` | Apply a frequency shift at the output rate, normalized to the sample rate. |
| `clear_interpolation()` | Release interpolation stages, reset the ratio to 1.0, and clear modulation/compensation stages. |

### `anysoap::TxCallbackIf`

Callbacks run in the worker thread. They should not block for long, and the device and callback objects
must remain alive until the thread has been stopped.

| Method | Description |
| --- | --- |
| `anysoap_tx_callback(int16_t* iq, size_t n, int& flags, long long& timeNs)` | Called from the TX thread to fill up to `n` interleaved I/Q samples at the callback rate. Returns the number of samples filled; `flags` and `timeNs` are passed to the following write and may set `SOAPY_SDR_HAS_TIME` with a valid timestamp. |
| `anysoap_tx_error(int code, const char* what)` | Called from the TX thread on write errors and worker exit (`code == 0`, `what` is the exception text). The default prints one line to stderr; override it to handle errors or silence it. |

## Errors

Stream errors are reported through the callback's error method and counted in `stats()`. The code is the
SoapySDR return code (`SOAPY_SDR_OVERFLOW`, `SOAPY_SDR_UNDERFLOW`, ...); code `0` means the worker stopped
because of an exception, with the exception text in `what`. The error callback runs on the worker thread:
keep it short, do not block and do not call `stop()`.

Without an override the callback prints one line per event to stderr, except RX timeout `-1` which is quiet
because it is normal on a quiet device. Override the method to change this, or give it an empty body to
silence it. `running()` becomes false when the worker ends or `stop()` is called, and `last_error()` keeps
the exception text after a worker failure. `stats()` reports counts since the last successful `start()`.

```cpp
struct RxHandler : anysoap::RxCallbackIf {
	void anysoap_rx_callback(int16_t*, size_t, int, long long) override {}
	void anysoap_rx_error(int code, const char* what) override {
		if (code == SOAPY_SDR_OVERFLOW) ++lost_blocks;
		else std::cerr << "RX error " << code << ": " << what << "\n";
	}
};
```

## Tests

Automatic tests are available that verifies the basic setup flow and filter properties: passband, alias attenuation, clipping etc. No hardware is needed for the tests.

To run tests, use for example following commands in build dir:

```sh
make && ctest
make && ./tests/anysoap_tests
make && ./tests/anysoap_tests Filter_Rx_Passband_Polyphase Filter_Rx_AliasRejection_Polyphase
```

The tests verify passband flatness, alias attenuation on stopband, clipping and snr at different ratios, as well as various usage scenarios.

## TODO

Add case if you want new features:

* dc cancel /iq offset
* multichannel
* downconversion (frequency translation)
* guaranteed identical ratio for rx/rx
* ThreadFifo/splitting processing to multiple threads
* multiple outputs from single capture?

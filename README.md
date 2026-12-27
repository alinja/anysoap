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

Transmit direction is still wip.

## Tests

Automatic tests are available that verifies the basic setup flow and filter properties: passband, alias attenuation, clipping etc. No hardware is needed for the tests.

To run tests, use for example following commands in build dir:

```sh
make && ctest
make && ./tests/anysoap_tests
make && ./tests/anysoap_tests Filter_Rx_Passband_Polyphase Filter_Rx_AliasRejection_Polyphase
```

## TODO

Add case if you want new features:

* tx interface
* dc cancel /iq offset
* multichannel
* downconversion (frequency translation)
* multiple outputs from single capture?

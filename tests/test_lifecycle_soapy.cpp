#include <cstdint>
#include <stdexcept>
#include <vector>

#include <SoapySDR/Constants.h>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

// write_tx_blocking() treats a positive timeout as an overall deadline for the whole buffer.
// Keep it generous so scheduler delays under parallel test load cannot expire it between chunks.
const int kWriteTimeoutUs = 100000;

// Every stream I/O entry point of Soapy must refuse to run without a usable stream
void check_all_io_throws(anysoap::Soapy& sdr)
{
	int16_t buf[64] = {};
	int16_t* acquired = nullptr;
	size_t handle = 0;

	CHECK_THROWS_AS(sdr.read_rx_blocking(buf, 32, 1000), std::runtime_error);
	CHECK_THROWS_AS(sdr.acq_rx_buffer(&acquired, &handle, 1000), std::runtime_error);
	CHECK_THROWS_AS(sdr.rel_rx_buffer(0), std::runtime_error);
	CHECK_THROWS_AS(sdr.write_tx_blocking(buf, 32, 1000), std::runtime_error);
}

}

TEST(Lifecycle_Soapy_ReadWriteGuards,
	"Soapy::read_rx_blocking, acq_rx_buffer, rel_rx_buffer, write_tx_blocking",
	"stream I/O without a device, before stream setup and after the stream was closed throws "
	"std::runtime_error instead of dereferencing null; with streams set up it works")
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	int16_t buf[64] = {};

	set_context("no device opened -> every call throws");
	{
		anysoap::Soapy sdr(nullptr); // nothing is opened
		check_all_io_throws(sdr);
	}

	set_context("device open but no stream set up -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		check_all_io_throws(sdr);
	}

	set_context("streams set up -> read and write work");
	{
		std::vector<int16_t> input(32 * 2);
		fill_pattern(input.data(), 32, 0);
		fake.rx_samples = input;

		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		sdr.setup_tx();
		CHECK_EQ(sdr.read_rx_blocking(buf, 32, 1000), 32);
		CHECK_EQ(sdr.write_tx_blocking(buf, 32, 1000), 32);
	}

	set_context("streams closed again -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		sdr.setup_tx();
		sdr.close_rx();
		sdr.close_tx();
		check_all_io_throws(sdr);
	}

	set_context("device closed (close_all) -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		sdr.setup_rx();
		sdr.setup_tx();
		sdr.close_all();
		check_all_io_throws(sdr);
	}
}

TEST(Lifecycle_Soapy_ActivateArgs,
	"Soapy::start_rx, start_tx, stop_rx, stop_tx metadata",
	"the activate and deactivate flags/timestamp/element-count reach the device unchanged, and "
	"the calls without arguments still pass zeros")
{
	FakeSdrState& fake = fake_state();
	fake.reset();

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	sdr.setup_tx();

	set_context("start_rx(SOAPY_SDR_HAS_TIME, 123456789, 4096) -> device stores the same");
	sdr.start_rx(SOAPY_SDR_HAS_TIME, 123456789LL, 4096);
	CHECK_EQ(fake.rx_activate_flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.rx_activate_timeNs, 123456789LL);
	CHECK_EQ(fake.rx_activate_numElems, size_t(4096));

	set_context("start_tx(SOAPY_SDR_END_BURST, 7, 33) -> device stores the same");
	sdr.start_tx(SOAPY_SDR_END_BURST, 7, 33);
	CHECK_EQ(fake.tx_activate_flags, SOAPY_SDR_END_BURST);
	CHECK_EQ(fake.tx_activate_timeNs, 7LL);
	CHECK_EQ(fake.tx_activate_numElems, size_t(33));

	set_context("stop_rx / stop_tx -> deactivate args reach the device");
	sdr.stop_rx(SOAPY_SDR_END_BURST, 42);
	sdr.stop_tx(SOAPY_SDR_HAS_TIME, 43);
	CHECK_EQ(fake.rx_deactivate_flags, SOAPY_SDR_END_BURST);
	CHECK_EQ(fake.rx_deactivate_timeNs, 42LL);
	CHECK_EQ(fake.tx_deactivate_flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_deactivate_timeNs, 43LL);

	set_context("plain start_rx()/start_tx()/stop_rx()/stop_tx() still pass zeros");
	sdr.start_rx();
	sdr.start_tx();
	CHECK_EQ(fake.rx_activate_flags, 0);
	CHECK_EQ(fake.rx_activate_timeNs, 0LL);
	CHECK_EQ(fake.rx_activate_numElems, size_t(0));
	CHECK_EQ(fake.tx_activate_flags, 0);
	CHECK_EQ(fake.tx_activate_timeNs, 0LL);
	CHECK_EQ(fake.tx_activate_numElems, size_t(0));
	sdr.stop_rx();
	sdr.stop_tx();
	CHECK_EQ(fake.rx_deactivate_flags, 0);
	CHECK_EQ(fake.rx_deactivate_timeNs, 0LL);
	CHECK_EQ(fake.tx_deactivate_flags, 0);
	CHECK_EQ(fake.tx_deactivate_timeNs, 0LL);
}

TEST(Lifecycle_Soapy_ReadWriteArgs,
	"Soapy::read_rx_blocking, acq_rx_buffer, write_tx_blocking metadata overloads",
	"the reference overloads report the device's read flags/timestamp and forward write flags/"
	"timestamp, while the plain overloads keep working")
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	std::vector<int16_t> input(64 * 2);
	fill_pattern(input.data(), 64, 0);
	fake.rx_samples = input;
	fake.rx_read_flags_out = SOAPY_SDR_HAS_TIME;
	fake.rx_read_timeNs_out = 987654321LL;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_rx();
	sdr.setup_tx();

	int16_t buf[64] = {};
	int flags = 0;
	long long timeNs = 0;

	set_context("read_rx_blocking(..., flags, timeNs) -> reports the device values");
	CHECK_EQ(sdr.read_rx_blocking(buf, 32, 1000, flags, timeNs), 32);
	CHECK_EQ(flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(timeNs, 987654321LL);

	set_context("plain read_rx_blocking still reads the remaining samples");
	CHECK_EQ(sdr.read_rx_blocking(buf, 32, 1000), 32);

	set_context("acq_rx_buffer(..., flags, timeNs) -> reports the device values");
	{
		std::lock_guard<std::mutex> lock(fake.mtx);
		fake.rx_pos = 0;
	}
	int16_t* acquired = nullptr;
	size_t handle = 0;
	flags = 0;
	timeNs = 0;
	const int n = sdr.acq_rx_buffer(&acquired, &handle, 1000, flags, timeNs);
	CHECK_EQ(n, 64);
	CHECK_EQ(flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(timeNs, 987654321LL);
	sdr.rel_rx_buffer(handle);

	set_context("write_tx_blocking(..., flags, timeNs) -> forwards input and returns output flags");
	fake.tx_write_flags_out = SOAPY_SDR_END_BURST;
	int writeFlags = SOAPY_SDR_HAS_TIME;
	CHECK_EQ(sdr.write_tx_blocking(buf, 32, 1000, writeFlags, 555), 32);
	CHECK_EQ(fake.tx_write_flags_in, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_in, 555LL);
	CHECK_EQ(writeFlags, SOAPY_SDR_END_BURST);

	set_context("plain write_tx_blocking still writes with zero metadata");
	CHECK_EQ(sdr.write_tx_blocking(buf, 32, 1000), 32);
	CHECK_EQ(fake.tx_write_flags_in, 0);
	CHECK_EQ(fake.tx_write_timeNs_in, 0LL);
}

TEST(Lifecycle_Soapy_PartialWriteLoop,
	"Soapy::write_tx_blocking partial writes",
	"a device that accepts fewer samples per call is driven repeatedly until the whole buffer "
	"was written, in order and with zero default metadata")
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.tx_ret_override = 7;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();

	std::vector<int16_t> input(32 * 2);
	fill_pattern(input.data(), 32, 0);

	set_context("write 32 samples with 7 accepted per call -> 5 calls, all data in order");
	CHECK_EQ(sdr.write_tx_blocking(input.data(), 32, kWriteTimeoutUs), 32);
	CHECK_EQ(fake.tx_write_calls, size_t(5));
	CHECK_EQ(fake.tx_total, size_t(32));
	CHECK(fake.tx_capture == input);
	REQUIRE_EQ(fake.tx_write_flags_calls.size(), size_t(5));
	REQUIRE_EQ(fake.tx_write_timeNs_calls.size(), size_t(5));
	for(size_t i = 0; i < fake.tx_write_flags_calls.size(); i++) {
		CHECK_EQ(fake.tx_write_flags_calls[i], 0);
		CHECK_EQ(fake.tx_write_timeNs_calls[i], 0LL);
	}
}

TEST(Lifecycle_Soapy_PartialTimedWrite,
	"Soapy::write_tx_blocking timed partial writes",
	"only the first sub-write of a split buffer carries SOAPY_SDR_HAS_TIME and the original "
	"timestamp; the remainder is sent untimed")
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.tx_ret_override = 3;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();

	std::vector<int16_t> input(10 * 2);
	fill_pattern(input.data(), 10, 0);

	int flags = SOAPY_SDR_HAS_TIME;
	set_context("write 10 samples in 4 calls -> first timed, rest untimed");
	CHECK_EQ(sdr.write_tx_blocking(input.data(), 10, kWriteTimeoutUs, flags, 1000LL), 10);
	REQUIRE_EQ(fake.tx_write_flags_calls.size(), size_t(4));
	CHECK_EQ(fake.tx_write_flags_calls[0], SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_calls[0], 1000LL);
	for(size_t i = 1; i < fake.tx_write_flags_calls.size(); i++) {
		CHECK_EQ(fake.tx_write_flags_calls[i] & SOAPY_SDR_HAS_TIME, 0);
		CHECK_EQ(fake.tx_write_timeNs_calls[i], 0LL);
	}
	CHECK_EQ(flags, 0); // in/out flags end up as the last sub-write's flags
	CHECK_EQ(fake.tx_total, size_t(10));
	CHECK(fake.tx_capture == input);
}

TEST(Lifecycle_Soapy_PartialWriteErrors,
	"Soapy::write_tx_blocking error handling",
	"an immediate device error is returned as-is, and a failure after some accepted chunks still "
	"returns the negative error instead of spinning or reporting success")
{
	FakeSdrState& fake = fake_state();
	fake.reset();
	fake.tx_ret_override = SOAPY_SDR_TIMEOUT;

	anysoap::Soapy sdr("driver=fake");
	sdr.setup_tx();

	std::vector<int16_t> input(32 * 2);
	fill_pattern(input.data(), 32, 0);

	set_context("device returns SOAPY_SDR_TIMEOUT -> returned unchanged, nothing written");
	CHECK_EQ(sdr.write_tx_blocking(input.data(), 32, kWriteTimeoutUs), static_cast<int>(SOAPY_SDR_TIMEOUT));
	CHECK_EQ(fake.tx_total, size_t(0));

	set_context("third call fails after 14 samples -> SOAPY_SDR_UNDERFLOW, 14 written");
	fake.reset();
	fake.tx_ret_override = 7;
	fake.tx_fail_on_call = 3;
	fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;
	CHECK_EQ(sdr.write_tx_blocking(input.data(), 32, kWriteTimeoutUs), static_cast<int>(SOAPY_SDR_UNDERFLOW));
	CHECK_EQ(fake.tx_total, size_t(14));
	CHECK_EQ(fake.tx_write_calls, size_t(2));
}

TEST(Lifecycle_Soapy_Open,
	"Soapy constructors, open, is_open, close_all",
	"a device can be opened by string, later, by autodetect or handed over by the caller, "
	"and Soapy releases a handed-over device")
{
	fake_state().reset();

	set_context("Soapy(nullptr), then open by string, close and open again");
	{
		anysoap::Soapy sdr(nullptr);
		CHECK(!sdr.is_open());
		CHECK_THROWS_AS(sdr.open(nullptr), std::invalid_argument);
		sdr.open("driver=fake");
		CHECK(sdr.is_open());
		CHECK_THROWS_AS(sdr.open("driver=fake"), std::runtime_error);
		sdr.close_all();
		CHECK(!sdr.is_open());
		sdr.open("driver=fake");
		CHECK(sdr.is_open());
	}

	set_context("caller's device -> Soapy owns it and unmakes it");
	{
		SoapySDR::Device* dev = SoapySDR::Device::make("driver=fake");
		{
			anysoap::Soapy sdr(dev);
			CHECK(sdr.is_open());
			sdr.setup_rx();
		}
		// already unmade by Soapy, so SoapySDR no longer knows it
		CHECK_THROWS_AS(SoapySDR::Device::unmake(dev), std::runtime_error);
	}

	// Autodetect could open real hardware, so only run it when the fake device is all there is
	set_context("autodetect -> a device is opened");
	if(SoapySDR::Device::enumerate().size() == 1) {
		anysoap::Soapy a;
		CHECK(a.is_open());
		a.close_all();
		anysoap::Soapy b(" ");
		CHECK(b.is_open());
	} else {
		note("skipped: other SoapySDR devices are present");
	}
}

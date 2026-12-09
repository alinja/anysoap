#include <cstdint>
#include <stdexcept>
#include <vector>

#include <SoapySDR/Constants.h>

#include "support/Check.hpp"
#include "support/Harness.hpp"
#include "support/TestSignal.hpp"

using namespace anysoap_test;

namespace {

// Every stream I/O entry point of Soapy must refuse to run without a usable stream
void checkAllIoThrows(anysoap::Soapy& sdr)
{
	int16_t buf[64] = {};
	int16_t* acquired = nullptr;
	size_t handle = 0;

	CHECK_THROWS_AS(sdr.ReadRxBlocking(buf, 32, 1000), std::runtime_error);
	CHECK_THROWS_AS(sdr.AcqRxBuffer(&acquired, &handle, 1000), std::runtime_error);
	CHECK_THROWS_AS(sdr.RelRxBuffer(0), std::runtime_error);
	CHECK_THROWS_AS(sdr.WriteTxBlocking(buf, 32, 1000), std::runtime_error);
}

}

TEST(Lifecycle_Soapy_ReadWriteGuards,
	"Soapy::ReadRxBlocking, AcqRxBuffer, RelRxBuffer, WriteTxBlocking",
	"stream I/O without a device, before stream setup and after the stream was closed throws "
	"std::runtime_error instead of dereferencing null; with streams set up it works")
{
	FakeSdrState& fake = fakeState();
	fake.reset();
	int16_t buf[64] = {};

	setContext("no device opened -> every call throws");
	{
		anysoap::Soapy sdr(""); // empty string: nothing is opened
		checkAllIoThrows(sdr);
	}

	setContext("device open but no stream set up -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		checkAllIoThrows(sdr);
	}

	setContext("streams set up -> read and write work");
	{
		std::vector<int16_t> input(32 * 2);
		fillPattern(input.data(), 32, 0);
		fake.rx_samples = input;

		anysoap::Soapy sdr("driver=fake");
		sdr.SetupRx();
		sdr.SetupTx();
		CHECK_EQ(sdr.ReadRxBlocking(buf, 32, 1000), 32);
		CHECK_EQ(sdr.WriteTxBlocking(buf, 32, 1000), 32);
	}

	setContext("streams closed again -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		sdr.SetupRx();
		sdr.SetupTx();
		sdr.CloseRx();
		sdr.CloseTx();
		checkAllIoThrows(sdr);
	}

	setContext("device closed (CloseAll) -> every call throws");
	{
		anysoap::Soapy sdr("driver=fake");
		sdr.SetupRx();
		sdr.SetupTx();
		sdr.CloseAll();
		checkAllIoThrows(sdr);
	}
}

TEST(Lifecycle_Soapy_ActivateArgs,
	"Soapy::StartRx, StartTx, StopRx, StopTx metadata",
	"the activate and deactivate flags/timestamp/element-count reach the device unchanged, and "
	"the calls without arguments still pass zeros")
{
	FakeSdrState& fake = fakeState();
	fake.reset();

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	sdr.SetupTx();

	setContext("StartRx(SOAPY_SDR_HAS_TIME, 123456789, 4096) -> device stores the same");
	sdr.StartRx(SOAPY_SDR_HAS_TIME, 123456789LL, 4096);
	CHECK_EQ(fake.rx_activate_flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.rx_activate_timeNs, 123456789LL);
	CHECK_EQ(fake.rx_activate_numElems, size_t(4096));

	setContext("StartTx(SOAPY_SDR_END_BURST, 7, 33) -> device stores the same");
	sdr.StartTx(SOAPY_SDR_END_BURST, 7, 33);
	CHECK_EQ(fake.tx_activate_flags, SOAPY_SDR_END_BURST);
	CHECK_EQ(fake.tx_activate_timeNs, 7LL);
	CHECK_EQ(fake.tx_activate_numElems, size_t(33));

	setContext("StopRx / StopTx -> deactivate args reach the device");
	sdr.StopRx(SOAPY_SDR_END_BURST, 42);
	sdr.StopTx(SOAPY_SDR_HAS_TIME, 43);
	CHECK_EQ(fake.rx_deactivate_flags, SOAPY_SDR_END_BURST);
	CHECK_EQ(fake.rx_deactivate_timeNs, 42LL);
	CHECK_EQ(fake.tx_deactivate_flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_deactivate_timeNs, 43LL);

	setContext("plain StartRx()/StartTx()/StopRx()/StopTx() still pass zeros");
	sdr.StartRx();
	sdr.StartTx();
	CHECK_EQ(fake.rx_activate_flags, 0);
	CHECK_EQ(fake.rx_activate_timeNs, 0LL);
	CHECK_EQ(fake.rx_activate_numElems, size_t(0));
	CHECK_EQ(fake.tx_activate_flags, 0);
	CHECK_EQ(fake.tx_activate_timeNs, 0LL);
	CHECK_EQ(fake.tx_activate_numElems, size_t(0));
	sdr.StopRx();
	sdr.StopTx();
	CHECK_EQ(fake.rx_deactivate_flags, 0);
	CHECK_EQ(fake.rx_deactivate_timeNs, 0LL);
	CHECK_EQ(fake.tx_deactivate_flags, 0);
	CHECK_EQ(fake.tx_deactivate_timeNs, 0LL);
}

TEST(Lifecycle_Soapy_ReadWriteArgs,
	"Soapy::ReadRxBlocking, AcqRxBuffer, WriteTxBlocking metadata overloads",
	"the reference overloads report the device's read flags/timestamp and forward write flags/"
	"timestamp, while the plain overloads keep working")
{
	FakeSdrState& fake = fakeState();
	fake.reset();
	std::vector<int16_t> input(64 * 2);
	fillPattern(input.data(), 64, 0);
	fake.rx_samples = input;
	fake.rx_read_flags_out = SOAPY_SDR_HAS_TIME;
	fake.rx_read_timeNs_out = 987654321LL;

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupRx();
	sdr.SetupTx();

	int16_t buf[64] = {};
	int flags = 0;
	long long timeNs = 0;

	setContext("ReadRxBlocking(..., flags, timeNs) -> reports the device values");
	CHECK_EQ(sdr.ReadRxBlocking(buf, 32, 1000, flags, timeNs), 32);
	CHECK_EQ(flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(timeNs, 987654321LL);

	setContext("plain ReadRxBlocking still reads the remaining samples");
	CHECK_EQ(sdr.ReadRxBlocking(buf, 32, 1000), 32);

	setContext("AcqRxBuffer(..., flags, timeNs) -> reports the device values");
	{
		std::lock_guard<std::mutex> lock(fake.mtx);
		fake.rx_pos = 0;
	}
	int16_t* acquired = nullptr;
	size_t handle = 0;
	flags = 0;
	timeNs = 0;
	const int n = sdr.AcqRxBuffer(&acquired, &handle, 1000, flags, timeNs);
	CHECK_EQ(n, 64);
	CHECK_EQ(flags, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(timeNs, 987654321LL);
	sdr.RelRxBuffer(handle);

	setContext("WriteTxBlocking(..., flags, timeNs) -> forwards input and returns output flags");
	fake.tx_write_flags_out = SOAPY_SDR_END_BURST;
	int writeFlags = SOAPY_SDR_HAS_TIME;
	CHECK_EQ(sdr.WriteTxBlocking(buf, 32, 1000, writeFlags, 555), 32);
	CHECK_EQ(fake.tx_write_flags_in, SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_in, 555LL);
	CHECK_EQ(writeFlags, SOAPY_SDR_END_BURST);

	setContext("plain WriteTxBlocking still writes with zero metadata");
	CHECK_EQ(sdr.WriteTxBlocking(buf, 32, 1000), 32);
	CHECK_EQ(fake.tx_write_flags_in, 0);
	CHECK_EQ(fake.tx_write_timeNs_in, 0LL);
}

TEST(Lifecycle_Soapy_PartialWriteLoop,
	"Soapy::WriteTxBlocking partial writes",
	"a device that accepts fewer samples per call is driven repeatedly until the whole buffer "
	"was written, in order and with zero default metadata")
{
	FakeSdrState& fake = fakeState();
	fake.reset();
	fake.tx_ret_override = 7;

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();

	std::vector<int16_t> input(32 * 2);
	fillPattern(input.data(), 32, 0);

	setContext("write 32 samples with 7 accepted per call -> 5 calls, all data in order");
	CHECK_EQ(sdr.WriteTxBlocking(input.data(), 32, 1000), 32);
	CHECK_EQ(fake.tx_write_calls, size_t(5));
	CHECK_EQ(fake.tx_total, size_t(32));
	CHECK(fake.tx_capture == input);
	REQUIRE_EQ(fake.tx_write_flags_calls.size(), size_t(5));
	REQUIRE_EQ(fake.tx_write_timeNs_calls.size(), size_t(5));
	for (size_t i = 0; i < fake.tx_write_flags_calls.size(); i++) {
		CHECK_EQ(fake.tx_write_flags_calls[i], 0);
		CHECK_EQ(fake.tx_write_timeNs_calls[i], 0LL);
	}
}

TEST(Lifecycle_Soapy_PartialTimedWrite,
	"Soapy::WriteTxBlocking timed partial writes",
	"only the first sub-write of a split buffer carries SOAPY_SDR_HAS_TIME and the original "
	"timestamp; the remainder is sent untimed")
{
	FakeSdrState& fake = fakeState();
	fake.reset();
	fake.tx_ret_override = 3;

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();

	std::vector<int16_t> input(10 * 2);
	fillPattern(input.data(), 10, 0);

	int flags = SOAPY_SDR_HAS_TIME;
	setContext("write 10 samples in 4 calls -> first timed, rest untimed");
	CHECK_EQ(sdr.WriteTxBlocking(input.data(), 10, 1000, flags, 1000LL), 10);
	REQUIRE_EQ(fake.tx_write_flags_calls.size(), size_t(4));
	CHECK_EQ(fake.tx_write_flags_calls[0], SOAPY_SDR_HAS_TIME);
	CHECK_EQ(fake.tx_write_timeNs_calls[0], 1000LL);
	for (size_t i = 1; i < fake.tx_write_flags_calls.size(); i++) {
		CHECK_EQ(fake.tx_write_flags_calls[i] & SOAPY_SDR_HAS_TIME, 0);
		CHECK_EQ(fake.tx_write_timeNs_calls[i], 0LL);
	}
	CHECK_EQ(flags, 0); // in/out flags end up as the last sub-write's flags
	CHECK_EQ(fake.tx_total, size_t(10));
	CHECK(fake.tx_capture == input);
}

TEST(Lifecycle_Soapy_PartialWriteErrors,
	"Soapy::WriteTxBlocking error handling",
	"an immediate device error is returned as-is, and a failure after some accepted chunks still "
	"returns the negative error instead of spinning or reporting success")
{
	FakeSdrState& fake = fakeState();
	fake.reset();
	fake.tx_ret_override = SOAPY_SDR_TIMEOUT;

	anysoap::Soapy sdr("driver=fake");
	sdr.SetupTx();

	std::vector<int16_t> input(32 * 2);
	fillPattern(input.data(), 32, 0);

	setContext("device returns SOAPY_SDR_TIMEOUT -> returned unchanged, nothing written");
	CHECK_EQ(sdr.WriteTxBlocking(input.data(), 32, 1000), static_cast<int>(SOAPY_SDR_TIMEOUT));
	CHECK_EQ(fake.tx_total, size_t(0));

	setContext("third call fails after 14 samples -> SOAPY_SDR_UNDERFLOW, 14 written");
	fake.reset();
	fake.tx_ret_override = 7;
	fake.tx_fail_on_call = 3;
	fake.tx_fail_code = SOAPY_SDR_UNDERFLOW;
	CHECK_EQ(sdr.WriteTxBlocking(input.data(), 32, 1000), static_cast<int>(SOAPY_SDR_UNDERFLOW));
	CHECK_EQ(fake.tx_total, size_t(14));
	CHECK_EQ(fake.tx_write_calls, size_t(2));
}

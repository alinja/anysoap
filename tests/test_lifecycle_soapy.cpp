#include <cstdint>
#include <stdexcept>
#include <vector>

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

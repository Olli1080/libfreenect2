/** Tests for finding and opening devices: search, serial numbers, retries, USB reset and clean-up.
 *
 * Needs no Kinect: Freenect2Impl gets a bus with made-up devices.
 *
 * The library does not export these classes, so this executable compiles context_impl.cpp and device_impl.cpp itself.
 */

#include <libfreenect2/context_impl.h>
#include <libfreenect2/device_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/usb/device_bus.h>

#include "fake_usb.h"

#include <cstdlib>
#include <memory>

namespace
{

struct Kinect
{
	uint8_t address;
	std::string serial;
	int failing_opens = 0; ///< this many open() calls fail first; -1: all of them
	int opens = 0;         ///< open() calls so far
	Wire wire;             ///< what happens on its transport
};

struct Bus
{
	std::vector<std::shared_ptr<Kinect>> kinects;
	bool good = true;
	int searches = 0;
	int resets = 0;
	usb::ResetResult reset_result = usb::ResetResult::Ok;

	bool grant_reset = true;
	int claims = 0;
	int completions = 0;

	std::shared_ptr<Kinect> plug(uint8_t address, const std::string& serial)
	{
		auto kinect = std::make_shared<Kinect>();
		kinect->address = address;
		kinect->serial = serial;
		kinects.push_back(kinect);
		return kinect;
	}
};

class FakeConnection : public usb::BusConnection
{
public:
	FakeConnection(Bus& bus, Kinect& kinect) : bus_(bus), kinect_(kinect) {}

	std::string serialNumber(std::string& error) override
	{
		if (kinect_.serial.empty())
			error = "no serial";
		return kinect_.serial;
	}
	usb::ResetResult reset(std::string& error) override
	{
		++bus_.resets;
		if (bus_.reset_result != usb::ResetResult::Ok)
			error = "reset";
		return bus_.reset_result;
	}
	std::unique_ptr<usb::DeviceTransport> makeTransport() override
	{
		return std::make_unique<FakeTransport>(kinect_.wire, usb::BusAddress{1, kinect_.address});
	}

private:
	Bus& bus_;
	Kinect& kinect_;
};

class FakeBusDevice : public usb::BusDevice
{
public:
	FakeBusDevice(Bus& bus, std::shared_ptr<Kinect> kinect) : bus_(bus), kinect_(std::move(kinect)) {}

	usb::BusAddress address() const override { return {1, kinect_->address}; }
	std::unique_ptr<usb::BusConnection> open(std::string& error) override
	{
		++kinect_->opens;
		if (kinect_->failing_opens != 0)
		{
			if (kinect_->failing_opens > 0)
				--kinect_->failing_opens;
			error = "busy";
			return nullptr;
		}
		return std::make_unique<FakeConnection>(bus_, *kinect_);
	}

private:
	Bus& bus_;
	std::shared_ptr<Kinect> kinect_;
};

class FakeDeviceBus : public usb::DeviceBus
{
public:
	explicit FakeDeviceBus(Bus& bus) : bus_(bus) {}

	bool good() const override { return bus_.good; }
	std::vector<std::shared_ptr<usb::BusDevice>> kinects() override
	{
		++bus_.searches;
		std::vector<std::shared_ptr<usb::BusDevice>> found;
		for (const auto& kinect : bus_.kinects)
			found.push_back(std::make_shared<FakeBusDevice>(bus_, kinect));
		return found;
	}

private:
	Bus& bus_;
};

std::unique_ptr<Freenect2Impl> make_context(Bus& bus)
{
	return std::make_unique<Freenect2Impl>(std::make_unique<FakeDeviceBus>(bus),
	                                       ResetCoordination{[&bus] { ++bus.claims; return bus.grant_reset; },
	                                                         [&bus] { ++bus.completions; }});
}

std::unique_ptr<const PacketPipeline> pipeline()
{
	return std::make_unique<DumpPacketPipeline>();
}

void set_no_reset(bool set)
{
#ifdef _WIN32
	_putenv_s("LIBFREENECT2_NO_RESET", set ? "1" : "");
#else
	if (set)
		setenv("LIBFREENECT2_NO_RESET", "1", 1);
	else
		unsetenv("LIBFREENECT2_NO_RESET");
#endif
}

void test_search()
{
	Bus bus;
	bus.plug(1, "A");
	bus.plug(2, "busy")->failing_opens = -1;
	bus.plug(3, ""); // serial number unreadable
	bus.plug(4, "B");
	auto context = make_context(bus);

	CHECK(context->getNumDevices() == 2);
	CHECK(context->getDeviceSerialNumber(0) == "A");
	CHECK(context->getDeviceSerialNumber(1) == "B");
	CHECK(context->getDeviceSerialNumber(2).empty());
	CHECK(context->getDeviceSerialNumber(-1).empty());
	CHECK(bus.searches == 1); // remembered

	bus.plug(5, "C");
	CHECK(context->getNumDevices() == 2);
	context->clearDeviceEnumeration();
	CHECK(context->getNumDevices() == 3);
}

void test_unusable_bus()
{
	Bus bus;
	bus.plug(1, "A");
	bus.good = false;
	auto context = make_context(bus);

	CHECK(context->getNumDevices() == 0);
	CHECK(context->openDevice(0, pipeline()) == nullptr);
	CHECK(bus.searches == 0);
}

void test_open_resets_and_sets_up()
{
	Bus bus;
	bus.plug(1, "A");
	auto kinect = bus.plug(2, "B");
	auto context = make_context(bus);

	Freenect2Device* device = context->openDevice("B", pipeline());
	CHECK(device != nullptr);
	if (device == nullptr)
		return;
	CHECK(device->getSerialNumber() == "B");
	CHECK(bus.claims == 1 && bus.resets == 1 && bus.completions == 1);
	CHECK(contains(kinect->wire.log, "setConfiguration"));
	CHECK(contains(kinect->wire.log, "allocate, iso packet 33792"));

	// Already open: the same object, without touching the device again
	const int opens = kinect->opens;
	CHECK(context->openDevice("B", pipeline()) == device);
	CHECK(kinect->opens == opens);
	CHECK(bus.resets == 1);

	// and a new search keeps it without opening it
	context->clearDeviceEnumeration();
	CHECK(context->getNumDevices() == 2);
	CHECK(kinect->opens == opens);
}

void test_open_unknown_device()
{
	Bus bus;
	bus.plug(1, "A");
	auto context = make_context(bus);

	CHECK(context->openDevice("Z", pipeline()) == nullptr);
	CHECK(context->openDevice(1, pipeline()) == nullptr);
	CHECK(bus.resets == 0);
}

void test_open_negative_index()
{
	Bus bus;
	bus.plug(1, "A");
	auto context = make_context(bus);

	CHECK(context->openDevice(-1, pipeline()) == nullptr);
}

void test_open_retries()
{
	Bus bus;
	auto kinect = bus.plug(1, "A");
	auto context = make_context(bus);
	CHECK(context->getNumDevices() == 1);

	kinect->opens = 0;
	kinect->failing_opens = 3;
	CHECK(context->openDevice(0, pipeline()) != nullptr);
	CHECK(kinect->opens == 4);

	Bus stuck;
	auto busy = stuck.plug(1, "A");
	auto other = make_context(stuck);
	CHECK(other->getNumDevices() == 1);
	busy->opens = 0;
	busy->failing_opens = -1;
	CHECK(other->openDevice(0, pipeline()) == nullptr);
	CHECK(busy->opens == 10);
}

void test_reset_claimed_elsewhere()
{
	// freenect2_audio has reset the device already: a second reset would break its session
	Bus bus;
	bus.plug(1, "A");
	bus.grant_reset = false;
	auto context = make_context(bus);

	CHECK(context->openDevice(0, pipeline()) != nullptr);
	CHECK(bus.claims == 1 && bus.resets == 0 && bus.completions == 0);
}

void test_reset_fails()
{
	Bus bus;
	auto kinect = bus.plug(1, "A");
	bus.reset_result = usb::ResetResult::Failed;
	auto context = make_context(bus);

	CHECK(context->openDevice(0, pipeline()) == nullptr);
	CHECK(bus.completions == 1); // whoever waits for the claim is released anyway
	CHECK(kinect->wire.log.empty());
}

void test_reset_reconnects()
{
	Bus bus;
	bus.plug(1, "A");
	bus.reset_result = usb::ResetResult::Reconnected;
	auto context = make_context(bus);

	CHECK(context->openDevice(0, pipeline()) != nullptr);
	CHECK(bus.searches == 2);                      // searched again
	CHECK(bus.resets == 1 && bus.completions == 1); // and not reset a second time
}

void test_no_reset_variable()
{
	Bus bus;
	bus.plug(1, "A");
	auto context = make_context(bus);

	set_no_reset(true);
	CHECK(context->openDevice(0, pipeline()) != nullptr);
	set_no_reset(false);
	CHECK(bus.claims == 0 && bus.resets == 0);
}

void test_setup_fails()
{
	Bus bus;
	auto kinect = bus.plug(1, "A");
	kinect->wire.failing = "claimInterfaces";
	auto context = make_context(bus);

	CHECK(context->openDevice(0, pipeline()) == nullptr);
	CHECK(contains(kinect->wire.log, "close"));

	kinect->wire.failing.clear();
	CHECK(context->openDevice(0, pipeline()) != nullptr); // not remembered as open
}

void test_clean_up()
{
	Bus bus;
	auto first = bus.plug(1, "A");
	auto second = bus.plug(2, "B");
	auto context = make_context(bus);
	Freenect2Device* device = context->openDevice(0, pipeline());
	CHECK(context->openDevice(1, pipeline()) != nullptr);

	delete device; // the application may delete a device itself
	CHECK(contains(first->wire.log, "close"));
	CHECK(!contains(second->wire.log, "close"));
	first->wire.take();

	context.reset();
	CHECK(contains(second->wire.log, "close"));
	CHECK(first->wire.log.empty()); // not closed twice
}

void test_no_pipeline()
{
	Bus bus;
	auto kinect = bus.plug(1, "A");
	auto context = make_context(bus);

	CHECK(context->openDevice(0, std::unique_ptr<const PacketPipeline>()) == nullptr);
	CHECK(context->openDevice("A", std::unique_ptr<const PacketPipeline>()) == nullptr);
	CHECK(bus.resets == 0);
	CHECK(kinect->wire.log.empty()); // the device was left alone
}

} // namespace

int main(int argc, char** argv)
{
	const struct
	{
		const char* name;
		void (*run)();
	} tests[] = {
		{"search", test_search},
		{"unusable bus", test_unusable_bus},
		{"open resets and sets up", test_open_resets_and_sets_up},
		{"open unknown device", test_open_unknown_device},
		{"open negative index", test_open_negative_index},
		{"open retries", test_open_retries},
		{"reset claimed elsewhere", test_reset_claimed_elsewhere},
		{"reset fails", test_reset_fails},
		{"reset reconnects", test_reset_reconnects},
		{"no reset variable", test_no_reset_variable},
		{"setup fails", test_setup_fails},
		{"clean up", test_clean_up},
		{"no pipeline", test_no_pipeline},
	};

	for (const auto& test : tests)
	{
		std::fprintf(stderr, "[ RUN ] %s\n", test.name);
		test.run();
	}

	if (failures != 0)
	{
		std::fprintf(stderr, "%d check(s) failed\n", failures);
		return EXIT_FAILURE;
	}
	std::puts("context_test: ok");
	return EXIT_SUCCESS;
}

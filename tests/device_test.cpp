/** Tests for the control of a real device: states, command sequences, streams and settings.
 *
 * Needs no Kinect: Freenect2DeviceImpl gets a transport that writes every USB operation into a log and answers
 * commands with made-up responses.
 *
 * The library does not export the device control, so this executable compiles device_impl.cpp itself.
 */

#include <libfreenect2/device_impl.h>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/protocol/command.h>
#include <libfreenect2/protocol/response.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

using namespace libfreenect2;
using namespace libfreenect2::protocol;

namespace
{

int failures = 0;

#define CHECK(cond)                                                              \
	do                                                                           \
	{                                                                            \
		if (!(cond))                                                             \
		{                                                                        \
			std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
			++failures;                                                          \
		}                                                                        \
	} while (false)

using Log = std::vector<std::string>;

constexpr float device_ir_fx = 365.0f;
constexpr float device_color_f = 1081.0f;
constexpr uint32_t device_setting_value = 0x3f800000; // 1.0f

/** Command id and parameters, without the sequence number. */
std::string name_of(const CommandBase& command)
{
	std::vector<uint32_t> words(command.size() / sizeof(uint32_t));
	std::memcpy(words.data(), command.data(), command.size());

	char buffer[16];
	std::snprintf(buffer, sizeof(buffer), "cmd %x", words[3]);
	std::string name = buffer;
	for (size_t i = 5; i < words.size(); ++i)
	{
		std::snprintf(buffer, sizeof(buffer), " %x", words[i]);
		name += buffer;
	}
	return name;
}

template<typename CommandT>
std::string sent()
{
	return name_of(CommandT(0));
}

/** What the test sees of the USB connection; it outlives the device. */
struct Wire
{
	Log log;
	std::string failing;           ///< this operation reports an error
	int iso_packet_size = 0x8400;
	bool short_responses = false;

	bool run(const std::string& operation)
	{
		log.push_back(operation);
		return operation != failing;
	}

	/** The log since the last call. */
	Log take()
	{
		Log taken;
		taken.swap(log);
		return taken;
	}
};

class FakeControl : public ControlRequests
{
public:
	explicit FakeControl(Wire& wire) : wire_(wire) {}

	ResultCode getIrMaxIsoPacketSize(int& size) override
	{
		size = wire_.iso_packet_size;
		return result("getIrMaxIsoPacketSize");
	}
	ResultCode setConfiguration() override { return result("setConfiguration"); }
	ResultCode claimInterfaces() override { return result("claimInterfaces"); }
	ResultCode releaseInterfaces() override { return result("releaseInterfaces"); }
	ResultCode setIsochronousDelay() override { return result("setIsochronousDelay"); }
	ResultCode enablePowerStates() override { return result("enablePowerStates"); }
	ResultCode setVideoTransferFunctionState(State state) override
	{
		return result(state == Enabled ? "video on" : "video off");
	}
	ResultCode setIrInterfaceState(State state) override
	{
		return result(state == Enabled ? "ir interface on" : "ir interface off");
	}

private:
	ResultCode result(const std::string& operation) { return wire_.run(operation) ? Success : Error; }
	Wire& wire_;
};

class FakeCommands : public CommandChannel
{
public:
	explicit FakeCommands(Wire& wire) : wire_(wire) {}

	bool execute(const CommandBase& command, Result& result) override
	{
		const std::string name = name_of(command);
		result.assign(wire_.short_responses ? 0 : command.maxResponseLength(), 0);

		if (name == sent<ReadStatus0x090000Command>() && !result.empty())
			result[0] = 1; // ready
		else if (name == sent<ReadDepthCameraParametersCommand>() && !result.empty())
		{
			const float intrinsics[] = {device_ir_fx, device_ir_fx, 0.0f, 256.0f, 212.0f};
			std::memcpy(result.data(), intrinsics, sizeof(intrinsics));
		}
		else if (name == sent<ReadRgbCameraParametersCommand>() && !result.empty())
			std::memcpy(result.data() + 1, &device_color_f, sizeof(device_color_f)); // after the table id byte
		else if (command.maxResponseLength() == sizeof(ColorSettingResponse) && !result.empty())
			std::memcpy(result.data() + 12, &device_setting_value, sizeof(device_setting_value));

		return wire_.run(name);
	}

private:
	Wire& wire_;
};

class FakeStream : public usb::TransferStream
{
public:
	FakeStream(Wire& wire, std::string name) : wire_(wire), name_(std::move(name)) {}

	void setCallback(DataCallback*) override {}
	void enableSubmission() override { enabled_ = true; wire_.run(name_ + " enable"); }
	void disableSubmission() override { enabled_ = false; wire_.run(name_ + " disable"); }
	bool enabled() const override { return enabled_; }
	bool submit() override { return wire_.run(name_ + " submit"); }
	void cancel() override { wire_.run(name_ + " cancel"); }
	void deallocate() override { wire_.run(name_ + " deallocate"); }

private:
	Wire& wire_;
	std::string name_;
	bool enabled_ = false;
};

class FakeTransport : public usb::DeviceTransport
{
public:
	explicit FakeTransport(Wire& wire) : wire_(wire), control_(wire), commands_(wire), rgb_(wire, "rgb"), ir_(wire, "ir") {}

	ControlRequests& control() override { return control_; }
	CommandChannel& commands() override { return commands_; }
	usb::TransferStream& rgbStream() override { return rgb_; }
	usb::TransferStream& irStream() override { return ir_; }
	void allocateTransfers(const usb::TransferSizes& sizes) override
	{
		wire_.run("allocate, iso packet " + std::to_string(sizes.ir_packet_size));
	}
	void close() override { open_ = false; wire_.run("close"); }
	bool isSameDevice(libusb_device*) const override { return open_; }
	void* usbContext() const override { return &wire_; }
	void* usbDeviceHandle() const override { return open_ ? &wire_ : nullptr; }

private:
	Wire& wire_;
	FakeControl control_;
	FakeCommands commands_;
	FakeStream rgb_;
	FakeStream ir_;
	bool open_ = true;
};

std::unique_ptr<Freenect2DeviceImpl> make_device(Wire& wire, DumpPacketPipeline* pipeline = new DumpPacketPipeline(),
                                                 Freenect2DeviceImpl::DestroyedCallback on_destroyed = nullptr)
{
	return std::make_unique<Freenect2DeviceImpl>(std::make_unique<FakeTransport>(wire),
	                                             std::unique_ptr<const PacketPipeline>(pipeline), "123",
	                                             std::move(on_destroyed));
}

void check_log(const Log& actual, const Log& expected, const char* what)
{
	if (actual == expected)
		return;
	std::fprintf(stderr, "unexpected USB operations in %s\n", what);
	for (size_t i = 0; i < actual.size() || i < expected.size(); ++i)
		std::fprintf(stderr, "  %-28s | %s\n", i < expected.size() ? expected[i].c_str() : "",
		             i < actual.size() ? actual[i].c_str() : "");
	++failures;
}

bool contains(const Log& log, const std::string& operation)
{
	for (const auto& entry : log)
		if (entry == operation)
			return true;
	return false;
}

void test_open()
{
	Wire wire;
	auto device = make_device(wire);

	CHECK(device->open());
	check_log(wire.take(), {"setConfiguration", "claimInterfaces", "setIsochronousDelay", "ir interface off",
	                        "enablePowerStates", "video off", "getIrMaxIsoPacketSize", "allocate, iso packet 33792"},
	          "open");

	CHECK(!device->open()); // only once
	CHECK(wire.take().empty());
}

void test_open_failures()
{
	for (const char* step : {"setConfiguration", "claimInterfaces", "setIsochronousDelay", "ir interface off",
	                         "enablePowerStates", "video off", "getIrMaxIsoPacketSize"})
	{
		Wire wire;
		wire.failing = step;
		auto device = make_device(wire);
		CHECK(!device->open());
		CHECK(wire.log.back() == step); // nothing happens after the failed step
	}

	Wire wire;
	wire.iso_packet_size = 0x8000;
	auto device = make_device(wire);
	CHECK(!device->open());
	CHECK(!contains(wire.log, "allocate, iso packet 32768"));
}

void test_start()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(!device->start()); // not open yet
	CHECK(device->open());
	wire.take();

	CHECK(device->start());
	check_log(wire.take(), {"video on",
	                        sent<ReadFirmwareVersionsCommand>(), sent<ReadHardwareInfoCommand>(),
	                        sent<ReadSerialNumberCommand>(), sent<ReadDepthCameraParametersCommand>(),
	                        sent<ReadP0TablesCommand>(), sent<ReadRgbCameraParametersCommand>(),
	                        sent<SetModeEnabledWith0x00640064Command>(), sent<SetModeDisabledCommand>(),
	                        sent<ReadStatus0x090000Command>(), sent<InitStreamsCommand>(), "ir interface on",
	                        sent<ReadStatus0x090000Command>(), sent<SetStreamEnabledCommand>(),
	                        "rgb enable", "rgb submit", "ir enable", "ir submit"},
	          "start");

	CHECK(device->getIrCameraParams().fx == device_ir_fx);
	CHECK(device->getColorCameraParams().fx == device_color_f);
	CHECK(!device->start()); // already streaming
}

void test_start_failure()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());

	wire.failing = sent<InitStreamsCommand>();
	CHECK(!device->start());
	CHECK(wire.log.back() == sent<InitStreamsCommand>());
	CHECK(!contains(wire.log, "ir submit"));

	wire.failing.clear();
	CHECK(device->start()); // the device stayed usable
}

void test_stop()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	CHECK(!device->stop()); // nothing to stop
	CHECK(device->start());
	wire.take();

	CHECK(device->stop());
	check_log(wire.take(), {"rgb disable", "rgb cancel", "ir disable", "ir cancel", "ir interface off",
	                        sent<SetModeEnabledWith0x00640064Command>(), sent<SetModeDisabledCommand>(),
	                        sent<StopCommand>(), sent<SetStreamDisabledCommand>(),
	                        sent<SetModeEnabledCommand>(), sent<SetModeDisabledCommand>(),
	                        sent<SetModeEnabledCommand>(), sent<SetModeDisabledCommand>(), "video off"},
	          "stop");

	CHECK(!device->stop());
	CHECK(wire.take().empty());
	CHECK(device->start()); // streaming can resume
}

void test_color_stream()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	CHECK(!device->setColorStreamEnabled(true)); // not streaming

	CHECK(device->startStreams(false, true));
	CHECK(!device->colorStreamEnabled());
	CHECK(!contains(wire.log, "rgb submit"));
	wire.take();

	CHECK(device->setColorStreamEnabled(true));
	CHECK(device->colorStreamEnabled());
	check_log(wire.take(), {"rgb enable", "rgb submit"}, "color on");

	CHECK(device->setColorStreamEnabled(true)); // already on
	CHECK(wire.take().empty());

	CHECK(device->setColorStreamEnabled(false));
	CHECK(!device->colorStreamEnabled());
	check_log(wire.take(), {"rgb disable", "rgb cancel"}, "color off");

	wire.failing = "rgb submit";
	CHECK(!device->setColorStreamEnabled(true));
	CHECK(!device->colorStreamEnabled());
}

void test_close()
{
	Wire wire;
	int destroyed = 0;
	auto device = make_device(wire, new DumpPacketPipeline(), [&](Freenect2DeviceImpl*) { ++destroyed; });
	CHECK(device->open());
	CHECK(device->start());
	CHECK(device->getUsbDeviceHandle() != nullptr);
	CHECK(device->isSameUsbDevice(nullptr));
	wire.take();

	CHECK(device->close());
	const Log log = wire.take();
	CHECK(contains(log, sent<StopCommand>())); // a streaming device is stopped first
	CHECK(log.size() >= 4);
	if (log.size() >= 4)
		check_log(Log(log.end() - 4, log.end()), {"releaseInterfaces", "rgb deallocate", "ir deallocate", "close"},
		          "end of close");
	CHECK(device->getUsbDeviceHandle() == nullptr);
	CHECK(!device->isSameUsbDevice(nullptr));
	CHECK(!device->start());

	CHECK(device->close());
	CHECK(wire.take().empty()); // closed only once

	CHECK(destroyed == 0);
	device.reset();
	CHECK(destroyed == 1);
	CHECK(wire.take().empty());
}

void test_start_replaces_camera_parameters()
{
	// As documented at Freenect2Device::start(): own calibration values have to be set after it
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());

	Freenect2Device::IrCameraParams own{};
	own.fx = own.fy = 400.0f;
	device->setIrCameraParams(own);
	CHECK(device->start());
	CHECK(device->getIrCameraParams().fx == device_ir_fx);

	device->setIrCameraParams(own);
	CHECK(device->getIrCameraParams().fx == 400.0f);
}

void test_replacement_backend_gets_calibration()
{
	Wire wire;
	auto* pipeline = new DumpPacketPipeline();
	auto device = make_device(wire, pipeline);
	CHECK(device->open());
	CHECK(device->start());

	size_t length = 0;
	const float* table = pipeline->getDepthXTable(&length);
	const std::vector<float> before(table, table + length / sizeof(float));
	CHECK(!before.empty());

	CHECK(device->replaceDepthPipeline(std::make_unique<DumpPacketPipeline>()));

	table = pipeline->getDepthXTable(&length);
	CHECK(std::vector<float>(table, table + length / sizeof(float)) == before);
	CHECK(pipeline->getDepthP0Tables(&length) != nullptr);
	CHECK(length > 0);
}

void test_color_settings()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	wire.take();

	device->setColorManualExposure(10.0f, 2.0f);
	check_log(wire.take(), {name_of(ColorSettingCommand(COLOR_SETTING_SET_ACS, 0u)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_EXPOSURE_MODE, 4u)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_INTEGRATION_TIME, 10.0f)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_ANALOG_GAIN, 2.0f))},
	          "manual exposure");

	CHECK(device->getColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == device_setting_value);
	CHECK(device->getColorSettingFloat(COLOR_SETTING_GET_ANALOG_GAIN) == 1.0f);

	wire.short_responses = true;
	CHECK(device->getColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == 0u);
}

} // namespace

int main()
{
	const struct
	{
		const char* name;
		void (*run)();
	} tests[] = {
		{"open", test_open},
		{"open failures", test_open_failures},
		{"start", test_start},
		{"start failure", test_start_failure},
		{"stop", test_stop},
		{"color stream", test_color_stream},
		{"close", test_close},
		{"start replaces camera parameters", test_start_replaces_camera_parameters},
		{"replacement backend gets calibration", test_replacement_backend_gets_calibration},
		{"color settings", test_color_settings},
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
	std::puts("device_test: ok");
	return EXIT_SUCCESS;
}

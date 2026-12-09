/** Tests for the control of a real device: states, command sequences, streams and settings.
 *
 * Needs no Kinect: Freenect2DeviceImpl gets a transport that writes every USB operation into a log and answers
 * commands with made-up responses.
 *
 * The library does not export the device control, so this executable compiles device_impl.cpp itself.
 */

#include <libfreenect2/device_impl.h>
#include <libfreenect2/packet_pipeline.h>

#include "fake_usb.h"

#include <cstdlib>
#include <memory>

namespace
{

std::unique_ptr<Freenect2DeviceImpl> make_device(Wire& wire, DumpPacketPipeline* pipeline = new DumpPacketPipeline(),
                                                 Freenect2DeviceImpl::DestroyedCallback on_destroyed = nullptr)
{
	return std::make_unique<Freenect2DeviceImpl>(std::make_unique<FakeTransport>(wire),
	                                             std::unique_ptr<const PacketPipeline>(pipeline), "123",
	                                             std::move(on_destroyed));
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
	CHECK(device->isAt({1, 2}));
	wire.take();

	CHECK(device->close());
	const Log log = wire.take();
	CHECK(contains(log, sent<StopCommand>())); // a streaming device is stopped first
	CHECK(log.size() >= 4);
	if (log.size() >= 4)
		check_log(Log(log.end() - 4, log.end()), {"releaseInterfaces", "rgb deallocate", "ir deallocate", "close"},
		          "end of close");
	CHECK(device->getUsbDeviceHandle() == nullptr);
	CHECK(!device->isAt({1, 2}));
	CHECK(!device->start());

	CHECK(device->close());
	CHECK(wire.take().empty()); // closed only once

	CHECK(destroyed == 0);
	device.reset();
	CHECK(destroyed == 1);
	CHECK(wire.take().empty());
}

void test_reboot()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	CHECK(device->start());
	wire.take();

	CHECK(device->reboot()); // waits for the Kinect to come back
	const Log log = wire.take();
	CHECK(contains(log, sent<StopCommand>())); // a streaming device is stopped first
	CHECK(log.size() >= 5);
	if (log.size() >= 5)
		check_log(Log(log.end() - 5, log.end()),
		          {sent<ShutdownCommand>(), "releaseInterfaces", "rgb deallocate", "ir deallocate", "close"},
		          "end of reboot");
	CHECK(device->getUsbDeviceHandle() == nullptr);

	CHECK(!device->reboot()); // nothing left to tell
	CHECK(!device->start());
	CHECK(wire.take().empty());

	// the Kinect cannot be told: reported, and the device is closed all the same
	Wire broken;
	auto other = make_device(broken);
	CHECK(other->open());
	broken.failing = sent<ShutdownCommand>();
	CHECK(!other->reboot());
	CHECK(broken.log.back() == "close");
	CHECK(other->getUsbDeviceHandle() == nullptr);
}

std::vector<float> x_table(DumpPacketPipeline& pipeline)
{
	size_t length = 0;
	const float* table = pipeline.getDepthXTable(&length);
	return std::vector<float>(table, table + length / sizeof(float));
}

void test_own_camera_parameters()
{
	Wire wire;
	auto* pipeline = new DumpPacketPipeline();
	auto device = make_device(wire, pipeline);
	CHECK(device->open());
	CHECK(device->getIrCameraParams().fx == 0.0f); // nothing known yet, not garbage
	CHECK(device->getColorCameraParams().fx == 0.0f);

	Freenect2Device::IrCameraParams own{};
	own.fx = own.fy = 400.0f;
	own.cx = 256.0f;
	own.cy = 212.0f;
	device->setIrCameraParams(own);
	const std::vector<float> own_table = x_table(*pipeline);

	// start() reads the factory values, but keeps what the application has set, also after a restart
	for (int run = 0; run < 2; ++run)
	{
		CHECK(device->start());
		CHECK(device->getIrCameraParams().fx == 400.0f);
		CHECK(x_table(*pipeline) == own_table);                  // and so does the depth processor
		CHECK(device->getColorCameraParams().fx == device_color_f); // nothing set for color: factory
		CHECK(device->stop());
	}
}

void test_own_color_parameters()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());

	Freenect2Device::ColorCameraParams own{};
	own.fx = 1000.0f;
	device->setColorCameraParams(own);
	CHECK(device->start());
	CHECK(device->getColorCameraParams().fx == 1000.0f);
	CHECK(device->getIrCameraParams().fx == device_ir_fx);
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
	CHECK(device->start());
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

// A Kinect whose color camera is not running leaves the command unanswered and takes none after it
void check_color_settings_held_back(Freenect2DeviceImpl& device, Wire& wire, const char* when)
{
	wire.take();
	CHECK(!device.setColorSetting(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f));
	CHECK(!device.setColorSetting(COLOR_SETTING_SET_ACS, 0u));
	CHECK(!device.setColorAutoExposure(0.0f));
	CHECK(!device.setColorSemiAutoExposure(10.0f));
	CHECK(!device.setColorManualExposure(10.0f, 2.0f));
	CHECK(!device.tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(!device.tryGetColorSettingFloat(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(device.getColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == 0u);
	CHECK(device.getColorSettingFloat(COLOR_SETTING_GET_ANALOG_GAIN) == 0.0f);
	check_log(wire.take(), {}, when);
}

void test_settings_need_streaming()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	check_color_settings_held_back(*device, wire, "color settings before start");
	CHECK(device->setLedStatus(LedSettings{})); // the LED does not depend on the color camera

	CHECK(device->startStreams(false, true)); // depth alone is enough
	CHECK(device->setColorSetting(COLOR_SETTING_SET_ACS, 0u));
	CHECK(device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == device_setting_value);

	CHECK(device->stop());
	check_color_settings_held_back(*device, wire, "color settings after stop");
	CHECK(device->setLedStatus(LedSettings{}));
}

void test_settings_after_close()
{
	// The libusb handle is gone by then, nothing may be sent on it
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	CHECK(device->close());
	wire.take();

	device->setColorAutoExposure(0.0f);
	device->setColorSemiAutoExposure(10.0f);
	device->setColorManualExposure(10.0f, 2.0f);
	device->setColorSetting(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f);
	device->setColorSetting(COLOR_SETTING_SET_ACS, 0u);
	CHECK(device->getColorSetting(COLOR_SETTING_GET_DIGITAL_GAIN) == 0u);
	CHECK(device->getColorSettingFloat(COLOR_SETTING_GET_DIGITAL_GAIN) == 0.0f);
	device->setLedStatus(LedSettings{});

	check_log(wire.take(), {}, "settings after close");
}

void test_setting_errors()
{
	Wire wire;
	auto device = make_device(wire);
	CHECK(device->open());
	CHECK(device->start());

	CHECK(device->setColorSetting(COLOR_SETTING_SET_ACS, 0u));
	CHECK(device->setColorSetting(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f));
	CHECK(device->setColorAutoExposure(0.0f));
	CHECK(device->setColorSemiAutoExposure(10.0f));
	CHECK(device->setColorManualExposure(10.0f, 2.0f));
	CHECK(device->setLedStatus(LedSettings{}));
	CHECK(device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == device_setting_value);
	CHECK(device->tryGetColorSettingFloat(COLOR_SETTING_GET_ANALOG_GAIN) == 1.0f);

	// one command of several fails: reported, and the others are still sent
	wire.take();
	wire.failing = name_of(ColorSettingCommand(COLOR_SETTING_SET_EXPOSURE_MODE, 4u));
	CHECK(!device->setColorManualExposure(10.0f, 2.0f));
	CHECK(wire.take().size() == 4);

	wire.failing = name_of(ColorSettingCommand(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(!device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(!device->tryGetColorSettingFloat(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(device->getColorSetting(COLOR_SETTING_GET_ANALOG_GAIN) == 0u);

	wire.failing.clear();
	wire.short_responses = true;
	CHECK(!device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN));

	wire.short_responses = false;
	wire.color_status = 0xefa; // as a Kinect answers a value it does not take
	CHECK(!device->setColorSetting(COLOR_SETTING_SET_FLICKER_FREE_FREQUENCY, 50.0f));
	CHECK(!device->setColorManualExposure(10.0f, 2.0f));
	CHECK(!device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN));
	CHECK(device->setLedStatus(LedSettings{})); // has no status to look at
	CHECK(!device->setColorSetting(COLOR_SETTING_SET_FRAME_RATE, 7.5f));

	wire.color_status = 0xffa; // as a Kinect answers a new frame rate, which it applies on the next open
	CHECK(device->setColorSetting(COLOR_SETTING_SET_FRAME_RATE, 15.0f));
	CHECK(device->setColorSetting(COLOR_SETTING_SET_FRAME_RATE, 30)); // as a plain number
	CHECK(!device->setColorSetting(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f)); // only the frame rate is answered so
	CHECK(!device->tryGetColorSetting(COLOR_SETTING_GET_FRAME_RATE));

	wire.color_status = 0;
	CHECK(device->close());
	CHECK(!device->setColorSetting(COLOR_SETTING_SET_ACS, 0u));
	CHECK(!device->setColorAutoExposure(0.0f));
	CHECK(!device->setLedStatus(LedSettings{}));
	CHECK(!device->tryGetColorSetting(COLOR_SETTING_GET_ANALOG_GAIN));
}

void test_plain_numbers()
{
	Wire wire;
	auto impl = make_device(wire);
	CHECK(impl->open());
	CHECK(impl->start());
	wire.take();
	Freenect2Device& device = *impl; // as applications see it

	CHECK(device.setColorSetting(COLOR_SETTING_SET_ACS, 0));          // integer setting
	CHECK(device.setColorSetting(COLOR_SETTING_SET_ANALOG_GAIN, 2));  // takes a float
	CHECK(device.setColorSetting(COLOR_SETTING_SET_ANALOG_GAIN, 1.5));
	CHECK(device.setColorSetting(COLOR_SETTING_SET_EXPOSURE_MODE, 4u));
	CHECK(device.setColorSetting(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f));
	CHECK(impl->setColorSetting(COLOR_SETTING_SET_ACS, 1)); // also through the implementation
	CHECK(device.setColorSetting(COLOR_SETTING_SET_MAX_DIGITAL_GAIN_CAP, 4));   // takes a float
	CHECK(device.setColorSetting(COLOR_SETTING_SET_MAX_ANALOG_GAIN_CAP, 0x20)); // an integer code
	check_log(wire.take(), {name_of(ColorSettingCommand(COLOR_SETTING_SET_ACS, 0u)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_ANALOG_GAIN, 2.0f)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_ANALOG_GAIN, 1.5f)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_EXPOSURE_MODE, 4u)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_DIGITAL_GAIN, 1.0f)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_ACS, 1u)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_MAX_DIGITAL_GAIN_CAP, 4.0f)),
	                        name_of(ColorSettingCommand(COLOR_SETTING_SET_MAX_ANALOG_GAIN_CAP, 0x20u))},
	          "plain numbers");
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
		{"reboot", test_reboot},
		{"own camera parameters", test_own_camera_parameters},
		{"own color parameters", test_own_color_parameters},
		{"replacement backend gets calibration", test_replacement_backend_gets_calibration},
		{"color settings", test_color_settings},
		{"settings need streaming", test_settings_need_streaming},
		{"setting errors", test_setting_errors},
		{"plain numbers", test_plain_numbers},
		{"settings after close", test_settings_after_close},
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

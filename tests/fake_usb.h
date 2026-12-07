/** Fake USB for the tests of device control and device search: every operation goes into a log.
 *
 * Include it in one translation unit per test executable.
 */

#ifndef FAKE_USB_H_
#define FAKE_USB_H_

#include <libfreenect2/protocol/command.h>
#include <libfreenect2/protocol/response.h>
#include <libfreenect2/usb/device_transport.h>

#include <cstdio>
#include <cstring>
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
	uint32_t color_status = 0; ///< what the camera answers to color settings, 0 is accepted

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
		{
			std::memcpy(result.data() + 8, &wire_.color_status, sizeof(wire_.color_status));
			std::memcpy(result.data() + 12, &device_setting_value, sizeof(device_setting_value));
		}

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
	explicit FakeTransport(Wire& wire, usb::BusAddress address = {1, 2})
		: wire_(wire), address_(address), control_(wire), commands_(wire), rgb_(wire, "rgb"), ir_(wire, "ir") {}

	ControlRequests& control() override { return control_; }
	CommandChannel& commands() override { return commands_; }
	usb::TransferStream& rgbStream() override { return rgb_; }
	usb::TransferStream& irStream() override { return ir_; }
	void allocateTransfers(const usb::TransferSizes& sizes) override
	{
		wire_.run("allocate, iso packet " + std::to_string(sizes.ir_packet_size));
	}
	void close() override { open_ = false; wire_.run("close"); }
	bool isAt(const usb::BusAddress& other) const override
	{
		return open_ && other.bus == address_.bus && other.device == address_.device;
	}
	void* usbContext() const override { return &wire_; }
	void* usbDeviceHandle() const override { return open_ ? &wire_ : nullptr; }

private:
	Wire& wire_;
	usb::BusAddress address_;
	FakeControl control_;
	FakeCommands commands_;
	FakeStream rgb_;
	FakeStream ir_;
	bool open_ = true;
};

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

} // namespace

#endif // FAKE_USB_H_

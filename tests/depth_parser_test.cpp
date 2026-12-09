/** Tests for the depth stream parser against damaged data from the device.
 *
 * Needs no Kinect. The parser gets a processor whose packet buffer is followed by guard bytes. The library does not
 * export the parser, so this executable compiles depth_packet_stream_parser.cpp itself.
 */

#include <libfreenect2/depth_packet_processor.h>
#include <libfreenect2/depth_packet_stream_parser.h>
#include <libfreenect2/logger.h>

#include "check.h"

#include <algorithm>
#include <string>
#include <string_view>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr size_t subpacket_size = 512 * 424 * 11 / 8;
constexpr size_t packet_size = 10 * subpacket_size;
constexpr unsigned char good_byte = 0x55;
constexpr unsigned char bad_byte = 0xee;
constexpr unsigned char untouched = 0xaa;

class GuardedProcessor : public BaseDepthPacketProcessor
{
public:
	std::vector<unsigned char> memory = std::vector<unsigned char>(packet_size + 2 * subpacket_size, untouched);
	std::vector<uint32_t> processed;
	bool damaged_data_processed = false;

	void process(const DepthPacket& packet) override
	{
		processed.push_back(packet.sequence);
		if (std::count(packet.buffer, packet.buffer + packet_size, good_byte) != static_cast<ptrdiff_t>(packet_size))
			damaged_data_processed = true;
	}

	void allocateBuffer(DepthPacket& packet, size_t size) override
	{
		buffer_.data = memory.data();
		buffer_.capacity = size;
		buffer_.length = 0;
		packet.memory = &buffer_;
	}

	void releaseBuffer(DepthPacket& packet) override { packet.memory = nullptr; }

	bool guard_intact() const
	{
		return std::all_of(memory.begin() + packet_size, memory.end(), [](unsigned char b) { return b == untouched; });
	}

private:
	Buffer buffer_{};
};

void feed(DepthPacketStreamParser& parser, uint32_t sequence, uint32_t subsequence, unsigned char value = good_byte)
{
	std::vector<unsigned char> chunk(subpacket_size + sizeof(DepthSubPacketFooter), value);
	DepthSubPacketFooter footer{};
	footer.sequence = sequence;
	footer.subsequence = subsequence;
	footer.length = subpacket_size;
	std::copy_n(reinterpret_cast<const unsigned char*>(&footer), sizeof(footer), chunk.begin() + subpacket_size);
	parser.onDataReceived(chunk.data(), chunk.size());
}

/** A complete packet, one damaged subpacket in it, and the start of the next packet. */
void run_with_damaged_subsequence(uint32_t damaged)
{
	GuardedProcessor processor;
	DepthPacketStreamParser parser;
	parser.setPacketProcessor(&processor);

	for (uint32_t sub = 0; sub < 10; ++sub)
		feed(parser, 1, sub);
	feed(parser, 1, damaged, bad_byte);
	feed(parser, 2, 0);

	CHECK(processor.guard_intact());
	CHECK(processor.processed == std::vector<uint32_t>{1}); // the ten good ones still count
	CHECK(!processor.damaged_data_processed);
}

/** All ten subpackets of one packet. It is processed when the first subpacket of the next one arrives. */
void feed_packet(DepthPacketStreamParser& parser, uint32_t sequence)
{
	for (uint32_t sub = 0; sub < 10; ++sub)
		feed(parser, sequence, sub);
}

/** What the library says about lost packets while the parser sees these sequence numbers, then one more to finish. */
std::vector<std::string> lost_packet_messages(const std::vector<uint32_t>& sequences)
{
	std::vector<std::string> messages;
	setLogLevel(LogLevel::Info);
	setLogSink([&messages](LogLevel, std::string_view message) {
		if (message.find("lost") != std::string_view::npos)
			messages.emplace_back(message);
	});

	GuardedProcessor processor;
	DepthPacketStreamParser parser;
	parser.setPacketProcessor(&processor);
	for (uint32_t sequence : sequences)
		feed_packet(parser, sequence);
	feed(parser, sequences.back() + 1, 0); // finishes the last packet

	setLogSink(nullptr);
	CHECK(processor.processed.size() == sequences.size());
	return messages;
}

void test_lost_packets()
{
	// Nothing missing
	CHECK(lost_packet_messages({10, 11, 12, 13}).empty());

	// A real gap is reported
	const auto gap = lost_packet_messages({10, 11, 100, 101});
	CHECK(gap.size() == 1);

	// After stop() and start() the device counts from the start again: that is not a loss
	CHECK(lost_packet_messages({100, 101, 102, 3, 4, 5}).empty());
	CHECK(lost_packet_messages({226, 227, 30, 31}).empty()); // also on a multiple of the check interval
}

} // namespace

int main()
{
	test_lost_packets();
	run_with_damaged_subsequence(10); // one past the end: starts exactly where the buffer stops
	run_with_damaged_subsequence(11);
	run_with_damaged_subsequence(32);    // no longer a bit of the 32 bit mask
	run_with_damaged_subsequence(14389); // times the length wraps around to an offset inside the buffer
	run_with_damaged_subsequence(0xffffffff);
	return report("depth_parser_test");
}

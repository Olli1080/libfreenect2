/** Tests for how isochronous transfers are split into packets.
 *
 * Needs no Kinect: the transfer is filled by hand and never submitted. The library does not export the transfer pools,
 * so this executable compiles transfer_pool.cpp itself.
 */

#include <libfreenect2/usb/transfer_pool.h>

#include "check.h"

#include <memory>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr int packets = 4;
constexpr unsigned packet_size = 100;

class ExposedIsoPool : public usb::IsoTransferPool
{
public:
	ExposedIsoPool() : IsoTransferPool(nullptr, 0x84) { allocate(0, packets, packet_size); }
	void complete(libusb_transfer* transfer) { processTransfer(transfer); }
};

/** For every packet handed on: its first byte and its length. */
class Received : public DataCallback
{
public:
	std::vector<std::pair<int, size_t>> data;
	void onDataReceived(unsigned char* buffer, size_t length) override { data.emplace_back(buffer[0], length); }
};

/** Every packet is filled with its own number, and `lost` ones are marked as failed. */
std::vector<std::pair<int, size_t>> receive(const std::vector<int>& lost)
{
	std::vector<unsigned char> buffer(packets * packet_size);
	std::unique_ptr<libusb_transfer, void (*)(libusb_transfer*)> transfer(libusb_alloc_transfer(packets), libusb_free_transfer);
	transfer->buffer = buffer.data();
	transfer->num_iso_packets = packets;
	for (int i = 0; i < packets; ++i)
	{
		for (unsigned j = 0; j < packet_size; ++j)
			buffer[i * packet_size + j] = static_cast<unsigned char>(i);
		transfer->iso_packet_desc[i].length = packet_size;
		transfer->iso_packet_desc[i].actual_length = 10 + i;
		transfer->iso_packet_desc[i].status = LIBUSB_TRANSFER_COMPLETED;
	}
	for (int i : lost)
		transfer->iso_packet_desc[i].status = LIBUSB_TRANSFER_ERROR;

	Received received;
	ExposedIsoPool pool;
	pool.setCallback(&received);
	pool.complete(transfer.get());
	return received.data;
}

} // namespace

int main()
{
	using Data = std::vector<std::pair<int, size_t>>;
	CHECK((receive({}) == Data{{0, 10}, {1, 11}, {2, 12}, {3, 13}}));
	CHECK((receive({1}) == Data{{0, 10}, {2, 12}, {3, 13}}));
	CHECK((receive({0, 2}) == Data{{1, 11}, {3, 13}}));
	CHECK(receive({0, 1, 2, 3}).empty());
	return report("transfer_pool_test");
}

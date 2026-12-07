/** Tests for Registration: what it writes where, with depth values and calibrations that are out of the ordinary.
 *
 * Needs no Kinect. The calibration used here has no distortion and shifts the depth image over the color image by a
 * chosen offset, so that depth pixels can be placed anywhere, including the corners.
 */

#include <libfreenect2/registration.h>

#include "check.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <vector>

using namespace libfreenect2;

namespace
{

constexpr size_t depth_pixels = 512 * 424;
constexpr size_t color_pixels = 1920 * 1080;
constexpr size_t bigdepth_pixels = 1920 * 1082;
// Read as floats the guard bytes are huge: the filter only writes where it finds something farther away
constexpr unsigned char untouched = 0x7f;

Freenect2Device::IrCameraParams ir_params()
{
	Freenect2Device::IrCameraParams p{};
	p.fx = p.fy = 365.0f;
	p.cx = 256.0f;
	p.cy = 212.0f;
	return p;
}

/** Depth pixel (x, y) lands on color pixel (x + offset_x, y + offset_y). */
Freenect2Device::ColorCameraParams color_params(float offset_x, float offset_y, float shift_m = 0.0f)
{
	Freenect2Device::ColorCameraParams p{};
	p.fx = p.fy = 1000.0f;
	p.cx = 256.0f + offset_x;
	p.cy = 212.0f + offset_y;
	p.shift_d = 1.0f;
	p.shift_m = shift_m;
	p.mx_x1y0 = 0.002199f / 0.01f; // color_q / depth_q: one depth pixel is one color pixel
	p.my_x0y1 = 0.002199f / 0.01f;
	return p;
}

/** A buffer with guard bytes on both sides. */
struct Guarded
{
	static constexpr size_t guard = 4 * 1920 * 4; // four lines of the big depth image
	std::vector<unsigned char> memory;
	size_t size;

	explicit Guarded(size_t bytes) : memory(bytes + 2 * guard, untouched), size(bytes) {}
	unsigned char* data() { return memory.data() + guard; }
	bool intact() const
	{
		auto is_untouched = [](unsigned char b) { return b == untouched; };
		return std::all_of(memory.begin(), memory.begin() + guard, is_untouched)
		    && std::all_of(memory.begin() + guard + size, memory.end(), is_untouched);
	}
};

struct Images
{
	Frame color{1920, 1080, 4}, depth{512, 424, 4}, undistorted{512, 424, 4}, registered{512, 424, 4};

	explicit Images(float depth_value)
	{
		auto* c = reinterpret_cast<uint32_t*>(color.data);
		for (size_t i = 0; i < color_pixels; ++i)
			c[i] = static_cast<uint32_t>(i + 1); // every color pixel is recognizable, none is zero
		float* d = reinterpret_cast<float*>(depth.data);
		std::fill(d, d + depth_pixels, depth_value);
	}
	uint32_t at(int x, int y) const { return reinterpret_cast<const uint32_t*>(registered.data)[y * 512 + x]; }
	bool all_registered_zero() const
	{
		const auto* r = reinterpret_cast<const uint32_t*>(registered.data);
		return std::all_of(r, r + depth_pixels, [](uint32_t v) { return v == 0; });
	}
};

uint32_t color_at(int x, int y)
{
	return static_cast<uint32_t>(y * 1920 + x + 1);
}

void test_mapping()
{
	Registration registration(ir_params(), color_params(700, 300));
	Images images(1000.0f);
	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered);

	for (int y = 0; y < 424; y += 47)
		for (int x = 0; x < 512; x += 61)
			CHECK(images.at(x, y) == color_at(x + 700, y + 300));
}

/** The depth image reaches into a corner of the color image: the filter window around it must stay inside. */
void test_corner(float offset_x, float offset_y, int x, int y)
{
	Registration registration(ir_params(), color_params(offset_x, offset_y));
	Images images(1000.0f);
	Guarded memory(bigdepth_pixels * 4);
	Frame bigdepth(1920, 1082, 4, memory.data());

	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered, true, &bigdepth);
	CHECK(memory.intact());
	CHECK(images.at(x, y) == color_at(x + static_cast<int>(offset_x), y + static_cast<int>(offset_y)));

	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered); // own filter map
}

/** Depth pixels left or right of the color image have no color; they do not continue in the neighboring line. */
void test_beside_the_color_image()
{
	Registration registration(ir_params(), color_params(-100, 300));
	Images images(1000.0f);
	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered, false);
	CHECK(images.at(0, 100) == 0);
	CHECK(images.at(99, 100) == 0);
	CHECK(images.at(100, 100) == color_at(0, 400));
}

void test_wrong_bigdepth()
{
	Registration registration(ir_params(), color_params(700, 300));
	Images images(1000.0f);
	Guarded memory(color_pixels * 4); // the obvious mistake: as large as the color image, two lines short
	Frame bigdepth(1920, 1080, 4, memory.data());

	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered, true, &bigdepth);
	CHECK(memory.intact());
}

/** Non-positive, NaN and infinite depth is invalid, see Frame::Depth. */
void test_invalid_depth()
{
	Registration registration(ir_params(), color_params(700, 300, 50.0f));
	for (float value : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
	                    -std::numeric_limits<float>::infinity(), 0.0f, -5.0f})
	{
		for (bool filter : {true, false})
		{
			Images images(value);
			registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered, filter);
			CHECK(images.all_registered_zero());
		}
		Images images(value);
		registration.undistortDepth(&images.depth, &images.undistorted);
		float x, y, z;
		registration.getPointXYZ(&images.undistorted, 212, 256, x, y, z);
		CHECK(std::isnan(x) && std::isnan(y) && std::isnan(z));
	}
}

/** A depth value close to zero throws the color position far outside of anything an int can hold. */
void test_tiny_depth()
{
	Registration registration(ir_params(), color_params(700, 300, 50.0f));
	Images images(1e-30f);
	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered);
	CHECK(images.all_registered_zero());
}

/** What a replay device has when the application sets no parameters. */
void test_no_calibration()
{
	Registration registration(Freenect2Device::IrCameraParams{}, Freenect2Device::ColorCameraParams{});
	Images images(1000.0f);
	registration.apply(&images.color, &images.depth, &images.undistorted, &images.registered);
	CHECK(images.all_registered_zero());
}

} // namespace

int main()
{
	test_mapping();
	test_corner(0, 0, 0, 0);                // top left
	test_corner(1408, 0, 511, 0);           // top right
	test_corner(0, 656, 0, 423);            // bottom left
	test_corner(1408, 656, 511, 423);       // bottom right
	test_beside_the_color_image();
	test_wrong_bigdepth();
	test_invalid_depth();
	test_tiny_depth();
	test_no_calibration();
	return report("registration_test");
}

/** Tests for the direction estimates, with synthetic sound arriving at the four microphones from a known direction.
 *
 * Which microphone hears a source first is the model doa.cpp uses, which was checked against real sources. These tests
 * take it as given: they cannot tell whether left and right are mixed up on the real device.
 */

#include <libfreenect2/audio_doa.hpp>

#include "check.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

using namespace libfreenect2;

namespace
{

const double kPi = 3.14159265358979323846;
const int kRate = 16000;
const size_t kWindow = 1024; // what the estimator analyses at once
const double kMicPositions[4] = {0.113, 0.073, 0.037, -0.113};

/** White noise in -1..1, the same on every platform. */
std::vector<double> noise(size_t length, uint32_t seed)
{
	std::mt19937 random(seed);
	std::vector<double> out(length);
	for (double& value : out)
		value = random() / 2147483647.5 - 1.0;
	return out;
}

/** Value of `signal` between its samples, by windowed sinc interpolation. */
double at(const std::vector<double>& signal, double position)
{
	const int half = 32;
	const int base = static_cast<int>(std::floor(position));
	double sum = 0;
	for (int i = base - half + 1; i <= base + half; ++i)
	{
		const double x = position - i;
		const double sinc = x == 0 ? 1.0 : std::sin(kPi * x) / (kPi * x);
		const double window = 0.5 + 0.5 * std::cos(kPi * x / half);
		sum += signal[static_cast<size_t>(i)] * sinc * window;
	}
	return sum;
}

AudioFrame empty_frame(size_t length)
{
	AudioFrame frame;
	frame.channels = 4;
	frame.sample_rate = kRate;
	frame.frame_count = length;
	frame.samples.assign(length * 4, 0.0f);
	return frame;
}

/** A source far away at `azimuth` degrees, plus noise of its own at every microphone. */
AudioFrame sound_from(double azimuth, size_t length, uint32_t seed, double level = 0.5, double own_noise = 0.0)
{
	const size_t margin = 100;
	const std::vector<double> source = noise(length + 2 * margin, seed);
	AudioFrame frame = empty_frame(length);
	for (int c = 0; c < 4; ++c)
	{
		const double delay = kMicPositions[c] * std::sin(azimuth * kPi / 180) / 343.0 * kRate; // in samples
		const std::vector<double> own = noise(length, seed * 101 + c + 1);
		for (size_t i = 0; i < length; ++i)
			frame.samples[i * 4 + c] = static_cast<float>(level * (at(source, margin + i - delay) + own_noise * own[i]));
	}
	return frame;
}

/** Four microphones hearing nothing in common. */
AudioFrame unrelated_noise(size_t length, uint32_t seed)
{
	AudioFrame frame = empty_frame(length);
	for (int c = 0; c < 4; ++c)
	{
		const std::vector<double> own = noise(length, seed * 977 + c);
		for (size_t i = 0; i < length; ++i)
			frame.samples[i * 4 + c] = static_cast<float>(0.5 * own[i]);
	}
	return frame;
}

void check_direction(const char* what, double azimuth, const DoaEstimate& estimate, double tolerance)
{
	if (!estimate.valid || std::fabs(estimate.azimuth_degrees - azimuth) > tolerance || estimate.confidence < 0.5f)
	{
		std::fprintf(stderr, "%s, source at %g: valid %d, %g degrees, confidence %g\n", what, azimuth, estimate.valid,
		             estimate.azimuth_degrees, estimate.confidence);
		++failures;
	}
}

void test_finds_the_source()
{
	for (double azimuth : {-60.0, -35.0, -10.0, 0.0, 10.0, 35.0, 60.0})
	{
		DoaEstimator doa;
		doa.addSamples(sound_from(azimuth, kWindow, 7));
		check_direction("correlation", azimuth, doa.estimateGccPhat(), 6);
		check_direction("beamforming", azimuth, doa.estimateBeamforming(), 4);
	}
}

void test_finds_the_source_in_noise()
{
	for (double azimuth : {-40.0, 25.0})
	{
		DoaEstimator doa;
		doa.addSamples(sound_from(azimuth, kWindow, 11, 0.5, 0.5));
		check_direction("noisy correlation", azimuth, doa.estimateGccPhat(), 8);
		check_direction("noisy beamforming", azimuth, doa.estimateBeamforming(), 6);
	}
}

void test_no_confidence_without_a_source()
{
	const float usable = 0.15f; // from where on the example programs show an estimate
	const int windows = 400;
	float correlation = 0, beamforming = 0; // sums
	int correlation_usable = 0, beamforming_usable = 0;
	for (uint32_t seed = 1; seed <= windows; ++seed)
	{
		DoaEstimator doa;
		doa.addSamples(unrelated_noise(kWindow, seed));
		correlation += doa.estimateGccPhat().confidence;
		correlation_usable += doa.estimateGccPhat().confidence >= usable;
		beamforming += doa.estimateBeamforming().confidence;
		beamforming_usable += doa.estimateBeamforming().confidence >= usable;
	}
	// A few windows of noise look like a source by chance, but only a few
	CHECK(correlation / windows < 0.12f);
	CHECK(correlation_usable < windows / 5);
	CHECK(beamforming / windows < 0.12f);
	CHECK(beamforming_usable < windows / 5);
}

void test_silence()
{
	DoaEstimator doa;
	doa.addSamples(empty_frame(kWindow));
	CHECK(doa.estimateGccPhat().confidence == 0.0f);
	CHECK(doa.estimateBeamforming().confidence == 0.0f);
}

void test_level_does_not_matter()
{
	DoaEstimator loud, quiet;
	loud.addSamples(sound_from(30, kWindow, 3, 0.5, 0.3));
	quiet.addSamples(sound_from(30, kWindow, 3, 1e-5, 0.3));

	CHECK(loud.estimateGccPhat().azimuth_degrees == quiet.estimateGccPhat().azimuth_degrees);
	CHECK(std::fabs(loud.estimateGccPhat().confidence - quiet.estimateGccPhat().confidence) < 0.05f);
	CHECK(loud.estimateBeamforming().azimuth_degrees == quiet.estimateBeamforming().azimuth_degrees);
	CHECK(std::fabs(loud.estimateBeamforming().confidence - quiet.estimateBeamforming().confidence) < 0.05f);
}

void test_needs_a_full_window()
{
	DoaEstimator doa;
	doa.addSamples(sound_from(20, kWindow - 1, 5));
	CHECK(!doa.estimateGccPhat().valid && !doa.estimateBeamforming().valid);
	doa.addSamples(sound_from(20, 1, 5));
	CHECK(doa.estimateGccPhat().valid && doa.estimateBeamforming().valid);
}

/** Capture delivers a few samples at a time. */
void test_small_pieces()
{
	const AudioFrame whole = sound_from(-25, 3 * kWindow, 9, 0.5, 0.4);
	DoaEstimator at_once, in_pieces;
	at_once.addSamples(whole);
	for (size_t start = 0; start < whole.frame_count; start += 7)
	{
		AudioFrame piece = empty_frame(std::min<size_t>(7, whole.frame_count - start));
		std::copy_n(whole.samples.begin() + start * 4, piece.samples.size(), piece.samples.begin());
		in_pieces.addSamples(piece);
	}
	CHECK(at_once.estimateGccPhat().azimuth_degrees == in_pieces.estimateGccPhat().azimuth_degrees);
	CHECK(at_once.estimateGccPhat().confidence == in_pieces.estimateGccPhat().confidence);
	CHECK(at_once.estimateBeamforming().azimuth_degrees == in_pieces.estimateBeamforming().azimuth_degrees);
	CHECK(at_once.estimateBeamforming().confidence == in_pieces.estimateBeamforming().confidence);
}

void test_follows_the_source()
{
	DoaEstimator doa;
	doa.addSamples(sound_from(-45, 2 * kWindow, 13));
	check_direction("before", -45, doa.estimateBeamforming(), 4);
	doa.addSamples(sound_from(45, 2 * kWindow, 14));
	check_direction("after", 45, doa.estimateBeamforming(), 4);
}

void test_unusable_frames_are_ignored()
{
	DoaEstimator doa;

	AudioFrame stereo = sound_from(10, kWindow, 1);
	stereo.channels = 2;
	doa.addSamples(stereo);

	AudioFrame truncated = sound_from(10, kWindow, 1);
	truncated.samples.resize(16);
	doa.addSamples(truncated);

	AudioFrame no_rate = sound_from(10, kWindow, 1);
	no_rate.sample_rate = 0;
	doa.addSamples(no_rate);

	CHECK(!doa.estimateGccPhat().valid && !doa.estimateBeamforming().valid);
}

} // namespace

int main()
{
	test_finds_the_source();
	test_finds_the_source_in_noise();
	test_no_confidence_without_a_source();
	test_silence();
	test_level_does_not_matter();
	test_needs_a_full_window();
	test_small_pieces();
	test_follows_the_source();
	test_unusable_frames_are_ignored();
	return report("audio_doa_test");
}

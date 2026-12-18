// Unit tests for the EB200 protocol parser (no hardware needed).
#include "Eb200Protocol.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

static int failures = 0;
#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } \
    } while (0)

using namespace eb200;

static std::vector<int32_t> ramp(size_t n, int32_t step)
{
    std::vector<int32_t> v(2 * n);
    for (size_t i = 0; i < n; i++) { v[2 * i] = int32_t(i) * step; v[2 * i + 1] = -int32_t(i) * step; }
    return v;
}

static void testRoundTrip(int16_t mode)
{
    const auto iq = ramp(4096, 1 << 16);
    const uint64_t start = 1797612721756928690ull, count = 3342722;
    const auto frame = buildIfFrame(0x12345, mode, 32000, 2407325000ull, 12000, count, start, iq);

    FrameHeader h;
    CHECK(parseFrameHeader(frame.data(), frame.size(), h));
    CHECK(h.versionMajor == 2 && h.versionMinor == 0x64);
    CHECK(h.sequence == 0x12345);
    CHECK(h.dataSize == frame.size());
    CHECK(frame.size() == (mode == IF_LONG ? 32854u : 16470u)); // sizes seen on the real EB500

    int traces = 0;
    std::string err;
    const bool ok = parseFrame(frame.data(), frame.size(), [&](const IfTrace &t) {
        traces++;
        CHECK(t.hasHeader);
        CHECK(t.ifMode == mode);
        CHECK(t.sampleRate == 32000);
        CHECK(t.frequency == 2407325000ull);
        CHECK(t.bandwidth == 12000);
        CHECK(t.demodString == "IQ");
        CHECK(t.sampleCount == count);
        CHECK(t.startTimestampNs == start);
        CHECK(t.numSamples == 4096);
        CHECK(t.bytesPerComponent == (mode == IF_LONG ? 4u : 2u));
        std::vector<int32_t> out(2 * t.numSamples);
        samplesToInt32(t, out.data());
        CHECK(out == iq);
        // first sample time = start + count / rate
        const long long expect = (long long)start + (long long)(count / 32000) * 1000000000LL +
                                 (long long)((count % 32000) * 1000000000ull / 32000);
        CHECK(t.firstSampleTimeNs() == expect);
    }, &err);
    CHECK(ok);
    CHECK(traces == 1);
}

static void testFrequencyAbove4GHz()
{
    const auto frame = buildIfFrame(1, IF_LONG, 1000, 26500000000ull, 100, 0, 1, ramp(4, 1));
    uint64_t f = 0;
    CHECK(parseFrame(frame.data(), frame.size(), [&](const IfTrace &t) { f = t.frequency; }));
    CHECK(f == 26500000000ull);
}

static void testUnknownTagSkipped()
{
    auto frame = buildIfFrame(1, IF_SHORT, 1000, 100e6, 100, 0, 1, ramp(8, 1 << 16));
    // Insert an AUDio attribute (tag 401, 6 bytes body) before the IF attribute.
    const uint8_t audio[] = {0x01, 0x91, 0x00, 0x06, 1, 2, 3, 4, 5, 6};
    frame.insert(frame.begin() + FRAME_HEADER_SIZE, audio, audio + sizeof(audio));
    const uint32_t size = uint32_t(frame.size());
    frame[12] = uint8_t(size >> 24); frame[13] = uint8_t(size >> 16); frame[14] = uint8_t(size >> 8); frame[15] = uint8_t(size);
    int traces = 0;
    CHECK(parseFrame(frame.data(), frame.size(), [&](const IfTrace &) { traces++; }));
    CHECK(traces == 1);
}

static void testMalformed()
{
    auto frame = buildIfFrame(1, IF_SHORT, 1000, 100e6, 100, 0, 1, ramp(8, 1 << 16));
    std::string err;
    // Truncated: attribute claims more bytes than the frame holds
    CHECK(!parseFrame(frame.data(), frame.size() - 4, [](const IfTrace &) {}, &err));
    CHECK(!err.empty());
    frame[0] = 0xFF;
    CHECK(!parseFrame(frame.data(), frame.size(), [](const IfTrace &) {}));
}

static void testSwap()
{
    // Build a SHORT frame, then rewrite the payload as little-endian and set SWAP.
    auto frame = buildIfFrame(1, IF_SHORT, 1000, 100e6, 100, 7, 1, ramp(4, 1 << 16));
    const size_t attr = FRAME_HEADER_SIZE + 4;
    frame[attr + 4] |= 0x20; // selector flags MSB byte: SWAP
    const size_t oh = attr + 8;
    auto swap16 = [&](size_t o) { std::swap(frame[o], frame[o + 1]); };
    auto swapN = [&](size_t o, size_t n) { for (size_t i = 0; i < n / 2; i++) std::swap(frame[o + i], frame[o + n - 1 - i]); };
    swap16(oh + 0); swap16(oh + 2); swapN(oh + 4, 4); swapN(oh + 8, 4); swapN(oh + 12, 4);
    swap16(oh + 16); swap16(oh + 18); swap16(oh + 20); swap16(oh + 22);
    swapN(oh + 32, 8); swapN(oh + 40, 4); swap16(oh + 44); swapN(oh + 48, 8); swap16(oh + 56);
    for (size_t i = 0; i < 8; i++) swap16(oh + 58 + 2 * i);
    std::vector<int32_t> out;
    uint64_t count = 0;
    CHECK(parseFrame(frame.data(), frame.size(), [&](const IfTrace &t) {
        count = t.sampleCount;
        out.resize(2 * t.numSamples);
        samplesToInt32(t, out.data());
    }));
    CHECK(count == 7);
    CHECK(out == ramp(4, 1 << 16));
}

int main()
{
    testRoundTrip(IF_SHORT);
    testRoundTrip(IF_LONG);
    testFrequencyAbove4GHz();
    testUnknownTagSkipped();
    testMalformed();
    testSwap();
    if (failures == 0) std::printf("all protocol tests passed\n");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

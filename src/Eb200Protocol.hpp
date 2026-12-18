// EB200 protocol: frame header, generic attributes and the IF (I/Q) trace.
// Reference: R&S EB500 operating manual, chapter 6.4 "EB200 Protocol".
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace eb200 {

constexpr uint32_t MAGIC = 0x000EB200;
constexpr size_t FRAME_HEADER_SIZE = 16;
constexpr uint16_t TAG_IF = 901;
constexpr uint32_t SEL_SWAP = 0x20000000u;
constexpr uint32_t SEL_OPTIONAL_HEADER = 0x80000000u;
constexpr size_t IF_HEADER_BASE_SIZE = 58;
// Largest frame the reader accepts; real IF frames are about 33 kB.
constexpr uint32_t MAX_FRAME_SIZE = 16u * 1024u * 1024u;

enum IfMode : int16_t { IF_OFF = 0, IF_SHORT = 1, IF_LONG = 2 };

struct FrameHeader
{
    uint16_t versionMinor = 0;
    uint16_t versionMajor = 0;
    uint32_t sequence = 0;
    uint32_t dataSize = 0; // size of the whole frame in bytes, header included
};

// Reads the 16-byte frame header. Returns false if the magic number is wrong.
bool parseFrameHeader(const uint8_t *p, size_t len, FrameHeader &h);

struct IfTrace
{
    uint8_t channel = 0;
    uint32_t selectorFlags = 0;
    bool hasHeader = false;

    // From the IF optional header (valid if hasHeader)
    int16_t ifMode = IF_OFF;
    uint32_t sampleRate = 0;
    uint64_t frequency = 0;
    uint32_t bandwidth = 0;
    uint16_t demodulation = 0;
    std::string demodString;
    int16_t rxAttenuation = 0;
    uint16_t flags = 0;
    int16_t kFactor = 0;
    uint64_t sampleCount = 0;
    int16_t rxGainTenthDb = 0;
    uint64_t startTimestampNs = 0;
    int16_t signalSource = 0;
    // VersionMinor >= 0x80 only; 0 if absent
    uint64_t baseSampleRate = 0;
    uint32_t decimation = 0;
    uint32_t interpolation = 0;

    // Sample data
    size_t numSamples = 0;
    size_t bytesPerComponent = 0; // 2 (SHORT) or 4 (LONG)
    bool littleEndian = false;    // SWAP flag set
    const uint8_t *samples = nullptr;

    // Exact rate if the fractional fields are present, else SampleRate
    double exactSampleRate() const;
    // Time of the first sample in this trace, ns since 1970 (receiver clock)
    long long firstSampleTimeNs() const;
};

// Walks all generic attributes of one complete frame and calls onIf for each
// IF trace. Unknown tags are skipped. Returns false and fills err if the
// frame is malformed.
bool parseFrame(const uint8_t *frame, size_t len,
                const std::function<void(const IfTrace &)> &onIf, std::string *err = nullptr);

// Converts the trace's samples to interleaved int32 I/Q with full scale 2^31.
// SHORT samples are shifted left by 16, LONG samples are copied.
void samplesToInt32(const IfTrace &t, int32_t *out);

// Builds a frame with one IF trace (used by the tests and handy for tools).
std::vector<uint8_t> buildIfFrame(uint32_t sequence, int16_t ifMode, uint32_t sampleRate,
                                  uint64_t frequency, uint32_t bandwidth, uint64_t sampleCount,
                                  uint64_t startTimestampNs, const std::vector<int32_t> &iq,
                                  uint16_t versionMinor = 0x64);

} // namespace eb200

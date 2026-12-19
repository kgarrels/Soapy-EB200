#include "Eb200Protocol.hpp"

#include <boost/endian/buffers.hpp>
#include <boost/endian/conversion.hpp>

#include <cmath>
#include <cstring>
#include <type_traits>

namespace eb200 {

namespace {

namespace be = boost::endian;
using be::order;

// Wire layouts. Endian buffer types are byte arrays (alignment 1), so these
// structs have no padding and match the bytes on the wire exactly.
template <order O, class T> using Field = be::endian_buffer<O, T, sizeof(T) * 8>;

// EB200 header, manual table 6-2. Always big-endian.
struct WireFrameHeader
{
    Field<order::big, uint32_t> magic;
    Field<order::big, uint16_t> versionMinor, versionMajor;
    Field<order::big, uint16_t> sequenceLow, sequenceHigh;
    Field<order::big, uint32_t> dataSize;
};

// GenericAttribute head, table 6-3. Always big-endian.
struct WireAttribute
{
    Field<order::big, uint16_t> tag, length;
};

// Trace attribute head, table 6-5. Protocol data, so not affected by SWAP.
struct WireTrace
{
    Field<order::big, int16_t> numberOfTraceItems;
    uint8_t channelNumber;
    uint8_t optionalHeaderLength;
    Field<order::big, uint32_t> selectorFlags;
};

// IF optional header, table 6-21. Byte order follows the SWAP flag.
template <order O> struct WireIfHeader
{
    Field<O, int16_t> ifMode, frameLength;
    Field<O, uint32_t> sampleRate, freqLow, bandwidth;
    Field<O, uint16_t> demodulation;
    Field<O, int16_t> rxAttenuation;
    Field<O, uint16_t> flags;
    Field<O, int16_t> kFactor;
    char demodulationString[8];
    Field<O, uint64_t> sampleCount;
    Field<O, uint32_t> freqHigh;
    Field<O, int16_t> rxGain, reserved;
    Field<O, uint64_t> startTimestamp;
    Field<O, int16_t> signalSource;
};

// Fractional sample rate, appended from VersionMinor 0x80
template <order O> struct WireIfFractionalRate
{
    Field<O, uint64_t> baseSampleRate;
    Field<O, uint32_t> decimation, interpolation;
};

static_assert(sizeof(WireFrameHeader) == FRAME_HEADER_SIZE, "EB200 header is 16 bytes");
static_assert(sizeof(WireAttribute) == 4, "GenericAttribute head is 4 bytes");
static_assert(sizeof(WireTrace) == 8, "trace attribute head is 8 bytes");
static_assert(sizeof(WireIfHeader<order::big>) == IF_HEADER_BASE_SIZE, "IF header is 58 bytes");
static_assert(sizeof(WireIfFractionalRate<order::big>) == 16, "fractional rate is 16 bytes");

template <class S> S load(const uint8_t *p)
{
    static_assert(std::is_trivially_copyable<S>::value, "wire structs are plain bytes");
    S s;
    std::memcpy(&s, p, sizeof(S));
    return s;
}

template <class S> void append(std::vector<uint8_t> &v, const S &s)
{
    const auto *p = reinterpret_cast<const uint8_t *>(&s);
    v.insert(v.end(), p, p + sizeof(S));
}

bool fail(std::string *err, const std::string &msg)
{
    if (err) *err = msg;
    return false;
}

template <order O> void readIfHeader(const uint8_t *p, size_t len, IfTrace &t)
{
    const auto h = load<WireIfHeader<O>>(p);
    t.hasHeader = true;
    t.ifMode = h.ifMode.value();
    t.sampleRate = h.sampleRate.value();
    t.frequency = (uint64_t(h.freqHigh.value()) << 32) | h.freqLow.value();
    t.bandwidth = h.bandwidth.value();
    t.demodulation = h.demodulation.value();
    t.demodString.assign(h.demodulationString, strnlen(h.demodulationString, sizeof(h.demodulationString)));
    t.rxAttenuation = h.rxAttenuation.value();
    t.flags = h.flags.value();
    t.kFactor = h.kFactor.value();
    t.sampleCount = h.sampleCount.value();
    t.rxGainTenthDb = h.rxGain.value();
    t.startTimestampNs = h.startTimestamp.value();
    t.signalSource = h.signalSource.value();

    // The manual does not say whether the UINT64 after SignalSource is padded
    // to 8 bytes, so accept it at offset 58 or 64 if the values fit the rate.
    for (size_t off : {sizeof(WireIfHeader<O>), size_t(64)})
    {
        if (len < off + sizeof(WireIfFractionalRate<O>)) continue;
        const auto f = load<WireIfFractionalRate<O>>(p + off);
        const uint64_t base = f.baseSampleRate.value();
        const uint32_t dec = f.decimation.value(), itp = f.interpolation.value();
        if (base != 0 && dec != 0 && itp != 0 &&
            std::fabs(double(base) * itp / dec - double(t.sampleRate)) < 1.0 + t.sampleRate * 1e-3)
        {
            t.baseSampleRate = base;
            t.decimation = dec;
            t.interpolation = itp;
            return;
        }
    }
}

template <order O> void convertSamples(const IfTrace &t, int32_t *out)
{
    const size_t n = t.numSamples * 2;
    const uint8_t *p = t.samples;
    if (t.bytesPerComponent == 2)
    {
        for (size_t i = 0; i < n; i++, p += 2)
            out[i] = int32_t(uint32_t(uint16_t(be::endian_load<int16_t, 2, O>(p))) << 16);
    }
    else
    {
        for (size_t i = 0; i < n; i++, p += 4) out[i] = be::endian_load<int32_t, 4, O>(p);
    }
}

} // namespace

bool parseFrameHeader(const uint8_t *p, size_t len, FrameHeader &h)
{
    if (len < sizeof(WireFrameHeader)) return false;
    const auto w = load<WireFrameHeader>(p);
    if (w.magic.value() != MAGIC) return false;
    h.versionMinor = w.versionMinor.value();
    h.versionMajor = w.versionMajor.value();
    h.sequence = uint32_t(w.sequenceLow.value()) | (uint32_t(w.sequenceHigh.value()) << 16);
    h.dataSize = w.dataSize.value();
    return true;
}

double IfTrace::exactSampleRate() const
{
    if (baseSampleRate != 0 && decimation != 0 && interpolation != 0)
        return double(baseSampleRate) * double(interpolation) / double(decimation);
    return double(sampleRate);
}

long long IfTrace::firstSampleTimeNs() const
{
    if (startTimestampNs == 0 || sampleRate == 0) return 0;
    const double rate = exactSampleRate();
    // Split into whole seconds and remainder so large counts keep ns precision.
    const uint64_t whole = uint64_t(double(sampleCount) / rate);
    const double rest = double(sampleCount) - double(whole) * rate;
    return (long long)(startTimestampNs + whole * 1000000000ull) + std::llround(rest * 1e9 / rate);
}

bool parseFrame(const uint8_t *frame, size_t len, const std::function<void(const IfTrace &)> &onIf,
                std::string *err)
{
    FrameHeader h;
    if (!parseFrameHeader(frame, len, h)) return fail(err, "bad magic number");
    size_t end = len;
    if (h.dataSize != 0 && h.dataSize < end) end = h.dataSize;

    size_t pos = sizeof(WireFrameHeader);
    while (pos + sizeof(WireAttribute) <= end)
    {
        const auto attr = load<WireAttribute>(frame + pos);
        const uint16_t tag = attr.tag.value();
        const size_t length = attr.length.value();
        const size_t body = pos + sizeof(WireAttribute);
        // Tags >= 5000 are the "advanced" attribute (VersionMinor >= 0x50),
        // whose layout the manual does not give: stop at this point.
        if (tag >= 5000) return true;
        if (body + length > end) return fail(err, "attribute runs past end of frame");
        pos = body + length;
        if (tag != TAG_IF) continue;
        if (length < sizeof(WireTrace)) return fail(err, "IF attribute too short");

        const auto trace = load<WireTrace>(frame + body);
        const int16_t items = trace.numberOfTraceItems.value();
        const size_t ohl = trace.optionalHeaderLength;
        if (items < 0) return fail(err, "negative item count");
        if (sizeof(WireTrace) + ohl > length) return fail(err, "optional header runs past attribute");

        IfTrace t;
        t.channel = trace.channelNumber;
        t.selectorFlags = trace.selectorFlags.value();
        t.littleEndian = (t.selectorFlags & SEL_SWAP) != 0;
        t.numSamples = size_t(items);

        const uint8_t *optional = frame + body + sizeof(WireTrace);
        if (ohl >= IF_HEADER_BASE_SIZE)
        {
            if (t.littleEndian) readIfHeader<order::little>(optional, ohl, t);
            else readIfHeader<order::big>(optional, ohl, t);
        }

        if (t.numSamples == 0) continue;
        const size_t dataBytes = length - sizeof(WireTrace) - ohl;
        if (t.hasHeader && (t.ifMode == IF_SHORT || t.ifMode == IF_LONG))
            t.bytesPerComponent = t.ifMode == IF_LONG ? 4 : 2;
        else
            t.bytesPerComponent = dataBytes / t.numSamples / 2; // no header: infer from size
        if (t.bytesPerComponent != 2 && t.bytesPerComponent != 4)
            return fail(err, "cannot tell IF sample size");
        if (t.numSamples * 2 * t.bytesPerComponent > dataBytes) return fail(err, "IF samples run past attribute");
        t.samples = optional + ohl;
        onIf(t);
    }
    return true;
}

void samplesToInt32(const IfTrace &t, int32_t *out)
{
    if (t.littleEndian) convertSamples<order::little>(t, out);
    else convertSamples<order::big>(t, out);
}

std::vector<uint8_t> buildIfFrame(uint32_t sequence, int16_t ifMode, uint32_t sampleRate, uint64_t frequency,
                                  uint32_t bandwidth, uint64_t sampleCount, uint64_t startTimestampNs,
                                  const std::vector<int32_t> &iq, uint16_t versionMinor)
{
    const size_t n = iq.size() / 2;
    const size_t comp = ifMode == IF_LONG ? 4 : 2;
    const size_t traceBytes = sizeof(WireTrace) + sizeof(WireIfHeader<order::big>) + n * 2 * comp;

    WireFrameHeader fh{};
    fh.magic = MAGIC;
    fh.versionMinor = versionMinor;
    fh.versionMajor = 0x02;
    fh.sequenceLow = uint16_t(sequence);
    fh.sequenceHigh = uint16_t(sequence >> 16);
    fh.dataSize = uint32_t(sizeof(WireFrameHeader) + sizeof(WireAttribute) + traceBytes);

    WireAttribute attr{};
    attr.tag = TAG_IF;
    attr.length = uint16_t(traceBytes);

    WireTrace trace{};
    trace.numberOfTraceItems = int16_t(n);
    trace.channelNumber = 0;
    trace.optionalHeaderLength = uint8_t(sizeof(WireIfHeader<order::big>));
    trace.selectorFlags = SEL_OPTIONAL_HEADER;

    WireIfHeader<order::big> ih{};
    ih.ifMode = ifMode;
    ih.frameLength = int16_t(2 * comp);
    ih.sampleRate = sampleRate;
    ih.freqLow = uint32_t(frequency);
    ih.freqHigh = uint32_t(frequency >> 32);
    ih.bandwidth = bandwidth;
    ih.demodulation = 4; // IQ
    ih.flags = 1;        // signal valid
    ih.kFactor = 0x7fff;
    std::memcpy(ih.demodulationString, "IQ\0\0\0\0\0\0", 8);
    ih.sampleCount = sampleCount;
    ih.startTimestamp = startTimestampNs;

    std::vector<uint8_t> v;
    v.reserve(fh.dataSize.value());
    append(v, fh);
    append(v, attr);
    append(v, trace);
    append(v, ih);
    const size_t start = v.size();
    v.resize(start + n * 2 * comp);
    uint8_t *p = v.data() + start;
    for (int32_t s : iq)
    {
        if (comp == 2) be::endian_store<int16_t, 2, order::big>(p, int16_t(s >> 16));
        else be::endian_store<int32_t, 4, order::big>(p, s);
        p += comp;
    }
    return v;
}

} // namespace eb200

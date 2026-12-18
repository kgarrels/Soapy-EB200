#include "Eb200Protocol.hpp"

#include <cmath>
#include <cstring>

namespace eb200 {

namespace {

inline uint16_t be16(const uint8_t *p) { return uint16_t((p[0] << 8) | p[1]); }
inline uint32_t be32(const uint8_t *p)
{
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}
inline uint64_t be64(const uint8_t *p) { return (uint64_t(be32(p)) << 32) | be32(p + 4); }
inline uint16_t le16(const uint8_t *p) { return uint16_t(p[0] | (p[1] << 8)); }
inline uint32_t le32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}
inline uint64_t le64(const uint8_t *p) { return uint64_t(le32(p)) | (uint64_t(le32(p + 4)) << 32); }

// Reader for the optional header, which follows the SWAP flag.
struct Rd
{
    const uint8_t *p;
    bool le;
    uint16_t u16(size_t o) const { return le ? le16(p + o) : be16(p + o); }
    int16_t i16(size_t o) const { return int16_t(u16(o)); }
    uint32_t u32(size_t o) const { return le ? le32(p + o) : be32(p + o); }
    uint64_t u64(size_t o) const { return le ? le64(p + o) : be64(p + o); }
};

inline void put16(std::vector<uint8_t> &v, uint16_t x)
{
    v.push_back(uint8_t(x >> 8));
    v.push_back(uint8_t(x));
}
inline void put32(std::vector<uint8_t> &v, uint32_t x)
{
    put16(v, uint16_t(x >> 16));
    put16(v, uint16_t(x));
}
inline void put64(std::vector<uint8_t> &v, uint64_t x)
{
    put32(v, uint32_t(x >> 32));
    put32(v, uint32_t(x));
}

bool fail(std::string *err, const std::string &msg)
{
    if (err) *err = msg;
    return false;
}

} // namespace

bool parseFrameHeader(const uint8_t *p, size_t len, FrameHeader &h)
{
    if (len < FRAME_HEADER_SIZE || be32(p) != MAGIC) return false;
    h.versionMinor = be16(p + 4);
    h.versionMajor = be16(p + 6);
    h.sequence = uint32_t(be16(p + 8)) | (uint32_t(be16(p + 10)) << 16);
    h.dataSize = be32(p + 12);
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

bool parseFrame(const uint8_t *frame, size_t len,
                const std::function<void(const IfTrace &)> &onIf, std::string *err)
{
    FrameHeader h;
    if (!parseFrameHeader(frame, len, h)) return fail(err, "bad magic number");
    size_t end = len;
    if (h.dataSize != 0 && h.dataSize < end) end = h.dataSize;

    size_t pos = FRAME_HEADER_SIZE;
    while (pos + 4 <= end)
    {
        const uint16_t tag = be16(frame + pos);
        const uint16_t attrLen = be16(frame + pos + 2);
        const size_t body = pos + 4;
        if (tag >= 5000)
        {
            // "Advanced" generic attribute (VersionMinor >= 0x50) with a
            // layout the manual does not give here: stop at this point.
            return true;
        }
        if (body + attrLen > end) return fail(err, "attribute runs past end of frame");
        pos = body + attrLen;
        if (tag != TAG_IF) continue;
        if (attrLen < 8) return fail(err, "IF attribute too short");

        const uint8_t *a = frame + body;
        IfTrace t;
        const int16_t items = int16_t(be16(a));
        t.channel = a[2];
        const uint8_t ohl = a[3];
        t.selectorFlags = be32(a + 4);
        t.littleEndian = (t.selectorFlags & SEL_SWAP) != 0;
        if (items < 0) return fail(err, "negative item count");
        t.numSamples = size_t(items);
        if (8u + ohl > attrLen) return fail(err, "optional header runs past attribute");

        const Rd r{a + 8, t.littleEndian};
        if (ohl >= IF_HEADER_BASE_SIZE)
        {
            t.hasHeader = true;
            t.ifMode = r.i16(0);
            t.sampleRate = r.u32(4);
            const uint32_t freqLow = r.u32(8);
            t.bandwidth = r.u32(12);
            t.demodulation = r.u16(16);
            t.rxAttenuation = r.i16(18);
            t.flags = r.u16(20);
            t.kFactor = r.i16(22);
            const char *ds = reinterpret_cast<const char *>(a + 8 + 24);
            t.demodString.assign(ds, strnlen(ds, 8));
            t.sampleCount = r.u64(32);
            const uint32_t freqHigh = r.u32(40);
            t.frequency = (uint64_t(freqHigh) << 32) | freqLow;
            t.rxGainTenthDb = r.i16(44);
            t.startTimestampNs = r.u64(48);
            t.signalSource = r.i16(56);
            // From VersionMinor 0x80: base rate, decimation, interpolation.
            // A 2-byte gap may align the UINT64, so accept both offsets.
            for (size_t off : {size_t(58), size_t(64)})
            {
                if (ohl >= off + 16)
                {
                    const uint64_t base = r.u64(off);
                    const uint32_t dec = r.u32(off + 8), itp = r.u32(off + 12);
                    if (base != 0 && dec != 0 && itp != 0 &&
                        std::fabs(double(base) * itp / dec - double(t.sampleRate)) < 1.0 + t.sampleRate * 1e-3)
                    {
                        t.baseSampleRate = base;
                        t.decimation = dec;
                        t.interpolation = itp;
                        break;
                    }
                }
            }
        }

        const size_t dataBytes = attrLen - 8u - ohl;
        if (t.numSamples == 0) continue;
        if (t.hasHeader && (t.ifMode == IF_SHORT || t.ifMode == IF_LONG))
            t.bytesPerComponent = t.ifMode == IF_LONG ? 4 : 2;
        else
            t.bytesPerComponent = dataBytes / t.numSamples / 2; // no header: infer from size
        if (t.bytesPerComponent != 2 && t.bytesPerComponent != 4)
            return fail(err, "cannot tell IF sample size");
        if (t.numSamples * 2 * t.bytesPerComponent > dataBytes)
            return fail(err, "IF samples run past attribute");
        t.samples = a + 8 + ohl;
        onIf(t);
    }
    return true;
}

void samplesToInt32(const IfTrace &t, int32_t *out)
{
    const size_t n = t.numSamples * 2;
    const uint8_t *p = t.samples;
    if (t.bytesPerComponent == 2)
    {
        for (size_t i = 0; i < n; i++, p += 2)
        {
            const int16_t v = int16_t(t.littleEndian ? le16(p) : be16(p));
            out[i] = int32_t(uint32_t(uint16_t(v)) << 16);
        }
    }
    else
    {
        for (size_t i = 0; i < n; i++, p += 4)
            out[i] = int32_t(t.littleEndian ? le32(p) : be32(p));
    }
}

std::vector<uint8_t> buildIfFrame(uint32_t sequence, int16_t ifMode, uint32_t sampleRate,
                                  uint64_t frequency, uint32_t bandwidth, uint64_t sampleCount,
                                  uint64_t startTimestampNs, const std::vector<int32_t> &iq,
                                  uint16_t versionMinor)
{
    const size_t n = iq.size() / 2;
    const size_t comp = ifMode == IF_LONG ? 4 : 2;
    std::vector<uint8_t> v;
    v.reserve(FRAME_HEADER_SIZE + 12 + IF_HEADER_BASE_SIZE + n * 2 * comp);
    put32(v, MAGIC);
    put16(v, versionMinor);
    put16(v, 0x02);
    put16(v, uint16_t(sequence));
    put16(v, uint16_t(sequence >> 16));
    put32(v, 0); // DataSize, patched below

    put16(v, TAG_IF);
    put16(v, uint16_t(8 + IF_HEADER_BASE_SIZE + n * 2 * comp));
    put16(v, uint16_t(n));
    v.push_back(0);                            // channel
    v.push_back(uint8_t(IF_HEADER_BASE_SIZE)); // optional header length
    put32(v, SEL_OPTIONAL_HEADER);

    put16(v, uint16_t(ifMode));
    put16(v, uint16_t(2 * comp)); // FrameLength
    put32(v, sampleRate);
    put32(v, uint32_t(frequency));
    put32(v, bandwidth);
    put16(v, 4); // IQ
    put16(v, 0); // RxAttenuation
    put16(v, 1); // Flags: signal valid
    put16(v, 0x7fff);
    const char demod[8] = {'I', 'Q', 0, 0, 0, 0, 0, 0};
    v.insert(v.end(), demod, demod + 8);
    put64(v, sampleCount);
    put32(v, uint32_t(frequency >> 32));
    put16(v, 0); // RxGain
    put16(v, 0); // reserved
    put64(v, startTimestampNs);
    put16(v, 0); // SignalSource

    for (int32_t s : iq)
    {
        if (comp == 2) put16(v, uint16_t(int16_t(s >> 16)));
        else put32(v, uint32_t(s));
    }
    const uint32_t size = uint32_t(v.size());
    v[12] = uint8_t(size >> 24);
    v[13] = uint8_t(size >> 16);
    v[14] = uint8_t(size >> 8);
    v[15] = uint8_t(size);
    return v;
}

} // namespace eb200

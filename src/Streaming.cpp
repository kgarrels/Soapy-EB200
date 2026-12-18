// I/Q streaming over a TCP data path (manual 6.3 and 6.7).
//
// activateStream: connect to <rx>:<data_port>, send one byte, register the
// socket's own address with TRAC:TCP:TAG ... IF and TRAC:TCP:FLAG ... "OPT","PRIV".
// A reader thread splits the byte stream into EB200 frames and queues the
// IF traces; readStream hands them out with timestamps.

#include "Net.hpp"
#include "SoapyEB200.hpp"

#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <sys/socket.h>

namespace {
constexpr size_t STREAM_MTU = 4096;           // I/Q pairs per frame sent by the EB500
constexpr int DATA_RCVBUF = 16 * 1024 * 1024; // socket receive buffer
constexpr int READER_POLL_MS = 200;
} // namespace

std::vector<std::string> SoapyEB200::getStreamFormats(const int direction, const size_t) const
{
    if (direction != SOAPY_SDR_RX) return {};
    return {SOAPY_SDR_CF32, SOAPY_SDR_CS32, SOAPY_SDR_CS16};
}

std::string SoapyEB200::getNativeStreamFormat(const int, const size_t, double &fullScale) const
{
    // SHORT samples are scaled up to 32 bits, so both modes share one scale.
    fullScale = 2147483648.0;
    return SOAPY_SDR_CS32;
}

SoapySDR::ArgInfoList SoapyEB200::getStreamArgsInfo(const int, const size_t) const
{
    SoapySDR::ArgInfo a;
    a.key = "buffers";
    a.name = "Buffered frames";
    a.type = SoapySDR::ArgInfo::INT;
    a.value = "256";
    a.description = "Frames (4096 I/Q pairs each) queued on the host before data is dropped";
    return {a};
}

SoapySDR::Stream *SoapyEB200::setupStream(const int direction, const std::string &format,
                                          const std::vector<size_t> &channels, const SoapySDR::Kwargs &args)
{
    if (direction != SOAPY_SDR_RX) throw std::runtime_error("SoapyEB200: the EB500 can only receive");
    if (channels.size() > 1 || (channels.size() == 1 && channels[0] != 0))
        throw std::runtime_error("SoapyEB200: only channel 0 is supported");
    if (format != SOAPY_SDR_CF32 && format != SOAPY_SDR_CS32 && format != SOAPY_SDR_CS16)
        throw std::runtime_error("SoapyEB200: stream format " + format + " not supported (use CF32, CS32 or CS16)");
    if (_streamSetup) throw std::runtime_error("SoapyEB200: a stream is already set up");

    _format = format;
    const auto it = args.find("buffers");
    _numBuffers = it != args.end() ? size_t(std::max(4, std::atoi(it->second.c_str()))) : 256;
    _streamSetup = true;
    return reinterpret_cast<SoapySDR::Stream *>(this);
}

void SoapyEB200::closeStream(SoapySDR::Stream *stream)
{
    if (_running) deactivateStream(stream);
    _streamSetup = false;
}

size_t SoapyEB200::getStreamMTU(SoapySDR::Stream *) const { return STREAM_MTU; }

int SoapyEB200::activateStream(SoapySDR::Stream *, const int flags, const long long, const size_t)
{
    if (!_streamSetup) return SOAPY_SDR_STREAM_ERROR;
    if (flags != 0) return SOAPY_SDR_NOT_SUPPORTED;
    if (_running) return 0;

    // Fresh queues
    {
        std::lock_guard<std::mutex> lock(_qMutex);
        _ready.clear();
        _free.clear();
        _free.resize(_numBuffers);
        for (auto &f : _free) f.iq.reserve(2 * STREAM_MTU);
        _haveCurrent = false;
        _currentOffset = 0;
        _overflow = false;
        _readerError.clear();
    }
    {
        std::lock_guard<std::mutex> lock(_statMutex);
        _haveTrace = false;
        _haveSampleCount = false;
        _framesTotal = _framesDropped = _discontinuities = 0;
    }

    try
    {
        _dataFd = eb200::tcpConnect(_host, _dataPort, _timeoutMs, DATA_RCVBUF);
        eb200::setRecvTimeout(_dataFd, READER_POLL_MS);
        eb200::localEndpoint(_dataFd, _localIp, _localPort);
        const char wake = 0; // manual 6.3: one byte starts keep-alive; the receiver ignores it
        eb200::sendAll(_dataFd, &wake, 1);

        _running = true;
        _reader = std::thread(&SoapyEB200::readerLoop, this);

        const std::string path = "\"" + _localIp + "\"," + std::to_string(_localPort);
        applyIfMode();
        // 8 and 10 MHz bandwidth (12.8 MS/s) need jumbo frames (manual 6.8.1);
        // with MTU 1500 the receiver sends nothing at all.
        if (scpiQueryNum("BAND?") > 5e6)
        {
            const double mtu = scpiQueryNum("SYST:COMM:LAN:ACT:MTU?");
            if (mtu < 9000)
                SoapySDR::logf(SOAPY_SDR_WARNING,
                               "SoapyEB200: 12.8 MS/s needs MTU 9000 (jumbo frames) on the receiver and the whole network "
                               "path; the receiver's MTU is %.0f, so it will likely send no data. Use 6.4 MS/s or less.",
                               mtu);
        }
        // Flags first, so that the very first IF frame already has its header
        scpiSet("TRAC:TCP:FLAG " + path + ",\"OPT\",\"PRIV\"");
        scpiSet("TRAC:TCP:TAG " + path + ",IF");
        SoapySDR::logf(SOAPY_SDR_INFO, "SoapyEB200: streaming I/Q from %s:%d to %s:%d", _host.c_str(), _dataPort,
                       _localIp.c_str(), _localPort);
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_ERROR, "SoapyEB200: activateStream: %s", ex.what());
        stopReader();
        return SOAPY_SDR_STREAM_ERROR;
    }
    return 0;
}

int SoapyEB200::deactivateStream(SoapySDR::Stream *, const int flags, const long long)
{
    if (flags != 0) return SOAPY_SDR_NOT_SUPPORTED;
    if (!_running && _dataFd < 0) return 0;
    // Stop first: the receiver closes the data socket once the path is deleted,
    // and that is not an error.
    _running = false;
    try
    {
        _scpi->command("TRAC:TCP:DEL \"" + _localIp + "\"," + std::to_string(_localPort));
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: removing the data path: %s", ex.what());
    }
    stopReader();
    return 0;
}

void SoapyEB200::stopReader()
{
    _running = false;
    _qCond.notify_all();
    if (_reader.joinable()) _reader.join();
    eb200::closeSocket(_dataFd);
}

/***********************************************************************
 * Reader thread
 **********************************************************************/
void SoapyEB200::readerLoop()
{
    std::vector<uint8_t> buf(4 * 1024 * 1024);
    size_t head = 0, tail = 0; // valid data is buf[head, tail)
    uint64_t resyncs = 0;
    std::string err;

    while (_running)
    {
        if (buf.size() - tail < 256 * 1024)
        {
            // Move unread data to the front, grow if a frame is larger than the buffer
            std::memmove(buf.data(), buf.data() + head, tail - head);
            tail -= head;
            head = 0;
            if (buf.size() - tail < 256 * 1024) buf.resize(buf.size() * 2);
        }
        const ssize_t n = ::recv(_dataFd, buf.data() + tail, buf.size() - tail, 0);
        if (n == 0) { err = "receiver closed the data connection"; break; }
        if (n < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
            err = std::string("data connection: ") + std::strerror(errno);
            break;
        }
        tail += size_t(n);

        while (tail - head >= eb200::FRAME_HEADER_SIZE)
        {
            eb200::FrameHeader h;
            const uint8_t *p = buf.data() + head;
            if (!eb200::parseFrameHeader(p, tail - head, h) || h.dataSize < eb200::FRAME_HEADER_SIZE ||
                h.dataSize > eb200::MAX_FRAME_SIZE)
            {
                // Lost the frame boundary: look for the next magic number
                static const uint8_t magic[4] = {0x00, 0x0E, 0xB2, 0x00};
                size_t i = head + 1;
                for (; i + 4 <= tail; i++)
                    if (std::memcmp(buf.data() + i, magic, 4) == 0) break;
                head = (i + 4 <= tail) ? i : tail - 3;
                if (resyncs++ == 0) SoapySDR::log(SOAPY_SDR_WARNING, "SoapyEB200: lost frame sync, searching");
                continue;
            }
            if (tail - head < h.dataSize) break; // wait for the rest of the frame

            {
                std::lock_guard<std::mutex> lock(_statMutex);
                _lastHeader = h;
            }
            std::string perr;
            if (!eb200::parseFrame(p, h.dataSize, [this](const eb200::IfTrace &t) { handleTrace(t); }, &perr))
                SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: bad frame %u: %s", h.sequence, perr.c_str());
            head += h.dataSize;
        }
        if (head == tail) head = tail = 0;
    }

    if (!err.empty() && _running)
    {
        SoapySDR::logf(SOAPY_SDR_ERROR, "SoapyEB200: %s", err.c_str());
        std::lock_guard<std::mutex> lock(_qMutex);
        _readerError = err;
    }
    _qCond.notify_all();
}

void SoapyEB200::handleTrace(const eb200::IfTrace &t)
{
    if (t.channel != 0 || t.numSamples == 0) return;

    bool gap = false;
    {
        std::lock_guard<std::mutex> lock(_statMutex);
        if (t.hasHeader)
        {
            _lastTrace = t;
            _lastTrace.samples = nullptr;
            _haveTrace = true;
        }
        _framesTotal++;
        if (t.hasHeader && _haveSampleCount && t.sampleCount != _nextSampleCount)
        {
            gap = true;
            _discontinuities++;
            SoapySDR::logf(SOAPY_SDR_DEBUG, "SoapyEB200: sample count %llu, expected %llu (frame %llu, seq %u)",
                           (unsigned long long)t.sampleCount, (unsigned long long)_nextSampleCount,
                           (unsigned long long)_framesTotal, _lastHeader.sequence);
        }
        if (t.hasHeader)
        {
            _nextSampleCount = t.sampleCount + t.numSamples;
            _haveSampleCount = true;
        }
    }

    Frame f;
    {
        std::lock_guard<std::mutex> lock(_qMutex);
        if (_free.empty())
        {
            _overflow = true; // readStream is not keeping up
            std::lock_guard<std::mutex> slock(_statMutex);
            _framesDropped++;
            return;
        }
        f = std::move(_free.back());
        _free.pop_back();
    }

    f.numSamples = t.numSamples;
    f.iq.resize(2 * t.numSamples);
    eb200::samplesToInt32(t, f.iq.data());
    f.sampleRate = t.exactSampleRate();
    f.timeNs = t.hasHeader ? t.firstSampleTimeNs() : 0;
    f.discontinuity = gap;

    {
        std::lock_guard<std::mutex> lock(_qMutex);
        if (gap) _overflow = true;
        _ready.push_back(std::move(f));
    }
    _qCond.notify_one();
}

/***********************************************************************
 * readStream
 **********************************************************************/
int SoapyEB200::readStream(SoapySDR::Stream *, void *const *buffs, const size_t numElems, int &flags,
                           long long &timeNs, const long timeoutUs)
{
    flags = 0;
    if (!_haveCurrent)
    {
        std::unique_lock<std::mutex> lock(_qMutex);
        if (_ready.empty() && !_overflow && _readerError.empty())
        {
            if (!_running) return SOAPY_SDR_STREAM_ERROR;
            _qCond.wait_for(lock, std::chrono::microseconds(timeoutUs),
                            [this] { return !_ready.empty() || _overflow || !_readerError.empty() || !_running; });
        }
        if (_overflow)
        {
            _overflow = false;
            return SOAPY_SDR_OVERFLOW;
        }
        if (_ready.empty())
        {
            if (!_readerError.empty()) return SOAPY_SDR_STREAM_ERROR;
            return SOAPY_SDR_TIMEOUT;
        }
        _current = std::move(_ready.front());
        _ready.pop_front();
        _haveCurrent = true;
        _currentOffset = 0;
    }

    const size_t n = std::min(numElems, _current.numSamples - _currentOffset);
    const int32_t *src = _current.iq.data() + 2 * _currentOffset;
    if (_format == SOAPY_SDR_CF32)
    {
        float *out = static_cast<float *>(buffs[0]);
        constexpr float scale = 1.0f / 2147483648.0f;
        for (size_t i = 0; i < 2 * n; i++) out[i] = float(src[i]) * scale;
    }
    else if (_format == SOAPY_SDR_CS32)
    {
        std::memcpy(buffs[0], src, n * 2 * sizeof(int32_t));
    }
    else
    {
        int16_t *out = static_cast<int16_t *>(buffs[0]);
        for (size_t i = 0; i < 2 * n; i++) out[i] = int16_t(src[i] >> 16);
    }

    if (_current.timeNs != 0 && _current.sampleRate > 0)
    {
        flags |= SOAPY_SDR_HAS_TIME;
        timeNs = _current.timeNs + std::llround(double(_currentOffset) * 1e9 / _current.sampleRate);
    }

    _currentOffset += n;
    if (_currentOffset >= _current.numSamples)
    {
        std::lock_guard<std::mutex> lock(_qMutex);
        _free.push_back(std::move(_current));
        _haveCurrent = false;
    }
    return int(n);
}

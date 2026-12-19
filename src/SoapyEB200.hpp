// SoapySDR device for the R&S EB500 (EB200 protocol over TCP, SCPI control).
#pragma once

#include "BandwidthTable.hpp"
#include "Eb200Protocol.hpp"
#include "ScpiClient.hpp"

#include <SoapySDR/Device.hpp>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class SoapyEB200 : public SoapySDR::Device
{
public:
    explicit SoapyEB200(const SoapySDR::Kwargs &args);
    ~SoapyEB200() override;

    // Identification
    std::string getDriverKey() const override;
    std::string getHardwareKey() const override;
    SoapySDR::Kwargs getHardwareInfo() const override;

    // Channels
    size_t getNumChannels(const int direction) const override;
    SoapySDR::Kwargs getChannelInfo(const int direction, const size_t channel) const override;
    bool getFullDuplex(const int direction, const size_t channel) const override;

    // Stream
    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const override;
    std::string getNativeStreamFormat(const int direction, const size_t channel, double &fullScale) const override;
    SoapySDR::ArgInfoList getStreamArgsInfo(const int direction, const size_t channel) const override;
    SoapySDR::Stream *setupStream(const int direction, const std::string &format,
                                  const std::vector<size_t> &channels = std::vector<size_t>(),
                                  const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    void closeStream(SoapySDR::Stream *stream) override;
    size_t getStreamMTU(SoapySDR::Stream *stream) const override;
    int activateStream(SoapySDR::Stream *stream, const int flags = 0, const long long timeNs = 0,
                       const size_t numElems = 0) override;
    int deactivateStream(SoapySDR::Stream *stream, const int flags = 0, const long long timeNs = 0) override;
    int readStream(SoapySDR::Stream *stream, void *const *buffs, const size_t numElems, int &flags,
                   long long &timeNs, const long timeoutUs = 100000) override;

    // Antenna
    std::vector<std::string> listAntennas(const int direction, const size_t channel) const override;
    void setAntenna(const int direction, const size_t channel, const std::string &name) override;
    std::string getAntenna(const int direction, const size_t channel) const override;

    // Gain
    std::vector<std::string> listGains(const int direction, const size_t channel) const override;
    bool hasGainMode(const int direction, const size_t channel) const override;
    void setGainMode(const int direction, const size_t channel, const bool automatic) override;
    bool getGainMode(const int direction, const size_t channel) const override;
    void setGain(const int direction, const size_t channel, const std::string &name, const double value) override;
    double getGain(const int direction, const size_t channel, const std::string &name) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel, const std::string &name) const override;

    // Frequency
    void setFrequency(const int direction, const size_t channel, const std::string &name,
                      const double frequency, const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    double getFrequency(const int direction, const size_t channel, const std::string &name) const override;
    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel,
                                          const std::string &name) const override;

    // Sample rate and bandwidth
    void setSampleRate(const int direction, const size_t channel, const double rate) override;
    double getSampleRate(const int direction, const size_t channel) const override;
    std::vector<double> listSampleRates(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getSampleRateRange(const int direction, const size_t channel) const override;
    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    std::vector<double> listBandwidths(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

    // Time
    std::vector<std::string> listTimeSources() const override;
    std::string getTimeSource() const override;
    bool hasHardwareTime(const std::string &what = "") const override;
    long long getHardwareTime(const std::string &what = "") const override;

    // Sensors
    std::vector<std::string> listSensors(const int direction, const size_t channel) const override;
    SoapySDR::ArgInfo getSensorInfo(const int direction, const size_t channel, const std::string &key) const override;
    std::string readSensor(const int direction, const size_t channel, const std::string &key) const override;

    // Settings
    SoapySDR::ArgInfoList getSettingInfo() const override;
    void writeSetting(const std::string &key, const std::string &value) override;
    std::string readSetting(const std::string &key) const override;

private:
    // SCPI helpers
    void scpiSet(const std::string &cmd) const;
    std::string scpiQuery(const std::string &q) const;
    double scpiQueryNum(const std::string &q) const;
    void refreshState();
    void applyIfMode();
    bool usable(const eb200::BandwidthEntry &e) const;
    std::string antennaName(const std::string &socket) const;

    // Streaming
    struct Frame
    {
        std::vector<int32_t> iq; // interleaved, full scale 2^31
        size_t numSamples = 0;
        long long timeNs = 0;
        double sampleRate = 0;
        bool discontinuity = false;
    };
    void readerLoop();
    void handleTrace(const eb200::IfTrace &t);
    void stopReader();

    SoapySDR::Kwargs _args;
    std::string _host;
    int _scpiPort;
    int _dataPort;
    int _timeoutMs;
    std::unique_ptr<eb200::ScpiClient> _scpi;

    // Identity
    std::string _idn, _serial, _firmware, _model, _options;

    // Cached receiver state (mutable: refreshed by getters when needed)
    double _freqMin = 8e3, _freqMax = 3.6e9;
    double _mgcMin = -30, _mgcMax = 130;
    double _attMin = 0, _attMax = 40;
    bool _hasX14 = false;     // HF-only antenna socket (HF option)
    double _maxRate = 12.8e6; // highest I/Q rate offered (6.4 MS/s without jumbo frames)
    double _frequency = 0;
    double _bandwidth = 0;
    double _attenuation = 0;
    double _mgc = 0;
    bool _agc = true;
    std::string _ifMode = "LONG";    // requested: LONG or SHORT
    std::string _origIfMode = "OFF"; // restored on close

    // Stream state
    bool _streamSetup = false;
    std::string _format;
    size_t _numBuffers = 64;
    std::atomic<bool> _running{false};
    std::thread _reader;
    int _dataFd = -1;
    std::string _localIp;
    int _localPort = 0;

    std::mutex _qMutex;
    std::condition_variable _qCond;
    std::deque<Frame> _ready;
    std::vector<Frame> _free;
    Frame _current;
    bool _haveCurrent = false;
    size_t _currentOffset = 0;
    bool _overflow = false;
    std::string _readerError;

    // Last values seen in the stream
    mutable std::mutex _statMutex;
    eb200::FrameHeader _lastHeader;
    eb200::IfTrace _lastTrace; // header fields only (samples pointer not kept)
    bool _haveTrace = false;
    uint64_t _nextSampleCount = 0;
    bool _haveSampleCount = false;
    uint64_t _framesTotal = 0, _framesDropped = 0, _discontinuities = 0;
};

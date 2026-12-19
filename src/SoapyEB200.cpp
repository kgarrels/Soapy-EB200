#include "SoapyEB200.hpp"
#include "BandwidthTable.hpp"

#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>
#include <sstream>
#include <stdexcept>

using eb200::BANDWIDTH_TABLE;
using eb200::BANDWIDTH_TABLE_SIZE;

namespace {

std::string argOr(const SoapySDR::Kwargs &args, const std::string &key, const std::string &def)
{
    const auto it = args.find(key);
    return it == args.end() || it->second.empty() ? def : it->second;
}

std::string upper(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::toupper(c)); });
    return s;
}

std::vector<std::string> splitCsv(const std::string &s)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) out.push_back(item);
    return out;
}

std::string fmtHz(double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.0f", v);
    return buf;
}

bool truthy(const std::string &v)
{
    const std::string u = upper(v);
    return u == "1" || u == "TRUE" || u == "ON" || u == "YES";
}

// Values the receiver uses to mark "no valid measurement" (9.9E37 etc.)
bool isSpecialValue(double v) { return std::fabs(v) > 1e37; }

const eb200::BandwidthEntry *entryForBandwidth(double bw)
{
    const eb200::BandwidthEntry *best = &BANDWIDTH_TABLE[0];
    for (size_t i = 0; i < BANDWIDTH_TABLE_SIZE; i++)
        if (std::fabs(BANDWIDTH_TABLE[i].bandwidth - bw) < std::fabs(best->bandwidth - bw)) best = &BANDWIDTH_TABLE[i];
    return best;
}

} // namespace

/***********************************************************************
 * Construction
 **********************************************************************/
SoapyEB200::SoapyEB200(const SoapySDR::Kwargs &args) : _args(args)
{
    _host = argOr(args, "addr", argOr(args, "host", ""));
    if (_host.empty()) throw std::runtime_error("SoapyEB200: give the receiver address, e.g. addr=192.168.2.5");
    _scpiPort = std::atoi(argOr(args, "port", "5555").c_str());
    _dataPort = std::atoi(argOr(args, "data_port", std::to_string(_scpiPort + 10)).c_str());
    _timeoutMs = std::atoi(argOr(args, "timeout_ms", "3000").c_str());
    _ifMode = upper(argOr(args, "if_mode", "LONG"));
    if (_ifMode != "LONG" && _ifMode != "SHORT") throw std::runtime_error("SoapyEB200: if_mode must be LONG or SHORT");

    _scpi.reset(new eb200::ScpiClient(_host, _scpiPort, _timeoutMs));
    _scpi->write("*CLS");

    _idn = _scpi->query("*IDN?");
    const auto parts = splitCsv(_idn);
    _model = parts.size() > 1 ? parts[1] : "EB500";
    _serial = parts.size() > 2 ? parts[2] : "";
    _firmware = parts.size() > 3 ? parts[3] : "";
    _options = _scpi->query("*OPT?");
    // Socket X14 needs the HF option; ROUT:HF? MAX is 1 when it can be selected.
    try
    {
        const std::string r = _scpi->query("ROUT:HF? MAX");
        _hasX14 = r.find("(@1)") != std::string::npos;
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: cannot read the HF antenna inputs: %s", ex.what());
    }
    SoapySDR::logf(SOAPY_SDR_INFO, "SoapyEB200: connected to %s at %s:%d", _idn.c_str(), _host.c_str(), _scpiPort);

    _freqMin = scpiQueryNum("FREQ? MIN");
    _freqMax = scpiQueryNum("FREQ? MAX");
    _mgcMin = scpiQueryNum("GCON? MIN");
    _mgcMax = scpiQueryNum("GCON? MAX");
    _origIfMode = _scpi->query("SYST:IF:REM:MODE?");

    // 12.8 MS/s (8 and 10 MHz) needs jumbo frames; with a smaller MTU the
    // receiver sends no data at all, so that rate is not offered.
    try
    {
        const double mtu = scpiQueryNum("SYST:COMM:LAN:ACT:MTU?");
        if (mtu < 9000)
        {
            _maxRate = 6.4e6;
            SoapySDR::logf(SOAPY_SDR_INFO, "SoapyEB200: receiver MTU is %.0f, highest sample rate 6.4 MS/s "
                                           "(12.8 MS/s needs MTU 9000)", mtu);
        }
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: cannot read the receiver MTU: %s", ex.what());
    }

    // I/Q demodulation gives an IF centred on the tuned frequency.
    const std::string demod = upper(argOr(args, "demod", "IQ"));
    if (demod != "KEEP") scpiSet("DEM " + demod);

    refreshState();
}

SoapyEB200::~SoapyEB200()
{
    try
    {
        if (_running) deactivateStream(reinterpret_cast<SoapySDR::Stream *>(this));
        if (!_origIfMode.empty()) _scpi->write("SYST:IF:REM:MODE " + _origIfMode);
        _scpi->query("*OPC?"); // make sure the commands went out before closing
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: cleanup: %s", ex.what());
    }
}

/***********************************************************************
 * SCPI helpers
 **********************************************************************/
void SoapyEB200::scpiSet(const std::string &cmd) const
{
    const std::string err = _scpi->command(cmd);
    if (!err.empty())
    {
        SoapySDR::logf(SOAPY_SDR_ERROR, "SoapyEB200: '%s' failed: %s", cmd.c_str(), err.c_str());
        throw std::runtime_error("EB500 rejected '" + cmd + "': " + err);
    }
}

std::string SoapyEB200::scpiQuery(const std::string &q) const
{
    return _scpi->query(q);
}

double SoapyEB200::scpiQueryNum(const std::string &q) const
{
    const std::string r = _scpi->query(q);
    char *end = nullptr;
    const double v = std::strtod(r.c_str(), &end);
    if (end == r.c_str()) throw std::runtime_error("EB500 answered '" + r + "' to " + q);
    return v;
}

void SoapyEB200::refreshState()
{
    _frequency = scpiQueryNum("FREQ?");
    _bandwidth = scpiQueryNum("BAND?");
    _attenuation = scpiQueryNum("INP:ATT?");
    _mgc = scpiQueryNum("GCON?");
    _agc = upper(scpiQuery("GCON:MODE?")).rfind("AUTO", 0) == 0;
}

void SoapyEB200::applyIfMode()
{
    // Above 1 MHz bandwidth the receiver switches to SHORT by itself.
    scpiSet("SYST:IF:REM:MODE " + _ifMode);
}

/***********************************************************************
 * Identification
 **********************************************************************/
std::string SoapyEB200::getDriverKey() const { return "eb200"; }

std::string SoapyEB200::getHardwareKey() const { return _model; }

SoapySDR::Kwargs SoapyEB200::getHardwareInfo() const
{
    SoapySDR::Kwargs info;
    info["idn"] = _idn;
    info["serial"] = _serial;
    info["firmware"] = _firmware;
    info["options"] = _options;
    info["addr"] = _host;
    info["scpi_port"] = std::to_string(_scpiPort);
    info["data_port"] = std::to_string(_dataPort);
    std::lock_guard<std::mutex> lock(_statMutex);
    if (_haveTrace)
    {
        char v[16];
        std::snprintf(v, sizeof(v), "%u.%02x", _lastHeader.versionMajor, _lastHeader.versionMinor);
        info["eb200_protocol_version"] = v;
    }
    return info;
}

/***********************************************************************
 * Channels
 **********************************************************************/
size_t SoapyEB200::getNumChannels(const int direction) const
{
    return direction == SOAPY_SDR_RX ? 1 : 0;
}

SoapySDR::Kwargs SoapyEB200::getChannelInfo(const int, const size_t) const
{
    SoapySDR::Kwargs info;
    info["name"] = "Receiver";
    return info;
}

bool SoapyEB200::getFullDuplex(const int, const size_t) const { return false; }

/***********************************************************************
 * Antenna
 **********************************************************************/
// The antennas are the input sockets: X13 (HF/V/UHF) and X14 (HF only, needs
// the HF option). The V/UHF tuner always uses X13; ROUT:HF picks the socket for
// the HF tuner, which covers frequencies below the HF tuner limit. AUTO lets the
// receiver choose from its antenna setup table.
//
// Names carry the band: "X13 HF/V/UHF" and "X14 HF". setAntenna only looks at
// the first word, so "X13", "X14" and names saved by older versions work too.
std::string SoapyEB200::antennaName(const std::string &socket) const
{
    if (socket == "X13") return "X13 HF/V/UHF";
    if (socket == "X14") return "X14 HF";
    return socket;
}

std::vector<std::string> SoapyEB200::listAntennas(const int direction, const size_t) const
{
    if (direction != SOAPY_SDR_RX) return {};
    if (_hasX14) return {"AUTO", antennaName("X13"), antennaName("X14")};
    return {"AUTO", antennaName("X13")};
}

void SoapyEB200::setAntenna(const int direction, const size_t, const std::string &name)
{
    if (direction != SOAPY_SDR_RX) throw std::runtime_error("SoapyEB200: the EB500 has no TX antennas");
    const std::string n = upper(name.substr(0, name.find(' '))); // socket: first word of the name
    if (n == "AUTO")
    {
        scpiSet("ROUT:AUTO ON");
        return;
    }
    if (n != "X13" && !(n == "X14" && _hasX14))
        throw std::runtime_error("SoapyEB200: unknown antenna " + name);
    scpiSet(n == "X14" ? "ROUT:HF (@1)" : "ROUT:HF (@0)"); // also switches automatic control off
    if (n == "X14")
    {
        const double limit = scpiQueryNum("FREQ:RANG:HF?");
        if (scpiQueryNum("FREQ?") >= limit)
            SoapySDR::logf(SOAPY_SDR_INFO,
                           "SoapyEB200: X14 is used below %.3f MHz (HF tuner limit); at the current frequency "
                           "the V/UHF tuner receives from X13",
                           limit / 1e6);
    }
}

std::string SoapyEB200::getAntenna(const int, const size_t) const
{
    if (std::atoi(scpiQuery("ROUT:AUTO?").c_str()) != 0) return "AUTO";
    // Answer is a block like #14(@1)
    const std::string r = scpiQuery("ROUT:HF?");
    const auto pos = r.find("(@");
    return antennaName((pos != std::string::npos && r.compare(pos + 2, 1, "1") == 0) ? "X14" : "X13");
}

/***********************************************************************
 * Gain
 *  RF = attenuator max - attenuation (INP:ATT)
 *  IF = MGC max - MGC value (GCON); the MGC value is a level in dBuV,
 *       higher level = less gain
 **********************************************************************/
std::vector<std::string> SoapyEB200::listGains(const int, const size_t) const { return {"RF", "IF"}; }

bool SoapyEB200::hasGainMode(const int, const size_t) const { return true; }

void SoapyEB200::setGainMode(const int, const size_t, const bool automatic)
{
    scpiSet(automatic ? "GCON:MODE AUTO" : "GCON:MODE FIX");
    _agc = automatic;
}

bool SoapyEB200::getGainMode(const int, const size_t) const
{
    return upper(scpiQuery("GCON:MODE?")).rfind("AUTO", 0) == 0;
}

void SoapyEB200::setGain(const int, const size_t, const std::string &name, const double value)
{
    if (name == "RF")
    {
        const double att = std::clamp(std::round(_attMax - value), _attMin, _attMax);
        scpiSet("INP:ATT " + fmtHz(att));
        _attenuation = scpiQueryNum("INP:ATT?");
    }
    else if (name == "IF")
    {
        const double mgc = std::clamp(std::round(_mgcMax - value), _mgcMin, _mgcMax);
        scpiSet("GCON " + fmtHz(mgc));
        _mgc = scpiQueryNum("GCON?");
    }
    else
    {
        throw std::runtime_error("SoapyEB200: unknown gain element " + name);
    }
}

double SoapyEB200::getGain(const int, const size_t, const std::string &name) const
{
    if (name == "RF") return _attMax - scpiQueryNum("INP:ATT?");
    if (name == "IF") return _mgcMax - scpiQueryNum("GCON?");
    throw std::runtime_error("SoapyEB200: unknown gain element " + name);
}

SoapySDR::Range SoapyEB200::getGainRange(const int direction, const size_t channel, const std::string &name) const
{
    if (name == "RF") return SoapySDR::Range(0, _attMax - _attMin, 1);
    if (name == "IF") return SoapySDR::Range(0, _mgcMax - _mgcMin, 1);
    throw std::runtime_error("SoapyEB200: unknown gain element " + name);
}

/***********************************************************************
 * Frequency
 **********************************************************************/
void SoapyEB200::setFrequency(const int, const size_t, const std::string &name, const double frequency,
                              const SoapySDR::Kwargs &)
{
    if (name != "RF") throw std::runtime_error("SoapyEB200: unknown frequency element " + name);
    const double f = std::clamp(std::round(frequency), _freqMin, _freqMax);
    scpiSet("FREQ " + fmtHz(f));
    _frequency = f;
}

double SoapyEB200::getFrequency(const int, const size_t, const std::string &name) const
{
    if (name != "RF") throw std::runtime_error("SoapyEB200: unknown frequency element " + name);
    return scpiQueryNum("FREQ?");
}

std::vector<std::string> SoapyEB200::listFrequencies(const int, const size_t) const { return {"RF"}; }

SoapySDR::RangeList SoapyEB200::getFrequencyRange(const int, const size_t, const std::string &name) const
{
    if (name != "RF") throw std::runtime_error("SoapyEB200: unknown frequency element " + name);
    return {SoapySDR::Range(_freqMin, _freqMax, 1)};
}

/***********************************************************************
 * Sample rate and bandwidth
 * The I/Q rate is fixed by the demodulation bandwidth (manual table 6-45).
 **********************************************************************/
bool SoapyEB200::usable(const eb200::BandwidthEntry &e) const
{
    return e.sampleRate > 0 && e.sampleRate <= _maxRate;
}

void SoapyEB200::setSampleRate(const int, const size_t, const double rate)
{
    // Smallest usable rate >= requested (else the highest); the widest bandwidth with that rate.
    double chosenRate = 0, highest = 0;
    for (size_t i = 0; i < BANDWIDTH_TABLE_SIZE; i++)
    {
        if (!usable(BANDWIDTH_TABLE[i])) continue;
        const double r = BANDWIDTH_TABLE[i].sampleRate;
        highest = std::max(highest, r);
        if (r >= rate * 0.999 && (chosenRate == 0 || r < chosenRate)) chosenRate = r;
    }
    if (chosenRate == 0) chosenRate = highest;

    double bw = 0;
    for (size_t i = 0; i < BANDWIDTH_TABLE_SIZE; i++)
        if (BANDWIDTH_TABLE[i].sampleRate == chosenRate) bw = std::max(bw, BANDWIDTH_TABLE[i].bandwidth);

    if (std::fabs(chosenRate - rate) > 1)
        SoapySDR::logf(SOAPY_SDR_WARNING, "SoapyEB200: %.0f S/s not available, using %.0f S/s", rate, chosenRate);
    scpiSet("BAND " + fmtHz(bw));
    _bandwidth = scpiQueryNum("BAND?");
}

double SoapyEB200::getSampleRate(const int, const size_t) const
{
    {
        std::lock_guard<std::mutex> lock(_statMutex);
        if (_running && _haveTrace && std::fabs(_lastTrace.bandwidth - _bandwidth) < 1)
            return _lastTrace.exactSampleRate();
    }
    return entryForBandwidth(scpiQueryNum("BAND?"))->sampleRate;
}

std::vector<double> SoapyEB200::listSampleRates(const int, const size_t) const
{
    std::set<double> rates;
    for (size_t i = 0; i < BANDWIDTH_TABLE_SIZE; i++)
        if (usable(BANDWIDTH_TABLE[i])) rates.insert(BANDWIDTH_TABLE[i].sampleRate);
    return std::vector<double>(rates.begin(), rates.end());
}

SoapySDR::RangeList SoapyEB200::getSampleRateRange(const int direction, const size_t channel) const
{
    SoapySDR::RangeList out;
    for (double r : listSampleRates(direction, channel)) out.push_back(SoapySDR::Range(r, r));
    return out;
}

// The bandwidth is chosen among those that keep the current sample rate, so a
// bandwidth request never changes the rate the application set (gqrx, for
// example, sets the rate first and then asks for a bandwidth of 30 MHz).
void SoapyEB200::setBandwidth(const int direction, const size_t channel, const double bw)
{
    if (bw <= 0) return; // 0 = automatic: keep what setSampleRate chose
    const std::vector<double> choices = listBandwidths(direction, channel);
    if (choices.empty()) return;
    double chosen = choices.back();
    for (double b : choices)
        if (b >= bw * 0.999) { chosen = b; break; }
    if (std::fabs(chosen - bw) > 1)
        SoapySDR::logf(SOAPY_SDR_INFO, "SoapyEB200: bandwidth %.0f Hz requested, using %.0f Hz (sample rate stays %.0f S/s)",
                       bw, chosen, entryForBandwidth(chosen)->sampleRate);
    scpiSet("BAND " + fmtHz(chosen));
    _bandwidth = scpiQueryNum("BAND?");
}

double SoapyEB200::getBandwidth(const int, const size_t) const
{
    return scpiQueryNum("BAND?");
}

// Bandwidths available at the current sample rate
std::vector<double> SoapyEB200::listBandwidths(const int, const size_t) const
{
    const double rate = entryForBandwidth(scpiQueryNum("BAND?"))->sampleRate;
    std::vector<double> out;
    for (size_t i = 0; i < BANDWIDTH_TABLE_SIZE; i++)
        if (usable(BANDWIDTH_TABLE[i]) && BANDWIDTH_TABLE[i].sampleRate == rate) out.push_back(BANDWIDTH_TABLE[i].bandwidth);
    return out;
}

SoapySDR::RangeList SoapyEB200::getBandwidthRange(const int direction, const size_t channel) const
{
    SoapySDR::RangeList out;
    for (double b : listBandwidths(direction, channel)) out.push_back(SoapySDR::Range(b, b));
    return out;
}

/***********************************************************************
 * Time: receiver clock, taken from the IF stream
 **********************************************************************/
std::vector<std::string> SoapyEB200::listTimeSources() const { return {"receiver"}; }

std::string SoapyEB200::getTimeSource() const { return "receiver"; }

bool SoapyEB200::hasHardwareTime(const std::string &what) const { return what.empty(); }

long long SoapyEB200::getHardwareTime(const std::string &) const
{
    std::lock_guard<std::mutex> lock(_statMutex);
    if (!_haveTrace) return 0;
    const double rate = _lastTrace.exactSampleRate();
    return _lastTrace.firstSampleTimeNs() + (rate > 0 ? (long long)(_lastTrace.numSamples * 1e9 / rate) : 0);
}

/***********************************************************************
 * Sensors
 **********************************************************************/
std::vector<std::string> SoapyEB200::listSensors(const int, const size_t) const
{
    return {"level", "rx_gain", "rx_attenuation", "signal_valid", "stream_stats"};
}

SoapySDR::ArgInfo SoapyEB200::getSensorInfo(const int, const size_t, const std::string &key) const
{
    SoapySDR::ArgInfo info;
    info.key = key;
    if (key == "level")
    {
        info.name = "Signal level";
        info.units = "dBuV";
        info.type = SoapySDR::ArgInfo::FLOAT;
        info.description = "Level measured by the receiver (SENS:DATA? \"VOLT:AC\"); empty if no valid value";
    }
    else if (key == "rx_gain")
    {
        info.name = "Receiver gain";
        info.units = "dB";
        info.type = SoapySDR::ArgInfo::FLOAT;
        info.description = "Gain from antenna to I/Q, from the IF stream header (only while streaming)";
    }
    else if (key == "rx_attenuation")
    {
        info.name = "Receiver attenuation";
        info.type = SoapySDR::ArgInfo::INT;
        info.description = "RxAttenuation from the IF stream header (only while streaming)";
    }
    else if (key == "signal_valid")
    {
        info.name = "Signal valid";
        info.type = SoapySDR::ArgInfo::BOOL;
        info.description = "SignalValid flag from the IF stream header";
    }
    else if (key == "stream_stats")
    {
        info.name = "Stream statistics";
        info.type = SoapySDR::ArgInfo::STRING;
        info.description = "Frames received, frames dropped on the host, sample-count gaps";
    }
    else
    {
        throw std::runtime_error("SoapyEB200: unknown sensor " + key);
    }
    return info;
}

std::string SoapyEB200::readSensor(const int, const size_t, const std::string &key) const
{
    if (key == "level")
    {
        const std::string r = scpiQuery("SENS:DATA? \"VOLT:AC\"");
        const double v = std::strtod(r.c_str(), nullptr);
        return isSpecialValue(v) ? "" : r;
    }
    std::lock_guard<std::mutex> lock(_statMutex);
    if (key == "stream_stats")
    {
        std::ostringstream ss;
        ss << "frames=" << _framesTotal << " dropped=" << _framesDropped << " gaps=" << _discontinuities;
        return ss.str();
    }
    if (!_haveTrace) return "";
    if (key == "rx_gain") return std::to_string(_lastTrace.rxGainTenthDb / 10.0);
    if (key == "rx_attenuation") return std::to_string(_lastTrace.rxAttenuation);
    if (key == "signal_valid") return (_lastTrace.flags & 1) ? "true" : "false";
    throw std::runtime_error("SoapyEB200: unknown sensor " + key);
}

/***********************************************************************
 * Settings
 **********************************************************************/
SoapySDR::ArgInfoList SoapyEB200::getSettingInfo() const
{
    SoapySDR::ArgInfoList list;
    {
        SoapySDR::ArgInfo a;
        a.key = "demod";
        a.name = "Demodulation";
        a.type = SoapySDR::ArgInfo::STRING;
        a.value = "IQ";
        a.description = "Receiver demodulation mode (DEM). IQ gives an I/Q stream centred on the tuned frequency.";
        a.options = {"IQ", "FM", "AM", "PULS", "PM", "ISB", "CW", "USB", "LSB"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "if_mode";
        a.name = "I/Q sample size";
        a.type = SoapySDR::ArgInfo::STRING;
        a.value = "LONG";
        a.description = "LONG = 32-bit, SHORT = 16-bit I/Q. Above 1 MHz bandwidth the receiver always sends SHORT.";
        a.options = {"LONG", "SHORT"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "att_mode";
        a.name = "Attenuation mode";
        a.type = SoapySDR::ArgInfo::STRING;
        a.value = "NORM";
        a.description = "NORM = normal reception, LOWD = low distortion (many strong signals)";
        a.options = {"NORM", "LOWD"};
        a.optionNames = {"Normal", "Low distortion"};
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "att_auto";
        a.name = "Automatic attenuation";
        a.type = SoapySDR::ArgInfo::BOOL;
        a.value = "true";
        a.description = "Couple the RF attenuator to the input level (INP:ATT:AUTO). Setting the RF gain turns this off.";
        list.push_back(a);
    }
    {
        SoapySDR::ArgInfo a;
        a.key = "agc_time";
        a.name = "AGC time";
        a.type = SoapySDR::ArgInfo::STRING;
        a.value = "DEF";
        a.description = "Gain control time constant (GCON:AUTO:TIME)";
        a.options = {"SLOW", "DEF", "FAST"};
        list.push_back(a);
    }
    return list;
}

void SoapyEB200::writeSetting(const std::string &key, const std::string &value)
{
    const std::string v = upper(value);
    if (key == "demod") scpiSet("DEM " + v);
    else if (key == "if_mode")
    {
        if (v != "LONG" && v != "SHORT") throw std::runtime_error("SoapyEB200: if_mode must be LONG or SHORT");
        _ifMode = v;
        if (_running) applyIfMode();
    }
    else if (key == "att_mode") scpiSet("INP:ATT:MODE " + v);
    else if (key == "att_auto") scpiSet(std::string("INP:ATT:AUTO ") + (truthy(v) ? "ON" : "OFF"));
    else if (key == "agc_time") scpiSet("GCON:AUTO:TIME " + v);
    else throw std::runtime_error("SoapyEB200: unknown setting " + key);
}

std::string SoapyEB200::readSetting(const std::string &key) const
{
    if (key == "demod") return scpiQuery("DEM?");
    if (key == "if_mode") return _ifMode;
    if (key == "att_mode") return scpiQuery("INP:ATT:MODE?");
    if (key == "att_auto") return std::atoi(scpiQuery("INP:ATT:AUTO?").c_str()) ? "true" : "false";
    if (key == "agc_time") return scpiQuery("GCON:AUTO:TIME?");
    throw std::runtime_error("SoapyEB200: unknown setting " + key);
}

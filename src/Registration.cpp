#include "ScpiClient.hpp"
#include "SoapyEB200.hpp"

#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Registry.hpp>

#include <cstdlib>
#include <sstream>

// No broadcast discovery: the receiver is found from addr=<ip> only.
static SoapySDR::KwargsList findEB200(const SoapySDR::Kwargs &args)
{
    SoapySDR::KwargsList results;
    const auto drv = args.find("driver");
    if (drv != args.end() && drv->second != "eb200") return results;

    auto addr = args.find("addr");
    if (addr == args.end()) addr = args.find("host");
    if (addr == args.end() || addr->second.empty()) return results;

    const auto portIt = args.find("port");
    const int port = portIt != args.end() ? std::atoi(portIt->second.c_str()) : 5555;
    try
    {
        eb200::ScpiClient scpi(addr->second, port, 1500);
        const std::string idn = scpi.query("*IDN?");
        if (idn.find("ROHDE") == std::string::npos && idn.find("EB") == std::string::npos) return results;

        std::vector<std::string> parts;
        std::stringstream ss(idn);
        std::string item;
        while (std::getline(ss, item, ',')) parts.push_back(item);

        SoapySDR::Kwargs dev = args;
        dev["driver"] = "eb200";
        dev["addr"] = addr->second;
        if (parts.size() > 2) dev["serial"] = parts[2];
        dev["label"] = "R&S " + (parts.size() > 1 ? parts[1] : std::string("EB500")) +
                       (parts.size() > 2 ? " " + parts[2] : "") + " @ " + addr->second;
        results.push_back(dev);
    }
    catch (const std::exception &ex)
    {
        SoapySDR::logf(SOAPY_SDR_DEBUG, "SoapyEB200: no receiver at %s:%d: %s", addr->second.c_str(), port, ex.what());
    }
    return results;
}

static SoapySDR::Device *makeEB200(const SoapySDR::Kwargs &args)
{
    return new SoapyEB200(args);
}

static SoapySDR::Registry registerEB200("eb200", &findEB200, &makeEB200, SOAPY_SDR_ABI_VERSION);

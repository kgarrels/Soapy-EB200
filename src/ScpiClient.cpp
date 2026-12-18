#include "ScpiClient.hpp"
#include "Net.hpp"

#include <cerrno>
#include <cstdlib>
#include <stdexcept>
#include <sys/socket.h>

namespace eb200 {

ScpiClient::ScpiClient(const std::string &host, int port, int timeoutMs)
    : _host(host)
{
    _fd = tcpConnect(host, port, timeoutMs);
    setRecvTimeout(_fd, timeoutMs);
}

ScpiClient::~ScpiClient()
{
    closeSocket(_fd);
}

void ScpiClient::sendLine(const std::string &line)
{
    if (_fd < 0) throw std::runtime_error("SCPI connection is closed");
    const std::string out = line + "\n";
    sendAll(_fd, out.data(), out.size());
}

std::string ScpiClient::readLine()
{
    for (;;)
    {
        const auto pos = _rx.find('\n');
        if (pos != std::string::npos)
        {
            std::string line = _rx.substr(0, pos);
            _rx.erase(0, pos + 1);
            while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
            return line;
        }
        char buf[4096];
        const ssize_t n = ::recv(_fd, buf, sizeof(buf), 0);
        if (n > 0) { _rx.append(buf, size_t(n)); continue; }
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            throw std::runtime_error("SCPI reply timed out from " + _host);
        throw std::runtime_error("SCPI connection closed by " + _host);
    }
}

void ScpiClient::write(const std::string &cmd)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    sendLine(cmd);
}

std::string ScpiClient::query(const std::string &q)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    _rx.clear(); // drop anything stale before a new query
    sendLine(q);
    return readLine();
}

std::string ScpiClient::command(const std::string &cmd)
{
    std::lock_guard<std::recursive_mutex> lock(_mutex);
    sendLine(cmd);
    const std::string err = query("SYST:ERR?");
    if (scpiErrorCode(err) == 0) return "";
    return err;
}

int scpiErrorCode(const std::string &reply)
{
    return std::atoi(reply.c_str());
}

} // namespace eb200

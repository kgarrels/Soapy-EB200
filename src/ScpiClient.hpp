// Line-based SCPI client for the EB500 control port (TCP 5555).
#pragma once

#include <mutex>
#include <string>

namespace eb200 {

class ScpiClient
{
public:
    ScpiClient(const std::string &host, int port, int timeoutMs);
    ~ScpiClient();

    ScpiClient(const ScpiClient &) = delete;
    ScpiClient &operator=(const ScpiClient &) = delete;

    // Sends a command without reading anything back.
    void write(const std::string &cmd);

    // Sends a query and returns its one-line answer (without the line end).
    std::string query(const std::string &q);

    // Sends a command, then reads the error queue with SYST:ERR?.
    // Returns an empty string on success, else the receiver's error text.
    std::string command(const std::string &cmd);

    const std::string &host() const { return _host; }

private:
    void sendLine(const std::string &line);
    std::string readLine();

    std::string _host;
    int _fd = -1;
    std::string _rx;
    std::recursive_mutex _mutex;
};

// Parses an SCPI error reply such as `-221,"Settings conflict"`.
// Returns 0 for `0,"No error"`.
int scpiErrorCode(const std::string &reply);

} // namespace eb200

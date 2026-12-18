// Small POSIX TCP helpers used by the SCPI client and the data stream.
#pragma once

#include <cstddef>
#include <string>

namespace eb200 {

// Connects to host:port with a timeout. rcvBufBytes > 0 sets SO_RCVBUF before
// connecting (the manual asks for this for real-time I/Q streams).
// Returns the socket, or throws std::runtime_error.
int tcpConnect(const std::string &host, int port, int timeoutMs, int rcvBufBytes = 0);

// Sets the receive timeout used by blocking recv() calls.
void setRecvTimeout(int fd, int timeoutMs);

// Local address and port of a connected socket.
void localEndpoint(int fd, std::string &ip, int &port);

// Sends all bytes or throws.
void sendAll(int fd, const void *data, size_t len);

void closeSocket(int &fd);

} // namespace eb200

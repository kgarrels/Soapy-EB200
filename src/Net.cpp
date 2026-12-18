#include "Net.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>

namespace eb200 {

static std::string errnoText(const std::string &what)
{
    return what + ": " + std::strerror(errno);
}

int tcpConnect(const std::string &host, int port, int timeoutMs, int rcvBufBytes)
{
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo *res = nullptr;
    const std::string portStr = std::to_string(port);
    const int rc = getaddrinfo(host.c_str(), portStr.c_str(), &hints, &res);
    if (rc != 0) throw std::runtime_error("cannot resolve " + host + ": " + gai_strerror(rc));

    std::string lastErr = "no address";
    for (addrinfo *ai = res; ai != nullptr; ai = ai->ai_next)
    {
        int fd = ::socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) { lastErr = errnoText("socket"); continue; }

#ifdef SO_NOSIGPIPE
        int one = 1;
        setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
        if (rcvBufBytes > 0)
            setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvBufBytes, sizeof(rcvBufBytes));
        int nodelay = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        const int flags = fcntl(fd, F_GETFL, 0);
        fcntl(fd, F_SETFL, flags | O_NONBLOCK);
        int r = ::connect(fd, ai->ai_addr, ai->ai_addrlen);
        if (r < 0 && errno == EINPROGRESS)
        {
            pollfd pfd{fd, POLLOUT, 0};
            r = ::poll(&pfd, 1, timeoutMs);
            if (r == 0) { errno = ETIMEDOUT; r = -1; }
            else if (r > 0)
            {
                int soErr = 0;
                socklen_t len = sizeof(soErr);
                getsockopt(fd, SOL_SOCKET, SO_ERROR, &soErr, &len);
                if (soErr != 0) { errno = soErr; r = -1; }
                else r = 0;
            }
        }
        if (r == 0)
        {
            fcntl(fd, F_SETFL, flags);
            freeaddrinfo(res);
            return fd;
        }
        lastErr = errnoText("connect to " + host + ":" + portStr);
        ::close(fd);
    }
    freeaddrinfo(res);
    throw std::runtime_error(lastErr);
}

void setRecvTimeout(int fd, int timeoutMs)
{
    timeval tv{};
    tv.tv_sec = timeoutMs / 1000;
    tv.tv_usec = (timeoutMs % 1000) * 1000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

void localEndpoint(int fd, std::string &ip, int &port)
{
    sockaddr_in addr{};
    socklen_t len = sizeof(addr);
    if (getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len) != 0)
        throw std::runtime_error(errnoText("getsockname"));
    char buf[INET_ADDRSTRLEN] = {};
    inet_ntop(AF_INET, &addr.sin_addr, buf, sizeof(buf));
    ip = buf;
    port = ntohs(addr.sin_port);
}

void sendAll(int fd, const void *data, size_t len)
{
    const char *p = static_cast<const char *>(data);
    while (len > 0)
    {
#ifdef MSG_NOSIGNAL
        const ssize_t n = ::send(fd, p, len, MSG_NOSIGNAL);
#else
        const ssize_t n = ::send(fd, p, len, 0);
#endif
        if (n < 0)
        {
            if (errno == EINTR) continue;
            throw std::runtime_error(errnoText("send"));
        }
        p += n;
        len -= size_t(n);
    }
}

void closeSocket(int &fd)
{
    if (fd >= 0)
    {
        ::shutdown(fd, SHUT_RDWR);
        ::close(fd);
    }
    fd = -1;
}

} // namespace eb200

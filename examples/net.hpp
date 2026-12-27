#pragma once
// Minimal cross-platform (POSIX + Winsock) byte link for the example programs.
//
//   udp:14550                listen on a UDP port and reply to whoever talks to us (SITL, MAVProxy, radios)
//   udpout:127.0.0.1:14550   send to a remote UDP endpoint first
//   tcp:127.0.0.1:5760       TCP client (ArduPilot SITL's native serial0)
//
// The library itself has no networking code: transports belong to the application (a Qt ground
// station uses QUdpSocket / QTcpSocket / QSerialPort and feeds the same Pipeline).

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace net {

#ifdef _WIN32
using socket_t = SOCKET;
inline constexpr socket_t kInvalid = INVALID_SOCKET;
inline void close_socket(socket_t s) { closesocket(s); }
inline void platform_init() {
    static bool done = false;
    if (!done) {
        WSADATA wsa;
        WSAStartup(MAKEWORD(2, 2), &wsa);
        done = true;
    }
}
#else
using socket_t = int;
inline constexpr socket_t kInvalid = -1;
inline void close_socket(socket_t s) { ::close(s); }
inline void platform_init() {}
#endif

class Link {
public:
    Link() = default;
    ~Link() { close(); }
    Link(const Link&) = delete;
    Link& operator=(const Link&) = delete;

    /// Opens a link from a spec string (see the top of this file). Returns false on failure.
    bool open(const std::string& spec) {
        platform_init();
        close();
        const std::size_t colon = spec.find(':');
        if (colon == std::string::npos) return fail("expected udp:PORT, udpout:HOST:PORT or tcp:HOST:PORT");
        const std::string kind = spec.substr(0, colon);
        const std::string rest = spec.substr(colon + 1);
        if (kind == "udp") {
            const int port = std::atoi(rest.c_str());
            sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
            if (sock_ == kInvalid) return fail("socket() failed");
            int yes = 1;
            ::setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof(yes));
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
            addr.sin_port = htons(static_cast<std::uint16_t>(port));
            if (::bind(sock_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) return fail("bind() failed (port in use?)");
            datagram_ = true;
            return true;
        }
        const std::size_t c2 = rest.rfind(':');
        if (c2 == std::string::npos) return fail("expected HOST:PORT");
        const std::string host = rest.substr(0, c2);
        const std::string port = rest.substr(c2 + 1);
        const bool udp = (kind == "udpout");
        if (!udp && kind != "tcp") return fail("unknown link type");
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = udp ? SOCK_DGRAM : SOCK_STREAM;
        addrinfo* res = nullptr;
        if (::getaddrinfo(host.c_str(), port.c_str(), &hints, &res) != 0 || res == nullptr) return fail("cannot resolve host");
        sock_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
        if (sock_ == kInvalid) {
            ::freeaddrinfo(res);
            return fail("socket() failed");
        }
        if (udp) {
            std::memcpy(&peer_, res->ai_addr, sizeof(sockaddr_in));
            have_peer_ = true;
            datagram_ = true;
        } else {
            if (::connect(sock_, res->ai_addr, static_cast<int>(res->ai_addrlen)) != 0) {
                ::freeaddrinfo(res);
                return fail("connect() failed (is the autopilot listening?)");
            }
            int yes = 1;  // telemetry and commands are tiny and latency sensitive: disable Nagle
            ::setsockopt(sock_, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&yes), sizeof(yes));
        }
        ::freeaddrinfo(res);
        return true;
    }

    /// Waits up to timeout_ms for data. Returns the number of bytes read, 0 on timeout, -1 when
    /// the link is closed or broken.
    int read(std::uint8_t* buf, std::size_t capacity, int timeout_ms) {
        if (sock_ == kInvalid) return -1;
        fd_set set;
        FD_ZERO(&set);
        FD_SET(sock_, &set);
        timeval tv;
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;
        const int ready = ::select(static_cast<int>(sock_) + 1, &set, nullptr, nullptr, &tv);
        if (ready == 0) return 0;
        if (ready < 0) return -1;
        if (datagram_) {
            sockaddr_in from{};
#ifdef _WIN32
            int from_len = sizeof(from);
#else
            socklen_t from_len = sizeof(from);
#endif
            const auto n = ::recvfrom(sock_, reinterpret_cast<char*>(buf), static_cast<int>(capacity), 0,
                                      reinterpret_cast<sockaddr*>(&from), &from_len);
            if (n < 0) return 0;  // e.g. ICMP port unreachable surfaced on a UDP socket: not fatal
            peer_ = from;  // reply to the most recent sender
            have_peer_ = true;
            return static_cast<int>(n);
        }
        const auto n = ::recv(sock_, reinterpret_cast<char*>(buf), static_cast<int>(capacity), 0);
        if (n <= 0) return -1;  // orderly shutdown or error
        return static_cast<int>(n);
    }

    bool write(const std::uint8_t* data, std::size_t n) {
        if (sock_ == kInvalid) return false;
        if (datagram_) {
            if (!have_peer_) return false;  // nobody has talked to us yet
            return ::sendto(sock_, reinterpret_cast<const char*>(data), static_cast<int>(n), 0,
                            reinterpret_cast<const sockaddr*>(&peer_), sizeof(peer_)) == static_cast<long>(n);
        }
        std::size_t sent = 0;
        while (sent < n) {
            const auto k = ::send(sock_, reinterpret_cast<const char*>(data + sent), static_cast<int>(n - sent), 0);
            if (k <= 0) return false;
            sent += static_cast<std::size_t>(k);
        }
        return true;
    }

    template <typename Bytes>
    bool write(const Bytes& bytes) {
        return write(bytes.data(), bytes.size());
    }

    void close() {
        if (sock_ != kInvalid) {
            close_socket(sock_);
            sock_ = kInvalid;
        }
        have_peer_ = false;
        datagram_ = false;
    }

    bool is_open() const noexcept { return sock_ != kInvalid; }
    const std::string& error() const noexcept { return error_; }

private:
    bool fail(const char* why) {
        error_ = why;
        close();
        return false;
    }

    socket_t sock_ = kInvalid;
    bool datagram_ = false;
    bool have_peer_ = false;
    sockaddr_in peer_{};
    std::string error_;
};

}  // namespace net

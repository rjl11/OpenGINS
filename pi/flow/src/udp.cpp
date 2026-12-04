#include "udp.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace flow {

std::string UdpPeer::str() const
{
    char b[24];
    std::snprintf(b, sizeof b, "%u.%u.%u.%u:%u", ip >> 24, (ip >> 16) & 255u, (ip >> 8) & 255u, ip & 255u,
                  static_cast<unsigned>(port));
    return b;
}

static UdpPeer peer_of(uint64_t key)
{
    UdpPeer p;
    p.ip = static_cast<uint32_t>(key >> 16);
    p.port = static_cast<uint16_t>(key & 0xFFFFu);
    return p;
}

static sockaddr_in sa_of(const UdpPeer& p)
{
    sockaddr_in sa{};
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(p.ip);
    sa.sin_port = htons(p.port);
    return sa;
}

UdpSender::~UdpSender()
{
    if (fd_ >= 0) ::close(fd_);
}

void UdpSender::open(const std::string& dest, uint16_t default_port)
{
    std::string host = dest;
    std::string port = std::to_string(default_port);
    const size_t colon = dest.rfind(':');
    if (colon != std::string::npos) {
        host = dest.substr(0, colon);
        port = dest.substr(colon + 1);
    }
    const int one = 1;
    if (host == "auto") {
        auto_ = true;
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) throw std::runtime_error(std::string("udp: socket: ") + std::strerror(errno));
        ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        ::setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof one);  // receive times for the clock sync
        sockaddr_in sa{};
        sa.sin_family = AF_INET;
        sa.sin_addr.s_addr = htonl(INADDR_ANY);  // the beacon is a broadcast: every interface
        sa.sin_port = htons(static_cast<uint16_t>(std::stoi(port)));
        if (::bind(fd_, reinterpret_cast<const sockaddr*>(&sa), sizeof sa) != 0)
            throw std::runtime_error("udp: bind port " + port + ": " + std::strerror(errno));
        return;
    }
    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo* res = nullptr;
    const int rc = ::getaddrinfo(host.c_str(), port.c_str(), &hints, &res);
    if (rc != 0) throw std::runtime_error("udp: " + dest + ": " + ::gai_strerror(rc));
    fd_ = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd_ < 0) {
        ::freeaddrinfo(res);
        throw std::runtime_error(std::string("udp: socket: ") + std::strerror(errno));
    }
    ::setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof one);
    ::setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &one, sizeof one);  // receive times for the clock sync
    // connect() fixes the destination, so send() needs no address.
    const int c = ::connect(fd_, res->ai_addr, res->ai_addrlen);
    ::freeaddrinfo(res);
    if (c != 0) throw std::runtime_error("udp: connect " + dest + ": " + std::strerror(errno));
}

bool UdpSender::send(const uint8_t* p, size_t n)
{
    if (!auto_) {
        // An ICMP port-unreachable from an earlier datagram shows as an
        // error here; the next send goes out regardless.
        return ::send(fd_, p, n, 0) == static_cast<ssize_t>(n);
    }
    const uint64_t k = peer_.load();
    if (k == 0) return false;  // no beacon yet
    return send_to(peer_of(k), p, n);
}

bool UdpSender::send_to(const UdpPeer& to, const uint8_t* p, size_t n)
{
    if (!auto_) return ::send(fd_, p, n, 0) == static_cast<ssize_t>(n);
    const sockaddr_in sa = sa_of(to);
    return ::sendto(fd_, p, n, 0, reinterpret_cast<const sockaddr*>(&sa), sizeof sa) == static_cast<ssize_t>(n);
}

PeerPick::Result UdpSender::offer_peer(const UdpPeer& from, int64_t now_ns)
{
    if (!auto_) return PeerPick::Result::Same;
    const PeerPick::Result r = pick_.offer(from.key(), now_ns);
    if (r == PeerPick::Result::New) peer_.store(from.key());  // never 0: a sender has a port
    return r;
}

UdpPeer UdpSender::peer() const { return peer_of(peer_.load()); }

static int64_t ns_of(const timespec& t) { return static_cast<int64_t>(t.tv_sec) * 1000000000 + t.tv_nsec; }

long UdpSender::recv(uint8_t* p, size_t cap, int timeout_ms, int64_t* rx_mono_ns, UdpPeer* from)
{
    pollfd pfd{fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, timeout_ms);
    if (r <= 0) return r == 0 || errno == EINTR ? 0 : -1;
    iovec       iov{p, cap};
    alignas(cmsghdr) char ctl[CMSG_SPACE(sizeof(timespec))];
    sockaddr_in src{};
    msghdr      mh{};
    mh.msg_name = &src;
    mh.msg_namelen = sizeof src;
    mh.msg_iov = &iov;
    mh.msg_iovlen = 1;
    mh.msg_control = ctl;
    mh.msg_controllen = sizeof ctl;
    const ssize_t n = ::recvmsg(fd_, &mh, 0);
    if (n < 0) return errno == ECONNREFUSED || errno == EINTR ? 0 : -1;
    if (from) {
        from->ip = ntohl(src.sin_addr.s_addr);
        from->port = ntohs(src.sin_port);
    }
    if (rx_mono_ns) {
        *rx_mono_ns = 0;
        for (cmsghdr* c = CMSG_FIRSTHDR(&mh); c; c = CMSG_NXTHDR(&mh, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS) {
                timespec k{}, rt{}, mono{};
                std::memcpy(&k, CMSG_DATA(c), sizeof k);
                ::clock_gettime(CLOCK_REALTIME, &rt);
                ::clock_gettime(CLOCK_MONOTONIC, &mono);
                const int64_t ago = ns_of(rt) - ns_of(k);  // kernel receive to now
                // An NTP step of the realtime clock in between would show as
                // a negative or absurd age: then use the time now.
                *rx_mono_ns = ns_of(mono) - (ago >= 0 && ago < 1000000000 ? ago : 0);
            }
        }
    }
    return n;
}

}  // namespace flow

// UDP link to the Pico (front camera unit, plans/front-camera-unit.md): one
// flow_link frame per datagram, and the Pico's clock sync requests and
// settings coming back on the same socket. Over the Pico's W5500 or its
// Wi-Fi.
//
// Two ways to find the Pico:
//  - "HOST[:PORT]": a fixed address (or name); the socket is connected to
//    it, from a port the kernel picks.
//  - "auto[:PORT]": the socket listens on PORT (5800) on every interface,
//    and the Pico is whoever sends its beacon there (the unit settings,
//    broadcast once a second while the Pico has no unit; PeerPick in
//    peer_pick.hpp). Works on a DHCP network, where neither side knows the
//    other's address, and follows the Pico to a new address. Nothing is
//    sent until a beacon came.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

#include "peer_pick.hpp"

namespace flow {

// An IPv4 address and port, both in host byte order.
struct UdpPeer {
    uint32_t ip = 0;
    uint16_t port = 0;
    uint64_t key() const { return (static_cast<uint64_t>(ip) << 16) | port; }
    std::string str() const;
};

class UdpSender {
public:
    UdpSender() = default;
    ~UdpSender();
    UdpSender(const UdpSender&) = delete;
    UdpSender& operator=(const UdpSender&) = delete;

    // "HOST", "HOST:PORT", "auto" or "auto:PORT"; default_port when no port
    // is given. Throws std::runtime_error on failure.
    void open(const std::string& dest, uint16_t default_port);
    bool is_auto() const { return auto_; }

    // One datagram to the Pico; false on an error, or in auto mode while no
    // Pico is known yet (has_peer() tells which). Safe to call from two
    // threads (one datagram is one syscall).
    bool send(const uint8_t* p, size_t n);
    // One datagram to this sender (a reply).
    bool send_to(const UdpPeer& to, const uint8_t* p, size_t n);

    // Waits up to timeout_ms for a datagram; returns its length, 0 on a
    // timeout or a refused port, -1 on another error.
    // rx_mono_ns, if not null, gets the kernel's receive time on
    // CLOCK_MONOTONIC (from SO_TIMESTAMPNS, which is CLOCK_REALTIME,
    // moved over by the two clocks' difference read right after), so the
    // wake-up delay of the calling thread is not in it; 0 if the kernel
    // gave none. from, if not null, gets the sender.
    // After -1, poll() returns at once: the caller waits before trying again.
    long recv(uint8_t* p, size_t cap, int timeout_ms, int64_t* rx_mono_ns = nullptr, UdpPeer* from = nullptr);

    // A Pico -> unit message came from this sender at now_ns. Fixed address:
    // always Same. Auto: PeerPick's choice; New makes it the destination of
    // send(). From the receiving thread only.
    PeerPick::Result offer_peer(const UdpPeer& from, int64_t now_ns);

    // The Pico, if known (auto: since its first beacon).
    bool has_peer() const { return peer_.load() != 0; }
    UdpPeer peer() const;

private:
    int                   fd_ = -1;
    bool                  auto_ = false;
    std::atomic<uint64_t> peer_{0};  // UdpPeer::key(), 0 = none; auto only
    PeerPick              pick_;
};

}  // namespace flow

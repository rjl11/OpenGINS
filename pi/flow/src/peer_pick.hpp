// Which Pico the front camera unit talks to with --udp auto: the sender of
// the Pico's beacon (FLOW_MSG_UNIT_CFG to the subnet broadcast, once a
// second while it has no unit) or of any Pico -> unit message. The first
// one is taken; another is ignored while the current one still sends, and
// taken once the current one has been silent for gone_ns (the Pico
// rebooted with a new DHCP address, or the unit moved to another network).
// The Pico side does the same (firmware/core/front_link.h). No sockets, so
// it is host-tested in tests/test_flow.cpp.
#pragma once

#include <cstdint>

namespace flow {

class PeerPick {
public:
    static constexpr int64_t kGoneNs = 5'000'000'000;  // FRONT_LINK_GONE_US on the Pico

    enum class Result { Other, Same, New };

    // key: the sender (address and port, any packing); now_ns: its arrival.
    Result offer(uint64_t key, int64_t now_ns, int64_t gone_ns = kGoneNs)
    {
        if (have_ && key == key_) {
            last_ns_ = now_ns;
            return Result::Same;
        }
        if (have_ && now_ns - last_ns_ <= gone_ns) return Result::Other;
        key_ = key;
        last_ns_ = now_ns;
        have_ = true;
        changes_++;
        return Result::New;
    }

    bool     have() const { return have_; }
    uint64_t key() const { return key_; }
    uint32_t changes() const { return changes_; }

private:
    bool     have_ = false;
    uint64_t key_ = 0;
    int64_t  last_ns_ = 0;
    uint32_t changes_ = 0;
};

}  // namespace flow

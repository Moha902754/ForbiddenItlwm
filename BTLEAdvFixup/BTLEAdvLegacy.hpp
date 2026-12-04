// SPDX-License-Identifier: GPL-3.0-only
// -btleadvlegacy (experimental): lets bluetoothd's extended-advertising path run on a controller that only has
// legacy (Bluetooth 4.x) advertising, such as the Intel Wireless-AC 7265. Kept free of kernel types for host tests
// (tests/btleadv_legacy.cpp).
//
// With BTLEAdvPatches.hpp's patches, bluetoothd takes the extended-advertising route: it asks the controller for its
// capabilities (LE Read Maximum Advertising Data Length 0x203A, LE Read Number of Supported Advertising Sets 0x203B)
// and then drives advertising sets with 0x2035 to 0x203D. A 4.x controller answers none of those. This header:
//   * answers the two capability queries itself (31 bytes of data, 4 sets);
//   * keeps each advertising set (parameters, data, scan response, random address, enabled) in a table instead of in
//     the controller, and answers 0x2035 to 0x203D with Command Complete (status 0);
//   * keeps ONE legacy advertiser running: it programs the controller with the legacy commands 0x2005 / 0x2006 /
//     0x2008 / 0x2009 / 0x200A for one enabled set, and rotates to the next enabled set on a timer (lgRotate), so
//     that, for example, Handoff and NearbyInfo are both on air.
// The command a set command is replaced by, and the reply bluetoothd gets, use the marker mechanism of
// BTLEAdvIrk.hpp: the controller sees a harmless HCI_Read_Local_Version_Information (0x1001) and its Command
// Complete is rewritten into the reply bluetoothd waits for.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace BTLEAdv {

enum : uint16_t {
    kLgOpReset = 0x0c03, kLgOpReadLocalVersion = 0x1001, kLgOpLeReadFeatures = 0x2003,
    kLgOpSetRandomAddress = 0x2005, kLgOpSetAdvParams = 0x2006, kLgOpSetAdvData = 0x2008,
    kLgOpSetScanRspData = 0x2009, kLgOpSetAdvEnable = 0x200a,
    kLgOpExtSetAddress = 0x2035, kLgOpExtParams = 0x2036, kLgOpExtData = 0x2037, kLgOpExtScanRsp = 0x2038,
    kLgOpExtEnable = 0x2039, kLgOpReadMaxAdvData = 0x203a, kLgOpReadNumSets = 0x203b,
    kLgOpExtRemove = 0x203c, kLgOpExtClear = 0x203d,
};
enum : uint8_t { kLgStatusOk = 0x00, kLgStatusInvalid = 0x12, kLgStatusUnknownSet = 0x42, kLgEvtCommandComplete = 0x0e };

static constexpr unsigned kLgSets = 8;          // handles 0..7 (bluetoothd asks for maxAdvHandles=4)
static constexpr unsigned kLgReportedSets = 4;  // what 0x203B answers
static constexpr unsigned kLgMaxCommands = 8;   // legacy commands one action can need
static constexpr size_t kLgMaxCommandBytes = 36;

struct LgSet {
    bool exists, enabled, haveParams, haveAddress, truncated;
    uint16_t properties;
    uint32_t intervalMin, intervalMax;      // 0.625 ms units
    uint8_t channelMap, ownType, peerType, peer[6], filter;
    int8_t txPower;
    uint8_t address[6];
    uint8_t data[31]; uint8_t dataLength;
    uint8_t scan[31]; uint8_t scanLength;
};

struct LgCounters {
    uint32_t capabilityReplies, setReplies, programs, rotations, truncations, unknownSets, malformed;
};

struct LgState {
    LgSet set[kLgSets];
    int active;               // handle the controller is advertising now, -1 for none (valid when advOn)
    bool advOn;               // legacy LE Set Advertising Enable(1) sent since the last reset
    uint8_t lastRotated;      // handle chosen by the previous rotation
    LgCounters n;
};

// What bluetoothd is told: a Command Complete for `opcode` with `n` return parameters (status first).
struct LgReply { uint16_t opcode; uint8_t n; uint8_t ret[5]; };
struct LgCommand { uint8_t length; uint8_t bytes[kLgMaxCommandBytes]; };   // HCI layout: opcode (LE), length, parameters

struct LgResult {
    bool handled;             // false: forward the command to the controller unchanged
    LgReply reply;            // meaningful when handled
    LgCommand command[kLgMaxCommands];
    unsigned count;
};

inline void lgInit(LgState &s) {
    memset(&s, 0, sizeof(s));
    s.active = -1;
}
inline unsigned lgEnabledCount(const LgState &s) {
    unsigned c = 0;
    for (const auto &x : s.set)
        if (x.exists && x.enabled)
            ++c;
    return c;
}

namespace lgdetail {
inline void put(LgResult &r, uint16_t op, const uint8_t *params, uint8_t n) {
    if (r.count >= kLgMaxCommands)
        return;
    LgCommand &c = r.command[r.count++];
    c.bytes[0] = uint8_t(op & 0xff);
    c.bytes[1] = uint8_t(op >> 8);
    c.bytes[2] = n;
    if (n)
        memcpy(c.bytes + 3, params, n);
    c.length = uint8_t(3 + n);
}
inline uint32_t le24(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16; }
inline void reply(LgResult &r, uint16_t op, uint8_t status) {
    r.handled = true;
    r.reply = {op, 1, {status, 0, 0, 0, 0}};
}
inline uint8_t legacyType(uint16_t props) {
    const bool connectable = props & 0x01, scannable = props & 0x02, directed = props & 0x04, highDuty = props & 0x08;
    if (directed)
        return highDuty ? 0x01 : 0x04;
    if (connectable)
        return 0x00;     // ADV_IND
    if (scannable)
        return 0x02;     // ADV_SCAN_IND
    return 0x03;         // ADV_NONCONN_IND
}
}  // namespace lgdetail

// The commands that put set `h` on the controller's single advertiser: disable (when one is on), the set's address,
// parameters, data, scan response, enable. Marks it active.
inline void lgProgram(LgState &s, unsigned h, LgResult &r) {
    using namespace lgdetail;
    if (h >= kLgSets)
        return;
    LgSet &x = s.set[h];
    if (s.advOn) {
        const uint8_t off = 0;
        put(r, kLgOpSetAdvEnable, &off, 1);
        s.advOn = false;
    }
    const uint8_t type = legacyType(x.properties);
    if (x.ownType && x.haveAddress)
        put(r, kLgOpSetRandomAddress, x.address, 6);
    uint32_t mn = x.intervalMin, mx = x.intervalMax;
    // Legacy limits: 20 ms to 10.24 s, and 100 ms or more for non-connectable and scannable PDUs on 4.0 controllers.
    const uint32_t floor = (type == 0x02 || type == 0x03) ? 0xa0 : 0x20;
    if (mn < floor) mn = floor;
    if (mx < mn) mx = mn;
    if (mn > 0x4000) mn = 0x4000;
    if (mx > 0x4000) mx = 0x4000;
    uint8_t p[15] = {};
    p[0] = uint8_t(mn & 0xff); p[1] = uint8_t(mn >> 8);
    p[2] = uint8_t(mx & 0xff); p[3] = uint8_t(mx >> 8);
    p[4] = type;
    p[5] = x.ownType ? 1 : 0;           // the random address programmed above (a 4.x controller has no RPA here)
    p[6] = x.peerType & 1;
    memcpy(p + 7, x.peer, 6);
    p[13] = x.channelMap & 7 ? uint8_t(x.channelMap & 7) : 7;
    p[14] = x.filter & 3;
    put(r, kLgOpSetAdvParams, p, 15);
    uint8_t d[32] = {};
    d[0] = x.dataLength;
    memcpy(d + 1, x.data, x.dataLength);
    put(r, kLgOpSetAdvData, d, 32);
    uint8_t sr[32] = {};
    sr[0] = x.scanLength;
    memcpy(sr + 1, x.scan, x.scanLength);
    put(r, kLgOpSetScanRspData, sr, 32);
    const uint8_t on = 1;
    put(r, kLgOpSetAdvEnable, &on, 1);
    s.advOn = true;
    s.active = int(h);
    ++s.n.programs;
}

// After an enable, remove or clear: leave the controller with an advertiser that matches the table.
inline void lgSettle(LgState &s, LgResult &r) {
    using namespace lgdetail;
    const unsigned enabled = lgEnabledCount(s);
    if (!enabled) {
        if (s.advOn) {
            const uint8_t off = 0;
            put(r, kLgOpSetAdvEnable, &off, 1);
            s.advOn = false;
        }
        s.active = -1;
        return;
    }
    if (s.advOn && s.active >= 0 && s.active < int(kLgSets) && s.set[s.active].exists && s.set[s.active].enabled)
        return;   // the set on air is still wanted
    for (unsigned h = 0; h < kLgSets; ++h)
        if (s.set[h].exists && s.set[h].enabled) {
            lgProgram(s, h, r);
            s.lastRotated = uint8_t(h);
            return;
        }
}

// Timer tick: move the advertiser to the next enabled set. Nothing to do for fewer than two enabled sets.
inline void lgRotate(LgState &s, LgResult &r) {
    r.count = 0;
    if (lgEnabledCount(s) < 2)
        return;
    for (unsigned k = 1; k <= kLgSets; ++k) {
        const unsigned h = (s.lastRotated + k) % kLgSets;
        if (s.set[h].exists && s.set[h].enabled) {
            lgProgram(s, h, r);
            s.lastRotated = uint8_t(h);
            ++s.n.rotations;
            return;
        }
    }
}

// Appends (or replaces) a data buffer according to the fragment operation of 0x2037 / 0x2038.
inline void lgStoreData(LgSet &x, bool scan, uint8_t op, const uint8_t *data, uint8_t n, LgCounters &c) {
    uint8_t *buf = scan ? x.scan : x.data;
    uint8_t &len = scan ? x.scanLength : x.dataLength;
    if (op == 4)
        return;                                  // unchanged data
    if (op == 1 || op == 3)
        len = 0;                                 // first fragment or complete data starts over
    for (uint8_t i = 0; i < n; ++i) {
        if (len >= 31) {
            x.truncated = true;
            ++c.truncations;
            break;
        }
        buf[len++] = data[i];
    }
}

// hci: the whole command, opcode first. Returns handled = false for anything that isn't ours. Call with the state
// locked. When it returns handled, the caller sends result.command[0..count) to the controller in order (from its
// own thread, before the marker), then answers bluetoothd with result.reply.
inline LgResult lgOnCommand(LgState &s, const uint8_t *hci, size_t length) {
    using namespace lgdetail;
    LgResult r {};
    if (!hci || length < 3)
        return r;
    const uint16_t op = uint16_t(hci[0] | hci[1] << 8);
    const size_t plen = hci[2] <= length - 3 ? hci[2] : length - 3;
    const uint8_t *p = hci + 3;
    switch (op) {
    case kLgOpReset: {
        const LgCounters keep = s.n;
        lgInit(s);
        s.n = keep;
        return r;                                // the controller resets too
    }
    case kLgOpReadMaxAdvData:
        r.handled = true;
        r.reply = {op, 3, {kLgStatusOk, 31, 0, 0, 0}};            // Status, Max_Advertising_Data_Length (2)
        ++s.n.capabilityReplies;
        return r;
    case kLgOpReadNumSets:
        r.handled = true;
        r.reply = {op, 2, {kLgStatusOk, uint8_t(kLgReportedSets), 0, 0, 0}};   // Status, Num_Supported_Advertising_Sets
        ++s.n.capabilityReplies;
        return r;
    case kLgOpExtSetAddress:
        if (plen < 7) { ++s.n.malformed; reply(r, op, kLgStatusInvalid); return r; }
        // bluetoothd may send it before the set's parameters, so it's kept whether the set exists yet or not.
        if (p[0] < kLgSets) {
            LgSet &x = s.set[p[0]];
            memcpy(x.address, p + 1, 6);
            x.haveAddress = true;
        }
        reply(r, op, kLgStatusOk);
        ++s.n.setReplies;
        return r;
    case kLgOpExtParams: {
        // handle, properties(2), interval min(3), max(3), channel map, own type, peer type, peer address(6), filter,
        // TX power, primary PHY, ...
        if (plen < 21 || p[0] >= kLgSets) { ++s.n.malformed; reply(r, op, kLgStatusInvalid); return r; }
        LgSet &x = s.set[p[0]];
        x.exists = true;
        x.haveParams = true;
        x.properties = uint16_t(p[1] | p[2] << 8);
        x.intervalMin = le24(p + 3);
        x.intervalMax = le24(p + 6);
        x.channelMap = p[9];
        x.ownType = p[10];
        x.peerType = p[11];
        memcpy(x.peer, p + 12, 6);
        x.filter = p[18];
        x.txPower = int8_t(p[19]);
        r.handled = true;
        r.reply = {op, 2, {kLgStatusOk, 0, 0, 0, 0}};              // Status, Selected_TX_Power
        ++s.n.setReplies;
        return r;
    }
    case kLgOpExtData:
    case kLgOpExtScanRsp: {
        // handle, operation, fragment preference, data length, data
        if (plen < 4 || p[0] >= kLgSets) { ++s.n.malformed; reply(r, op, kLgStatusInvalid); return r; }
        LgSet &x = s.set[p[0]];
        if (!x.exists) { ++s.n.unknownSets; reply(r, op, kLgStatusUnknownSet); return r; }
        // The caller may have seen only the first bytes of a long command: only the data present is used, and a
        // legacy set holds 31 bytes at most anyway.
        const size_t present = plen - 4 < p[3] ? plen - 4 : p[3];
        lgStoreData(x, op == kLgOpExtScanRsp, p[1], p + 4, uint8_t(present), s.n);
        reply(r, op, kLgStatusOk);
        ++s.n.setReplies;
        if (s.advOn && s.active == p[0])         // the set on air changed its data: put the new data on air
            lgProgram(s, p[0], r);
        return r;
    }
    case kLgOpExtEnable: {
        // enable, number of sets, then per set: handle, duration(2), max events
        if (plen < 2 || plen < 2u + 4u * p[1]) { ++s.n.malformed; reply(r, op, kLgStatusInvalid); return r; }
        const bool on = p[0] & 1;
        const unsigned n = p[1];
        if (!n) {
            if (on) { reply(r, op, kLgStatusInvalid); return r; }   // enable with no sets is not valid
            for (auto &x : s.set)
                x.enabled = false;
        } else {
            for (unsigned i = 0; i < n; ++i)
                if (p[2 + 4 * i] >= kLgSets || !s.set[p[2 + 4 * i]].exists) {
                    ++s.n.unknownSets;
                    reply(r, op, kLgStatusUnknownSet);
                    return r;
                }
            for (unsigned i = 0; i < n; ++i)
                s.set[p[2 + 4 * i]].enabled = on;
        }
        reply(r, op, kLgStatusOk);
        ++s.n.setReplies;
        lgSettle(s, r);
        return r;
    }
    case kLgOpExtRemove:
        if (plen < 1 || p[0] >= kLgSets || !s.set[p[0]].exists) { ++s.n.unknownSets; reply(r, op, kLgStatusUnknownSet); return r; }
        s.set[p[0]] = LgSet{};
        reply(r, op, kLgStatusOk);
        ++s.n.setReplies;
        lgSettle(s, r);
        return r;
    case kLgOpExtClear:
        for (auto &x : s.set)
            x = LgSet{};
        reply(r, op, kLgStatusOk);
        ++s.n.setReplies;
        lgSettle(s, r);
        return r;
    default:
        return r;
    }
}

// If `event` is the Command Complete of the 0x1001 marker, rewrites it in place into `reply`'s Command Complete,
// sets *matched, and returns the new length; otherwise returns `length` unchanged. num_hci_command_packets is kept.
// The buffer must hold at least 5 + reply.n bytes (the caller checks 13).
inline size_t rewriteMarkerReply(uint8_t *event, size_t length, const LgReply &reply, bool *matched = nullptr) {
    if (matched)
        *matched = false;
    if (!event || length < 6 || event[0] != kLgEvtCommandComplete || event[1] < 4 || reply.n < 1 || reply.n > 5)
        return length;
    if (uint16_t(event[3] | event[4] << 8) != kLgOpReadLocalVersion)
        return length;
    event[1] = uint8_t(3 + reply.n);
    event[3] = uint8_t(reply.opcode & 0xff);
    event[4] = uint8_t(reply.opcode >> 8);
    for (uint8_t i = 0; i < reply.n; ++i)
        event[5 + i] = reply.ret[i];
    if (matched)
        *matched = true;
    return size_t(5) + reply.n;
}

// Status of a Command Complete for one of the legacy commands this sends (0x2005, 0x2006, 0x2008, 0x2009, 0x200A),
// or -1. Read-only: for the registry, so a refused command shows up in a report.
inline int lgCompletionStatus(const uint8_t *event, size_t length, uint16_t *opcode) {
    if (!event || length < 6 || event[0] != kLgEvtCommandComplete || event[1] < 4)
        return -1;
    const uint16_t op = uint16_t(event[3] | event[4] << 8);
    if (op != kLgOpSetRandomAddress && op != kLgOpSetAdvParams && op != kLgOpSetAdvData &&
        op != kLgOpSetScanRspData && op != kLgOpSetAdvEnable)
        return -1;
    if (opcode)
        *opcode = op;
    return event[5];
}

// Sets bit 12 (LE Extended Advertising) in the Command Complete for 0x2003 (LE Read Local Supported Features), so
// bluetoothd's LE_InitMultipleAdvertising doesn't abort with STATUS 105 before querying 0x203A/0x203B.
// Event layout: [0]=0x0e, [1]=length, [2]=packets, [3..4]=opcode, [5]=status, [6..13]=the 8 feature bytes. Bit 12 is
// bit 4 of feature byte 1, which is event[7]. (event[6] is byte 0, whose bit 4 is LE Ping: the old code set that one,
// and a 4.2 controller already has it set, so nothing changed.)
inline bool lgSpoofLeFeatures(uint8_t *event, size_t length) {
    if (!event || length < 14 || event[0] != kLgEvtCommandComplete || event[1] < 12)
        return false;
    if (uint16_t(event[3] | event[4] << 8) != kLgOpLeReadFeatures || event[5] != kLgStatusOk)
        return false;
    if (event[7] & 0x10)
        return false;
    event[7] |= 0x10;
    return true;
}

// Sets, in the Command Complete for 0x1002 (Read Local Supported Commands), the bits for the extended advertising
// commands this layer answers: octet 36 bits 0-7 are 0x2035 to 0x203C and octet 37 bit 0 is 0x203D. bluetoothd may
// check them before it uses extended advertising. Event: [5]=status, [6..69]=the 64 octets, so octet n is event[6+n].
inline bool lgSpoofSupportedCommands(uint8_t *event, size_t length) {
    if (!event || length < 70 || event[0] != kLgEvtCommandComplete || event[1] < 68)
        return false;
    if (uint16_t(event[3] | event[4] << 8) != 0x1002 || event[5] != kLgStatusOk)
        return false;
    if (event[42] == 0xff && (event[43] & 0x01))
        return false;
    event[42] = 0xff;
    event[43] |= 0x01;
    return true;
}

// What the controller really answered to three queries, before any change, for the registry: the HCI version byte of
// 0x1001, the supported commands' octets 32 to 39 of 0x1002 and the LE features of 0x2003.
struct LgSnap { uint8_t ver, cmds[8], feat[8], evLen1002; uint16_t len1002; bool haveVer, haveCmds, haveFeat; };
// Returns true when something new was stored.
inline bool lgCaptureReply(LgSnap &s, const uint8_t *event, size_t length) {
    if (!event || length < 6 || event[0] != kLgEvtCommandComplete || event[5] != kLgStatusOk)
        return false;
    const uint16_t op = uint16_t(event[3] | event[4] << 8);
    if (op == kLgOpReadLocalVersion && length >= 7) {
        s.ver = event[6];
        s.haveVer = true;
        return true;
    }
    if (op == 0x1002) {
        s.len1002 = uint16_t(length);   // what arrived, in case it isn't the 70 bytes expected
        s.evLen1002 = event[1];
        if (length >= 70) {
            for (unsigned i = 0; i < 8; ++i)
                s.cmds[i] = event[6 + 32 + i];
            s.haveCmds = true;
        }
        return true;
    }
    if (op == kLgOpLeReadFeatures && length >= 14) {
        for (unsigned i = 0; i < 8; ++i)
            s.feat[i] = event[6 + i];
        s.haveFeat = true;
        return true;
    }
    return false;
}

// Command Complete for 0x1001 (Read Local Version): HCI version [6], revision [7..8], LMP version [9]. The 7265 says 6
// (Bluetooth 4.0); this raises both to 9 (5.0) so a version check in bluetoothd doesn't turn extended advertising
// down. Only the controller's real replies: the marker replies are rewritten before this is reached.
inline bool lgSpoofVersion(uint8_t *event, size_t length) {
    if (!event || length < 14 || event[0] != kLgEvtCommandComplete || event[1] < 12)
        return false;
    if (uint16_t(event[3] | event[4] << 8) != kLgOpReadLocalVersion || event[5] != kLgStatusOk)
        return false;
    if (event[6] >= 9 && event[9] >= 9)
        return false;
    event[6] = 9;
    event[9] = 9;
    return true;
}

// Every distinct HCI opcode seen going to the controller, with a count, so a report shows what bluetoothd sends on the
// extended path (the capability queries are the only ones known for sure). Under the caller's lock.
static constexpr unsigned kLgSeenMax = 48;
struct LgSeen { uint16_t op[kLgSeenMax]; uint32_t count[kLgSeenMax]; unsigned used; };
// Returns true the first time an opcode is seen.
inline bool lgNoteOpcode(LgSeen &s, uint16_t op) {
    for (unsigned i = 0; i < s.used; ++i)
        if (s.op[i] == op) {
            ++s.count[i];
            return false;
        }
    if (s.used >= kLgSeenMax)
        return false;
    s.op[s.used] = op;
    s.count[s.used++] = 1;
    return true;
}

}  // namespace BTLEAdv

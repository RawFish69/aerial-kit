// Host C++17 tests for AK-Link 2.4 framing, AKP tunnel reassembly, RFX2401C
// safety clamps, and link/failsafe supervision.

#include "ak_lora_link.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{
int failures;

void check(bool condition, const char *what)
{
    if (!condition)
    {
        std::printf("FAIL %s\n", what);
        ++failures;
    }
}

void test_hardware_safety_contracts()
{
    check(ak_lora::clamp_sx1280_drive_dbm(-30) == -18, "clamp low");
    check(ak_lora::clamp_sx1280_drive_dbm(-10) == -10, "clamp mid");
    check(ak_lora::clamp_sx1280_drive_dbm(5) == 5, "clamp max boundary");
    check(ak_lora::clamp_sx1280_drive_dbm(13) == 5, "clamp overdrive to +5 dBm");

    const auto off = ak_lora::fem_pins_for_mode(ak_lora::FemMode::Shutdown);
    const auto rx = ak_lora::fem_pins_for_mode(ak_lora::FemMode::Receive);
    const auto tx = ak_lora::fem_pins_for_mode(ak_lora::FemMode::Transmit);
    check(!off.txen && !off.rxen, "FEM shutdown 0/0");
    check(!rx.txen && rx.rxen, "FEM RX 0/1");
    check(tx.txen && !tx.rxen, "FEM TX 1/0");

    check(ak_lora::role_switch_matches(true, false), "GPIO4 high matches TX");
    check(ak_lora::role_switch_matches(false, true), "GPIO4 low matches RX");
    check(!ak_lora::role_switch_matches(false, false), "GPIO4 low mismatches TX");
    check(!ak_lora::role_switch_matches(true, true), "GPIO4 high mismatches RX");
}

void test_frame_codec_and_corruption()
{
    const uint8_t payload[] = {1, 2, 3, 4, 5};
    uint8_t wire[ak_lora::kMaxFifoBytes] = {};
    const size_t n = ak_lora::encode_frame(
        ak_lora::PacketType::Heartbeat, 0x1073A11Fu, 42u, ak_lora::kFlagArmed,
        payload, sizeof(payload), wire, sizeof(wire));
    check(n == ak_lora::kHeaderSize + sizeof(payload) + ak_lora::kCrcSize,
          "encoded frame length");

    ak_lora::FrameView view = {};
    check(ak_lora::decode_frame(wire, n, view), "valid frame decodes");
    check(view.type == ak_lora::PacketType::Heartbeat, "type matches");
    check(view.link_id == 0x1073A11Fu, "link_id matches");
    check(view.seq == 42u, "seq matches");
    check(view.flags == ak_lora::kFlagArmed, "flags match");
    check(view.payload_len == sizeof(payload), "payload_len matches");
    check(std::memcmp(view.payload, payload, sizeof(payload)) == 0, "payload bytes match");

    // Single-bit corruption anywhere must fail CRC.
    for (size_t i = 0; i < n; ++i)
    {
        uint8_t bad[ak_lora::kMaxFifoBytes] = {};
        std::memcpy(bad, wire, n);
        bad[i] ^= 0x01u;
        check(!ak_lora::decode_frame(bad, n, view), "corrupted byte rejected");
    }

    // Truncated, oversized, bad version, and bad type rejected.
    check(!ak_lora::decode_frame(wire, n - 1u, view), "truncated rejected");
    check(ak_lora::encode_frame(ak_lora::PacketType::Heartbeat, 1u, 0u, 0u,
                                payload, ak_lora::kMaxPayloadBytes + 1u,
                                wire, sizeof(wire)) == 0u,
          "oversized payload rejected");
    check(ak_lora::encode_frame(ak_lora::PacketType::Heartbeat, 1u, 0u, 0u,
                                payload, sizeof(payload), wire, n - 1u) == 0u,
          "insufficient output buffer rejected");
}

void test_rc_channel_packing_and_link_stats()
{
    uint16_t channels[ak_lora::kRcChannelCount] = {
        0, 172, 992, 1811, 2047, 512, 1024, 1536,
        111, 222, 333, 444, 555, 666, 777, 888};
    uint8_t packed[ak_lora::kRcPayloadBytes] = {};
    check(ak_lora::pack_rc_channels(channels, packed), "pack valid channels");

    uint16_t unpacked[ak_lora::kRcChannelCount] = {};
    ak_lora::unpack_rc_channels(packed, unpacked);
    check(std::memcmp(channels, unpacked, sizeof(channels)) == 0,
          "16x11-bit round-trip exact");

    channels[3] = 2048u;
    check(!ak_lora::pack_rc_channels(channels, packed), "out-of-range channel rejected");

    uint8_t stats_buf[ak_lora::kLinkStatsPayloadBytes] = {};
    const ak_lora::LinkStatsPayload in = {-33, 12, 120, 99, 20};
    ak_lora::encode_link_stats(in, stats_buf);
    ak_lora::LinkStatsPayload out = {};
    check(ak_lora::decode_link_stats(stats_buf, sizeof(stats_buf), out), "decode stats");
    check(out.rssi_dbm == -33 && out.snr_db == 12, "rssi/snr preserved");
    check(out.uplink_lq == 100 && out.downlink_lq == 99, "LQ clamped to 100");
    check(out.tx_drive_dbm == 5, "TX drive clamped to +5 dBm");
}

void test_akp_tunnel_reassembly()
{
    // Sample AKP frame: AA 55 ver=1 cmd=0x01 len=4 payload="TEST" crc16
    const uint8_t akp_frame[] = {0xAA, 0x55, 0x01, 0x01, 0x04, 'T', 'E', 'S', 'T', 0x12, 0x34};
    ak_lora::AkpTunnelReassembler reassembler;
    uint8_t out[64] = {};

    ak_lora::FrameView seg0 = {
        ak_lora::PacketType::AkpTunnel, 0x11223344u, 10u,
        ak_lora::kFlagTunnelFirst, akp_frame, 5u};
    ak_lora::FrameView seg1 = {
        ak_lora::PacketType::AkpTunnel, 0x11223344u, 11u,
        ak_lora::kFlagTunnelLast, akp_frame + 5u, sizeof(akp_frame) - 5u};

    check(reassembler.push(seg0, out, sizeof(out)) == 0u, "first segment buffered");
    const size_t got = reassembler.push(seg1, out, sizeof(out));
    check(got == sizeof(akp_frame), "final segment completes AKP frame");
    check(std::memcmp(out, akp_frame, sizeof(akp_frame)) == 0, "reassembled AKP bytes exact");

    // Sequence gap aborts partial frame.
    check(reassembler.push(seg0, out, sizeof(out)) == 0u, "restart frame");
    seg1.seq = 13u; // skipped 11
    check(reassembler.push(seg1, out, sizeof(out)) == 0u, "seq gap aborted");

    // Non-AKP magic rejected.
    const uint8_t bogus[] = {0x00, 0x11, 0x22};
    ak_lora::FrameView bad_magic = {
        ak_lora::PacketType::AkpTunnel, 0x11223344u, 20u,
        static_cast<uint8_t>(ak_lora::kFlagTunnelFirst | ak_lora::kFlagTunnelLast),
        bogus, sizeof(bogus)};
    check(reassembler.push(bad_magic, out, sizeof(out)) == 0u, "non-AA55 rejected");
}

void test_link_supervisor_and_failsafe()
{
    ak_lora::LinkSupervisor rx(0xDEADBEEFu, true, 500u);
    rx.check_role_switch(false); // GPIO4 low = RX
    check(rx.state() == ak_lora::LinkState::Searching, "initial searching");
    check(rx.requested_fem_mode(false) == ak_lora::FemMode::Receive, "RX FEM enabled");

    ak_lora::FrameView f = {ak_lora::PacketType::RcChannels, 0x11111111u, 1u, 0u, nullptr, 0u};
    check(!rx.accept_frame(f, 100u), "foreign link_id rejected");

    f.link_id = 0xDEADBEEFu;
    check(rx.accept_frame(f, 100u), "bound frame 1 accepted");
    check(rx.state() == ak_lora::LinkState::Connected, "connected after valid frame");
    check(rx.link_quality() == 100u, "100% LQ");
    check(!rx.accept_frame(f, 110u), "duplicate seq rejected");

    // Skip 1 frame (seq 2 missed, seq 3 received) -> 2 received out of 3 = 66%.
    f.seq = 3u;
    check(rx.accept_frame(f, 120u), "seq 3 accepted");
    check(rx.link_quality() == 66u, "LQ reflects missed packet");

    // Failsafe triggers after 500 ms without frames.
    rx.tick(619u);
    check(rx.state() == ak_lora::LinkState::Connected, "still connected before timeout");
    rx.tick(620u);
    check(rx.state() == ak_lora::LinkState::Failsafe, "failsafe on timeout");
    check(rx.link_quality() == 0u, "LQ zero in failsafe");

    // Recovery on new frame.
    f.seq = 4u;
    check(rx.accept_frame(f, 700u), "recovers from failsafe");
    check(rx.state() == ak_lora::LinkState::Connected, "connected again");

    // Role mismatch latches RoleFault and shuts down FEM permanently.
    rx.check_role_switch(true); // GPIO4 high on RX build -> fault
    check(rx.state() == ak_lora::LinkState::RoleFault, "role mismatch latches RoleFault");
    check(!rx.can_transmit(), "cannot transmit in RoleFault");
    check(rx.requested_fem_mode(true) == ak_lora::FemMode::Shutdown, "FEM forced off on TX request");
    check(rx.requested_fem_mode(false) == ak_lora::FemMode::Shutdown, "FEM forced off on RX request");
    f.seq = 5u;
    check(!rx.accept_frame(f, 710u), "frames ignored in RoleFault");

    // Unbound link_id == 0 refuses TX and RX frames.
    ak_lora::LinkSupervisor unbound(0u, false, 500u);
    check(!unbound.can_transmit(), "unbound link cannot transmit");
    check(unbound.requested_fem_mode(true) == ak_lora::FemMode::Shutdown, "unbound TX stays shutdown");
}
} // namespace

int main()
{
    test_hardware_safety_contracts();
    test_frame_codec_and_corruption();
    test_rc_channel_packing_and_link_stats();
    test_akp_tunnel_reassembly();
    test_link_supervisor_and_failsafe();
    if (failures == 0)
    {
        std::printf("OK\n");
    }
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

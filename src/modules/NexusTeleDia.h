// SPDX-License-Identifier: AGPL-3.0-only
// Nexus daily telemetry (TELEDIA command): the node samples up to 12 series (temperature, INA current / voltage /
// energy, channel utilisation, own TX airtime), each at its own interval, keeps 8 days (PSRAM + flash), and once a day
// (03:00 local by default, plus a per-node offset of 0-19 min) broadcasts yesterday and the day before on the Nexus
// channel, one compressed message per day (NexusTeleDiaCodec.h). A node that receives a part relays it, keeps it from
// its phone and writes it to its log as `TELEDIA part ...` lines, which reach a PC by syslog; the PC joins and decodes.
// Sampling and sending: ESP32 with PSRAM. Receiving and logging: every platform.
#pragma once
#include "configuration.h"
#include "mesh/generated/meshtastic/mesh.pb.h"
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#ifndef NEXUS_ENABLE_TELEDIA
#ifdef ARCH_ESP32
#define NEXUS_ENABLE_TELEDIA 1
#else
#define NEXUS_ENABLE_TELEDIA 0
#endif
#endif

namespace nexus
{
namespace teledia
{
constexpr meshtastic_PortNum PORT = (meshtastic_PortNum)291; // first transport of older senders, only received
/// A TELEDIA part: "TB:" / "TD:" on TEXT_MESSAGE_APP or PRIVATE_APP, or anything on PORT
bool isPart(const meshtastic_MeshPacket &mp);
/// A TELEDIA part from another node (the caller relays it): written to the log for the PC.
void handleRx(const meshtastic_MeshPacket &mp);

#if NEXUS_ENABLE_TELEDIA
/// `TELEDIA ...` (args after the word). Reply in reply[].
void command(const char *args, char *reply, size_t replyLen);
/// From NexusModule::runOnce (at least once a second): sampling, day roll, hourly save, daily send. `channel` = index of
/// the Nexus channel (-1: none, nothing is sent).
void tick(int channel);
#else
inline void command(const char *, char *reply, size_t replyLen)
{
    snprintf(reply, replyLen, "JT TELEDIA: not in this firmware (sampling needs an ESP32 with PSRAM). Parts are still relayed and logged.");
}
inline void tick(int) {}
#endif
} // namespace teledia
} // namespace nexus

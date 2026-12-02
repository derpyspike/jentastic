// SPDX-License-Identifier: AGPL-3.0-only
// Copyright (C) 2026 Jennifer Sanchez
//
// The external QSPI flash (sizes in NexusExtLayout.h):
//   ota        1 MB raw, first: "OxiOTA" header (version, length), written v0 when blank
//   /ext       LittleFS (contacts/identity/small metadata): 256 KB on 2 MB, 512 KB on 8 MB
//   /secondary LittleFS, the rest (history/logs/archive)
//
// Mount is checked from runOnce(); a blank partition is provisioned in small
// erase steps across ticks so the node never blocks for a full format.

#pragma once

#include "configuration.h"

#if NEXUS_ENABLE_EXTERNAL_FLASH && defined(ARCH_NRF52)

#include <stddef.h>

namespace nexus::extstorage
{
/// One provisioning step. Returns true while work remains (caller should poll
/// again soon instead of the normal idle interval).
bool loop();

/// Compact status for every partition (used/free/total or formatting progress).
void status(char *out, size_t cap);

/// Start re-provisioning: "ota", "ext", "secondary" (alias "sec"), or "all".
void format(const char *which, char *out, size_t cap);

/// Write/read/remove a small file. which: "ext" (default) or "secondary".
void selfTest(const char *which, char *out, size_t cap);
} // namespace nexus::extstorage

#endif // NEXUS_ENABLE_EXTERNAL_FLASH && ARCH_NRF52

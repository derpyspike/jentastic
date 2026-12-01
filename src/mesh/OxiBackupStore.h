// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

// The Oxi Backup page on this board (format: OxiBackup.h): reading it, writing it from the live settings
// (/nexus OXIBACKUP NOW only, never automatically), and putting it back.
//
// It restores:
// - at boot, each settings file on its own that is missing or does not decode (config.proto: LoRa, keys, role;
//   channels.proto; device.proto: owner and node number), plus /nexus.bin when that is missing;
// - on /nexus OXIBACKUP RESTORE CONFIRM: all of it, then the node reboots.
// With no valid backup the node boots as before (defaults).

#include "OxiBackup.h"

#if defined(NRF52840_XXAA)
// The page OxiMesh uses too, between the app (ends 0xEC000, see nrf52840_s140_v6/v7.ld) and LittleFS (0xED000)
#define OXI_BACKUP_PAGE_ADDR 0xEC000u
#define HAS_OXI_BACKUP 1
#else
#define HAS_OXI_BACKUP 0
#endif

namespace oxibackup
{

/// Which settings a restore replaces
struct Parts {
    bool config = false;   // LoRa, security (keys, admin keys, flags), device role / rebroadcast mode
    bool channels = false; // the channel table
    bool device = false;   // owner names and node number
    bool any() const { return config || channels || device; }
    static Parts all()
    {
        Parts p;
        p.config = p.channels = p.device = true;
        return p;
    }
};

enum class WriteResult : uint8_t { Written, Unchanged, Unsupported, Frozen, Locked, NoMemory, Failed };

/// Whether this board keeps a backup page
constexpr bool supported()
{
    return HAS_OXI_BACKUP != 0;
}

/// The record in flash. The vault / bond views point into flash.
Error read(Backup &out);

/// Writes the record from the live settings and /nexus.bin, unless flash already holds exactly that (same sequence).
WriteResult writeNow(uint32_t *sequence = nullptr, size_t *bytes = nullptr);

/// Puts `parts` of a valid backup into RAM (config / channelFile / owner / node number). Saves nothing.
void apply(const Backup &b, Parts parts);

/// Writes the backup's Nexus vault to /nexus.bin; false when it has none or the write failed
bool restoreNexusVault(const Backup &b);

/// Boot: the backup over the settings files that did not load, and its vault when /nexus.bin is missing. Returns the
/// backup's sequence, or 0 when nothing was restored. The caller saves the restored segments.
uint32_t restoreOnBoot(Parts broken);

} // namespace oxibackup

// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "mesh/generated/meshtastic/config.pb.h"
#include "mesh/generated/meshtastic/mesh.pb.h"
#include <stdint.h>
#include <string.h>

namespace nexus
{

/**
 * Role and rebroadcast mode per spreading factor (/nexus SETROLESF, SETREBROADCASTSF).
 *
 * Applies only to other nodes' packets this node relays, by the SF the packet was received on (rx_sf_tier). The
 * node's own traffic, duty cycle, telemetry and power keep config.device.role / rebroadcast_mode. Each SF has a
 * saved value (vault v77) and a RAM value that wins until reboot; UNSET means "use the general setting".
 */
class SfRelayPolicy
{
  public:
    static constexpr uint8_t SF_MIN = 5;
    static constexpr uint8_t SF_MAX = 12;
    static constexpr uint8_t COUNT = SF_MAX - SF_MIN + 1;
    static constexpr uint8_t UNSET = 0xFF;

    SfRelayPolicy() { clear(); }

    void clear()
    {
        memset(savedRole, UNSET, sizeof(savedRole));
        memset(ramRole, UNSET, sizeof(ramRole));
        memset(savedMode, UNSET, sizeof(savedMode));
        memset(ramMode, UNSET, sizeof(ramMode));
    }

    static constexpr bool validSf(uint8_t sf) { return sf >= SF_MIN && sf <= SF_MAX; }
    /// What SETROLESF offers (and a vault may hold): CLIENT, CLIENT_MUTE, ROUTER, ROUTER_LATE, CLIENT_BASE, or UNSET
    static constexpr bool validRole(uint8_t r)
    {
        return r == UNSET || r == meshtastic_Config_DeviceConfig_Role_CLIENT || r == meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE ||
               r == meshtastic_Config_DeviceConfig_Role_ROUTER || r == meshtastic_Config_DeviceConfig_Role_ROUTER_LATE ||
               r == meshtastic_Config_DeviceConfig_Role_CLIENT_BASE;
    }
    static constexpr bool validMode(uint8_t m) { return m == UNSET || m <= _meshtastic_Config_DeviceConfig_RebroadcastMode_MAX; }

    /// Effective override for `sf`: the RAM value, else the saved one, else UNSET
    uint8_t role(uint8_t sf) const { return validSf(sf) ? pick(ramRole[sf - SF_MIN], savedRole[sf - SF_MIN]) : UNSET; }
    uint8_t mode(uint8_t sf) const { return validSf(sf) ? pick(ramMode[sf - SF_MIN], savedMode[sf - SF_MIN]) : UNSET; }

    /// value UNSET = OFF. RAM OFF drops only the RAM test; a saved OFF drops both. A saved value replaces a RAM test.
    void setRole(uint8_t sf, uint8_t value, bool ram) { set(savedRole, ramRole, sf, value, ram); }
    void setMode(uint8_t sf, uint8_t value, bool ram) { set(savedMode, ramMode, sf, value, ram); }

    uint8_t savedRole[COUNT];
    uint8_t ramRole[COUNT];
    uint8_t savedMode[COUNT];
    uint8_t ramMode[COUNT];

  private:
    static uint8_t pick(uint8_t ram, uint8_t saved) { return ram != UNSET ? ram : saved; }
    static void set(uint8_t *saved, uint8_t *ramv, uint8_t sf, uint8_t value, bool ram)
    {
        if (!validSf(sf))
            return;
        const uint8_t i = sf - SF_MIN;
        if (ram) {
            ramv[i] = value;
        } else {
            saved[i] = value;
            ramv[i] = UNSET;
        }
    }
};

inline SfRelayPolicy sfRelayPolicy;

/// Role the router applies to relaying `p`: the SF override for another node's packet heard over LoRa, else
/// config.device.role
meshtastic_Config_DeviceConfig_Role relayRoleFor(const meshtastic_MeshPacket *p);
/// Rebroadcast mode likewise, else config.device.rebroadcast_mode
meshtastic_Config_DeviceConfig_RebroadcastMode relayModeFor(const meshtastic_MeshPacket *p);
/// Whether this node relays `p` at all: role not CLIENT_MUTE and mode not NONE, both by its SF
bool relaysPacket(const meshtastic_MeshPacket *p);

/// Whether the CORE_PORTNUMS_ONLY port filter applies to a decoded packet. A Nexus (trusted) channel is exempt: there
/// every port is handled and relayed, also the ones the filter would drop (PRIVATE_APP and other non-core ports).
inline bool corePortsOnlyApplies(meshtastic_Config_DeviceConfig_RebroadcastMode mode, bool onNexusChannel)
{
    return mode == meshtastic_Config_DeviceConfig_RebroadcastMode_CORE_PORTNUMS_ONLY && !onNexusChannel;
}

} // namespace nexus

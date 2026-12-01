// SPDX-License-Identifier: AGPL-3.0-only
#include "NexusSfRelay.h"
#include "NodeDB.h"

namespace nexus
{

// The SF a packet from another node was heard on, or 0 for our own packets and anything not received over LoRa
static uint8_t relaySf(const meshtastic_MeshPacket *p)
{
    if (!p || p->rx_sf_tier == 0)
        return 0;
    if (p->from == 0 || (nodeDB && p->from == nodeDB->getNodeNum()))
        return 0;
    return p->rx_sf_tier & 0x0F;
}

meshtastic_Config_DeviceConfig_Role relayRoleFor(const meshtastic_MeshPacket *p)
{
    const uint8_t v = sfRelayPolicy.role(relaySf(p));
    return v == SfRelayPolicy::UNSET ? config.device.role : (meshtastic_Config_DeviceConfig_Role)v;
}

meshtastic_Config_DeviceConfig_RebroadcastMode relayModeFor(const meshtastic_MeshPacket *p)
{
    const uint8_t v = sfRelayPolicy.mode(relaySf(p));
    return v == SfRelayPolicy::UNSET ? config.device.rebroadcast_mode : (meshtastic_Config_DeviceConfig_RebroadcastMode)v;
}

bool relaysPacket(const meshtastic_MeshPacket *p)
{
    return relayRoleFor(p) != meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE &&
           relayModeFor(p) != meshtastic_Config_DeviceConfig_RebroadcastMode_NONE;
}

} // namespace nexus

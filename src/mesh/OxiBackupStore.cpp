// SPDX-License-Identifier: AGPL-3.0-only
#include "OxiBackupStore.h"
#include "FSCommon.h"
#include "NodeDB.h"
#include "SPILock.h"
#include "configuration.h"
#include "modules/NexusRuntime.h"
#include <new>
#include <stdlib.h>

#if HAS_OXI_BACKUP
#include "flash/flash_nrf5x.h"
#endif
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
#include "security/EncryptedStorage.h"
#endif

namespace meshtastic
{
extern bool freeze_nodedb;
extern bool freeze_warm;
extern bool freeze_device;
extern bool freeze_config;
} // namespace meshtastic

namespace oxibackup
{

static const char *const NEXUS_VAULT_PATH = "/nexus.bin";

/// With encrypted storage active the keys must not sit in plaintext outside it
static bool storageLocked()
{
#ifdef MESHTASTIC_ENCRYPTED_STORAGE
    return EncryptedStorage::isLockdownActive();
#else
    return false;
#endif
}

#if HAS_OXI_BACKUP

#if WARM_NODE_COUNT > 0
#error "The Oxi Backup page (0xEC000) lies inside the warm-node-store ring (0xEA000-0xED000): set WARM_NODE_COUNT 0"
#endif

static const uint8_t *flashPage()
{
    return reinterpret_cast<const uint8_t *>(OXI_BACKUP_PAGE_ADDR);
}

// The flash_nrf5x page cache and the SoftDevice's flash-op semaphore are shared with LittleFS, whose writers (Bluefruit
// bond saves, on the callback task) hold only the FS mutex: spiLock first, then the FS lock, as WarmNodeStore did.
namespace
{
struct FsLock {
    FsLock() { FSCom._lockFS(); }
    ~FsLock() { FSCom._unlockFS(); }
};

struct FlashSink {
    void write(size_t offset, const uint8_t *data, size_t len) { flash_nrf5x_write(OXI_BACKUP_PAGE_ADDR + offset, data, len); }
};

/// Compares what would be written with what flash holds
struct CompareSink {
    bool same = true;
    void write(size_t offset, const uint8_t *data, size_t len)
    {
        if (same && memcmp(flashPage() + offset, data, len) != 0)
            same = false;
    }
};
} // namespace

Error read(Backup &out)
{
    {
        concurrency::LockGuard g(spiLock);
        FsLock fs;
        flash_nrf5x_flush(); // nothing of the page may still sit in the cache
    }
    return decode(flashPage(), PAGE_LEN, out);
}

#else

Error read(Backup &out)
{
    out = Backup();
    return Error::NoBackup;
}

#endif // HAS_OXI_BACKUP

/// The live settings as a backup; the Nexus vault is read into a heap buffer the caller frees
static void fromState(Backup &b, uint32_t sequence, uint8_t **vaultBuf)
{
    b = Backup();
    b.sequence = sequence;
    b.nodeNum = myNodeInfo.my_node_num;
    b.owner = owner;
    b.lora = config.lora;
    b.security = config.security;
    b.device = config.device;
    b.channels = channelFile;
    *vaultBuf = nullptr;
    concurrency::LockGuard g(spiLock);
    File f = FSCom.open(NEXUS_VAULT_PATH, FILE_O_READ);
    if (!f)
        return;
    const size_t size = f.size();
    if (size > NEXUS_MAX) {
        b.nexusLeftOut = true;
    } else if (size > 0 && (*vaultBuf = static_cast<uint8_t *>(malloc(size))) != nullptr) {
        if (f.read(*vaultBuf, size) == size) {
            b.nexusVault = *vaultBuf;
            b.nexusLen = size;
        }
    }
    f.close();
}

WriteResult writeNow(uint32_t *sequence, size_t *bytes)
{
#if HAS_OXI_BACKUP
    if (meshtastic::freeze_nodedb || meshtastic::freeze_warm || meshtastic::freeze_device || meshtastic::freeze_config)
        return WriteResult::Frozen;
    if (storageLocked())
        return WriteResult::Locked;
    Backup *b = new (std::nothrow) Backup();
    Backup *previous = new (std::nothrow) Backup();
    if (!b || !previous) {
        delete b;
        delete previous;
        return WriteResult::NoMemory;
    }
    const bool hadOne = read(*previous) == Error::None;
    uint8_t *vault = nullptr;
    WriteResult result = WriteResult::Failed;
    // Unchanged settings: the record with the same sequence is already in flash
    fromState(*b, hadOne ? previous->sequence : 1, &vault);
    CompareSink cmp;
    Error err = Error::None;
    size_t len = encode(*b, cmp, &err);
    if (hadOne && err == Error::None && cmp.same) {
        result = WriteResult::Unchanged;
    } else if (err == Error::None) {
        b->sequence = hadOne ? previous->sequence + 1 : 1;
        concurrency::LockGuard g(spiLock);
        FsLock fs;
        // Drop any cached state for the page before the real erase, so a later cache flush can't resurrect stale bytes
        flash_nrf5x_flush();
        flash_nrf5x_erase(OXI_BACKUP_PAGE_ADDR);
        FlashSink sink;
        len = encode(*b, sink, &err);
        flash_nrf5x_flush();
        result = err == Error::None ? WriteResult::Written : WriteResult::Failed;
    }
    if (result == WriteResult::Written || result == WriteResult::Unchanged) {
        // Read back: what flash holds must decode to this sequence
        Backup *check = previous;
        if (read(*check) != Error::None || check->sequence != b->sequence)
            result = WriteResult::Failed;
    }
    if (sequence)
        *sequence = b->sequence;
    if (bytes)
        *bytes = len;
    free(vault);
    delete b;
    delete previous;
    return result;
#else
    (void)sequence;
    (void)bytes;
    return WriteResult::Unsupported;
#endif
}

void apply(const Backup &b, Parts parts)
{
    if (parts.config) {
        config.has_lora = true;
        config.lora = b.lora;
        config.has_security = true;
        meshtastic_Config_SecurityConfig &s = config.security;
        s.public_key = b.security.public_key;
        s.private_key = b.security.private_key;
        s.admin_key_count = b.security.admin_key_count;
        memcpy(s.admin_key, b.security.admin_key, sizeof(s.admin_key));
        s.is_managed = b.security.is_managed;
        s.serial_enabled = b.security.serial_enabled;
        s.debug_log_api_enabled = b.security.debug_log_api_enabled;
        s.admin_channel_enabled = b.security.admin_channel_enabled;
        s.packet_signature_policy = b.security.packet_signature_policy;
        config.has_device = true;
        config.device.role = b.device.role;
        config.device.rebroadcast_mode = b.device.rebroadcast_mode;
    }
    if (parts.channels) {
        channelFile = b.channels;
        // As restored, not a pre-2.8 file: the opt-in migration must not run over the user's channel settings
        channelFile.version = POSITION_TELEMETRY_OPTIN_VER;
    }
    if (parts.device) {
        memcpy(owner.long_name, b.owner.long_name, sizeof(owner.long_name));
        memcpy(owner.short_name, b.owner.short_name, sizeof(owner.short_name));
        owner.is_licensed = b.owner.is_licensed;
        owner.role = b.device.role;
        if (b.security.public_key.size == 32) {
            owner.public_key.size = 32;
            memcpy(owner.public_key.bytes, b.security.public_key.bytes, 32);
        }
        if (b.nodeNum)
            myNodeInfo.my_node_num = b.nodeNum;
    }
}

bool restoreNexusVault(const Backup &b)
{
    if (!b.nexusLen)
        return false;
    // The vault bytes may point into flash: copy them out before LittleFS touches the shared page cache
    uint8_t *copy = static_cast<uint8_t *>(malloc(b.nexusLen));
    if (!copy)
        return false;
    memcpy(copy, b.nexusVault, b.nexusLen);
    concurrency::LockGuard g(spiLock);
    const bool ok = meshtastic::nexus::writeVault(FSCom, copy, b.nexusLen, FILE_O_READ, FILE_O_WRITE);
    free(copy);
    return ok;
}

uint32_t restoreOnBoot(Parts broken)
{
    if (!supported() || !broken.any() || storageLocked())
        return 0;
    Backup *b = new (std::nothrow) Backup();
    if (!b)
        return 0;
    uint32_t restored = 0;
    const Error err = read(*b);
    if (err != Error::None) {
        LOG_WARN("Oxi Backup: none usable (%s)", errorName(err));
    } else {
        apply(*b, broken);
        bool vaultMissing;
        {
            concurrency::LockGuard g(spiLock);
            vaultMissing = !FSCom.exists(NEXUS_VAULT_PATH);
        }
        if (vaultMissing && restoreNexusVault(*b))
            LOG_WARN("Oxi Backup: /nexus.bin restored from backup #%u", (unsigned)b->sequence);
        LOG_WARN("Oxi Backup: #%u restored over%s%s%s", (unsigned)b->sequence, broken.config ? " config" : "",
                 broken.channels ? " channels" : "", broken.device ? " device" : "");
        restored = b->sequence ? b->sequence : 1;
    }
    delete b;
    return restored;
}

} // namespace oxibackup

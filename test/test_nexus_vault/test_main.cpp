// Unit tests for nexus::writeVault in src/modules/NexusRuntime.h - the atomic save of the Nexus vault (/nexus.bin).
//
// Why it matters: the vault is written to /nexus.bin.tmp, read back and renamed over /nexus.bin. On a 28 KB LittleFS
// (nRF52) a tmp left behind by a failed save holds blocks that every other save (nodes, config) then lacks.
//
// Regressions guarded: a failed readback or rename that leaves /nexus.bin.tmp on disk; a successful save that leaves
// anything but /nexus.bin; a failed save that touches the previous /nexus.bin.
#include "modules/NexusRuntime.h"

#include "TestUtil.h"
#include <Arduino.h>
#include <map>
#include <string>
#include <unity.h>
#include <vector>

namespace
{
enum Mode { READ, WRITE };

struct FakeFs;

struct FakeFile {
    FakeFs *fs = nullptr;
    std::string path;
    size_t pos = 0;
    explicit operator bool() const { return fs != nullptr; }
    size_t write(const uint8_t *bytes, size_t size);
    int read();
    size_t size() const;
    void close() {}
};

// In-memory filesystem with switches to make the write short, the readback differ or the rename fail.
struct FakeFs {
    std::map<std::string, std::vector<uint8_t>> files;
    bool shortWrite = false;
    bool corruptReadback = false;
    bool failRename = false;

    bool exists(const char *path) const { return files.count(path) != 0; }
    bool remove(const char *path) { return files.erase(path) != 0; }
    FakeFile open(const char *path, Mode mode)
    {
        if (mode == WRITE)
            files[path].clear();
        else if (!exists(path))
            return FakeFile();
        FakeFile f;
        f.fs = this;
        f.path = path;
        return f;
    }
    bool rename(const char *from, const char *to)
    {
        if (failRename || !exists(from))
            return false;
        files[to] = files[from];
        files.erase(from);
        return true;
    }
};

size_t FakeFile::write(const uint8_t *bytes, size_t size)
{
    const size_t kept = fs->shortWrite ? size / 2 : size;
    fs->files[path].insert(fs->files[path].end(), bytes, bytes + kept);
    return kept;
}

int FakeFile::read()
{
    const std::vector<uint8_t> &data = fs->files[path];
    if (pos >= data.size())
        return -1;
    const uint8_t byte = data[pos++];
    return fs->corruptReadback ? (uint8_t)(byte ^ 0xFF) : byte;
}

size_t FakeFile::size() const
{
    return fs->files[path].size();
}

const uint8_t kImage[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};
const std::vector<uint8_t> kPrevious = {0xAA, 0xBB};

bool save(FakeFs &fs)
{
    return meshtastic::nexus::writeVault(fs, kImage, sizeof(kImage), READ, WRITE);
}

void assertFailedCleanly(FakeFs &fs)
{
    TEST_ASSERT_FALSE(fs.exists("/nexus.bin.tmp"));
    TEST_ASSERT_TRUE(fs.files["/nexus.bin"] == kPrevious);
}
} // namespace

void setUp() {}
void tearDown() {}

void test_a_good_save_leaves_only_the_vault()
{
    FakeFs fs;
    fs.files["/nexus.bin"] = kPrevious;
    TEST_ASSERT_TRUE(save(fs));
    TEST_ASSERT_FALSE(fs.exists("/nexus.bin.tmp"));
    TEST_ASSERT_EQUAL_MEMORY(kImage, fs.files["/nexus.bin"].data(), sizeof(kImage));
}

void test_a_short_write_removes_the_tmp()
{
    FakeFs fs;
    fs.files["/nexus.bin"] = kPrevious;
    fs.shortWrite = true;
    TEST_ASSERT_FALSE(save(fs));
    assertFailedCleanly(fs);
}

void test_a_failed_readback_removes_the_tmp()
{
    FakeFs fs;
    fs.files["/nexus.bin"] = kPrevious;
    fs.corruptReadback = true;
    TEST_ASSERT_FALSE(save(fs));
    assertFailedCleanly(fs);
}

void test_a_failed_rename_removes_the_tmp()
{
    FakeFs fs;
    fs.files["/nexus.bin"] = kPrevious;
    fs.failRename = true;
    TEST_ASSERT_FALSE(save(fs));
    assertFailedCleanly(fs);
}

void test_a_stale_tmp_is_replaced()
{
    FakeFs fs;
    fs.files["/nexus.bin.tmp"] = {0x01, 0x02, 0x03};
    TEST_ASSERT_TRUE(save(fs));
    TEST_ASSERT_FALSE(fs.exists("/nexus.bin.tmp"));
    TEST_ASSERT_EQUAL_UINT32(sizeof(kImage), fs.files["/nexus.bin"].size());
}

// --- nexus::decodeVault: which vault versions load -------------------------------------------------------------
//
// v76 is a friend's fork's format (jentastic-clean: roles / rebroadcast modes per SF). It shares our magic and CRC
// scheme, so a v76 file of the right size would pass every other check and its bytes be read as our fields. Ours
// skips 76: v77 adds sf_relay (per-SF relay role / mode). Guarded: v76 accepted (e.g. a `case 76` added while
// porting); v77 or v75 refused; a v75 file read with v77's size.
// decodeVault() is a template over the vault type; this stand-in has the field names it takes offsets of.
namespace
{
struct __attribute__((packed)) TestVault {
    char magic[4];
    uint32_t version;
    uint8_t head[8];
    uint8_t features_mask[8];
    uint8_t nexusVariantBits[4];
    uint8_t volt_rules[4];
    uint8_t split_config[4];
    uint8_t multi_sf[4];
    uint8_t jen_config[4];
    uint8_t jen_regions[4];
    uint8_t tier_channels[4];
    uint8_t jen_advert[4];
    uint8_t jen_flood[4];
    uint8_t sf_relay[16];
    uint32_t crc32;
};

// A file of `version` holding `payload` bytes plus its CRC, valid magic; returns decodeVault()'s verdict and reason
bool decodeFile(uint32_t version, size_t payload, const char **reason)
{
    TestVault v;
    memset(&v, 0xA5, sizeof(v));
    memcpy(v.magic, "JenT", 4);
    v.version = version;
    const uint32_t crc = meshtastic::nexus::crc32(&v, payload);
    memcpy(reinterpret_cast<uint8_t *>(&v) + payload, &crc, sizeof(crc));
    return meshtastic::nexus::decodeVault(v, payload + sizeof(crc), payload + sizeof(crc), reason);
}
bool decodeFullSize(uint32_t version, const char **reason)
{
    return decodeFile(version, offsetof(TestVault, crc32), reason);
}
} // namespace

static void test_decodeVault_v77_loads(void)
{
    const char *reason = nullptr;
    TEST_ASSERT_TRUE(decodeFullSize(77, &reason));
    TEST_ASSERT_EQUAL_STRING("OK", reason);
}

static void test_decodeVault_v75_still_loads(void)
{
    const char *reason = nullptr;
    TEST_ASSERT_TRUE(decodeFile(75, offsetof(TestVault, sf_relay), &reason)); // v75 ends before sf_relay
    TEST_ASSERT_FALSE(decodeFullSize(75, &reason));                           // v75 never had v77's size
    TEST_ASSERT_EQUAL_STRING("size does not match version", reason);
}

static void test_decodeVault_v76_is_rejected_even_when_size_and_crc_fit(void)
{
    const char *reason = nullptr;
    TEST_ASSERT_FALSE(decodeFullSize(76, &reason));
    TEST_ASSERT_EQUAL_STRING("v76 is another firmware's format", reason);
}

static void test_decodeVault_unknown_newer_version_is_rejected(void)
{
    const char *reason = nullptr;
    TEST_ASSERT_FALSE(decodeFullSize(78, &reason));
    TEST_ASSERT_EQUAL_STRING("unsupported version", reason);
}

void setup()
{
    initializeTestEnvironment();
    UNITY_BEGIN();
    RUN_TEST(test_a_good_save_leaves_only_the_vault);
    RUN_TEST(test_a_short_write_removes_the_tmp);
    RUN_TEST(test_a_failed_readback_removes_the_tmp);
    RUN_TEST(test_a_failed_rename_removes_the_tmp);
    RUN_TEST(test_a_stale_tmp_is_replaced);
    RUN_TEST(test_decodeVault_v77_loads);
    RUN_TEST(test_decodeVault_v75_still_loads);
    RUN_TEST(test_decodeVault_v76_is_rejected_even_when_size_and_crc_fit);
    RUN_TEST(test_decodeVault_unknown_newer_version_is_rejected);
    exit(UNITY_END());
}

void loop() {}

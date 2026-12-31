#include <AP_gtest.h>

#include <AP_Math/crc.h>
#include <string.h>

TEST(CRC, Crc8)
{
    static const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t zeros[6] = {0, 0, 0, 0, 0, 0};

    // zero-length and all-zero buffers yield 0
    EXPECT_EQ(crc_crc8(nullptr, 0), 0x00U);
    EXPECT_EQ(crc_crc8(zeros, sizeof(zeros)), 0x00U);

    // standard CRC-8/SMBUS (poly 0x07, init 0x00) check value
    EXPECT_EQ(crc_crc8(check_vec, sizeof(check_vec)), 0xF4U);

    // table-based crc_crc8 must agree with generic and bit-by-bit implementations
    EXPECT_EQ(crc_crc8(check_vec, sizeof(check_vec)),
              crc8_generic(check_vec, sizeof(check_vec), 0x07, 0x00));
    EXPECT_EQ(crc_crc8(check_vec, sizeof(check_vec)),
              crc8_dvb_update(0x00, check_vec, sizeof(check_vec)));

    // 6-byte DroneCAN DNA UID-hash CRC consistency
    static const uint8_t uid_hash[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
    EXPECT_EQ(crc_crc8(uid_hash, sizeof(uid_hash)),
              crc8_generic(uid_hash, sizeof(uid_hash), 0x07, 0x00));
}

TEST(CRC, Crc8Variants)
{
    static const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

    // empty buffer checks
    EXPECT_EQ(crc8_generic(nullptr, 0, 0x31, 0xFF), 0xFFU);
    EXPECT_EQ(crc8_dvb_s2_update(0x00, check_vec, 0), 0x00U);
    EXPECT_EQ(crc8_maxim(nullptr, 0), 0x00U);
    EXPECT_EQ(crc8_sae(nullptr, 0), 0x00U);

    // standard check values for "123456789"
    EXPECT_EQ(crc8_dvb_s2_update(0x00, check_vec, sizeof(check_vec)), 0xBCU);
    EXPECT_EQ(crc8_maxim(check_vec, sizeof(check_vec)), 0xA1U);
    EXPECT_EQ(crc8_sae(check_vec, sizeof(check_vec)), 0x4BU);
}

TEST(CRC, Fnv1a64)
{
    // official FNV-1a 64-bit test vectors
    uint64_t hash = FNV_1_OFFSET_BASIS_64;
    hash_fnv_1a(0, nullptr, &hash);
    EXPECT_EQ(hash, 0xcbf29ce484222325ULL);

    hash = FNV_1_OFFSET_BASIS_64;
    const uint8_t a[1] = {'a'};
    hash_fnv_1a(sizeof(a), a, &hash);
    EXPECT_EQ(hash, 0xaf63dc4c8601ec8cULL);

    hash = FNV_1_OFFSET_BASIS_64;
    const uint8_t foobar[6] = {'f', 'o', 'o', 'b', 'a', 'r'};
    hash_fnv_1a(sizeof(foobar), foobar, &hash);
    EXPECT_EQ(hash, 0x85944171f73967e8ULL);

    // incremental hashing must match single-shot hashing
    uint64_t inc_hash = FNV_1_OFFSET_BASIS_64;
    hash_fnv_1a(3, foobar, &inc_hash);
    hash_fnv_1a(3, &foobar[3], &inc_hash);
    EXPECT_EQ(inc_hash, hash);

    // 16-byte DroneCAN unique ID sensitivity (single bit flip changes hash)
    uint8_t uid_a[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    uint8_t uid_b[16];
    memcpy(uid_b, uid_a, sizeof(uid_a));
    uid_b[15] ^= 0x01;

    uint64_t h_a = FNV_1_OFFSET_BASIS_64;
    uint64_t h_b = FNV_1_OFFSET_BASIS_64;
    hash_fnv_1a(sizeof(uid_a), uid_a, &h_a);
    hash_fnv_1a(sizeof(uid_b), uid_b, &h_b);
    EXPECT_NE(h_a, h_b);
}

TEST(CRC, Crc16)
{
    static const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

    // empty buffer checks
    EXPECT_EQ(crc_xmodem(nullptr, 0), 0x0000U);
    EXPECT_EQ(crc16_ccitt(nullptr, 0, 0xFFFF), 0xFFFFU);
    EXPECT_EQ(calc_crc_modbus(nullptr, 0), 0xFFFFU);
    EXPECT_EQ(crc_fletcher16(nullptr, 0), 0x0000U);

    // standard check values for "123456789"
    EXPECT_EQ(crc_xmodem(check_vec, sizeof(check_vec)), 0x31C3U);
    EXPECT_EQ(crc16_ccitt(check_vec, sizeof(check_vec), 0x0000), 0x31C3U);
    EXPECT_EQ(crc16_ccitt(check_vec, sizeof(check_vec), 0xFFFF), 0x29B1U);
    EXPECT_EQ(calc_crc_modbus(check_vec, sizeof(check_vec)), 0x4B37U);

    // Fletcher-16 standard test vectors
    EXPECT_EQ(crc_fletcher16(reinterpret_cast<const uint8_t *>("abcde"), 5), 0xC8F0U);
    EXPECT_EQ(crc_fletcher16(reinterpret_cast<const uint8_t *>("abcdef"), 6), 0x2057U);
    EXPECT_EQ(crc_fletcher16(reinterpret_cast<const uint8_t *>("abcdefgh"), 8), 0x0627U);
}

TEST(CRC, Crc24And32)
{
    static const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

    // standard IEEE 802.3 CRC-32 check value
    const uint32_t ieee_crc32 = crc_crc32(0xFFFFFFFFU, check_vec, sizeof(check_vec)) ^ 0xFFFFFFFFU;
    EXPECT_EQ(ieee_crc32, 0xCBF43926U);
    EXPECT_EQ(crc_crc32(0xFFFFFFFFU, nullptr, 0), 0xFFFFFFFFU);

    // crc32_small must match table-driven crc_crc32 identically
    EXPECT_EQ(crc32_small(0xFFFFFFFFU, nullptr, 0), crc_crc32(0xFFFFFFFFU, nullptr, 0));
    EXPECT_EQ(crc32_small(0xFFFFFFFFU, check_vec, sizeof(check_vec)),
              crc_crc32(0xFFFFFFFFU, check_vec, sizeof(check_vec)));

    uint8_t all_bytes[256];
    for (uint16_t i = 0; i < 256; i++) {
        all_bytes[i] = uint8_t(i);
    }
    EXPECT_EQ(crc32_small(0, all_bytes, sizeof(all_bytes)),
              crc_crc32(0, all_bytes, sizeof(all_bytes)));

    // CRC-24Q (init 0, poly 0x1864CFB) empty and standard vector
    EXPECT_EQ(crc_crc24(nullptr, 0), 0x000000U);
    EXPECT_EQ(crc_crc24(check_vec, sizeof(check_vec)), 0xCDE703U);
}

TEST(CRC, ChecksumsAndParity)
{
    static const uint8_t data[4] = {0x10, 0x20, 0xFF, 0x01};
    EXPECT_EQ(crc_xor_of_bytes(nullptr, 0), 0x00U);
    EXPECT_EQ(crc_xor_of_bytes(data, sizeof(data)), uint8_t(0x10 ^ 0x20 ^ 0xFF ^ 0x01));

    EXPECT_EQ(crc_sum_of_bytes(nullptr, 0), 0x00U);
    EXPECT_EQ(crc_sum_of_bytes(data, sizeof(data)), uint8_t((0x10 + 0x20 + 0xFF + 0x01) & 0xFF));
    EXPECT_EQ(crc_sum_of_bytes_16(nullptr, 0), 0x0000U);
    EXPECT_EQ(crc_sum_of_bytes_16(data, sizeof(data)), uint16_t(0x10 + 0x20 + 0xFF + 0x01));

    // verify parity() against __builtin_parity across all 256 byte values
    for (uint16_t b = 0; b < 256; b++) {
        EXPECT_EQ(parity(uint8_t(b)), uint8_t(__builtin_parity(b)));
    }
}

AP_GTEST_MAIN()

// SPDX-License-Identifier: MIT
// OpenMDP — Read-only pairing loader implementation (stock settings + minimal FAT12/16/32).

#include "radio/pairing.hpp"

#include <cstring>

namespace radio {

namespace {

[[nodiscard]] constexpr uint16_t u16_le(const uint8_t* p, size_t off) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[off]) |
                                 (static_cast<uint16_t>(p[off + 1u]) << 8));
}

[[nodiscard]] constexpr uint32_t u32_le(const uint8_t* p, size_t off) noexcept {
    return static_cast<uint32_t>(p[off]) |
           (static_cast<uint32_t>(p[off + 1u]) << 8) |
           (static_cast<uint32_t>(p[off + 2u]) << 16) |
           (static_cast<uint32_t>(p[off + 3u]) << 24);
}

[[nodiscard]] constexpr char to_upper_ascii(char c) noexcept {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - ('a' - 'A')) : c;
}

[[nodiscard]] constexpr bool is_space(char c) noexcept {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

[[nodiscard]] constexpr int hex_nibble(char c) noexcept {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

[[nodiscard]] bool starts_with_ci(const char* s, size_t len, const char* prefix,
                                  size_t prefix_len) noexcept {
    if (len < prefix_len) {
        return false;
    }
    for (size_t i = 0; i < prefix_len; ++i) {
        if (to_upper_ascii(s[i]) != to_upper_ascii(prefix[i])) {
            return false;
        }
    }
    return true;
}

[[nodiscard]] bool parse_u32_dec(const char* s, size_t len, uint32_t& out) noexcept {
    if (len == 0u) {
        return false;
    }
    uint32_t val = 0;
    size_t digits = 0;
    for (size_t i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') {
            break;
        }
        const uint32_t d = static_cast<uint32_t>(s[i] - '0');
        if (val > 400000000u) {
            return false;
        }
        val = val * 10u + d;
        ++digits;
    }
    if (digits == 0u) {
        return false;
    }
    out = val;
    return true;
}

// Parse 5 MSB-first colon-separated hex bytes (e.g. "4b:aa:43:ee:e1") into
// nRF24 LSB-first wire order out_addr[0..4] = {0xE1, 0xEE, 0x43, 0xAA, 0x4B}.
[[nodiscard]] bool parse_msb_addr5(const char* s, size_t len,
                                   uint8_t out_addr[hal::kRadioAddrLen]) noexcept {
    uint8_t msb[5]{};
    size_t pos = 0;
    for (size_t octet = 0; octet < 5u; ++octet) {
        if (octet > 0u) {
            if (pos >= len || (s[pos] != ':' && s[pos] != '-')) {
                return false;
            }
            ++pos;
        }
        if (pos >= len) {
            return false;
        }
        const int h0 = hex_nibble(s[pos]);
        if (h0 < 0) {
            return false;
        }
        ++pos;
        uint8_t byte_val = static_cast<uint8_t>(h0);
        if (pos < len) {
            const int h1 = hex_nibble(s[pos]);
            if (h1 >= 0) {
                byte_val = static_cast<uint8_t>((h0 << 4) | h1);
                ++pos;
            }
        }
        msb[octet] = byte_val;
    }

    // Reject all-0x00 and all-0xFF (broadcast/unpaired) addresses.
    bool all_zero = true;
    bool all_ff = true;
    for (size_t i = 0; i < 5u; ++i) {
        if (msb[i] != 0x00u) {
            all_zero = false;
        }
        if (msb[i] != 0xFFu) {
            all_ff = false;
        }
    }
    if (all_zero || all_ff) {
        return false;
    }

    for (size_t i = 0; i < 5u; ++i) {
        out_addr[4u - i] = msb[i];
    }
    return true;
}

// --- Minimal Read-Only FAT12 / FAT16 / FAT32 Helper ---

enum class FatType : uint8_t {
    None = 0,
    Fat12 = 12,
    Fat16 = 16,
    Fat32 = 32,
};

struct FatBpb {
    FatType type = FatType::None;
    uint32_t part_offset = 0;      // Byte offset of VBR within flash
    uint32_t bytes_per_sec = 0;    // 512, 1024, 2048, or 4096
    uint32_t sec_per_clus = 0;
    uint32_t fat_offset = 0;       // Byte offset of FAT #0
    uint32_t root_dir_offset = 0;  // Byte offset of FAT12/16 fixed root dir
    uint32_t root_ent_cnt = 0;     // FAT12/16 entry count (0 for FAT32)
    uint32_t root_clus = 0;        // FAT32 root directory start cluster
    uint32_t data_offset = 0;      // Byte offset of cluster 2
    uint32_t cluster_bytes = 0;    // bytes_per_sec * sec_per_clus
    uint32_t total_clusters = 0;
};

[[nodiscard]] bool parse_fat_bpb(const uint8_t sec[512], uint32_t part_offset,
                                 FatBpb& out) noexcept {
    // Boot jump or signature check
    const bool has_jmp = (sec[0] == 0xEBu || sec[0] == 0xE9u);
    const bool has_sig = (sec[510] == 0x55u && sec[511] == 0xAAu);
    if (!has_jmp && !has_sig) {
        return false;
    }

    const uint16_t bps = u16_le(sec, 11u);
    if (bps != 512u && bps != 1024u && bps != 2048u && bps != 4096u) {
        return false;
    }

    const uint8_t spc = sec[13];
    if (spc == 0u || (spc & static_cast<uint8_t>(spc - 1u)) != 0u) {
        return false;
    }

    const uint16_t rsvd = u16_le(sec, 14u);
    const uint8_t num_fats = sec[16];
    const uint16_t root_ent = u16_le(sec, 17u);
    const uint16_t tot16 = u16_le(sec, 19u);
    const uint8_t media = sec[21];
    const uint16_t fatsz16 = u16_le(sec, 22u);
    const uint32_t tot32 = u32_le(sec, 32u);
    const uint32_t fatsz32 = u32_le(sec, 36u);

    if (rsvd == 0u || num_fats == 0u || num_fats > 2u) {
        return false;
    }
    if (media != 0xF0u && media < 0xF8u) {
        return false;
    }

    const uint32_t tot_sec = (tot16 != 0u) ? static_cast<uint32_t>(tot16) : tot32;
    const uint32_t fat_sz = (fatsz16 != 0u) ? static_cast<uint32_t>(fatsz16) : fatsz32;
    if (tot_sec == 0u || fat_sz == 0u) {
        return false;
    }

    const uint32_t root_dir_secs =
        ((static_cast<uint32_t>(root_ent) * 32u) + (static_cast<uint32_t>(bps) - 1u)) /
        static_cast<uint32_t>(bps);
    const uint32_t meta_secs =
        static_cast<uint32_t>(rsvd) + static_cast<uint32_t>(num_fats) * fat_sz + root_dir_secs;
    if (tot_sec <= meta_secs) {
        return false;
    }

    const uint32_t data_secs = tot_sec - meta_secs;
    const uint32_t clus_cnt = data_secs / static_cast<uint32_t>(spc);
    if (clus_cnt == 0u) {
        return false;
    }

    FatType ftype = FatType::None;
    if (root_ent == 0u && fatsz16 == 0u) {
        ftype = FatType::Fat32;
    } else if (clus_cnt < 4085u) {
        ftype = FatType::Fat12;
    } else if (clus_cnt < 65525u) {
        ftype = FatType::Fat16;
    } else {
        ftype = FatType::Fat32;
    }

    if (ftype == FatType::Fat32) {
        const uint32_t root_clus = u32_le(sec, 44u);
        if (root_clus < 2u) {
            return false;
        }
        out.root_clus = root_clus;
    } else {
        if (root_ent == 0u) {
            return false;
        }
        out.root_clus = 0u;
    }

    out.type = ftype;
    out.part_offset = part_offset;
    out.bytes_per_sec = bps;
    out.sec_per_clus = spc;
    out.fat_offset = part_offset + static_cast<uint32_t>(rsvd) * bps;
    out.root_dir_offset =
        part_offset + (static_cast<uint32_t>(rsvd) + static_cast<uint32_t>(num_fats) * fat_sz) * bps;
    out.root_ent_cnt = root_ent;
    out.data_offset = part_offset + meta_secs * bps;
    out.cluster_bytes = static_cast<uint32_t>(bps) * static_cast<uint32_t>(spc);
    out.total_clusters = clus_cnt;
    return true;
}

[[nodiscard]] bool fat_next_cluster(const hal::PairingSource& src, const FatBpb& bpb,
                                    uint32_t clus, uint32_t& next_out) noexcept {
    if (clus < 2u || clus >= bpb.total_clusters + 2u) {
        return false;
    }

    if (bpb.type == FatType::Fat12) {
        uint8_t raw[2]{};
        const uint32_t off = bpb.fat_offset + clus + (clus / 2u);
        if (!src.read_spi_flash(off, raw, 2u)) {
            return false;
        }
        const uint16_t val = u16_le(raw, 0u);
        const uint32_t next = (clus & 1u) ? static_cast<uint32_t>(val >> 4)
                                          : static_cast<uint32_t>(val & 0x0FFFu);
        if (next >= 0x0FF8u || next < 2u) {
            return false;
        }
        next_out = next;
        return true;
    }

    if (bpb.type == FatType::Fat16) {
        uint8_t raw[2]{};
        const uint32_t off = bpb.fat_offset + clus * 2u;
        if (!src.read_spi_flash(off, raw, 2u)) {
            return false;
        }
        const uint32_t next = u16_le(raw, 0u);
        if (next >= 0xFFF8u || next < 2u) {
            return false;
        }
        next_out = next;
        return true;
    }

    // FAT32
    uint8_t raw[4]{};
    const uint32_t off = bpb.fat_offset + clus * 4u;
    if (!src.read_spi_flash(off, raw, 4u)) {
        return false;
    }
    const uint32_t next = u32_le(raw, 0u) & 0x0FFFFFFFu;
    if (next >= 0x0FFFFFF8u || next < 2u) {
        return false;
    }
    next_out = next;
    return true;
}

[[nodiscard]] bool match_rx_addr_83(const uint8_t entry[32]) noexcept {
    static constexpr char kTarget[11] = {'R', 'X', '_', 'A', 'D', 'D', 'R', ' ', 'T', 'X', 'T'};
    for (size_t i = 0; i < 11u; ++i) {
        if (to_upper_ascii(static_cast<char>(entry[i])) != kTarget[i]) {
            return false;
        }
    }
    return true;
}

struct DirSearchResult {
    bool found = false;
    bool end_of_dir = false;
    uint32_t first_clus = 0;
    uint32_t file_size = 0;
};

[[nodiscard]] DirSearchResult scan_dir_chunk(const uint8_t* chunk, size_t chunk_len,
                                             FatType ftype) noexcept {
    DirSearchResult res{};
    for (size_t off = 0; off + 32u <= chunk_len; off += 32u) {
        const uint8_t* e = &chunk[off];
        if (e[0] == 0x00u) {
            res.end_of_dir = true;
            return res;
        }
        if (e[0] == 0xE5u) {
            continue;  // Deleted
        }
        const uint8_t attr = e[11];
        if ((attr & 0x0Fu) == 0x0Fu) {
            continue;  // LFN entry
        }
        if ((attr & 0x18u) != 0u) {
            continue;  // Volume label or subdirectory
        }
        if (match_rx_addr_83(e)) {
            res.found = true;
            uint32_t clus = u16_le(e, 26u);
            if (ftype == FatType::Fat32) {
                clus |= static_cast<uint32_t>(u16_le(e, 20u)) << 16;
            }
            res.first_clus = clus;
            res.file_size = u32_le(e, 28u);
            return res;
        }
    }
    return res;
}

}  // namespace

uint32_t bkdr131_hash(const uint8_t uid12[12]) noexcept {
    if (uid12[0] == 0u && uid12[1] == 0u && uid12[2] == 0u && uid12[3] == 0u) {
        return 0u;
    }
    uint32_t h = 0u;
    for (size_t i = 0; i < 12u; ++i) {
        h = h * 131u + uid12[i];
    }
    return h;
}

uint8_t derive_default_rf_ch(uint32_t uid_hash) noexcept {
    return static_cast<uint8_t>((((uid_hash & 0xFFu) * 73u) / 255u) + 5u);
}

void derive_slot_addr(uint32_t uid_hash, uint8_t slot,
                      uint8_t out_addr[hal::kRadioAddrLen]) noexcept {
    const uint8_t base0 = static_cast<uint8_t>((uid_hash & 0xF0u) + 1u);
    out_addr[0] = static_cast<uint8_t>(base0 + slot);
    out_addr[1] = static_cast<uint8_t>((uid_hash >> 0) & 0xFFu);
    out_addr[2] = static_cast<uint8_t>((uid_hash >> 8) & 0xFFu);
    out_addr[3] = static_cast<uint8_t>((uid_hash >> 16) & 0xFFu);
    out_addr[4] = static_cast<uint8_t>((uid_hash >> 24) & 0xFFu);
}

bool parse_stock_settings_96b(const uint8_t raw[hal::kStockSettingsLen],
                              StockSettings& out) noexcept {
    StockSettings tmp{};
    bool any_non_ff = false;

    for (uint8_t s = 0; s < kNumSlots; ++s) {
        // +0x00: 6 slots x 4 bytes stored 1 byte per LE halfword
        bool uid_erased = false;
        bool uid_nonzero = false;
        for (size_t b = 0; b < 4u; ++b) {
            const uint16_t hw = u16_le(raw, static_cast<size_t>(s) * 8u + b * 2u);
            if (hw == 0xFFFFu) {
                uid_erased = true;
            } else {
                any_non_ff = true;
                tmp.slots[s].uid[b] = static_cast<uint8_t>(hw & 0xFFu);
                if (tmp.slots[s].uid[b] != 0u) {
                    uid_nonzero = true;
                }
            }
        }
        if (uid_erased || !uid_nonzero) {
            tmp.slots[s].has_uid = false;
            std::memset(tmp.slots[s].uid, 0, 4u);
        } else {
            tmp.slots[s].has_uid = true;
        }

        // +0x30: 6 x uint16_t RGB565 colors
        const uint16_t col = u16_le(raw, 0x30u + static_cast<size_t>(s) * 2u);
        if (col != 0xFFFFu && col != 0x0000u) {
            any_non_ff = true;
            tmp.slots[s].color_rgb565 = col;
        } else {
            tmp.slots[s].color_rgb565 = default_slot_color(s);
        }

        // +0x48: 6 x uint16_t module types (1=P905, 2=P906, 3=L1060)
        const uint16_t mtype = u16_le(raw, 0x48u + static_cast<size_t>(s) * 2u);
        if (mtype != 0xFFFFu) {
            any_non_ff = true;
        }
        switch (mtype & 0xFFu) {
            case 1u:  tmp.slots[s].type = ModuleType::P905; break;
            case 2u:  tmp.slots[s].type = ModuleType::P906; break;
            case 3u:  tmp.slots[s].type = ModuleType::L1060; break;
            default:  tmp.slots[s].type = ModuleType::Unknown; break;
        }
        if (mtype == 0xFFFFu) {
            tmp.slots[s].type = ModuleType::Unknown;
        }
    }

    const uint16_t vol = u16_le(raw, 0x3Cu);
    if (vol <= 5u) {
        any_non_ff = true;
        tmp.buzzer_volume = static_cast<uint8_t>(vol);
    }

    tmp.valid = any_non_ff;
    out = tmp;
    return tmp.valid;
}

bool parse_rx_addr_txt(const char* text, size_t len, RxAddrTable& out) noexcept {
    RxAddrTable tmp{};
    size_t pos = 0;

    while (pos < len) {
        // Extract one line [line_start, line_end)
        const size_t line_start = pos;
        while (pos < len && text[pos] != '\n' && text[pos] != '\r') {
            ++pos;
        }
        size_t line_end = pos;
        while (pos < len && (text[pos] == '\n' || text[pos] == '\r')) {
            ++pos;
        }

        // Trim leading & trailing spaces
        size_t a = line_start;
        while (a < line_end && is_space(text[a])) {
            ++a;
        }
        while (line_end > a && is_space(text[line_end - 1u])) {
            --line_end;
        }
        if (a >= line_end || text[a] == '#' || text[a] == ';') {
            continue;
        }

        // Locate '='
        size_t eq = a;
        while (eq < line_end && text[eq] != '=') {
            ++eq;
        }
        if (eq >= line_end) {
            continue;
        }

        const char* key = &text[a];
        size_t key_len = eq - a;
        while (key_len > 0u && is_space(key[key_len - 1u])) {
            --key_len;
        }

        size_t val_start = eq + 1u;
        while (val_start < line_end && is_space(text[val_start])) {
            ++val_start;
        }
        const char* val = &text[val_start];
        const size_t val_len = line_end - val_start;

        // Match Addr1..Addr6
        if (key_len >= 5u && starts_with_ci(key, key_len, "Addr", 4u) &&
            key[4] >= '1' && key[4] <= '6') {
            const uint8_t slot = static_cast<uint8_t>(key[4] - '1');
            uint8_t addr[hal::kRadioAddrLen]{};
            if (parse_msb_addr5(val, val_len, addr)) {
                if (!tmp.slots[slot].has_addr) {
                    ++tmp.count;
                }
                tmp.slots[slot].has_addr = true;
                std::memcpy(tmp.slots[slot].addr, addr, hal::kRadioAddrLen);
            }
            continue;
        }

        // Match Freq1..Freq6 (e.g. "Freq1[2405,2478]MHz=2427" or "Freq1=2427")
        if (key_len >= 5u && starts_with_ci(key, key_len, "Freq", 4u) &&
            key[4] >= '1' && key[4] <= '6') {
            const uint8_t slot = static_cast<uint8_t>(key[4] - '1');
            uint32_t mhz = 0;
            if (parse_u32_dec(val, val_len, mhz)) {
                if (mhz >= 2405u && mhz <= 2478u) {
                    tmp.slots[slot].rf_ch = static_cast<uint8_t>(mhz - 2400u);
                    tmp.slots[slot].has_freq = true;
                } else if (mhz >= 5u && mhz <= 78u) {
                    tmp.slots[slot].rf_ch = static_cast<uint8_t>(mhz);
                    tmp.slots[slot].has_freq = true;
                }
            }
        }
    }

    out = tmp;
    return tmp.count > 0u;
}

bool read_fat_rx_addr_txt(const hal::PairingSource& src,
                          char* out_buf, size_t max_len,
                          size_t& out_len) noexcept {
    out_len = 0;
    if (!src.valid() || out_buf == nullptr || max_len == 0u) {
        return false;
    }

    uint8_t sec[512]{};
    if (!src.read_spi_flash(0u, sec, sizeof(sec))) {
        return false;
    }

    // 1. Try sector 0 directly as a superfloppy FAT VBR.
    FatBpb bpb{};
    bool have_bpb = parse_fat_bpb(sec, 0u, bpb);

    // 2. Otherwise inspect MBR partition entries at 0x1BE..0x1FD.
    if (!have_bpb && sec[510] == 0x55u && sec[511] == 0xAAu) {
        for (size_t p = 0; p < 4u && !have_bpb; ++p) {
            const size_t pe = 0x1BEu + p * 16u;
            const uint8_t ptype = sec[pe + 4u];
            const uint32_t lba = u32_le(sec, pe + 8u);
            if (ptype == 0u || lba == 0u) {
                continue;
            }
            uint8_t vbr[512]{};
            // Standard 512-byte LBA offset first.
            if (lba <= 0x007FFFFFu) {
                const uint32_t off512 = lba * 512u;
                if (src.read_spi_flash(off512, vbr, sizeof(vbr)) &&
                    parse_fat_bpb(vbr, off512, bpb)) {
                    have_bpb = true;
                    break;
                }
            }
            // Fallback for 4096-byte LBA MBRs on NOR flash.
            if (lba <= 0x000FFFFFu) {
                const uint32_t off4k = lba * 4096u;
                if (src.read_spi_flash(off4k, vbr, sizeof(vbr)) &&
                    parse_fat_bpb(vbr, off4k, bpb)) {
                    have_bpb = true;
                    break;
                }
            }
        }
    }

    if (!have_bpb) {
        return false;
    }

    // 3. Scan root directory for 8.3 entry "RX_ADDR TXT".
    DirSearchResult found{};
    if (bpb.type == FatType::Fat12 || bpb.type == FatType::Fat16) {
        const uint32_t total_bytes = bpb.root_ent_cnt * 32u;
        uint32_t offset = 0;
        while (offset < total_bytes && !found.found && !found.end_of_dir) {
            const uint32_t chunk = (total_bytes - offset > 512u) ? 512u : (total_bytes - offset);
            if (!src.read_spi_flash(bpb.root_dir_offset + offset, sec, chunk)) {
                return false;
            }
            found = scan_dir_chunk(sec, chunk, bpb.type);
            offset += chunk;
        }
    } else {
        // FAT32 root directory cluster chain (bounded to 64 clusters for safety).
        uint32_t clus = bpb.root_clus;
        for (uint32_t hop = 0; hop < 64u && !found.found && !found.end_of_dir; ++hop) {
            if (clus < 2u || clus >= bpb.total_clusters + 2u) {
                break;
            }
            const uint32_t clus_off = bpb.data_offset + (clus - 2u) * bpb.cluster_bytes;
            uint32_t pos = 0;
            while (pos < bpb.cluster_bytes && !found.found && !found.end_of_dir) {
                const uint32_t chunk =
                    (bpb.cluster_bytes - pos > 512u) ? 512u : (bpb.cluster_bytes - pos);
                if (!src.read_spi_flash(clus_off + pos, sec, chunk)) {
                    return false;
                }
                found = scan_dir_chunk(sec, chunk, bpb.type);
                pos += chunk;
            }
            if (!found.found && !found.end_of_dir) {
                uint32_t next = 0;
                if (!fat_next_cluster(src, bpb, clus, next)) {
                    break;
                }
                clus = next;
            }
        }
    }

    if (!found.found) {
        return false;
    }
    if (found.file_size == 0u) {
        return true;
    }

    // 4. Read file payload following the FAT cluster chain up to max_len.
    const size_t target_len =
        (found.file_size < max_len) ? static_cast<size_t>(found.file_size) : max_len;
    size_t written = 0;
    uint32_t clus = found.first_clus;
    for (uint32_t hop = 0; hop < 64u && written < target_len; ++hop) {
        if (clus < 2u || clus >= bpb.total_clusters + 2u) {
            break;
        }
        const uint32_t clus_off = bpb.data_offset + (clus - 2u) * bpb.cluster_bytes;
        const size_t remain = target_len - written;
        const size_t take = (remain < bpb.cluster_bytes) ? remain : bpb.cluster_bytes;
        if (!src.read_spi_flash(clus_off, reinterpret_cast<uint8_t*>(out_buf + written), take)) {
            return false;
        }
        written += take;
        if (written < target_len) {
            uint32_t next = 0;
            if (!fat_next_cluster(src, bpb, clus, next)) {
                break;
            }
            clus = next;
        }
    }

    out_len = written;
    return written > 0u;
}

PairingLoadSummary load_pairing(const hal::PairingSource& src,
                                uint32_t uid_hash,
                                SlotState slots[kNumSlots]) noexcept {
    PairingLoadSummary summary{};
    summary.spi_flash_id = src.spi_flash_id();

    for (uint8_t s = 0; s < kNumSlots; ++s) {
        slots[s] = SlotState{};
        slots[s].wire_slot = s;
        slots[s].color_rgb565 = default_slot_color(s);
    }

    // 1. Read stock 0x0803C000 96-byte settings header (read-only).
    StockSettings stock{};
    uint8_t raw_stock[hal::kStockSettingsLen]{};
    if (src.read_stock_settings(raw_stock)) {
        summary.stock_settings_ok = parse_stock_settings_96b(raw_stock, stock);
        if (summary.stock_settings_ok) {
            summary.buzzer_volume = stock.buzzer_volume;
        }
    }

    // 2. Read RX_ADDR.TXT from W25Q64 FAT root (read-only).
    RxAddrTable rx_table{};
    char txt_buf[kMaxRxAddrTxtLen]{};
    size_t txt_len = 0;
    if (read_fat_rx_addr_txt(src, txt_buf, sizeof(txt_buf), txt_len)) {
        summary.rx_addr_found = parse_rx_addr_txt(txt_buf, txt_len, rx_table);
    }

    // 3. Merge into SlotState[0..5], with BKDR-131 fallback if RX_ADDR.TXT is missing.
    const uint8_t default_ch = derive_default_rf_ch(uid_hash);
    for (uint8_t s = 0; s < kNumSlots; ++s) {
        if (summary.stock_settings_ok) {
            std::memcpy(slots[s].uid, stock.slots[s].uid, 4u);
            slots[s].color_rgb565 = stock.slots[s].color_rgb565;
            slots[s].type = stock.slots[s].type;
        }

        if (rx_table.slots[s].has_addr) {
            slots[s].paired = true;
            std::memcpy(slots[s].addr, rx_table.slots[s].addr, hal::kRadioAddrLen);
            slots[s].rf_ch = rx_table.slots[s].has_freq ? rx_table.slots[s].rf_ch : default_ch;
        } else if (!summary.rx_addr_found && summary.stock_settings_ok &&
                   (stock.slots[s].has_uid || stock.slots[s].type != ModuleType::Unknown)) {
            slots[s].paired = true;
            derive_slot_addr(uid_hash, s, slots[s].addr);
            slots[s].rf_ch = default_ch;
            summary.used_fallback = true;
        } else {
            slots[s].paired = false;
        }

        if (slots[s].paired) {
            summary.paired_mask |= static_cast<uint8_t>(1u << s);
            slots[s].link = LinkStatus::Offline;
        }
    }

    return summary;
}

}  // namespace radio

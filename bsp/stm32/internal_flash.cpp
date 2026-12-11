// SPDX-License-Identifier: MIT
// OpenMDP — Clean-room STM32F103HD internal flash driver (RM0008 / PM0075).
// Strictly hard-bounded to OpenMDP's 2 x 2 KiB config pages:
//   Page 0: 0x0803C800 .. 0x0803CFFF
//   Page 1: 0x0803D000 .. 0x0803D7FF
// Hard-rejects any page_idx >= 2 or any address outside [0x0803C800, 0x0803D800).

#include "internal_flash.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

inline constexpr uint32_t kFlashBusyTimeoutLoops = 4000000u;
inline constexpr uint32_t kHsiReadyTimeoutLoops  = 100000u;

inline constexpr uint32_t kFlashSrClearMask =
    stm32::kFlashSrEop | stm32::kFlashSrPgErr | stm32::kFlashSrWrPrtErr;

inline constexpr uint32_t kFlashSrErrMask =
    stm32::kFlashSrPgErr | stm32::kFlashSrWrPrtErr;

bool resolve_page_addr(uint8_t page_idx, uintptr_t& out_addr) {
    if (page_idx == 0u) {
        out_addr = kInternalFlashConfigPage0;
        return true;
    }
    if (page_idx == 1u) {
        out_addr = kInternalFlashConfigPage1;
        return true;
    }
    return false;
}

bool is_allowed_flash_range(uintptr_t addr, size_t byte_len) {
    if (byte_len == 0u) {
        return false;
    }
    const uintptr_t end = addr + byte_len;
    if (end < addr) {
        return false; // overflow guard
    }
    return (addr >= kInternalFlashConfigBase) && (end <= kInternalFlashConfigEnd);
}

bool ensure_hsi_ready() {
    // PM0075 §2.3.1: HSI internal RC oscillator MUST be enabled for STM32F103
    // internal flash erase/program operations.
    auto* rcc = stm32::RCC();
    if ((rcc->CR & stm32::kRccCrHsiOn) == 0u) {
        stm32::reg_set(rcc->CR, stm32::kRccCrHsiOn);
    }
    for (uint32_t i = 0u; i < kHsiReadyTimeoutLoops; ++i) {
        if ((rcc->CR & stm32::kRccCrHsiRdy) != 0u) {
            return true;
        }
    }
    return false;
}

bool wait_flash_not_busy() {
    auto* flash = stm32::FLASH();
    for (uint32_t i = 0u; i < kFlashBusyTimeoutLoops; ++i) {
        if ((flash->SR & stm32::kFlashSrBsy) == 0u) {
            return true;
        }
    }
    return false;
}

// RAII guard that masks IRQs, unlocks FPEC via KEYR, and unconditionally clears
// PG/PER, re-locks FLASH->CR.LOCK, and restores PRIMASK on exit.
class FlashUnlockGuard {
public:
    FlashUnlockGuard() {
        if (!ensure_hsi_ready()) {
            return;
        }
        primask_ = stm32::save_and_disable_irq();
        irq_saved_ = true;

        if (!wait_flash_not_busy()) {
            return;
        }

        auto* flash = stm32::FLASH();
        if ((flash->CR & stm32::kFlashCrLock) != 0u) {
            flash->KEYR = stm32::kFlashKey1;
            flash->KEYR = stm32::kFlashKey2;
        }
        if ((flash->CR & stm32::kFlashCrLock) != 0u) {
            return; // Unlock failed
        }

        // Clear any stale EOP/PGERR/WRPRTERR flags (write-1-to-clear)
        flash->SR = kFlashSrClearMask;
        unlocked_ = true;
    }

    ~FlashUnlockGuard() {
        if (irq_saved_) {
            auto* flash = stm32::FLASH();
            stm32::reg_clear(flash->CR, stm32::kFlashCrPg | stm32::kFlashCrPer);
            stm32::reg_set(flash->CR, stm32::kFlashCrLock);
            stm32::dsb();
            stm32::isb();
            stm32::restore_irq(primask_);
        }
    }

    FlashUnlockGuard(const FlashUnlockGuard&) = delete;
    FlashUnlockGuard& operator=(const FlashUnlockGuard&) = delete;

    [[nodiscard]] bool ok() const { return unlocked_; }

private:
    uint32_t primask_   = 0u;
    bool     irq_saved_ = false;
    bool     unlocked_  = false;
};

} // namespace

bool internal_flash_read_page(uint8_t page_idx, uint8_t* dst, size_t len) {
    uintptr_t page_addr = 0u;
    if (!resolve_page_addr(page_idx, page_addr)) {
        return false;
    }
    if (len == 0u) {
        return true;
    }
    if (dst == nullptr || len > kInternalFlashPageSize) {
        return false;
    }
    if (!is_allowed_flash_range(page_addr, len)) {
        return false;
    }

    const auto* src = reinterpret_cast<const volatile uint8_t*>(page_addr);
    for (size_t i = 0u; i < len; ++i) {
        dst[i] = src[i];
    }
    return true;
}

bool internal_flash_erase_page(uint8_t page_idx) {
    uintptr_t page_addr = 0u;
    if (!resolve_page_addr(page_idx, page_addr)) {
        return false;
    }
    // Ironclad safety gate: page-aligned and strictly inside [0x0803C800, 0x0803D800)
    if ((page_addr & (kInternalFlashPageSize - 1u)) != 0u) {
        return false;
    }
    if (!is_allowed_flash_range(page_addr, kInternalFlashPageSize)) {
        return false;
    }

    uint32_t sr = 0u;
    bool busy_ok = false;
    {
        FlashUnlockGuard guard;
        if (!guard.ok()) {
            return false;
        }

        auto* flash = stm32::FLASH();
        stm32::reg_set(flash->CR, stm32::kFlashCrPer);
        flash->AR = static_cast<uint32_t>(page_addr);
        stm32::reg_set(flash->CR, stm32::kFlashCrStrt);
        stm32::dsb();

        busy_ok = wait_flash_not_busy();
        sr = flash->SR;
        stm32::reg_clear(flash->CR, stm32::kFlashCrPer);
        flash->SR = kFlashSrClearMask;
    }

    if (!busy_ok || (sr & kFlashSrErrMask) != 0u) {
        return false;
    }

    // Verify full 2 KiB page erased cleanly to 0xFFFF
    const auto* words = reinterpret_cast<const volatile uint16_t*>(page_addr);
    for (size_t i = 0u; i < (kInternalFlashPageSize / 2u); ++i) {
        if (words[i] != 0xFFFFu) {
            return false;
        }
    }
    return true;
}

bool internal_flash_write_halfwords(uint8_t page_idx, uint16_t offset,
                                    const uint16_t* data, size_t count) {
    uintptr_t page_addr = 0u;
    if (!resolve_page_addr(page_idx, page_addr)) {
        return false;
    }
    if ((offset & 1u) != 0u || offset > kInternalFlashPageSize) {
        return false;
    }
    if (count == 0u) {
        return true;
    }
    if (data == nullptr) {
        return false;
    }
    const size_t remaining_halfwords = (kInternalFlashPageSize - offset) / 2u;
    if (count > remaining_halfwords) {
        return false;
    }

    const uintptr_t base_addr = page_addr + offset;
    const size_t byte_len = count * 2u;
    if (!is_allowed_flash_range(base_addr, byte_len)) {
        return false;
    }

    // Program one 16-bit halfword per guarded transaction (~50 us each) so IRQs
    // (SysTick and USB-FS) can service cleanly between halfwords while keeping
    // FPEC strictly locked whenever we are not actively writing.
    for (size_t i = 0u; i < count; ++i) {
        const uintptr_t addr = base_addr + (i * 2u);
        if (!is_allowed_flash_range(addr, 2u)) {
            return false;
        }

        auto* target = reinterpret_cast<volatile uint16_t*>(addr);
        const uint16_t value = data[i];
        const uint16_t cur   = *target;

        // NOR flash rule: cannot overwrite already-programmed halfwords
        if (cur != 0xFFFFu) {
            return false;
        }
        if (value == 0xFFFFu) {
            continue; // Already erased to 0xFFFF
        }

        uint32_t sr = 0u;
        bool busy_ok = false;
        {
            FlashUnlockGuard guard;
            if (!guard.ok()) {
                return false;
            }

            auto* flash = stm32::FLASH();
            stm32::reg_set(flash->CR, stm32::kFlashCrPg);
            *target = value;
            stm32::dsb();

            busy_ok = wait_flash_not_busy();
            sr = flash->SR;
            stm32::reg_clear(flash->CR, stm32::kFlashCrPg);
            flash->SR = kFlashSrClearMask;
        }

        if (!busy_ok || (sr & kFlashSrErrMask) != 0u) {
            return false;
        }
        if (*target != value) {
            return false;
        }
    }

    return true;
}

} // namespace bsp

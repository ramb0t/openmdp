// SPDX-License-Identifier: MIT
// Clean-room bare-metal STM32F103 USB-FS CDC-ACM driver (RM0008 Ch. 23).
// VID 0x1209 / PID 0x0001 (OpenMDP), zero vendor HAL/StdPeriph, zero heap.

#include "usb_cdc.hpp"
#include "clock.hpp"
#include "regs.hpp"

namespace bsp {

namespace {

inline constexpr uint8_t  kUsbLpIrq           = 20u;
inline constexpr uint32_t kEnumTimeoutMs      = 2500u;

// USB_CNTR / USB_ISTR bit masks
inline constexpr uint16_t kCntrFres           = 0x0001u;
inline constexpr uint16_t kCntrPdwn           = 0x0002u;
inline constexpr uint16_t kCntrResetM         = 0x0400u;
inline constexpr uint16_t kCntrCtrM           = 0x8000u;

inline constexpr uint16_t kIstrReset          = 0x0400u;
inline constexpr uint16_t kIstrCtr            = 0x8000u;
inline constexpr uint16_t kIstrDir            = 0x0010u;

// USB_EPnR fields
inline constexpr uint16_t kEpRegRwMask        = 0x070Fu; // EP_TYPE | EP_KIND | EA
inline constexpr uint16_t kEpCtrMask          = 0x8080u; // CTR_RX | CTR_TX (write 1 = keep)
inline constexpr uint16_t kEpCtrRx            = 0x8000u;
inline constexpr uint16_t kEpCtrTx            = 0x0080u;
inline constexpr uint16_t kEpSetup            = 0x0800u;
inline constexpr uint16_t kEpDtogRx           = 0x4000u;
inline constexpr uint16_t kEpDtogTx           = 0x0040u;

inline constexpr uint16_t kEpTypeBulk         = 0x0000u;
inline constexpr uint16_t kEpTypeControl      = 0x0200u;
inline constexpr uint16_t kEpTypeInterrupt    = 0x0600u;

inline constexpr uint16_t kStatDisabled       = 0u;
inline constexpr uint16_t kStatStall          = 1u;
inline constexpr uint16_t kStatNak            = 2u;
inline constexpr uint16_t kStatValid          = 3u;

// PMA layout (USB-side byte offsets; BTABLE at 0x0000 for EP0..EP3 = 32 B)
inline constexpr uint16_t kPmaEp0Rx           = 0x0040u; // 64 B
inline constexpr uint16_t kPmaEp0Tx           = 0x0080u; // 64 B
inline constexpr uint16_t kPmaEp1Tx           = 0x00C0u; // 64 B (Bulk IN 0x81)
inline constexpr uint16_t kPmaEp2Rx           = 0x0100u; // 64 B (Bulk OUT 0x02)
inline constexpr uint16_t kPmaEp3Tx           = 0x0140u; // 16 B (Interrupt IN 0x83)
inline constexpr uint16_t kCountRx64          = 0x8400u; // BL_SIZE=1 (32B), NUM_BLOCK=1 -> 64 B

// Ring buffers (power-of-2 sizes in .bss, zero heap)
inline constexpr size_t   kRxRingSize         = 512u;
inline constexpr size_t   kRxRingMask         = kRxRingSize - 1u;
inline constexpr size_t   kTxRingSize         = 1024u;
inline constexpr size_t   kTxRingMask         = kTxRingSize - 1u;

// --- USB Descriptors (OpenMDP VID 0x1209 / PID 0x0001) ---

alignas(2) constexpr uint8_t kDevDesc[18] = {
    18u,        // bLength
    0x01u,      // bDescriptorType (DEVICE)
    0x00u, 0x02u, // bcdUSB 2.00
    0x02u,      // bDeviceClass (CDC)
    0x00u,      // bDeviceSubClass
    0x00u,      // bDeviceProtocol
    64u,        // bMaxPacketSize0
    0x09u, 0x12u, // idVendor  = 0x1209 (pid.codes)
    0x01u, 0x00u, // idProduct = 0x0001 (OpenMDP test PID)
    0x20u, 0x00u, // bcdDevice = 0.20
    1u,         // iManufacturer
    2u,         // iProduct
    3u,         // iSerialNumber
    1u,         // bNumConfigurations
};

alignas(2) constexpr uint8_t kCfgDesc[67] = {
    // Configuration Descriptor (9 B)
    9u, 0x02u,
    67u, 0u,    // wTotalLength = 67
    2u,         // bNumInterfaces = 2 (Comm + Data)
    1u,         // bConfigurationValue
    0u,         // iConfiguration
    0x80u,      // bmAttributes (bus powered)
    250u,       // bMaxPower (500 mA)

    // Interface 0: CDC Communications Class (9 B)
    9u, 0x04u,
    0u,         // bInterfaceNumber
    0u,         // bAlternateSetting
    1u,         // bNumEndpoints (EP3 IN Interrupt)
    0x02u,      // bInterfaceClass (CDC)
    0x02u,      // bInterfaceSubClass (ACM)
    0x01u,      // bInterfaceProtocol (AT commands)
    0u,

    // CDC Header Functional Descriptor (5 B)
    5u, 0x24u, 0x00u, 0x10u, 0x01u,

    // CDC Call Management Functional Descriptor (5 B)
    5u, 0x24u, 0x01u, 0x00u, 0x01u,

    // CDC Abstract Control Management Functional Descriptor (4 B)
    4u, 0x24u, 0x02u, 0x02u,

    // CDC Union Functional Descriptor (5 B)
    5u, 0x24u, 0x06u, 0x00u, 0x01u,

    // Endpoint 3 IN Interrupt (7 B)
    7u, 0x05u,
    0x83u,      // bEndpointAddress (EP3 IN)
    0x03u,      // bmAttributes (Interrupt)
    8u, 0u,     // wMaxPacketSize = 8
    16u,        // bInterval = 16 ms

    // Interface 1: CDC Data Class (9 B)
    9u, 0x04u,
    1u,         // bInterfaceNumber
    0u,         // bAlternateSetting
    2u,         // bNumEndpoints (EP1 IN + EP2 OUT)
    0x0Au,      // bInterfaceClass (CDC Data)
    0x00u,      // bInterfaceSubClass
    0x00u,      // bInterfaceProtocol
    0u,

    // Endpoint 2 OUT Bulk (7 B)
    7u, 0x05u,
    0x02u,      // bEndpointAddress (EP2 OUT)
    0x02u,      // bmAttributes (Bulk)
    64u, 0u,    // wMaxPacketSize = 64
    0u,

    // Endpoint 1 IN Bulk (7 B)
    7u, 0x05u,
    0x81u,      // bEndpointAddress (EP1 IN)
    0x02u,      // bmAttributes (Bulk)
    64u, 0u,    // wMaxPacketSize = 64
    0u,
};

constexpr uint8_t kStrLang[4] = {4u, 0x03u, 0x09u, 0x04u};

constexpr uint8_t kStrMfr[16] = {
    16u, 0x03u,
    'O', 0, 'p', 0, 'e', 0, 'n', 0, 'M', 0, 'D', 0, 'P', 0,
};

constexpr uint8_t kStrProd[24] = {
    24u, 0x03u,
    'O', 0, 'p', 0, 'e', 0, 'n', 0, 'M', 0, 'D', 0, 'P', 0,
    ' ', 0, 'M', 0, '0', 0, '1', 0,
};

uint8_t g_str_serial[18] = {
    18u, 0x03u,
    '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0, '0', 0,
};

// Default CDC line coding: 115200 baud, 1 stop, no parity, 8 data bits
uint8_t g_line_coding[7] = {0x00u, 0xC2u, 0x01u, 0x00u, 0x00u, 0x00u, 0x08u};

// Driver state
volatile UsbMode  g_usb_mode        = UsbMode::DisabledSwd;
uint32_t          g_enum_start_ms   = 0u;
volatile uint8_t  g_config_val      = 0u;
volatile uint8_t  g_pending_addr    = 0u;
volatile bool     g_expect_line_cod = false;

// EP0 multi-packet IN transfer state
const uint8_t*    g_ep0_tx_ptr      = nullptr;
uint16_t          g_ep0_tx_rem      = 0u;
bool              g_ep0_tx_zlp      = false;
uint8_t           g_ep0_scratch[2]  = {};

// Bulk rings & TX/RX flow control state
uint8_t           g_rx_ring[kRxRingSize]{};
volatile uint16_t g_rx_head         = 0u;
volatile uint16_t g_rx_tail         = 0u;
volatile bool     g_rx_nak_paused   = false;

uint8_t           g_tx_ring[kTxRingSize]{};
volatile uint16_t g_tx_head         = 0u;
volatile uint16_t g_tx_tail         = 0u;
volatile bool     g_tx_busy         = false;
volatile bool     g_tx_need_zlp     = false;
volatile uint32_t g_tx_bytes_total  = 0u;

// --- PMA 16-bit Access Helpers (32-bit stride in CPU address space) ---

inline volatile uint32_t* pma_entry(uint16_t usb_offset) {
    return reinterpret_cast<volatile uint32_t*>(
        stm32::kUsbPmaBase + (static_cast<uintptr_t>(usb_offset) * 2u));
}

inline void btable_set_tx(uint8_t ep, uint16_t addr, uint16_t count) {
    const uint16_t base = static_cast<uint16_t>(ep * 8u);
    *pma_entry(base + 0u) = addr;
    *pma_entry(base + 2u) = count;
}

inline void btable_set_tx_count(uint8_t ep, uint16_t count) {
    *pma_entry(static_cast<uint16_t>(ep * 8u + 2u)) = count;
}

inline void btable_set_rx(uint8_t ep, uint16_t addr, uint16_t count_reg) {
    const uint16_t base = static_cast<uint16_t>(ep * 8u);
    *pma_entry(base + 4u) = addr;
    *pma_entry(base + 6u) = count_reg;
}

inline uint16_t btable_get_rx_count(uint8_t ep) {
    return static_cast<uint16_t>(*pma_entry(static_cast<uint16_t>(ep * 8u + 6u)) & 0x03FFu);
}

void pma_write(uint16_t usb_offset, const uint8_t* src, uint16_t len) {
    volatile uint32_t* dst = pma_entry(usb_offset);
    uint16_t i = 0u;
    while (i + 1u < len) {
        const uint16_t word = static_cast<uint16_t>(src[i]) |
                              static_cast<uint16_t>(static_cast<uint16_t>(src[i + 1u]) << 8);
        *dst++ = word;
        i = static_cast<uint16_t>(i + 2u);
    }
    if (i < len) {
        *dst = static_cast<uint16_t>(src[i]);
    }
}

void pma_read(uint16_t usb_offset, uint8_t* dst, uint16_t len) {
    const volatile uint32_t* src = pma_entry(usb_offset);
    uint16_t i = 0u;
    while (i + 1u < len) {
        const uint16_t word = static_cast<uint16_t>(*src++);
        dst[i]      = static_cast<uint8_t>(word & 0xFFu);
        dst[i + 1u] = static_cast<uint8_t>(word >> 8);
        i = static_cast<uint16_t>(i + 2u);
    }
    if (i < len) {
        const uint16_t word = static_cast<uint16_t>(*src);
        dst[i] = static_cast<uint8_t>(word & 0xFFu);
    }
}

// --- EPnR Safe Helpers ---

inline void ep_clear_ctr_rx(uint8_t ep) {
    auto* usb = stm32::USB();
    const uint16_t cur = static_cast<uint16_t>(usb->EPR[ep]);
    usb->EPR[ep] = static_cast<uint16_t>((cur & kEpRegRwMask) | kEpCtrTx);
}

inline void ep_clear_ctr_tx(uint8_t ep) {
    auto* usb = stm32::USB();
    const uint16_t cur = static_cast<uint16_t>(usb->EPR[ep]);
    usb->EPR[ep] = static_cast<uint16_t>((cur & kEpRegRwMask) | kEpCtrRx);
}

inline void ep_set_tx_status(uint8_t ep, uint16_t stat) {
    auto* usb = stm32::USB();
    const uint16_t cur = static_cast<uint16_t>(usb->EPR[ep]);
    const uint16_t tog = static_cast<uint16_t>((cur ^ (stat << 4)) & 0x0030u);
    usb->EPR[ep] = static_cast<uint16_t>((cur & kEpRegRwMask) | kEpCtrMask | tog);
}

inline void ep_set_rx_status(uint8_t ep, uint16_t stat) {
    auto* usb = stm32::USB();
    const uint16_t cur = static_cast<uint16_t>(usb->EPR[ep]);
    const uint16_t tog = static_cast<uint16_t>((cur ^ (stat << 12)) & 0x3000u);
    usb->EPR[ep] = static_cast<uint16_t>((cur & kEpRegRwMask) | kEpCtrMask | tog);
}

void ep_config(uint8_t ep, uint16_t ep_type, uint16_t stat_rx, uint16_t stat_tx) {
    auto* usb = stm32::USB();
    const uint16_t cur = static_cast<uint16_t>(usb->EPR[ep]);
    // Clear DTOG_RX and DTOG_TX if currently set; toggle STAT_RX / STAT_TX to desired values
    const uint16_t dtog_clr = static_cast<uint16_t>(cur & (kEpDtogRx | kEpDtogTx));
    const uint16_t stat_tog = static_cast<uint16_t>(
        ((cur ^ (stat_rx << 12)) & 0x3000u) | ((cur ^ (stat_tx << 4)) & 0x0030u));
    // Clear any stale CTR_RX/CTR_TX (write 0) while setting EA and EP_TYPE
    usb->EPR[ep] = static_cast<uint16_t>(ep_type | (ep & 0x0Fu) | dtog_clr | stat_tog);
}

// --- Ring Buffer Helpers ---

inline size_t rx_ring_used() {
    return static_cast<size_t>((g_rx_head - g_rx_tail) & kRxRingMask);
}

inline size_t rx_ring_free() {
    return (kRxRingSize - 1u) - rx_ring_used();
}

inline size_t tx_ring_used() {
    return static_cast<size_t>((g_tx_head - g_tx_tail) & kTxRingMask);
}

// Must be called with interrupts disabled (or inside USB ISR)
void ep1_start_next_tx_locked() {
    if (g_usb_mode != UsbMode::Configured) {
        g_tx_busy = false;
        g_tx_need_zlp = false;
        return;
    }

    const size_t avail = tx_ring_used();
    if (avail > 0u) {
        uint8_t chunk[64];
        const uint16_t n = static_cast<uint16_t>(avail > 64u ? 64u : avail);
        uint16_t tail = g_tx_tail;
        for (uint16_t i = 0u; i < n; ++i) {
            chunk[i] = g_tx_ring[tail];
            tail = static_cast<uint16_t>((tail + 1u) & kTxRingMask);
        }
        g_tx_tail = tail;
        g_tx_bytes_total = g_tx_bytes_total + n;

        pma_write(kPmaEp1Tx, chunk, n);
        btable_set_tx_count(1u, n);
        g_tx_busy = true;
        // Exact 64-byte final packet requires a trailing ZLP so Linux cdc_acm flushes immediately
        g_tx_need_zlp = (n == 64u && tx_ring_used() == 0u);
        ep_set_tx_status(1u, kStatValid);
        return;
    }

    if (g_tx_need_zlp) {
        g_tx_need_zlp = false;
        btable_set_tx_count(1u, 0u);
        g_tx_busy = true;
        ep_set_tx_status(1u, kStatValid);
        return;
    }

    g_tx_busy = false;
}

// --- EP0 Control Transfer Helpers ---

void ep0_send_next_chunk() {
    if (g_ep0_tx_rem > 0u) {
        const uint16_t n = (g_ep0_tx_rem > 64u) ? 64u : g_ep0_tx_rem;
        pma_write(kPmaEp0Tx, g_ep0_tx_ptr, n);
        btable_set_tx_count(0u, n);
        g_ep0_tx_ptr += n;
        g_ep0_tx_rem = static_cast<uint16_t>(g_ep0_tx_rem - n);
        ep_set_tx_status(0u, kStatValid);
    } else if (g_ep0_tx_zlp) {
        g_ep0_tx_zlp = false;
        btable_set_tx_count(0u, 0u);
        ep_set_tx_status(0u, kStatValid);
    } else {
        // Expect status OUT ZLP from host
        ep_set_rx_status(0u, kStatValid);
    }
}

void ep0_start_in(const uint8_t* data, uint16_t len, uint16_t w_length) {
    const uint16_t send_len = (len < w_length) ? len : w_length;
    g_ep0_tx_ptr = data;
    g_ep0_tx_rem = send_len;
    g_ep0_tx_zlp = (send_len > 0u) && ((send_len % 64u) == 0u) && (send_len < w_length);
    if (send_len == 0u) {
        btable_set_tx_count(0u, 0u);
        ep_set_tx_status(0u, kStatValid);
    } else {
        ep0_send_next_chunk();
    }
}

void ep0_send_zlp() {
    g_ep0_tx_ptr = nullptr;
    g_ep0_tx_rem = 0u;
    g_ep0_tx_zlp = false;
    btable_set_tx_count(0u, 0u);
    ep_set_tx_status(0u, kStatValid);
}

void ep0_stall() {
    g_ep0_tx_ptr = nullptr;
    g_ep0_tx_rem = 0u;
    g_ep0_tx_zlp = false;
    ep_set_tx_status(0u, kStatStall);
    ep_set_rx_status(0u, kStatValid);
}

void handle_setup_packet() {
    uint8_t req[8]{};
    pma_read(kPmaEp0Rx, req, 8u);

    const uint8_t  bm_req_type = req[0];
    const uint8_t  b_request   = req[1];
    const uint16_t w_value     = static_cast<uint16_t>(req[2] | (static_cast<uint16_t>(req[3]) << 8));
    const uint16_t w_index     = static_cast<uint16_t>(req[4] | (static_cast<uint16_t>(req[5]) << 8));
    const uint16_t w_length    = static_cast<uint16_t>(req[6] | (static_cast<uint16_t>(req[7]) << 8));

    g_expect_line_cod = false;

    const uint8_t req_type = static_cast<uint8_t>((bm_req_type >> 5) & 0x03u);

    // --- Standard Requests (type == 0) ---
    if (req_type == 0u) {
        switch (b_request) {
            case 0x00u: // GET_STATUS
                g_ep0_scratch[0] = 0u;
                g_ep0_scratch[1] = 0u;
                ep0_start_in(g_ep0_scratch, 2u, w_length);
                return;

            case 0x01u: // CLEAR_FEATURE
                if (bm_req_type == 0x02u && w_value == 0u) {
                    const uint8_t ep_num = static_cast<uint8_t>(w_index & 0x0Fu);
                    if (ep_num == 1u) {
                        ep_config(1u, kEpTypeBulk, kStatDisabled, kStatNak);
                        g_tx_busy = false;
                        g_tx_need_zlp = false;
                    } else if (ep_num == 2u) {
                        ep_config(2u, kEpTypeBulk, kStatValid, kStatDisabled);
                        g_rx_nak_paused = false;
                    }
                }
                ep0_send_zlp();
                return;

            case 0x03u: // SET_FEATURE
                ep0_send_zlp();
                return;

            case 0x05u: // SET_ADDRESS (apply in DADDR after status IN completes!)
                g_pending_addr = static_cast<uint8_t>(w_value & 0x7Fu);
                ep0_send_zlp();
                return;

            case 0x06u: { // GET_DESCRIPTOR
                const uint8_t desc_type = static_cast<uint8_t>(w_value >> 8);
                const uint8_t desc_idx  = static_cast<uint8_t>(w_value & 0xFFu);
                if (desc_type == 0x01u) {
                    ep0_start_in(kDevDesc, sizeof(kDevDesc), w_length);
                    return;
                }
                if (desc_type == 0x02u) {
                    ep0_start_in(kCfgDesc, sizeof(kCfgDesc), w_length);
                    return;
                }
                if (desc_type == 0x03u) {
                    if (desc_idx == 0u) {
                        ep0_start_in(kStrLang, sizeof(kStrLang), w_length);
                        return;
                    }
                    if (desc_idx == 1u) {
                        ep0_start_in(kStrMfr, sizeof(kStrMfr), w_length);
                        return;
                    }
                    if (desc_idx == 2u) {
                        ep0_start_in(kStrProd, sizeof(kStrProd), w_length);
                        return;
                    }
                    if (desc_idx == 3u) {
                        ep0_start_in(g_str_serial, sizeof(g_str_serial), w_length);
                        return;
                    }
                }
                ep0_stall();
                return;
            }

            case 0x08u: // GET_CONFIGURATION
                g_ep0_scratch[0] = g_config_val;
                ep0_start_in(g_ep0_scratch, 1u, w_length);
                return;

            case 0x09u: // SET_CONFIGURATION
                g_config_val = static_cast<uint8_t>(w_value & 0xFFu);
                if (g_config_val != 0u) {
                    // Enable bulk & interrupt endpoints
                    btable_set_tx(1u, kPmaEp1Tx, 0u);
                    ep_config(1u, kEpTypeBulk, kStatDisabled, kStatNak);

                    btable_set_rx(2u, kPmaEp2Rx, kCountRx64);
                    ep_config(2u, kEpTypeBulk, kStatValid, kStatDisabled);

                    btable_set_tx(3u, kPmaEp3Tx, 0u);
                    ep_config(3u, kEpTypeInterrupt, kStatDisabled, kStatNak);

                    g_rx_nak_paused = false;
                    g_tx_busy       = false;
                    g_tx_need_zlp   = false;
                    g_usb_mode      = UsbMode::Configured;
                } else {
                    g_enum_start_ms = millis();
                    g_usb_mode = UsbMode::WaitingEnum;
                }
                ep0_send_zlp();
                return;

            case 0x0Au: // GET_INTERFACE
                g_ep0_scratch[0] = 0u;
                ep0_start_in(g_ep0_scratch, 1u, w_length);
                return;

            case 0x0Bu: // SET_INTERFACE
                ep0_send_zlp();
                return;

            default:
                ep0_stall();
                return;
        }
    }

    // --- CDC Class Requests (type == 1) ---
    if (req_type == 1u) {
        switch (b_request) {
            case 0x20u: // SET_LINE_CODING (expect 7-byte DATA OUT stage)
                if (w_length == 7u) {
                    g_expect_line_cod = true;
                    ep_set_rx_status(0u, kStatValid);
                } else {
                    ep0_send_zlp();
                }
                return;

            case 0x21u: // GET_LINE_CODING
                ep0_start_in(g_line_coding, sizeof(g_line_coding), w_length);
                return;

            case 0x22u: // SET_CONTROL_LINE_STATE (DTR = bit 0, RTS = bit 1)
                ep0_send_zlp();
                return;

            case 0x23u: // SEND_BREAK
                ep0_send_zlp();
                return;

            default:
                ep0_stall();
                return;
        }
    }

    ep0_stall();
}

void handle_usb_reset() {
    auto* usb = stm32::USB();
    usb->BTABLE = 0x0000u;

    btable_set_rx(0u, kPmaEp0Rx, kCountRx64);
    btable_set_tx(0u, kPmaEp0Tx, 0u);
    ep_config(0u, kEpTypeControl, kStatValid, kStatNak);

    // Disable data/notify endpoints until SET_CONFIGURATION
    ep_config(1u, kEpTypeBulk, kStatDisabled, kStatDisabled);
    ep_config(2u, kEpTypeBulk, kStatDisabled, kStatDisabled);
    ep_config(3u, kEpTypeInterrupt, kStatDisabled, kStatDisabled);

    g_config_val      = 0u;
    g_pending_addr    = 0u;
    g_expect_line_cod = false;
    g_ep0_tx_ptr      = nullptr;
    g_ep0_tx_rem      = 0u;
    g_ep0_tx_zlp      = false;
    g_tx_busy         = false;
    g_tx_need_zlp     = false;
    g_rx_nak_paused   = false;
    if (g_usb_mode == UsbMode::Configured || g_usb_mode == UsbMode::WaitingEnum) {
        g_enum_start_ms = millis();
        g_usb_mode = UsbMode::WaitingEnum;
    }

    // Enable USB function at address 0
    usb->DADDR = 0x0080u;
}

void handle_ep0_ctr(bool is_rx) {
    auto* usb = stm32::USB();
    const uint16_t epr = static_cast<uint16_t>(usb->EPR[0]);

    if (is_rx) {
        const bool is_setup = ((epr & kEpSetup) != 0u);
        ep_clear_ctr_rx(0u);
        if (is_setup) {
            handle_setup_packet();
        } else {
            if (g_expect_line_cod) {
                const uint16_t n = btable_get_rx_count(0u);
                if (n >= 7u) {
                    pma_read(kPmaEp0Rx, g_line_coding, 7u);
                }
                g_expect_line_cod = false;
                ep0_send_zlp();
            } else {
                // Status OUT ZLP complete; re-arm EP0 RX for next SETUP
                ep_set_rx_status(0u, kStatValid);
            }
        }
    } else {
        ep_clear_ctr_tx(0u);
        if (g_pending_addr != 0u) {
            usb->DADDR = static_cast<uint16_t>(0x0080u | g_pending_addr);
            g_pending_addr = 0u;
            ep_set_rx_status(0u, kStatValid);
        } else {
            ep0_send_next_chunk();
        }
    }
}

void handle_ep2_rx() {
    ep_clear_ctr_rx(2u);
    const uint16_t count = btable_get_rx_count(2u);
    if (count > 0u && count <= 64u) {
        uint8_t tmp[64];
        pma_read(kPmaEp2Rx, tmp, count);
        uint16_t head = g_rx_head;
        for (uint16_t i = 0u; i < count; ++i) {
            const uint16_t next = static_cast<uint16_t>((head + 1u) & kRxRingMask);
            if (next == g_rx_tail) {
                break; // Ring full (flow control prevents this under normal load)
            }
            g_rx_ring[head] = tmp[i];
            head = next;
        }
        g_rx_head = head;
    }

    if (rx_ring_free() >= 64u) {
        g_rx_nak_paused = false;
        ep_set_rx_status(2u, kStatValid);
    } else {
        // Leave EP2 in NAK until main loop drains space (USB hardware backpressure)
        g_rx_nak_paused = true;
    }
}

void power_down_and_float_usb() {
    // Disable USB_LP IRQ (IRQ 20) and clear any pending bit
    stm32::NVIC()->ICER[0] = (1u << kUsbLpIrq);
    stm32::NVIC()->ICPR[0] = (1u << kUsbLpIrq);

    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1UsbEn);
    stm32::USB()->CNTR  = static_cast<uint16_t>(kCntrFres | kCntrPdwn);
    stm32::USB()->ISTR  = 0u;
    stm32::USB()->DADDR = 0u;
    stm32::reg_clear(rcc->APB1ENR, stm32::kRccApb1UsbEn);

    // Release PA10 (D+ pull-up control), PA11 (USB_DM), PA12 (USB_DP) to IN_FLOATING.
    // SAFETY: NEVER touch PA13 (SWDIO) or PA14 (SWCLK), and NEVER touch PD11/GPIOD!
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopaEn | stm32::kRccApb2AfioEn);
    stm32::AFIO()->MAPR = stm32::kAfioMaprVal;
    stm32::gpio_config_pin(stm32::GPIOA(), 10u, stm32::kGpioInFloat);
    stm32::gpio_config_pin(stm32::GPIOA(), 11u, stm32::kGpioInFloat);
    stm32::gpio_config_pin(stm32::GPIOA(), 12u, stm32::kGpioInFloat);
}

void format_serial_descriptor(uint32_t uid_hash) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    for (int i = 0; i < 8; ++i) {
        const uint8_t nib = static_cast<uint8_t>((uid_hash >> (28 - i * 4)) & 0x0Fu);
        g_str_serial[2 + i * 2]     = static_cast<uint8_t>(kHex[nib]);
        g_str_serial[2 + i * 2 + 1] = 0u;
    }
}

} // namespace

void usb_cdc_init(uint32_t uid_hash) {
    format_serial_descriptor(uid_hash);

    g_rx_head        = 0u;
    g_rx_tail        = 0u;
    g_tx_head        = 0u;
    g_tx_tail        = 0u;
    g_tx_busy        = false;
    g_tx_need_zlp    = false;
    g_rx_nak_paused  = false;
    g_config_val     = 0u;

    // Boot-time SWD safety gate:
    // 1) CoreDebug->DHCSR bit 0 (C_DEBUGEN) == 1 -> SWD debugger is attached!
    // 2) Button D (PE3, active-low) held at boot -> manual SWD-safe override!
    const uint32_t dhcsr = *reinterpret_cast<const volatile uint32_t*>(stm32::kCoreDebugDhcsr);
    const bool dbg_attached = ((dhcsr & 0x00000001u) != 0u);
    const bool btn_d_held   = ((stm32::GPIOE()->IDR & (1u << 3)) == 0u);

    if (dbg_attached || btn_d_held) {
        power_down_and_float_usb();
        g_usb_mode = UsbMode::DisabledSwd;
        return;
    }

    auto* rcc = stm32::RCC();
    stm32::reg_set(rcc->APB2ENR, stm32::kRccApb2IopaEn | stm32::kRccApb2AfioEn);
    stm32::AFIO()->MAPR = stm32::kAfioMaprVal;

    // Clean 20 ms SE0 detach pulse (PA10 floating, PA11/PA12 driven LOW)
    stm32::gpio_config_pin(stm32::GPIOA(), 10u, stm32::kGpioInFloat);
    stm32::GPIOA()->BRR = (1u << 11) | (1u << 12);
    stm32::gpio_config_pin(stm32::GPIOA(), 11u, stm32::kGpioOutPp50);
    stm32::gpio_config_pin(stm32::GPIOA(), 12u, stm32::kGpioOutPp50);
    delay_ms(20u);

    // Enable USB-FS clock (PLL/1.5 = 48 MHz from clock.cpp) and release PA11/PA12 to USB AF
    stm32::reg_set(rcc->APB1ENR, stm32::kRccApb1UsbEn);
    stm32::gpio_config_pin(stm32::GPIOA(), 11u, stm32::kGpioAfPp50);
    stm32::gpio_config_pin(stm32::GPIOA(), 12u, stm32::kGpioAfPp50);

    // Power on USB transceiver (RM0008: clear PDWN while FRES=1, wait t_STARTUP >= 1 us)
    auto* usb = stm32::USB();
    usb->CNTR = kCntrFres;
    for (int i = 0; i < 200; ++i) {
        __asm__ volatile("nop");
    }
    usb->CNTR   = 0u;
    usb->ISTR   = 0u;
    usb->BTABLE = 0x0000u;

    // Enable CTR and RESET interrupts + NVIC IRQ 20
    usb->CNTR = static_cast<uint16_t>(kCntrCtrM | kCntrResetM);
    stm32::NVIC()->ICPR[0] = (1u << kUsbLpIrq);
    stm32::NVIC()->ISER[0] = (1u << kUsbLpIrq);

    // Assert external 1.5 kOhm D+ pull-up via PA10 HIGH (matches M01 bootloader 0x080066c6)
    stm32::GPIOA()->BSRR = (1u << 10);
    stm32::gpio_config_pin(stm32::GPIOA(), 10u, stm32::kGpioOutPp50);

    g_enum_start_ms = millis();
    g_usb_mode      = UsbMode::WaitingEnum;
}

void usb_cdc_tick() {
    if (g_usb_mode == UsbMode::WaitingEnum) {
        if ((millis() - g_enum_start_ms) >= kEnumTimeoutMs) {
            power_down_and_float_usb();
            g_usb_mode = UsbMode::TimedOutSwd;
        }
    }
}

bool usb_cdc_is_connected() {
    return g_usb_mode == UsbMode::Configured;
}

bool usb_cdc_read_byte(uint8_t& out) {
    stm32::disable_irq();
    if (g_rx_tail == g_rx_head) {
        stm32::enable_irq();
        return false;
    }
    out = g_rx_ring[g_rx_tail];
    g_rx_tail = static_cast<uint16_t>((g_rx_tail + 1u) & kRxRingMask);

    // Resume EP2 OUT if we had paused via NAK backpressure and now have >= 64 B free
    if (g_rx_nak_paused && g_usb_mode == UsbMode::Configured && rx_ring_free() >= 64u) {
        g_rx_nak_paused = false;
        ep_set_rx_status(2u, kStatValid);
    }
    stm32::enable_irq();
    return true;
}

size_t usb_cdc_write(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0u || g_usb_mode != UsbMode::Configured) {
        return 0u;
    }

    stm32::disable_irq();
    size_t written = 0u;
    uint16_t head = g_tx_head;
    while (written < len) {
        const uint16_t next = static_cast<uint16_t>((head + 1u) & kTxRingMask);
        if (next == g_tx_tail) {
            break;
        }
        g_tx_ring[head] = data[written++];
        head = next;
    }
    g_tx_head = head;

    if (!g_tx_busy && written > 0u) {
        ep1_start_next_tx_locked();
    }
    stm32::enable_irq();
    return written;
}

void usb_cdc_flush() {
    if (g_usb_mode != UsbMode::Configured) {
        return;
    }
    stm32::disable_irq();
    if (!g_tx_busy && (tx_ring_used() > 0u || g_tx_need_zlp)) {
        ep1_start_next_tx_locked();
    }
    stm32::enable_irq();
}

UsbMode usb_cdc_mode() {
    return g_usb_mode;
}

uint32_t usb_cdc_tx_bytes() {
    return g_tx_bytes_total;
}

} // namespace bsp

extern "C" __attribute__((used)) void USB_LP_CAN1_RX0_IRQHandler() {
    auto* usb = stm32::USB();
    const uint16_t istr = static_cast<uint16_t>(usb->ISTR);

    if ((istr & bsp::kIstrReset) != 0u) {
        usb->ISTR = static_cast<uint16_t>(~bsp::kIstrReset);
        bsp::handle_usb_reset();
    }

    // Drain all pending endpoint Correct Transfer (CTR) events
    uint16_t cur_istr = static_cast<uint16_t>(usb->ISTR);
    while ((cur_istr & bsp::kIstrCtr) != 0u) {
        const uint8_t ep    = static_cast<uint8_t>(cur_istr & 0x0Fu);
        const bool    is_rx = ((cur_istr & bsp::kIstrDir) != 0u);

        if (ep == 0u) {
            bsp::handle_ep0_ctr(is_rx);
        } else if (ep == 1u && !is_rx) {
            bsp::ep_clear_ctr_tx(1u);
            bsp::ep1_start_next_tx_locked();
        } else if (ep == 2u && is_rx) {
            bsp::handle_ep2_rx();
        } else {
            // Unexpected endpoint event: clear safely
            if (is_rx) {
                bsp::ep_clear_ctr_rx(ep);
            } else {
                bsp::ep_clear_ctr_tx(ep);
            }
        }
        cur_istr = static_cast<uint16_t>(usb->ISTR);
    }
}

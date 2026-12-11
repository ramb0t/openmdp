#pragma once

// SPDX-License-Identifier: MIT
// Clean-room Si24R1 / nRF24L01+ driver on remapped SPI1 (PB3-PB5, PA15 CSN, PD2 CE, PD6 IRQ).

#include <cstdint>

namespace bsp {

// Initializes remapped SPI1 (9 MHz Mode 0), GPIOs (leaving PD11 untouched!),
// and brings Si24R1 into powered-up standby (CONFIG=0x0E, CRC16, 2 Mbps).
void si24r1_init();

// SPI presence self-test: writes 5x 0xA5 to TX_ADDR (0x10) and reads back.
bool si24r1_probe();

// Transmits a 32-byte Enhanced ShockBurst packet on (rf_ch, addr[0..4]) with
// SETUP_RETR=0x1A (500 us x 10 retries) and RF_SETUP=0x0F (2 Mbps, max power).
// Returns true iff hardware auto-ACK (TX_DS) succeeded.
bool si24r1_tx_packet(uint8_t rf_ch, const uint8_t addr[5], const uint8_t pkt[32]);

// Switches Si24R1 immediately to RX mode (CONFIG=0x0F, RX_PW_P0=32, CE=1) on (rf_ch, addr).
void si24r1_start_rx(uint8_t rf_ch, const uint8_t addr[5]);

// Non-blocking check for RX_DR; if ready, reads 32 bytes into out_pkt, clears IRQ, returns true.
bool si24r1_poll_rx(uint8_t out_pkt[32]);

// Lowers CE, flushes FIFOs, and clears STATUS IRQ flags.
void si24r1_standby();

} // namespace bsp

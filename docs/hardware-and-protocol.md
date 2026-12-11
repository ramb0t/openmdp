# OpenMDP Hardware & Radio Protocol Reference

Hardware, peripheral register, memory-map, display-initialization, and 2.4 GHz radio protocol interoperability reference for the Miniware MDP-M01 controller (application firmware loaded at `0x08008000` behind the stock V3.64D DFU bootloader) and its paired modules (MDP-P905, MDP-P906, MDP-L1060).

Values below are documented from hardware interoperability measurements and published prior art ([`prior-art.md`](prior-art.md)). No vendor source code, font bitmaps, or GPL-3.0 code is included.

---

## 1. Platform Architecture & MCU Compatibility

### 1.1 Supported MCUs & Single-Binary Rules

Miniware has shipped the MDP-M01 across PCB revisions with two pin-compatible Cortex-M3/M4-class MCUs. Hardware probing on a development unit confirmed a genuine **STM32F103VCT6** (`DBGMCU_IDCODE = 0x10036414`, Cortex-M3 r1p1, 256 KiB flash, 48 KiB SRAM, readout protection OFF).

| Property | STM32F103VCT6 (early PCBs) | GD32F303VET6 (PCB v1.3+) | OpenMDP Constraint |
|---|---|---|---|
| Architecture | ARM Cortex-M3 | ARM Cortex-M4 | Compile as `-mcpu=cortex-m3 -mthumb -mfloat-abi=soft` |
| Flash size | 256 KiB (`0x08000000–0x0803FFFF`) | 512 KiB (`0x08000000–0x0807FFFF`) | Link for 256 KiB; never place code or data above `0x0803FFFF` |
| Flash page size | 2 KiB (`0x800`) | 2 KiB (`0x800`) | Erase/program in 2 KiB pages using 16-bit halfword writes |
| SRAM size | 48 KiB (`0x20000000–0x2000BFFF`) | 64 KiB (`0x20000000–0x2000FFFF`) | Link for 48 KiB SRAM; initial MSP = `0x2000C000` |
| Max SYSCLK used | 72 MHz | 72 MHz (capable of 120 MHz) | Run both at 72 MHz so USB = PLL/1.5 = 48 MHz |
| DMA2 controller | Present (5 channels) | Present (5 channels) | Available on both parts |

**Runtime MCU vendor detection** (CoreSight ROM table JEP-106 ID):

Read `PID4` (`0xE00FFFD0`), `PID1` (`0xE00FFFE4`), and `PID2` (`0xE00FFFE8`). When `PID2 & 0x08` (JEDEC assigned bit) is set:

```text
jep106 = ((PID4 & 0x0F) << 8) | (((PID2 & 0x07) << 5) | 0x01) | (PID1 >> 3)
```

Note: more cleanly, bit-field `((PID2 & 0x07) << 4) | (PID1 >> 4)` is the standard JEP-106 identity code; the formula above (`((PID2 & 0x07) * 0x20 + 1) | ((PID4 & 0x0F) << 8) | (PID1 >> 3)`) is the exact packed value used in stock diagnostics:
- `0x041`: STMicroelectronics (STM32F103)
- `0x7A3`: GigaDevice (GD32F303)
- `0x477`: Third-party compatible clone

**GD32F303 compatibility rules:**
1. **`AFIO->MAPR` `SWJ_CFG[26:24]` is write-only** on both STM32F103 and GD32F303 (reads back undefined/zero). Writing back a read-modify-write of `AFIO->MAPR` without explicitly setting `SWJ_CFG = 0b010` (`0x02000000`) can disable SWD or re-enable JTAG on `PB3`/`PB4`/`PA15`. Always construct `AFIO->MAPR` with `SWJ_CFG = 0b010` explicitly masked in on every write.
2. **Flash wait states:** Setting `FLASH->ACR = PRFTBE (0x10) | LATENCY_2 (0x02)` is required on STM32F103 at 72 MHz and is safe on GD32F303 (where wait-state bits are ignored/compatible at 72 MHz).
3. **Clock startup:** Poll `RCC_CR.HSERDY` and `RCC_CR.PLLRDY` with generous timeouts; never assume fixed cycle delays.
4. **No writes above `0x0803FFFF`:** Older stock firmware stored settings at `0x08070000` (512 KiB parts only). OpenMDP never accesses `0x08040000+`.

### 1.2 Bootloader Handoff Contract (V3.64D)

The factory bootloader (`0x08000000–0x08007FFF`) performs the following sequence on reset:
1. Configures clocks to 72 MHz (HSE 8 MHz × 9).
2. Enables clocks for `GPIOA`, `GPIOD`, `GPIOE`, `AFIO`, `USB`; sets `SWJ_CFG = 0b010` (JTAG off, SWD on); sets `PA10` high; drives `PD11` push-pull high then low (enabling peripheral power on PCB v1.21) and waits 50 ms; configures `PE2–PE6` as `IN_PU`.
3. Initializes FSMC Bank 1 NORSRAM1 and the ILI9341 panel (`PB1` reset, `PB11` backlight high) and draws the boot logo from `0x0803D800`.
4. Checks front-panel boot straps:
   - `PE5` held low: displays hardware info screen and halts.
   - `PE6` held low: enters USB DFU virtual-disk mode (skips app jump).
5. Validates the application vector table at `0x08008000`:
   ```text
   uint32_t app_msp = *(const uint32_t *)0x08008000;
   if ((app_msp & 0x2FFF0000) == 0x20000000) {
       __set_MSP(app_msp);
       ((void (*)(void))(*(const uint32_t *)0x08008004))();
   }
   ```
   **Consequence:** Initial MSP at `0x08008000` **must** satisfy `0x20000000 <= MSP <= 0x2000FFFF` (e.g., `0x2000C000` for 48 KiB SRAM). An MSP of `0x20010000` fails the mask check and traps the unit in DFU mode.

**Application startup hygiene (`Reset_Handler`):**
1. Disable interrupts (`__disable_irq()`), set `SCB->VTOR = 0x08008000`.
2. Clear all `NVIC->ICER[0..2]` and `NVIC->ICPR[0..2]`, stop SysTick (`SysTick->CTRL = 0`), and reset/disable USB before re-initializing it.
3. Re-initialize RCC/clocks cleanly, re-initialize FSMC and ILI9341 explicitly (do not rely solely on bootloader panel state), and **never** reset `GPIOD` or disturb `PD11` on standard M01 hardware.

---

## 2. Clock Tree

External crystal: **8.000 MHz HSE**.

| Clock Domain | Configuration | Frequency | Consumers |
|---|---|---|---|
| HSE | `RCC_CR.HSEON = 1`, wait `HSERDY` | 8 MHz | PLL input |
| PLL | `PLLSRC = HSE (1)`, `PLLXTPRE = /1 (0)`, `PLLMUL = ×9 (0b0111)` (`RCC_CFGR |= 0x001D0000`) | 72 MHz | SYSCLK, USB prescaler |
| Flash | `FLASH_ACR = PRFTBE (0x10) \| LATENCY=2 (0x02)` | 2 wait states | Required for `48 MHz < SYSCLK <= 72 MHz` |
| SYSCLK / HCLK (AHB) | `SW = PLL (0b10)`, `HPRE = /1 (0)` | **72 MHz** | CPU, FSMC, DMA1, DMA2 |
| PCLK2 (APB2) | `PPRE2 = /1 (0)` | **72 MHz** | GPIOA–E, AFIO, SPI1, ADC1 |
| PCLK1 (APB1) | `PPRE1 = /2 (0b100)` (`RCC_CFGR \|= 0x00000400`) | **36 MHz** | SPI2, USB APB interface |
| APB1 Timers | Auto `×2` because `PPRE1 != /1` | **72 MHz** | TIM2, TIM4, TIM5 |
| USBCLK | `USBPRE = 0` (PLL / 1.5) | **48 MHz** | USB-FS device peripheral |
| ADCCLK | `ADCPRE = /6 (0b10)` (`RCC_CFGR \|= 0x00008000`) | **12 MHz** | ADC1 (within 14 MHz STM32 spec; M01P battery monitor) |
| SPI1 SCK (Si24R1) | `PCLK2 / 8` (`BR = 0b010`) | **9 MHz** | Si24R1 / nRF24L01+ (max 10 MHz) |
| SPI2 SCK (W25Q64) | `PCLK1 / 4` (`BR = 0b001`) | **9 MHz** | W25Q64 NOR flash (OpenMDP deliberately uses `/4` = 9 MHz for signal margin; stock uses `/2` = 18 MHz) |
| SysTick | `HCLK / 8` (9 MHz) or `HCLK` (72 MHz) | 1 ms tick | System timebase (`LOAD = 71999` at HCLK) |
| IWDG | LSI (~40 kHz), `PR = 3` (`/32` = 1.25 kHz), `RLR = 2499` (`0x09C3`, 2500 ticks) | ~2.0 s nominal timeout | Bare-metal hardware watchdog enabled in `main_stm32.cpp`; frozen during SWD halt via `DBGMCU_CR.DBG_IWDG_STOP` (`bsp/stm32/iwdg.cpp`) |

---

## 3. Internal Flash Memory Map

Total usable flash on the baseline STM32F103VCT6: **256 KiB** (128 pages × 2 KiB).

| Address Range | Size | Pages | Owner | Access Rule in OpenMDP |
|---|---|---|---|---|
| `0x08000000–0x08007FFF` | 32 KiB | 0–15 | Factory DFU Bootloader (V3.64D) | **NEVER erase or write** |
| `0x08008000–0x0803BFFF` | 208 KiB | 16–119 | Application firmware (`VTOR = 0x08008000`) | OpenMDP code & rodata |
| `0x0803C000–0x0803C7FF` | 2 KiB | 120 | Stock M01 settings (first 96 B used) | **Read-only** (preserve stock pairing/settings) |
| `0x0803C800–0x0803D7FF` | 4 KiB | 121–122 | OpenMDP settings, soft limits, user cal | Read/write (2 × 2 KiB pages; blank `0xFF` on stock unit) |
| `0x0803D800–0x0803FFFF` | 10 KiB | 123–127 | Factory boot logo BMP (`8310 B` BMP, ends by `0x0803F9FF`) | **Leave untouched** |

*DFU bootloader bounds note:* The factory V3.64D bootloader enforces only `[0x08008000, 0x08040000)` — it will erase and program any page a `.HEX` file touches up to `0x0803FFFF`, including stock settings (`0x0803C000`), OpenMDP config (`0x0803C800`), and the boot logo (`0x0803D800`). `tools/make_dfu_hex.py` and `tools/flash_dfu.sh` enforce the stricter `[0x08008000, 0x0803C000)` app-slot boundary and `<= 16`-byte data records before flashing.

### 3.1 Stock Settings Page Layout (`0x0803C000`, Read-Only)

Stock firmware stores each field as little-endian 16-bit halfwords (`0xFFFF` = erased/empty). OpenMDP reads this page at boot (together with `RX_ADDR.TXT` on SPI flash) to inherit existing pairings, module types, and colours without ever modifying it.

| Offset | Size | Halfwords | Field | Encoding & Notes |
|---|---|---|---|---|
| `+0x00` | 48 B | 24 | Paired module UIDs | 6 slots × 4 bytes (`slot_uid[slot][0..3]`), stored 1 byte per halfword (low byte); any halfword `== 0xFFFF` marks that slot's UID empty |
| `+0x30` | 12 B | 6 | Channel colours | 6 × `uint16_t` RGB565 |
| `+0x3C` | 2 B | 1 | Buzzer volume | `0..5` (default `3`; `0` = mute) |
| `+0x3E` | 10 B | 5 | Unused gap | `0xFFFF` |
| `+0x48` | 12 B | 6 | Module types | 6 slots × 1 byte per halfword (`0` = empty, `1` = P905, `2` = P906, `3` = L1060) |
| `+0x54` | 2 B | 1 | Unused gap | End of the 42-halfword (`0x54` B) region migrated by stock from `0x08070000` on 512 KiB units |
| `+0x56` | 2 B | 1 | `Menu_Pos` | Low byte: `bits[7:5]` = UI page, `bit[4]` = sub-mode, `bits[3:0]` = item |
| `+0x58` | 4 B | 2 | `Grid_Pos` | Nibble-packed UI grid slot positions |
| `+0x5C` | 4 B | 2 | `Wave_Pos` | Nibble-packed UI wave slot positions (2 halfwords at `+0x5C` and `+0x5E`) |
| `+0x5E` | 2 B | 1 | `Language` | `0..3` (stock bug: overlaps `Wave_Pos`'s upper halfword at `+0x5E`) |

---

## 4. Complete Pinout & Peripheral Map

### 4.1 LCD — ILI9341 on FSMC Bank 1 NORSRAM1 (16-bit Intel 8080)

| Pin | Signal | Mode | Notes |
|---|---|---|---|
| `PD14` | `FSMC_D0` | `AF_PP` 50 MHz | LCD DB0 |
| `PD15` | `FSMC_D1` | `AF_PP` 50 MHz | LCD DB1 |
| `PD0` | `FSMC_D2` | `AF_PP` 50 MHz | LCD DB2 |
| `PD1` | `FSMC_D3` | `AF_PP` 50 MHz | LCD DB3 |
| `PE7`–`PE15` | `FSMC_D4`–`FSMC_D12` | `AF_PP` 50 MHz | LCD DB4–DB12 |
| `PD8` | `FSMC_D13` | `AF_PP` 50 MHz | LCD DB13 |
| `PD9` | `FSMC_D14` | `AF_PP` 50 MHz | LCD DB14 |
| `PD10` | `FSMC_D15` | `AF_PP` 50 MHz | LCD DB15 |
| `PD4` | `FSMC_NOE` | `AF_PP` 50 MHz | LCD `nRD` |
| `PD5` | `FSMC_NWE` | `AF_PP` 50 MHz | LCD `nWR` |
| `PD7` | `FSMC_NE1` | `AF_PP` 50 MHz | LCD `nCS` (Bank 1 Subbank 1, `0x60000000`) |
| `PD13` | `FSMC_A18` | `AF_PP` 50 MHz | LCD `RS` / `D/C` (`0` = command, `1` = data) |
| `PB1` | `LCD_nRST` | `Out_PP` 50 MHz | Active-low hardware reset |
| `PB11` | `LCD_BL` | `Out_PP` or `AF_PP` (`TIM2_CH4`) | Active-high backlight; `TIM2_CH4` available via `AFIO_MAPR.TIM2_REMAP = 0b10` (Partial Remap 2 only — never `0b11`, which collides with `PA15`/`PB3` SPI1 radio pins) for PWM dimming (note: stock app leaves `PB11` high as GPIO from bootloader and repurposes `TIM2` as a ~9.9 kHz tick timer) |

### 4.2 Radio — Si24R1 / nRF24L01+ on Remapped SPI1

Requires `AFIO->MAPR` with `SPI1_REMAP = 1` (`bit 0`) and `SWJ_CFG = 0b010` (`JTAG-DP disabled, SW-DP enabled`) so `PB3`, `PB4`, and `PA15` are released from JTAG while preserving SWD on `PA13`/`PA14`.

| Pin | Signal | Mode | Notes |
|---|---|---|---|
| `PB3` | `SPI1_SCK` | `AF_PP` 50 MHz | Remapped SPI1 clock (9 MHz = APB2/8); formerly JTAG `JTDO` |
| `PB4` | `SPI1_MISO` | `IN_PU` (or `IN_FLOATING`) | Remapped SPI1 MISO; formerly JTAG `NJTRST` |
| `PB5` | `SPI1_MOSI` | `AF_PP` 50 MHz | Remapped SPI1 MOSI |
| `PA15` | `RF_CSN` | `Out_PP` 50 MHz | Active-low SPI chip select, idle HIGH; formerly JTAG `JTDI` |
| `PD2` | `RF_CE` | `Out_PP` 50 MHz | Active-high TX/RX enable, idle LOW |
| `PD6` | `RF_IRQ` | `IN_PU` | Active-low push-pull interrupt (OpenMDP uses `IN_PU`; stock configures `IN_PD` — push-pull IRQ works with either) -> `EXTI6` falling edge (`AFIO_EXTICR2 = Port D`), NVIC `EXTI9_5_IRQn` (IRQ #23) |

**SPI1 settings:** Master, 2-line full duplex, 8-bit, MSB-first, Mode 0 (`CPOL = 0, CPHA = 0`), software NSS (`SSM = 1, SSI = 1`), prescaler `/8` (`BR = 0b010`, 9 MHz).

### 4.3 External SPI Flash — W25Q64 (8 MiB) on SPI2

| Pin | Signal | Mode | Notes |
|---|---|---|---|
| `PB12` | `FLASH_CS` | `Out_PP` 50 MHz | Active-low chip select, idle HIGH |
| `PB13` | `SPI2_SCK` | `AF_PP` 50 MHz | 9 MHz in OpenMDP (`APB1 / 4`; stock uses 18 MHz `APB1 / 2`) |
| `PB14` | `SPI2_MISO` | `IN_PU` | MISO |
| `PB15` | `SPI2_MOSI` | `AF_PP` 50 MHz | MOSI |

**SPI2 settings:** Master, 2-line full duplex, 8-bit, MSB-first, Mode 3 (`CPOL = 1, CPHA = 1`), software NSS, prescaler `/4` (`BR = 0b001`, 9 MHz in OpenMDP; stock uses `/2`, 18 MHz).
**Geometry:** 8 MiB (`0x800000` bytes), 2048 sectors × 4 KiB (`0x1000` bytes), 256-byte page program (`0x02`), 4 KiB sector erase (`0x20`), standard read (`0x03`), status reg (`0x05`), write enable (`0x06`), manufacturer/device ID (`0x90 00 00 00`). Hosts the FAT volume containing `RX_ADDR.TXT`.

### 4.4 Rotary Encoders — Kailh EN8080 Thumbwheels (Polled)

| Wheel | Pin A | Pin B | Mode | Stock Events |
|---|---|---|---|---|
| Left wheel (Navigation / Timebase) | `PC15` | `PC13` | `IN_PU` | `0x2001` (dec/left), `0x2002` (inc/right) |
| Right wheel (Value edit) | `PC0` | `PC1` | `IN_PU` | `0x2003` (dec), `0x2004` (inc) |

**Kailh EN8080 non-quadrature waveform & decoding rule:**

The Kailh EN8080 miniature thumbwheel is **not** a standard 90°-quadrature encoder. At rest in consecutive detents, `(A, B)` alternates between `00` and `11` (one half-cycle per detent). Because of the asymmetric internal contact geometry:
- In **Direction 1**, the `00 -> 11` transition is **simultaneous** (both A and B rise together within the sampling interval), while the `11 -> 00` transition is **staggered** (A and B fall at different times).
- In **Direction 2**, the `00 -> 11` transition is **staggered**, while the `11 -> 00` transition is **simultaneous** (both A and B fall together).

A standard quadrature decoder fails on the simultaneous edge because `00 <-> 11` is an illegal Gray-code jump carrying no direction.

**Verified decoding rule** (polled every **2 ms / 500 Hz** from a 1 ms timer ISR):

```text
cur  = read_pins(A, B)          // 2-bit sample
rise = cur & ~prev              // bits that transitioned 0 -> 1
fall = prev & ~cur              // bits that transitioned 1 -> 0
prev = cur

if (rise & MASK_A):
    if (rise & MASK_B)  -> emit DIR_DEC   // simultaneous rise (00 -> 11)
    else                -> emit DIR_INC   // staggered rise (A rose without B)

if (fall & MASK_A):
    if (fall & MASK_B)  -> emit DIR_INC   // simultaneous fall (11 -> 00)
    else                -> emit DIR_DEC   // staggered fall (A fell without B)
```

For Left wheel (`A = PC15`, `B = PC13`): `DIR_DEC = 0x2001`, `DIR_INC = 0x2002`.
For Right wheel (`A = PC0`, `B = PC1`): `DIR_DEC = 0x2003`, `DIR_INC = 0x2004`.
Note: Keep the sampling interval at **2 ms** (500 Hz): sampling much faster (e.g., 10 kHz) can split a "simultaneous" mechanical contact bounce across two samples and misclassify direction, while sampling much slower (>5 ms) can merge a staggered transition into a simultaneous one.

### 4.5 Front-Panel Buttons (Polled)

Polled every **20 ms** (50 Hz); long press triggers after `> 24` consecutive pressed scans (~480–500 ms).

| Pin | Key | Mode (M01) | Polarity | Stock Bootloader / App Role |
|---|---|---|---|---|
| `PE6` | Key 1 (Softkey 1, leftmost) | `IN_PU` | Active-LOW | Boot: hold for **DFU mode** |
| `PE5` | Key 2 (Softkey 2) | `IN_PU` | Active-LOW | Boot: hold for hardware info screen |
| `PE4` | Key 3 (Softkey 3) | `IN_PU` | Active-LOW | App: softkey 3; held while turning wheel alters step |
| `PE3` | Key 4 (Softkey 4) | `IN_PU` | Active-LOW | App: short = output toggle, long = GRID view |
| `PE2` | Key 5 (Softkey 5, rightmost) | `IN_PU` (M01) / `IN_PD` (M01P) | Active-LOW (M01) / **Active-HIGH (M01P)** | App: short = menu/settings, long = screenshot / M01P power-off |

### 4.6 Status LEDs & Buzzer (TIM4)

All three outputs share **TIM4** (`APB1` timer clock = **72 MHz**). Because TIM4 has a single `ARR` register, configure one shared PWM frequency (recommended: **4 kHz**, `PSC = 0`, `ARR = 17999`) for all three channels.

| Pin | Function | Timer Channel | Mode | Polarity (`TIM4->CCER`) | Notes |
|---|---|---|---|---|---|
| `PB6` | Blue LED | `TIM4_CH1` | `AF_PP` 50 MHz | **Active-LOW** (`CC1P = 1`, PWM1) | `CCR1 = 0` is OFF; higher `CCR1` = brighter |
| `PB8` | Red LED | `TIM4_CH3` | `AF_PP` 50 MHz | **Active-LOW** (`CC3P = 1`, PWM1) | `CCR3 = 0` is OFF; higher `CCR3` = brighter |
| `PB9` | Piezo Buzzer | `TIM4_CH4` | `AF_PP` 50 MHz | **Active-HIGH** (`CC4P = 0`, PWM1) | 4 kHz tone; `CCR4 = 0` is silent |

### 4.7 USB & SWD Pin-Sharing Rules

| Pin | USB / Power Function | Shared Function | Critical Rule |
|---|---|---|---|
| `PA11` | `USB_DM` (D−) | Wired to micro-USB D− alongside `PA13` (`SWDIO`) | Soft-disconnect by setting `USB->CNTR = FRES \| PDWN` and driving `PA11`/`PA12` `Out_PP` LOW for 200 ms, then re-enabling USB |
| `PA12` | `USB_DP` (D+) | Wired to micro-USB D+ alongside `PA14` (`SWCLK`) | Same as `PA11` |
| `PA13` | — | `SWDIO` (on micro-USB D−) | **NEVER** drive as GPIO output; **NEVER** set `SWJ_CFG = 0b100` |
| `PA14` | — | `SWCLK` (on micro-USB D+) | **NEVER** drive as GPIO output; **NEVER** set `SWJ_CFG = 0b100` |
| `PA10` | Bootloader sets `Out_PP` HIGH (M01); `IN_PU` on M01P | — | On M01, do not conflict with bootloader pull-up/enable behavior |

**Safe `AFIO->MAPR` write rule:**
Write `AFIO->MAPR` in one atomic assignment containing `SWJ_CFG = 0b010` (`0x02000000`) plus `SPI1_REMAP = 1` (`0x00000001`) (and `TIM2_REMAP` if using `PB11` PWM):

```text
// Example without TIM2 remap:
AFIO->MAPR = (2u << 24) | (1u << 0);            // SWJ_NOJTAG + SPI1_REMAP

// Example with TIM2 partial remap 2 (CH3/CH4 on PB10/PB11):
AFIO->MAPR = (2u << 24) | (2u << 8) | (1u << 0);
```

**SWD recovery friendliness:** Stock firmware runs an 8-second timer from boot; if USB does not enumerate within 8 s, it floats `PA10–PA14` (`IN_FLOATING`) and disables the USB interrupt so an SWD probe plugged into the micro-USB port can attach without fighting USB pull-ups. OpenMDP should implement the same safe fallback (or keep `PA13`/`PA14` untouched in SWD mode and disable USB when unattached).

### 4.8 Board Straps & Power-Path Pins

| Pin | Function | Mode | Polarity / Meaning |
|---|---|---|---|
| `PD11` | Power-path pin (M01P latch / bootloader-configured on M01) | Leave as bootloader set it on M01 | Bootloader drives `PD11` `Out_PP` HIGH briefly then LOW and waits 50 ms; exact peripheral rail assignment on standard M01 is unverified without a schematic. **On standard M01 (`PB10 == 0`), NEVER modify `PD11` or reset `GPIOD`.** On M01P (`PB10 == 1`), `PD11` is an active-HIGH battery power latch (HIGH = keep power latched on; LOW = power off when USB is absent); M01P battery operation is currently unsupported in OpenMDP. |
| `PB7` | Factory board / copyright strap | `IN_PD` | Stock firmware hangs with `"Piratic,Check Fireware"` if high. OpenMDP ignores it (read-only diagnostic at most). |
| `PB10` | Hardware variant strap | `IN_PD` | `0` = standard **MDP-M01**; `1` = **MDP-M01P** (battery variant). Gates `PE2` polarity and M01P-only pins (`PA0` `ADC1_IN0` battery voltage = `raw * 1.0735` mV, `PA1` charger/power path, `PA2`/`PA3`/`PA10` `IN_PU` status inputs). |

---

## 5. Exact LCD, FSMC & DMA2 Initialization

### 5.1 FSMC Memory-Mapped Addresses

FSMC Bank 1 NORSRAM1 starts at `0x60000000`. With 16-bit bus width (`MWID = 01`), internal HADDR bit `[19]` drives external pin `FSMC_A18` (`PD13`, LCD `RS`/`D/C`):

| Purpose | Address | `FSMC_A18` (`HADDR[19]`) | Access Width |
|---|---|---|---|
| Command register (`LCD_REG`) | `0x6007FFFE` | `0` (`0x0007FFFE` has bit 19 = 0) | `volatile uint16_t` |
| Data / GRAM (`LCD_RAM`) | `0x60080000` | `1` (`0x00080000` has bit 19 = 1) | `volatile uint16_t` |

*(Using `0x6007FFFE` and `0x60080000` lets a 2-element `struct { volatile uint16_t REG; volatile uint16_t RAM; }` sit at `0x6007FFFE`.)*

### 5.2 Verified FSMC Bank 1 NORSRAM1 Registers

Clocks required before writing FSMC registers:
- `RCC->AHBENR |= (1u << 8)` (`FSMCEN`) and `(1u << 1)` (`DMA2EN`)
- `RCC->APB2ENR |= (1u << 3) | (1u << 5) | (1u << 6)` (`IOPBEN | IOPDEN | IOPEEN`)

Exact register values matching the V3.64D bootloader:

| Register | Address | Value | Bit-Field Breakdown (at HCLK = 72 MHz, 13.89 ns/cycle) |
|---|---|---|---|
| `FSMC_BCR1` | `0xA0000000` | `0x00005011` | `MBKEN=1` (b0), `MUXEN=0`, `MTYP=00` (SRAM), `MWID=01` (16-bit, b4), `WREN=1` (b12), `EXTMOD=1` (b14, separate read/write timing) |
| `FSMC_BTR1` | `0xA0000004` | `0x00000F01` | Mode A read (`ACCMOD=00`): `ADDSET=1` -> `(ADDSET+1)` = 2 HCLK (~28 ns), `ADDHLD=0`, `DATAST=15` -> `(DATAST+1)` = 16 HCLK (~222 ns) |
| `FSMC_BWTR1` | `0xA0000104` | `0x00000300` | Mode A write (`ACCMOD=00`): `ADDSET=0` (1 HCLK), `ADDHLD=0`, `DATAST=3` (3 HCLK NWE-low / 4 HCLK data phase; full write cycle 5 HCLK ≈ 69 ns, meeting ILI9341 66 ns minimum) |

### 5.3 Hardware Reset & Panel ID Probe

1. Configure `PB11` (`Out_PP`) LOW (backlight off) and `PB1` (`Out_PP`).
2. Hardware reset pulse on `PB1`: drive LOW for ~20–25 ms (or >= 10 ms per ILI9341 spec), drive HIGH, and allow the ILI9341 reset-cancel period before `SLPOUT` (note: datasheet specifies up to 120 ms when resetting from Sleep Out).
3. Probe ILI9341 ID: write command `0xD3`, read 4 halfwords from `0x60080000`:
   - Read 0: dummy
   - Read 1: `0x00`
   - Read 2: `0x93` (high byte)
   - Read 3: `0x41` (low byte) -> combined ID `0x9341`.

### 5.4 Exact ILI9341 Initialization Sequence

Matching the panel register sequence used by the factory bootloader. Every command is written as a 16-bit halfword to `0x6007FFFE`; each parameter byte is written as a 16-bit halfword (`0x00xx`) to `0x60080000`.

| Step | Cmd | Register Name | Parameter Bytes (hex) | Notes |
|---:|---|---|---|---|
| 1 | `0xCF` | Power Control B | `00 C1 30` | |
| 2 | `0xED` | Power-on Sequence Control | `64 03 12 81` | |
| 3 | `0xE8` | Driver Timing Control A | `85 10 7A` | |
| 4 | `0xCB` | Power Control A | `39 2C 00 34 02` | |
| 5 | `0xF7` | Pump Ratio Control | `20` | |
| 6 | `0xEA` | Driver Timing Control B | `00 00` | |
| 7 | `0xC0` | Power Control 1 | `1B` | VRH = 4.20 V |
| 8 | `0xC1` | Power Control 2 | `01` | SAP/BT |
| 9 | `0xC5` | VCOM Control 1 | `30 30` | VMH / VML |
| 10 | `0xC7` | VCOM Control 2 | `B7` | VMF offset |
| 11 | `0x36` | Memory Access Control (init) | `48` | Overwritten in step 22 |
| 12 | `0x3A` | Pixel Format Set (`COLMOD`) | `55` | 16-bit RGB565 (DBI & DPI) |
| 13 | `0xB1` | Frame Rate Control (Normal) | `00 1A` | ~73 Hz |
| 14 | `0xB6` | Display Function Control | `0A A2` | |
| 15 | `0xF2` | 3Gamma Function Disable | `00` | Disabled |
| 16 | `0x26` | Gamma Set | `01` | Gamma curve 1 |
| 17 | `0xE0` | Positive Gamma Correction (15 B) | `0F 2A 28 08 0E 08 54 A9 43 0A 0F 00 00 00 00` | |
| 18 | `0xE1` | Negative Gamma Correction (15 B) | `00 15 17 07 11 06 2B 56 3C 05 10 0F 3F 3F 0F` | |
| 19 | `0x2B` | Page Address Set (`PASET`) | `00 00 01 3F` | `0..319` |
| 20 | `0x2A` | Column Address Set (`CASET`) | `00 00 00 EF` | `0..239` |
| 21 | `0x11` | Sleep Out (`SLPOUT`) | *(none)* | Followed by orientation + 120 ms wait |
| 22 | `0x36` | Memory Access Control (final) | `88` | Landscape (`MY=1, MX=0, MV=0, BGR=1`); see §5.5 |
| 23 | `0x2B` | Page Address Set (`PASET`) | `00 00 01 3F` | X window `0..319` |
| 24 | `0x2A` | Column Address Set (`CASET`) | `00 00 00 EF` | Y window `0..239` |
| 25 | — | Delay | **120 ms** | Required post-`SLPOUT` settle |
| 26 | `0x29` | Display On (`DISPON`) | *(none)* | |
| 27 | `0x2C` | Memory Write (`RAMWR`) + Backlight | 76,800 × `0x0000`, then `PB11 = 1` | Clear to black before enabling backlight |

### 5.5 Orientation & Coordinate System (`MADCTL`)

With the bootloader's final `MADCTL = 0x88` (`MY=1, MX=0, MV=0, ML=0, BGR=1, MH=0`):
- The physical 240×320 panel is mounted 90° rotated into a **320×240 landscape** viewport.
- Because `MV = 0`, hardware **Page Address (`0x2B`) is logical X (`0..319`)** and hardware **Column Address (`0x2A`) is logical Y (`0..239`)**.
- Sequential writes to `0x2C` (`RAMWR`) advance along **Y first (column-major vertical stripes)**, then X.

For OpenMDP's **row-major horizontal strip renderer** (advancing X first, then Y, with `0x2A` = X `0..319` and `0x2B` = Y `0..239`), OpenMDP uses `MADCTL = 0xA8` (`MY=1, MX=0, MV=1, BGR=1`), which preserves the identical upright 320×240 landscape orientation as the bootloader's `0x88` (`BGR = 1` bit 3 is mandatory for RGB565).

### 5.6 DMA2 Channel 1 Memory-to-FSMC Blit

Stock M01 uses **DMA2 Channel 1** in memory-to-memory mode (`CPAR1` = FSMC LCD data address, `CMAR1` = SRAM pixel buffer) to stream RGB565 halfwords at bus speed:

1. Enable DMA2 clock once at init: `RCC->AHBENR |= (1u << 1)`.
2. Issue `0x2B` / `0x2A` window commands for the target rectangle, then write `0x2C` (`RAMWR`) to `0x6007FFFE`.
3. Wait for any previous transfer to finish (`while (DMA2_Channel1->CNDTR != 0) {}`).
4. Configure and trigger DMA2 Channel 1:
   ```text
   DMA2_Channel1->CCR   = 0x00006590;          // disabled while configuring
   DMA2_Channel1->CPAR  = 0x60080000;          // FSMC LCD_RAM (fixed destination)
   DMA2_Channel1->CMAR  = (uint32_t)src_buf;   // SRAM uint16_t[] pixel buffer
   DMA2_Channel1->CNDTR = pixel_count;         // number of 16-bit pixels (max 65535)
   DMA2_Channel1->CCR   = 0x00006591;          // EN = 1 -> start transfer
   ```
5. Poll completion (`while (DMA2_Channel1->CNDTR != 0) {}`, or enable `TCIE` and handle `DMA2_Channel1_IRQn`), then clear flags in `DMA2->IFCR = 0x0F`.

**`DMA2_CCR1 = 0x6590` bit decode:**
- `MEM2MEM (b14) = 1`: memory-to-memory mode
- `PL (b13:12) = 10`: high priority
- `MSIZE (b11:10) = 01`: 16-bit memory transfers
- `PSIZE (b9:8) = 01`: 16-bit peripheral transfers
- `MINC (b7) = 1`: increment `CMAR` (pixel buffer)
- `PINC (b6) = 0`: fixed `CPAR` (`0x60080000`)
- `CIRC (b5) = 0`: single-shot
- `DIR (b4) = 1`: read from memory (`CMAR`) -> write to peripheral (`CPAR`)
- `EN (b0)`: `0` during setup (`0x6590`), `1` to launch (`0x6591`)

*(Note: For solid fills of a constant RGB565 colour, clear `MINC` (`CCR = 0x6510 -> 0x6511`) and point `CMAR` to a single `uint16_t` color word.)*

---

## 6. Si24R1 / nRF24L01+ Radio Protocol

### 6.1 RF Physical & Link-Layer Configuration

SPI register commands: Read reg `0x00 | addr`, Write reg `0x20 | addr`, `R_RX_PAYLOAD = 0x61`, `W_TX_PAYLOAD = 0xA0`, `FLUSH_TX = 0xE1`, `FLUSH_RX = 0xE2`.

Presence self-test: write 5 × `0xA5` to `TX_ADDR (0x10)` and read back 5 bytes; all must equal `0xA5`.

| Register | Addr | TX Mode | RX Mode | Meaning |
|---|---|---|---|---|
| `CONFIG` | `0x00` | `0x0E` | `0x0F` | `EN_CRC=1`, `CRCO=1` (16-bit CRC), `PWR_UP=1`, `PRIM_RX=0` (TX) / `1` (RX), all IRQs unmasked |
| `EN_AA` | `0x01` | `0x01` | `0x01` | Enhanced ShockBurst Auto-ACK on Pipe 0 |
| `EN_RXADDR` | `0x02` | `0x01` | `0x01` | Enable Pipe 0 |
| `SETUP_AW` | `0x03` | *(0x03 default)* | *(0x03 default)* | 5-byte address width |
| `SETUP_RETR` | `0x04` | `0x1A` | *(unchanged)* | `ARD = 0b0001` (500 µs), `ARC = 0b1010` (10 auto-retries) |
| `RF_CH` | `0x05` | `ch` | `ch` | Frequency = `2400 + ch` MHz (`5..78` normal, `78` / `0x4E` pairing) |
| `RF_SETUP` | `0x06` | `0x0F` | `0x0F` | **2 Mbps** (`RF_DR_HIGH=1`), max TX power (`RF_PWR=11`: 0 dBm nRF24 / +7 dBm Si24R1), `LNA_HCURR=1` |
| `RX_ADDR_P0` | `0x0A` | `addr[0..4]` | `addr[0..4]` | 5-byte slot address (wire LSB first) |
| `TX_ADDR` | `0x10` | `addr[0..4]` | *(unchanged)* | Same 5-byte slot address (required for ESB Auto-ACK) |
| `RX_PW_P0` | `0x11` | *(unchanged)* | `0x20` | **32-byte static payload** |

**Half-duplex poll/reply transaction cycle (`EXTI6` falling edge on `PD6`):**
1. Clear `STATUS` (`0x07`) flags by writing back `STATUS`, flush RX (`0xE2`) & TX (`0xE1`), configure TX mode for target slot (`ch`, `addr[0..4]`), set `CE = 0`, write 32 bytes via `W_TX_PAYLOAD (0xA0)`, pulse/raise `CE = 1`.
2. On `EXTI6` interrupt, read `STATUS (0x07)`:
   - **`TX_DS` (bit 5 = `0x20`)**: Hardware ESB ACK received from module. Clear `STATUS` (`0x70`), switch immediately to RX mode on the same `(ch, addr)` to receive the module's 32-byte reply payload. Start RX timeout watchdog (stock uses 6 × 10 ms = 60 ms in normal mode; 4 × 300 ms = 1200 ms in pairing mode).
   - **`RX_DR` (bit 6 = `0x40`)**: Read 32 bytes via `R_RX_PAYLOAD (0x61)`, flush RX (`0xE2`), clear `STATUS` (`0x70`), verify `xor88` checksum, dispatch command handler, reset slot miss counter, mark slot online, and advance scheduler.
   - **`MAX_RT` (bit 4 = `0x10`)**: No hardware ACK after 10 retries. Flush RX & TX, clear `STATUS` (`0x70`), increment slot miss counter, mark offline if threshold exceeded (stock: 20 misses, or 244 on selected slot during UI edit/test), and advance scheduler.

### 6.2 UID Hash, Channel & Slot Address Derivation

The M01's 32-bit serial/hash is computed with **BKDR-131** over the 12 bytes of the MCU's 96-bit Unique Device ID at `0x1FFFF7E8..0x1FFFF7F3` (in little-endian byte order of `UID[0]`, `UID[1]`, `UID[2]`):

```text
uint32_t h = 0;
if (*(const uint32_t *)0x1FFFF7E8 != 0) {
    const uint8_t *uid = (const uint8_t *)0x1FFFF7E8;
    for (int i = 0; i < 12; i++) {
        h = h * 131u + uid[i];          // 32-bit unsigned wrap
    }
}
```

From `h`:
- **Default RF channel** (`5..78`, i.e., `2405..2478 MHz`):
  ```text
  rf_ch = (uint8_t)(((h & 0xFFu) * 73u) / 255u + 5u);
  ```
- **5-byte base address** (`addr[0..4]` in nRF24 SPI/register LSB-first order):
  ```text
  base[0] = (uint8_t)((h & 0xF0u) + 1u);
  base[1] = (uint8_t)((h >>  0) & 0xFFu);
  base[2] = (uint8_t)((h >>  8) & 0xFFu);
  base[3] = (uint8_t)((h >> 16) & 0xFFu);
  base[4] = (uint8_t)((h >> 24) & 0xFFu);
  ```
  Each paired slot `s` (`0..5`) shares `base[1..4]` and `rf_ch`, and gets a distinct `addr[0]` starting from `base[0]` (`base[0] + s` on bulk reset, or first unused byte in `[base[0]..0xFE]` wrapping to `[1..base[0]-1]` during auto-pair).

**`RX_ADDR.TXT` format (SPI flash FAT root, read-only in OpenMDP):**
Each paired slot `N` (`1..6`) is written in **MSB-first** byte order (`addr[4]:addr[3]:addr[2]:addr[1]:addr[0]`):
```text
Addr1=4b:aa:43:ee:e1
Freq1[2405,2478]MHz=2473
```
*(Synthetic worked example: `UID = 0102030405060708090a0b0c` -> `h = 0x4BAA43EE` -> `rf_ch = ((0xEE * 73) / 255) + 5 = 73` (`2473 MHz`), `base[0..4] = {0xE1, 0xEE, 0x43, 0xAA, 0x4B}`, formatted as `4b:aa:43:ee:e1`.)*

### 6.3 Frame Envelope & Checksum

Every 32-byte radio payload has the layout:

| Byte Index | Field | Description |
|---|---|---|
| `0` | `cmd` | Frame type (`0x05`..`0x0A`) |
| `1` | `len` | Payload length `N` in bytes (`0 <= N <= 29`) |
| `2 .. N+1` | `payload[0..N-1]` | Command-specific body |
| `N+2` | `chk` | `XOR(frame[0 .. N+1]) ^ 0x88` |
| `N+3 .. 31` | `pad` | Zero-padded (`0x00`) to 32 bytes |

```text
uint8_t rf_xor88(const uint8_t *buf, size_t count) {
    uint8_t x = 0;
    for (size_t i = 0; i < count; i++) x ^= buf[i];
    return x ^ 0x88u;
}
// Valid frame iff buf[1] <= 29 && rf_xor88(buf, buf[1] + 2) == buf[buf[1] + 2]
```

### 6.4 Packed BCD Encodings

All multi-byte BCD fields are big-endian (most-significant decimal digit first):

| Name | Bytes | Digits | Range | Byte Layout (`d5..d0` = decimal digits, MSD..LSD) |
|---|---:|---:|---|---|
| **BCD4** | 2 | 4 | `0..9999` | `b0 = (d3 << 4) \| d2`, `b1 = (d1 << 4) \| d0` |
| **BCD5** | 3 | 5 | `0..99999` (or `0..65535` u16) | `b0 = d4` *(low nibble only)*, `b1 = (d3 << 4) \| d2`, `b2 = (d1 << 4) \| d0` |
| **BCD6** | 3 | 6 | `0..999999` | `b0 = (d5 << 4) \| d4`, `b1 = (d3 << 4) \| d2`, `b2 = (d1 << 4) \| d0` |

Decode formulas:
- `BCD4(b0, b1) = (b0>>4)*1000 + (b0&0xF)*100 + (b1>>4)*10 + (b1&0xF)`
- `BCD5(b0, b1, b2) = b0*10000 + (b1>>4)*1000 + (b1&0xF)*100 + (b2>>4)*10 + (b2&0xF)`
- `BCD6(b0, b1, b2) = (b0>>4)*100000 + (b0&0xF)*10000 + (b1>>4)*1000 + (b1&0xF)*100 + (b2>>4)*10 + (b2&0xF)`

### 6.5 Pairing Protocol (`cmd 0x05` & `cmd 0x06`)

Pairing runs on broadcast channel **`78` (`0x4E`, 2478 MHz)** and address **`FF:FF:FF:FF:FF`**.

1. **M01 -> Module Beacon (`0x05`)**:
   - `[0]=0x05`, `[1]=0x01`, `[2]=0x4D` (`'M'`), `[3]=chk` (`0x05 ^ 0x01 ^ 0x4D ^ 0x88 = 0xC1`).
2. **Module -> M01 Pair Request (`0x05`)**:
   - `[0]=0x05`, `[1]=len`, `[2..5]=module_uid[0..3]` (4-byte module UID), `[len+2]=chk`.
   - M01 matches `module_uid` against existing paired slots (re-sending that slot's assignment if already paired) or allocates the first free slot `0..5`.
3. **M01 -> Module Address Assignment (`0x06`)**:
   - `[0]=0x06`, `[1]=0x06`, `[2..6]=slot_addr[0..4]` (5-byte nRF24 address, LSB-first), `[7]=slot_rf_ch` (`5..78`), `[8]=chk`.
4. **Module -> M01 Assignment ACK (`0x06`)**:
   - `[0]=0x06`, `[1]=len`:
     - If `len == 0x03`: `[2..3]` status/ack bytes, **`[4] = module_type`** (`1` = P905, `2` = P906, `3` = L1060).
     - If `len == 0x02`: legacy P905 ack -> **`module_type = 1` (P905)**.

### 6.6 Info, Colour & Calibration Query (`cmd 0x09`)

Sent on the slot's paired `(ch, addr)` at boot, whenever a slot comes back online from offline, or whenever its channel colour changes.

**M01 -> Module (`0x09`, `len = 0x08`):**

| Byte | Field | Notes |
|---|---|---|
| `0` | `0x09` | Command |
| `1` | `0x08` | Payload length |
| `2..5` | `uid[0..3]` | Target module 4-byte UID |
| `6` | `slot` | Slot index `0..5` |
| `7` | `selected` | `1` if this slot is currently selected on M01, else `0` (see §7.1) |
| `8` | `color_hi` | Channel RGB565 colour high byte (`rgb565 >> 8`) |
| `9` | `color_lo` | Channel RGB565 colour low byte (`rgb565 & 0xFF`) |
| `10` | `chk` | `rf_xor88(buf, 10)` |

**Module -> M01 Reply (`0x09`):**

First verify `buf[2..5]` matches the slot's expected 4-byte UID (if the slot's stored UID is `00:00:00:00`, learn `buf[2..5]` from the first valid reply).

| Reply `len` (`buf[1]`) | Module | Byte Layout |
|---|---|---|
| `0x05` | Legacy P905 (no cal) | `[2..5]=uid`, `[6]=error_flag`, `type = 1` |
| `0x06` | L1060 (no ADC cal) | `[2..5]=uid`, `[6]=error_flag`, `[7]=module_type (3)` |
| `0x0D` (13) | Legacy P905 (with cal) | `[2..5]=uid`, `[6]=error_flag`, `[7..8]=v_off`, `[9..10]=v_gain`, `[11..12]=i_off`, `[13..14]=i_gain` (all `u16 BE`), `type = 1` |
| `0x0E` (14) | P905 / P906 (with cal) | `[2..5]=uid`, `[6]=error_flag`, `[7..8]=v_off`, `[9..10]=v_gain`, `[11..12]=i_off`, `[13..14]=i_gain` (all `u16 BE`), `[15]=module_type (1 or 2)` |

For PSUs (`type == 1` or `2`), keep querying `0x09` until both `v_gain != 0` and `i_gain != 0`. For L1060 (`type == 3`), one valid `0x09` clears the info-query flag.

### 6.7 PSU Poll, Telemetry (`cmd 0x07`) & Wave (`cmd 0x08`)

**M01 -> Module Poll (`0x07`, `len = 0x06`):**

| Byte | `0` | `1` | `2..5` | `6` | `7` | `8` |
|---|---|---|---|---|---|---|
| Value | `0x07` | `0x06` | `uid[0..3]` | `slot (0..5)` | `selected (0/1)` | `rf_xor88(buf, 8)` |

**Module -> M01 Telemetry Reply (`0x07`):**

| Bytes | Size | Field | Encoding / Values |
|---|---:|---|---|
| `0` | 1 | `cmd` | `0x07` |
| `1` | 1 | `len` | `0x16` (22 B base), `0x1B` (27 B P905 + echo), or `0x1C` (28 B P906 + echo) |
| `2` | 1 | `error` | `0` = OK, `1` = fault/error |
| `3` | 1 | `locked` | `0` = unlocked, `1` = panel locked |
| `4..5` | 2 | `temp` | **BCD4**, units `0.1 °C` (e.g., `02 75` -> `27.5 °C`) |
| `6` | 1 | `mode` | `0x00` = OFF, `0x01` = CC (on), `0x02` = CV (on), `0x03` = ON, `0xFF` = ERR (off). Output is ON iff `mode != 0x00 && mode != 0xFF` |
| `7..9` | 3 | `vin_mv` | **BCD5**, input voltage in mV |
| `10..11` | 2 | `iin_ma` | **BCD4**, input current in mA |
| `12..23` (`0x0C..0x17`) | 12 | `samples[0..3]` | **4 × 3-byte** packed 12-bit `(v_raw, i_raw)` samples (chronological; sample 3 at `0x15..0x17` is newest) |
| `24..26` (`0x18..0x1A`) | 3 | `set_mv` *(if `len >= 0x1B`)* | **BCD5**, echoed voltage setpoint in mV |
| `27..28` (`0x1B..0x1C`) | 2 | `set_ma` *(if `len == 0x1B`, i.e., P905)* | **BCD4**, echoed current setpoint in mA (`0..5000`) |
| `27..29` (`0x1B..0x1D`) | 3 | `set_ma` *(if `len == 0x1C`, i.e., P906)* | **BCD5**, echoed current setpoint in mA (`0..10000`) |
| `len+2` | 1 | `chk` | `rf_xor88(buf, len + 2)` |

**3-byte packed 12-bit PSU sample layout** (`s = &buf[off]`):
```text
v12 = ((uint16_t)s[0] << 4) | (s[1] >> 4);         // 12-bit unsigned (0..4095)
i12 = (((uint16_t)s[1] & 0x0Fu) << 8) | s[2];      // 12-bit unsigned (0..4095)
```

**Exact PSU calibration conversion formulas:**

```text
// Voltage (mV) — identical for P905 and P906:
uint32_t v_scaled = (uint32_t)v12 << 4;            // v12 * 16
if (v_scaled <= cal_v_off) {
    v_mv = 0;
} else {
    double v = ((double)(v_scaled - cal_v_off) * (double)cal_v_gain) / 100000.0;
    v_mv = (uint16_t)(v + 0.5);                    // round to nearest mV
}

// Current (mA) — P906 (type == 2) multiplies by 2.0!
uint32_t i_scaled = (uint32_t)i12 << 2;            // i12 * 4
if (i_scaled <= cal_i_off) {
    i_ma = 0;
} else {
    double i = ((double)(i_scaled - cal_i_off) * (double)cal_i_gain) / 100000.0;
    if (module_type == 2) {                        // P906 10 A scale factor
        i *= 2.0;
    }
    i_ma = (uint16_t)(i + 0.5);                    // round to nearest mA
}
```

*Integer equivalent (no floating point required on Cortex-M3):*
- `v_mv = (uint16_t)(((uint64_t)(v_scaled - cal_v_off) * cal_v_gain + 50000u) / 100000u)`
- `i_ma (P905) = (uint16_t)(((uint64_t)(i_scaled - cal_i_off) * cal_i_gain + 50000u) / 100000u)`
- `i_ma (P906) = (uint16_t)(((uint64_t)(i_scaled - cal_i_off) * cal_i_gain * 2u + 50000u) / 100000u)`

*(Quirk in stock M01: stock adds `+0.5` rounding for all selected-slot samples and for unselected P905 current, but truncates unselected voltage and unselected P906 current. OpenMDP should round consistently with `+50000 / 100000` for all slots.)*

**PSU Wave Burst Reply (`0x08`):**
Wire format for optional burst wave frames (`0x08`):
- `[0]=0x08`, `[1]=len` (`1 + 3*count`, up to 9 samples), `[2]=error`, `[3 .. 3+3*count-1]` = `count` packed 3-byte 12-bit `(v12, i12)` samples decoded with the exact same PSU calibration formula, `[len+2]=chk`.

### 6.8 L1060 Electronic Load Poll & Telemetry (`cmd 0x0A`)

**M01 -> Module Poll (`0x0A`, `len = 0x06`):**

| Byte | `0` | `1` | `2..5` | `6` | `7` | `8` |
|---|---|---|---|---|---|---|
| Value | `0x0A` | `0x06` | `uid[0..3]` | `slot (0..5)` | `selected (0/1)` | `rf_xor88(buf, 8)` |

**Module -> M01 Telemetry Reply (`0x0A`):**

| Bytes | Size | Field | Encoding / Values |
|---|---:|---|---|
| `0` | 1 | `cmd` | `0x0A` |
| `1` | 1 | `len` | `0x17` (23 B base) or `0x1C` (28 B with 1 setpoint echo TLV) |
| `2` | 1 | `error` | `0` = OK, `1` = fault/error |
| `3` | 1 | `locked` | `0` = unlocked, `1` = panel locked |
| `4..5` | 2 | `temp` | **BCD4**, units `0.1 °C` |
| `6` | 1 | `mode_out` | High nibble `(b >> 4)` = mode (`0` = CC, `1` = CV, `2` = CR, `3` = CP); Low nibble `(b & 0x0F)` = output (`0` = OFF, `1` = ON) |
| `7..9` | 3 | `vin_mv` | **BCD5**, L1060 USB-C supply voltage in mV |
| `10..11` | 2 | `aux_ma` | **BCD4**, L1060 auxiliary current field in mA |
| `12..14` | 3 | `aux_mv` | **BCD5**, L1060 auxiliary voltage field in mV (remote sense / secondary V) |
| `15..24` (`0x0F..0x18`) | 10 | `samples[0..1]` | **2 × 5-byte** pre-calibrated decimal `(v_mv, i_ma)` terminal samples (sample 0 at `0x0F..0x13`, newest sample 1 at `0x14..0x18`) |
| `25` (`0x19`) | 1 | `echo_reg` *(if `len >= 0x1C && echo_len == 0x03`)* | Echoed register tag: `0x02` (I), `0x03` (V), `0x0D` (R), or `0x0E` (P) |
| `26` (`0x1A`) | 1 | `echo_len` *(if `len >= 0x1C`)* | Value byte count (`0x03`) |
| `27..29` (`0x1B..0x1D`) | 3 | `echo_val` *(if `len >= 0x1C && echo_len == 0x03`)* | Encoded value matching `echo_reg` (see table below) |
| `len+2` | 1 | `chk` | `rf_xor88(buf, len + 2)` |

**5-byte L1060 decimal sample decoding** (`s = &buf[off]`, pre-calibrated on the L1060 — no M01 gain/offset scaling):
```text
// Note: each byte is a binary integer 0..99 (two decimal digits per byte, NOT nibble BCD!)
uint16_t v_mv = (uint16_t)s[0] * 1000u + (uint16_t)s[1] * 10u + (s[2] / 10u);
uint16_t i_ma = (uint16_t)(s[2] % 10u) * 10000u + (uint16_t)s[3] * 100u + (uint16_t)s[4];
```
*(Verification: `s[0]` = whole volts `0..60`, `s[1]` = `00..99` tens-of-mV, `s[2]/10` = single mV `0..9`; `s[2]%10` = tens-of-amps `0..1`, `s[3]` = `00..99` hundreds-of-mA, `s[4]` = `00..99` single mA.)*

**L1060 echoed setpoint decoding (`len >= 0x1C && buf[26] == 0x03`):**
- `buf[25] == 0x02`: `set_ma = BCD5(buf[27], buf[28], buf[29])` (mA, `0..10000`)
- `buf[25] == 0x03`: `set_mv = BCD5(buf[27], buf[28], buf[29])` (mV, `0..60000`)
- `buf[25] == 0x0D`: `set_r_mohm = ((uint32_t)buf[27] << 16) | ((uint32_t)buf[28] << 8) | buf[29]` (**raw 24-bit big-endian**, mΩ, `10..4000000`)
- `buf[25] == 0x0E`: `set_p_mw = BCD6(buf[27], buf[28], buf[29])` (**BCD6**, mW, `3..100000`)

### 6.9 Control Frames & All Control Registers (`0x02`, `0x03`, `0x0B..0x13`)

Control frames use the **same command byte as polling** (`0x07` for P905/P906, `0x0A` for L1060), appending a `[reg][vlen][value...]` TLV starting at byte `[8]`:

| Byte | `0` | `1` | `2..5` | `6` | `7` | `8` | `9` | `10 .. 10+vlen-1` | `len+2` |
|---|---|---|---|---|---|---|---|---|---|
| Field | `0x07` or `0x0A` | `len` | `uid[0..3]` | `slot` | `selected` | `reg` | `vlen` | `value` | `chk` |

| Reg | `cmd` | `len` (`[1]`) | `vlen` (`[9]`) | Target | Encoding | Units & Safe Range | OpenMDP Policy |
|---|---|---:|---:|---|---|---|---|
| `0x02` | `0x07` | `0x0A` (10) | `0x02` | P905 | **BCD4** (2 B) | Current limit, mA (`0..5000`, stock UI min `1`) | Supported |
| `0x02` | `0x07` / `0x0A` | `0x0B` (11) | `0x03` | P906 / L1060 | **BCD5** (3 B) | Current setpoint, mA (P906 `0..10000`; L1060 `15..10000`) | Supported |
| `0x03` | `0x07` / `0x0A` | `0x0B` (11) | `0x03` | P905 / P906 / L1060 | **BCD5** (3 B) | Voltage setpoint, mV (P905/P906 `10..30000`; L1060 `100..60000`) | Supported |
| `0x0B` | `0x0A` | `0x09` (9) | `0x01` | L1060 | `uint8_t` (1 B) | Load mode: `0` = CC, `1` = CV, `2` = CR, `3` = CP | Supported |
| `0x0C` | `0x07` / `0x0A` | `0x09` (9) | `0x01` | All | `uint8_t` (1 B) | Output enable: `0` = OFF, `1` = ON | Supported |
| `0x0D` | `0x0A` | `0x0B` (11) | `0x03` | L1060 | **24-bit BE uint** (3 B) | Resistance setpoint, mΩ (`10..4000000`, i.e., `10 mΩ–4 kΩ`) | Supported (test unloaded first) |
| `0x0E` | `0x0A` | `0x0B` (11) | `0x03` | L1060 | **BCD6** (3 B) | Power setpoint, mW (`3..100000`, i.e., up to `100 W`) | Supported (test unloaded first) |
| `0x0F` | `0x0A` | `0x0A` (10) | `0x01` | L1060 | `0x01` (+ `0x00` pad) | L1060 test-mode reset/init | **DO NOT SEND** |
| `0x10` | `0x0A` | `0x14` (20) | `0x0C` | L1060 | 4 × **BCD5** (12 B) | L1060 dynamic-load test params (`I_hi, T_hi, I_lo, T_lo`) | **DO NOT SEND** |
| `0x11` | `0x0A` | `0x0A` (10) | `0x01` | L1060 | `0x01` (+ `0x00` pad) | L1060 test-mode start | **DO NOT SEND** |
| `0x12` | `0x0A` | `0x09` (9) | `0x01` | L1060 | `0x01` | L1060 OCP test trigger | **DO NOT SEND** |
| `0x13` | `0x0A` | `0x0B` (11) | `0x03` | L1060 | **BCD5** (3 B) | L1060 IR / step-current test target mA | **DO NOT SEND** |

**Module ratings & power-limit envelopes:**
- **P905:** `0–30 V`, `0–5 A`, `90 W` max (input `4.2–30 V`).
- **P906:** `0–30 V`, `0–10 A`, `300 W` max (input `4.2–30 V`).
- **L1060:** `0.1–60 V`, `0.015–10 A`, `10 mΩ–4 kΩ`, `100 W` max (USB-C 5 V + internal battery).
- **Startup silence:** Modules do not respond over radio for ~3.0–4.5 s after power-on.
- **Output-switch confirmation:** A module does not echo a dedicated ACK for `0x0C`; confirm the switch from the `mode` / `mode_out` field of the subsequent `0x07`/`0x0A` poll reply.

---

## 7. Open Protocol Questions ([`spec.md`](spec.md) #9 & #10)

### 7.1 Open Question #9 — Poll Byte `[7]` & Multi-Slot Fast Sample Streaming

**Question:** *What does poll byte `[7]` do: request wave samples or mark the selected slot? Can the fast sample stream run for more than one slot?*

**Current status (partially resolved):**
1. **Byte `[7]` is a "slot selected" indicator** (`1` when `poll_slot == selected_slot`, else `0`) across `cmd 0x09` info queries, `cmd 0x07`/`0x0A` telemetry polls, and control frames. Modules use byte `[7]` to indicate the currently focused slot on the module's own display/LED.
2. **Non-focused control frames (`byte[7] == 0`):** Live bench testing confirmed that both **P906** and **L1060** modules accept and confirm control frames (including output ON, setpoint changes, and output OFF) when `byte[7] == 0`. P905 non-focused `byte[7] == 0` behavior remains to be bench-verified; sending `byte[7] = 1` on critical OFF frames removes any P905 edge-case risk.
3. **Intra-packet older samples when `byte[7] == 0` (open):** Every `0x07` reply carries 4 sample slots (`0x0C..0x17`, newest at index 3) and every `0x0A` reply carries 2 sample slots (`0x0F..0x18`, newest at index 1). Whether modules populate fresh distinct values in `samples[0..2]` (PSU) / `samples[0]` (L1060) when polled with `byte[7] == 0` has not yet been independently verified on hardware; OpenMDP currently uses only the newest sample (`samples[3]` / `samples[1]`).

### 7.2 Open Question #10 — Setpoint Echoing on P905 and L1060

**Question:** *Do the P905 and L1060 echo setpoints in `0x07` / `0x0A` replies the way the P906 does?*

**Current status (partially resolved):**
1. **P905 / P906 (`0x07` reply):**
   - When `len >= 0x1B`:
     - `set_mv = BCD5(buf[0x18], buf[0x19], buf[0x1A])` (same offset/encoding for both P905 and P906).
     - If `len == 0x1C` (28 B, **P906**): `set_ma = BCD5(buf[0x1B], buf[0x1C], buf[0x1D])`.
     - If `len == 0x1B` (27 B, **P905**): `set_ma = BCD4(buf[0x1B], buf[0x1C])`.
   - **Reconciler rule:** Require `len >= 0x1B` (`0x1B` for P905 BCD4 current, `0x1C` for P906 BCD5 current). If an older P905 firmware sends a short `len == 0x16` frame without echoed setpoints, do not overwrite or treat the setpoint as confirmed from that frame.
2. **L1060 (`0x0A` reply):**
   - When `len >= 0x1C` and `buf[0x1A] == 0x03`, bytes `[0x19..0x1D]` carry a 5-byte TLV `[reg][vlen=3][3B val]`:
     - `buf[0x19] == 0x02` -> current setpoint `set_ma` (**BCD5**, mA)
     - `buf[0x19] == 0x03` -> voltage setpoint `set_mv` (**BCD5**, mV)
     - `buf[0x19] == 0x0D` -> resistance setpoint `set_r` (**24-bit big-endian**, mΩ)
     - `buf[0x19] == 0x0E` -> power setpoint `set_p` (**BCD6**, mW)
   - **Caveat (open):** While `0x02` (I) and `0x03` (V) echoes have been observed, whether L1060 firmware cycles `0x0D` (R) and `0x0E` (P) tags in `0x0A` replies has not yet been independently confirmed via raw RF capture. Reconciler logic requires a matching TLV tag before marking an L1060 setpoint confirmed (fail-safe: no false confirmation).

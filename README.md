# esp32p4-rax

An emulator of the Espressif ESP32-P4 on [rax](https://github.com/HexRaysSA/rax)'s RISC-V core, as
a library: the first high-power core, an RV32IMAFC, with its CLIC, the chip's memory map, the flash
behind its MMU, the boot ROM, and models of its peripherals, in virtual time (picoseconds). A board
around it reads what the firmware prints on UART0 and on the USB Serial/JTAG port.

It is made to run the control-board firmware of the [nebula-miner](https://github.com/GPTechinno/nebula-miner)
on an M5Stack CoreP4X (esp-hal 1.3, esp-rtos 0.5, embassy). This is its first stage: an esp-hal
firmware boots, logs, and runs embassy's timers on interrupts. Ethernet, the USB OTG host, I2C and
the DSI display come later.

## Booting

`Esp32p4::new` loads the firmware's ELF as the second-stage boot loader leaves an application: its
segments for the RAM copied there, its segments for the flash window (0x4000_0000) written to the
flash from 0x1_0000, the whole window mapped onto the flash from there through the MMU, the core at
the ELF's entry in machine mode with the interrupts enabled. The boot ROM and the boot loader do
not run.

The ROM still serves the functions a firmware calls in it (esp-hal links `memcpy`,
`__udivdi3`, `ets_delay_us`, `ets_update_cpu_frequency`, `rtc_get_reset_reason`, the cache
operations; esp-println's UART output goes through the ROM's `uart_tx_one_char2`). It is not part of
this crate: it is `esp32p4-rom.bin` of [Espressif's QEMU](https://github.com/espressif/qemu)
(`pc-bios/`), the v3.x (ECO5) ROM, 128 KB. Its data in the L2 memory (`g_ticks_per_us`, the cache
function table's pointer, ...) is set up as its start-up code does, from the ROM's own copy and zero
tables (0x4FC1_C860 to 0x4FC1_CAEC).

## Running a firmware

```sh
devenv shell -- bash -c 'cd test-firmware && cargo build --release'
devenv shell -- cargo run --release --example run -- --ms 10000 \
    test-firmware/target/riscv32imafc-unknown-none-elf/release/esp32p4-rax-test
```

prints the firmware's defmt log (esp-println's frames on UART0 and on the USB Serial/JTAG port,
decoded with the ELF's table), then a summary: the speed, the interrupts by CLIC line, the
exceptions, the clocks. `--unmodelled` lists the first access to each register not modelled,
`--trace-mmio` every access, `--rom FILE` another ROM image (by default
`../../upstream/qemu-espressif/pc-bios/esp32p4-rom.bin`), `--flash MB` the flash's size (16).

```text
     1.000 ms  [uart0] INFO  esp-hal initialised, CPU at 400 MHz
     1.000 ms  [uart0] INFO  esp-rtos started on SYSTIMER alarm 0
     1.000 ms  [uart0] INFO  counter 0 at 0 ms
  1001.000 ms  [uart0] INFO  counter 1 at 1000 ms
  2001.000 ms  [uart0] INFO  counter 2 at 2000 ms
  2505.000 ms  [uart0] INFO  heartbeat 1 at 2500 ms: pi ~ 3.1415877 (200000 terms in 4250 us)
  ...
--
10.000 s virtual in 0.09 s (109.53x real time), 5248882 instructions (57.5 MIPS), 100 % asleep
38 interrupts (line 3: 26, line 16: 12), 0 exceptions, 15 defmt frames (UART0 15, USB 0)
CPU at 400 MHz (memory 200, system 200, APB 100 MHz), PC 0x400091b0, mstatus 0x2088, MIL 0x0, MINTTHRESH 0x0
```

The times on the left are those of the runner's millisecond steps; the firmware's own are in its
messages. esp-hal brings the CPU to 400 MHz from the CPU PLL, esp-rtos takes SYSTIMER's alarm 0
(CLIC line 16, esp-hal's priority-1 vector) for embassy's time driver and switches tasks through the
CLINT's software interrupt (line 3). The core sleeps in WFI between events, so ten seconds of
virtual time take a tenth of a second; busy code runs at 55 to 65 MIPS.

## The test firmware

`test-firmware/` is a cargo project of its own (`riscv32imafc-unknown-none-elf`, its own
`Cargo.lock` and `.cargo/config.toml`): esp-hal 1.3.0, esp-rtos 0.5.0 with embassy,
esp-bootloader-esp-idf 0.7.0, esp-backtrace 0.21.0, esp-println 0.19.0. Its main task logs a counter
every second, a second task a heartbeat every 2.5 s with π summed from a series in `f32` (the FPU at
work). It logs with defmt through esp-println on UART0 by default (feature `log-uart`, as the
CoreP4X's firmware does: TX on GPIO37, 115200 baud), or on the USB Serial/JTAG port with
`--no-default-features --features log-usb`. Its cargo runner flashes a real board with espflash
(not in the devenv).

## What is modelled

- **Core**: rax's RISC-V interpreter as an RV32IMAFC with Zcb, Zcmp and Zcmt (Zicsr, Zifencei) in
  machine mode, one cycle of the CPU clock per instruction, WFI sleeping to the next event. Each
  instruction is decoded once: the decoded instructions of the ROM, the flash and the RAM holding
  code are kept, and forgotten when that RAM is written or the MMU changes. MCYCLE and MINSTRET
  count, updated every 256 instructions. The vendor CSRs (MTVT, MINTTHRESH, MINTSTATUS, the
  debug triggers, the PMP, ...) keep what is written.
- **Interrupts**: the core in CLIC mode. The CLIC's 48 lines (IP, IE, ATTR with hardware
  vectoring and level or edge triggering, CTL with 3 implemented bits, MNLBITS); the pending
  enabled line of the highest level is taken when MSTATUS.MIE is set and its level is above
  MINTSTATUS.MIL and MINTTHRESH, through the MTVT table (hardware vectoring) or MTVEC's base;
  MCAUSE carries MPIL, MPIE and MPP (MPIE and MPP shared with MSTATUS), MRET restores MIL. The
  interrupt matrix maps sources 0 to 127 to the CLIC lines (esp-hal uses 16 to 47), its status
  registers showing the 136 sources; HP_SYS's CPU_INTR_FROM_CPU raise sources 79 to 82; the
  CLINT's MSIP drives line 3.
- **Memory**: the TCM (8 KB at 0x3010_0000), the flash window (64 MB at 0x4000_0000, 1024 pages of
  64 KB, each mapped by its MMU entry through SPI0's MMU_ITEM_INDEX and MMU_ITEM_CONTENT), the ROM
  (128 KB at 0x4FC0_0000), the L2 memory (768 KB at 0x4FF0_0000), the LP SRAM (32 KB at
  0x5010_8000); the non-cacheable views 0x4000_0000 higher (0x8000_0000, 0x8FF0_0000). The PSRAM
  window (64 MB at 0x4800_0000) is reserved: an access there faults.
- **Clocks**: the crystal (40 MHz), RC_FAST (20 MHz), the CPU PLL (from its analog registers,
  400 MHz until written), the root selection (LP_AON_CLKRST), the CPU, memory, system and APB
  dividers and the timer groups' clock selections (HP_SYS_CLKRST), the PLL calibrations ending at
  once; the analog I2C master's transfers, the analog blocks' registers kept.
- **SYSTIMER**: two 52-bit units at 16 MHz, three comparators (target and period), interrupts.
- **TIMG0/1**: two 54-bit timers each with their alarms and auto-reload, the main watchdog
  (interrupt stages; a reset stage moves to the next), the RTC calibration of the clock
  HP_SYS_CLKRST selects.
- **UART0 to UART4**: sending, at once; REG_UPDATE applying at once.
- **USB Serial/JTAG**: the CDC-ACM port with a host attached (SOF frames), what the firmware writes
  out at once, what the host sends to read; `devices::usb_serial_jtag::Frames` separates esp-println's
  text from its defmt frames, on either port.
- **Cache controller**: no cache; syncs, locks, freezes, preloads and autoloads done at once.
- **LP timer**: its counter, latched by UPDATE, counts the RC slow clock (136 kHz).
- Registers that keep what is written, the first access to each reported: the other peripherals
  (GPIO, IO MUX, LP_SYS and its USB_CTRL, PMU, LP_WDT, LP_PERI, EFUSE, the second core's interrupt
  matrix and CLIC, ...). The eFuses read as a v3.0 chip (RD_MAC_SYS2's wafer version).

## Status and known gaps

- One core: the second high-power core and the LP core do not run (esp-hal parks the second core
  at start-up; its registers keep what is written).
- Not modelled yet: GPIO and IO MUX beyond registers, the Ethernet MAC, the USB OTG controllers,
  I2C, MIPI DSI, the DMA controllers, PSRAM, the flash controller's commands (SPI1), the debug
  triggers (no watchpoint fires), PMP checks, the CLINT's timer, receiving on the UARTs, interrupts
  of the UARTs. The PSRAM window faults.
- The MCYCLE count moves every 256 instructions, not every instruction; the CPU's fractional
  dividers and the calibration clock's divider are not applied.
- The ROM's data tables are those of the v3.x ROM; another ROM image needs their addresses.

## Building

rax comes by git from a commit of the fork's `feat/cortex-m-blocks` branch (its RISC-V core is
upstream's), named by its `rev` in `Cargo.toml`, so that a crate taking this one builds the rax it
was tested with. A devenv (stable Rust with the `riscv32imafc-unknown-none-elf` target for the test
firmware, LLVM's tools), kept out of git.

## References

The ESP32-P4 Technical Reference Manual; the `esp32p4` PAC and esp-hal 1.3 (registers, the CLIC
use of esp-hal and esp-riscv-rt); Espressif's QEMU machine for the P4 (`hw/riscv/esp32p4*.c`,
`hw/misc/esp32p4_*.c`) and its ROM image.

## License

GPL-3.0-or-later.

# esp32p4-rax

An emulator of the Espressif ESP32-P4 on [rax](https://github.com/HexRaysSA/rax)'s RISC-V core, as
a library: the first high-power core, an RV32IMAFC, with its CLIC, the chip's memory map, the flash
behind its MMU, the boot ROM, and models of its peripherals, in virtual time (picoseconds). A board
around it reads what the firmware prints on UART0 and on the USB Serial/JTAG port, puts devices on
the I2C buses, a PHY on the Ethernet MAC's MDIO bus and the wire behind the MAC, and reads the GPIO
levels.

It is made to run the control-board firmware of the [nebula-miner](https://github.com/GPTechinno/nebula-miner)
on an M5Stack CoreP4X (esp-hal 1.3, esp-rtos 0.5, embassy). Its first stage booted an esp-hal
firmware, its log and embassy's timers on interrupts; the second adds the I2C controllers, the
Ethernet MAC and the GPIO levels, with which that firmware switches its rails on through its I/O
expander, takes an address by DHCP and talks to its pool. The USB OTG host and the DSI display come
later.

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
exceptions, the clocks. The options:

- `--i2c-regs ADDR` (repeatable, `0x50` or `80`): a device of 256 byte registers at that 7-bit
  address on I2C1 (the first byte written after a START is the register pointer, the next ones are
  written from it on, reads go from it on); every transfer on I2C1 is printed, from its START to its
  STOP. Any other address does not acknowledge.
- `--net PHY_ADDR`: a PHY at that MDIO address (IEEE 802.3 registers, link up, auto-negotiation done
  at 100 Mb/s full duplex, the IP101GRI's identifier), and the MAC's wire to
  [emu-net](https://github.com/GPTechinno/emu-net)'s router: DHCP (10.0.2.15), the gateway and DNS
  server 10.0.2.2 (the host's resolver behind it), UDP and TCP to the outside through host sockets,
  10.0.2.2 meaning the host itself.
- `--realtime`: virtual time no faster than the wall clock, which host connections need.
- `--trace-gpio`: the output pins' level changes.
- `--profile`: the share of each second the core slept, and at the end where the PC was, function
  by function (in the ROM, the function it returns to).
- `--unmodelled` lists the first access to each register not modelled, `--trace-mmio` every access,
  `--rom FILE` another ROM image (by default `../../upstream/qemu-espressif/pc-bios/esp32p4-rom.bin`),
  `--flash MB` the flash's size (16), `--ms N` the run's length.

```text
     1.000 ms  [i2c1] 0x50 write 10 ab cd
     1.000 ms  [uart0] INFO  esp-hal initialised, CPU at 400 MHz
     1.000 ms  [uart0] INFO  esp-rtos started on SYSTIMER alarm 0
     2.000 ms  [i2c1] 0x50 write 10 read ab cd
     2.000 ms  [i2c1] 0x51 read (no ack)
     2.000 ms  [uart0] INFO  I2C: wrote ab cd at 0x50 register 0x10
     2.000 ms  [uart0] INFO  I2C: read back [ab, cd]: ok
     2.000 ms  [uart0] INFO  I2C: read at 0x51: AcknowledgeCheckFailed(Address) (no device there)
     2.000 ms  [uart0] INFO  counter 0 at 1 ms
  1002.000 ms  [uart0] INFO  counter 1 at 1001 ms
  2002.000 ms  [uart0] INFO  counter 2 at 2001 ms
  2505.000 ms  [uart0] INFO  heartbeat 1 at 2500 ms: pi ~ 3.1415877 (200000 terms in 4250 us)
  ...
--
10.000 s virtual in 0.10 s (101.48x real time), 5268630 instructions (53.5 MIPS), 100 % asleep
50 interrupts (line 3: 34, line 16: 16), 0 exceptions, 18 defmt frames (UART0 18, USB 0)
CPU at 400 MHz (memory 200, system 200, APB 100 MHz), PC 0x4000d62a, mstatus 0x2088, MIL 0x0, MINTTHRESH 0x0
I2C1: 3 transfers
```

(with `--i2c-regs 0x50`). The times on the left are those of the runner's millisecond steps; the
firmware's own are in its messages. esp-hal brings the CPU to 400 MHz from the CPU PLL, esp-rtos
takes SYSTIMER's alarm 0 (CLIC line 16, esp-hal's priority-1 vector) for embassy's time driver and
switches tasks through the CLINT's software interrupt (line 3). The core sleeps in WFI between
events, so ten seconds of virtual time take a tenth of a second; busy code runs at 30 to 65 MIPS
(the lower end for code that touches many registers, the peripherals being serviced after each
register write).

With the network, built with `--features net` (into its own target directory) and a TCP echo service
on the host's port 7777:

```sh
devenv shell -- bash -c 'cd test-firmware && cargo build --release --features net --target-dir target/net'
nix-shell -p socat --run "socat TCP-LISTEN:7777,bind=127.0.0.1,fork,reuseaddr EXEC:cat" &
devenv shell -- cargo run --release --example run -- --ms 4000 --i2c-regs 0x50 --net 1 --realtime \
    test-firmware/target/net/riscv32imafc-unknown-none-elf/release/esp32p4-rax-test
```

```text
    23.000 ms  [uart0] INFO  net: Ethernet up, MAC [60, 55, f9, 00, 00, 07]
    23.000 ms  [uart0] INFO  link_up = true
    24.000 ms  [net] DHCP: 10.0.2.15 for 60:55:f9:00:00:07
    24.000 ms  [net] the firmware took 10.0.2.15
    25.000 ms  [uart0] INFO  net: DHCP lease 10.0.2.15/24, gateway Some(10.0.2.2)
    36.000 ms  [uart0] INFO  net: DNS example.com -> [172.66.147.243]
    37.000 ms  [uart0] INFO  net: TCP connected to 10.0.2.2:7777
    41.000 ms  [uart0] INFO  net: TCP echo: hello from the esp32-p4
  ...
--
4.000 s virtual in 4.00 s (1.00x real time), 2188557 instructions (0.5 MIPS), 100 % asleep
Ethernet: MAC 60:55:f9:00:00:07, 10 frames sent, 10 received, 0 dropped, 0 waiting; 0 connections open
```

## A board around the chip

A board drives the chip through `Esp32p4::periph()`, between runs of `run_for` (what it did is taken
in when the next run starts):

- I2C: `periph().i2c[n].attach(address, Box<dyn I2cDevice>)`, where `devices::i2c::I2cDevice` is
  `start(read) -> ack`, `write(byte) -> ack`, `read(ack) -> byte` and `stop()`;
  `devices::i2c::Registers` is the generic register device; `i2c[n].log = Some(Vec::new())`
  records what goes on the bus (`I2cEvent`).
- Ethernet: `periph().emac.phy = Some(Box<dyn Mdio>)`, where `devices::emac::Mdio` is
  `read(phy, reg) -> u16` (all ones where no PHY answers) and `write(phy, reg, value)`;
  `devices::emac::GenericPhy::new(address, id)` is a PHY with its link up;
  `emac.take_tx_frames() -> Vec<Vec<u8>>` the frames the firmware sent (without their FCS),
  `emac.receive(frame)` a frame for it, `emac.mac_address()`.
- GPIO: `periph().gpio.output(pin)`, `output_enabled(pin)`, `level(pin)`, and
  `set_input(pin, high)` for the level an input reads.

## The test firmware

`test-firmware/` is a cargo project of its own (`riscv32imafc-unknown-none-elf`, its own
`Cargo.lock` and `.cargo/config.toml`): esp-hal 1.3.0, esp-rtos 0.5.0 with embassy,
esp-bootloader-esp-idf 0.7.0, esp-backtrace 0.21.0, esp-println 0.19.0. Its main task logs a counter
every second, a second task a heartbeat every 2.5 s with π summed from a series in `f32` (the FPU at
work). It logs with defmt through esp-println on UART0 by default (feature `log-uart`, as the
CoreP4X's firmware does: TX on GPIO37, 115200 baud), or on the USB Serial/JTAG port with
`--no-default-features --features log-usb`. Its cargo runner flashes a real board with espflash
(not in the devenv).

At start it tests I2C1 (SDA GPIO11, SCL GPIO9, 100 kHz, esp-hal's async driver): two registers
written at 0x50 and read back, then a read at 0x51, which must fail with no device there. With
the feature `net` it also brings Ethernet up as on the CoreP4X (RMII with the reference clock in on
GPIO32, the PHY at MDIO address 1, its reset on GPIO52), takes an address by DHCP (embassy-net
0.9), resolves `TEST_DNS_HOST` (example.com by default) and sends a line to the TCP service at the
gateway's port `TEST_TCP_PORT` (7777 by default), expecting it back. Both are read at build time.
Without a PHY esp-hal's PHY initialisation waits about a second, busy, which is why `net` is not
a default feature.

esp-hal is taken with its `embassy-time-05` feature: without it esp-hal's timed waits (the PHY's
link polling every 500 ms, the I2C driver's deadlines) wake their task at once instead of arming a
timer, so the network task keeps polling and the core never sleeps (an emulated second then takes
about ten).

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
- **I2C0 and I2C1** (`devices::i2c`), master mode: the command list (RSTART, WRITE, READ, STOP,
  END, with the acknowledge checks), the 32-byte TX and RX FIFOs and their pointers (FIFO_ST,
  which tell an address NACK from a data NACK), SR's counts, BUS_BUSY and RESP_REC. The commands
  run against the devices at once, their interrupts (TRANS_COMPLETE, END_DETECT, NACK,
  BYTE_TRANS_DONE, ...) rising when the transfer's bus time has elapsed, from the SCL periods and
  the controller's clock (HP_SYS_CLKRST's I2C clock selections and dividers); interrupt sources 44
  and 45. An absent address does not acknowledge. The bus clear (SCL_RST_SLV_EN) and the FSM reset
  end at once; HP_RST_EN1's reset bits reset the controllers.
- **Ethernet MAC** (`devices::emac`): the MAC (0x5009_8000) with its address filter and its MDIO
  master (GMIIADDR, MIIDATA) to the board's PHY, and its DMA (0x5009_9000) on chained or ring
  descriptors of 16 or 32 bytes in the L2 memory: transmit (frames padded to 60 bytes, TI, TU on a
  descriptor the firmware owns until a poll demand), receive (frames written padded with their
  FCS, the length with it, RI; without enough descriptors for a frame reception suspends, RU, and
  the frame waits), the status with its summaries and process states, the interrupt (source 92),
  the software reset; LP_AON_CLKRST's RST_EN_EMAC resets it. The DMA moves frames at once.
- **GPIO** (`devices::gpio`): the output levels and enables of GPIO0 to 56 (with their W1TS and
  W1TC), the inputs reading the output of an enabled pin or the level the board gives.
- Registers that keep what is written, the first access to each reported: the other peripherals
  (IO MUX, LP_SYS and its USB_CTRL, PMU, LP_WDT, LP_PERI, the LP I2C, EFUSE, the USB OTG
  controllers, the second core's interrupt matrix and CLIC, ...). The eFuses read as a v3.0 chip
  (RD_MAC_SYS2's wafer version) with the base MAC address 60:55:F9:00:00:04; the OTG controllers'
  GRSTCTL reads with AHBIDL set, as at reset.

## Status and known gaps

- One core: the second high-power core and the LP core do not run (esp-hal parks the second core
  at start-up; its registers keep what is written).
- Not modelled yet: the USB OTG controllers (a register file: esp-hal's host driver, after
  GRSTCTL's AHBIDL, waits for GINTSTS.CMOD, the host mode, polling every millisecond, forever), the
  IO MUX and the GPIO matrix beyond registers, GPIO interrupts, MIPI DSI, the DMA controllers,
  PSRAM, the flash controller's commands (SPI1), the debug triggers (no watchpoint fires), PMP
  checks, the CLINT's timer, receiving on the UARTs, interrupts of the UARTs, the LP I2C (a
  register file). The PSRAM window faults.
- I2C: slave mode, clock stretching, the timeouts, arbitration and 10-bit addresses are not
  modelled.
- Ethernet: no checksum is inserted on transmit or checked on receive (esp-hal computes the
  transmit checksums; received frames carry no extended status), no timestamps, MMC counters,
  flow control or MAC interrupts; the DMA reads and writes the L2 memory only.
- The MCYCLE count moves every 256 instructions, not every instruction; the CPU's fractional
  dividers and the calibration clock's divider are not applied.
- The ROM's data tables are those of the v3.x ROM; another ROM image needs their addresses.

## Building

rax comes by git from a commit of the fork's `feat/cortex-m-blocks` branch (its RISC-V core is
upstream's), named by its `rev` in `Cargo.toml`, so that a crate taking this one builds the rax it
was tested with. The runner (a development dependency, not the library's) takes
[emu-net](https://github.com/GPTechinno/emu-net) by git from its `main`, pinned by `Cargo.lock`. A
devenv (stable Rust with the `riscv32imafc-unknown-none-elf` target for the test firmware, LLVM's
tools), kept out of git.

## References

The ESP32-P4 Technical Reference Manual; the `esp32p4` PAC and esp-hal 1.3 (registers, the CLIC
use of esp-hal and esp-riscv-rt, the I2C master and Ethernet drivers); Synopsys's DesignWare
Ethernet MAC (GMAC) and its DMA descriptors, as the PAC and esp-hal describe them; esp32s3-rax's
I2C model, the same controller family; Espressif's QEMU machine for the P4
(`hw/riscv/esp32p4*.c`, `hw/misc/esp32p4_*.c`) and its ROM image.

## License

GPL-3.0-or-later.

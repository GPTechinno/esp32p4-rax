# esp32p4-rax

An emulator of the Espressif ESP32-P4 on [rax](https://github.com/HexRaysSA/rax)'s RISC-V core, as
a library: the first high-power core, an RV32IMAFC, with its CLIC, the chip's memory map, the flash
and the PSRAM behind their MMUs, the boot ROM, and models of its peripherals, in virtual time
(picoseconds). A board around it reads what the firmware prints on UART0 and on the USB Serial/JTAG
port, puts devices on the I2C buses, a PHY on the Ethernet MAC's MDIO bus and the wire behind the
MAC, a panel on the MIPI DSI link, a USB device (or a hub and its devices) on the full-speed USB
OTG's port, takes the frames the DSI sends, and reads the GPIO levels.

It is made to run the control-board firmware of the [nebula-miner](https://github.com/GPTechinno/nebula-miner)
on an M5Stack CoreP4X (esp-hal 1.3, esp-rtos 0.5, embassy). Its first stage booted an esp-hal
firmware, its log and embassy's timers on interrupts; the second adds the I2C controllers, the
Ethernet MAC and the GPIO levels, with which that firmware switches its rails on through its I/O
expander, takes an address by DHCP and talks to its pool; the third adds the PSRAM (32 MB of hex
PSRAM in the package, as on the CoreP4X) and the display path: the MIPI DSI host with its D-PHY,
the panel's commands, and the video stream that the DSI bridge fetches from a frame buffer in PSRAM
through the DMA controller; the fourth adds the full-speed USB OTG controller in host mode, on
which that firmware enumerates a USB hub and the hashboards behind it and drives them.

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
- `--dsi`: a panel on the MIPI DSI link (`devices::dsi::Panel`, READ_ID answering 98 81 5c), every
  packet the host sends and every answer printed, then the first frame and, at the end, the
  frames' count, rate and underruns, the lanes and their bit rate.
- `--screen-png FILE`: the last frame the DSI sent, written as an RGBA PNG at the end.
- `--usb-loopback`: a test device on the full-speed USB OTG's port, its VBUS on
  (`devices::otg::Loopback`: VID 0x1209, PID 0x0001, one vendor interface whose bulk IN endpoint
  sends back what its bulk OUT endpoint takes); what happens on the port is printed (`[otg]`), and
  at the end the OTG's mode, its port, the frames and the transactions.
- `--psram-mb N`: the PSRAM's size, 4, 8, 16, 32 (the default) or 64 MB, or 0 for none.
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
PSRAM: 32 MB, 0 commands to it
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

With the display, built with `--features display`:

```sh
devenv shell -- bash -c 'cd test-firmware && cargo build --release --features display --target-dir target/display'
devenv shell -- cargo run --release --example run -- --ms 3000 --i2c-regs 0x50 --dsi --screen-png screen.png \
    test-firmware/target/display/riscv32imafc-unknown-none-elf/release/esp32p4-rax-test
```

```text
     1.000 ms  [uart0] INFO  PSRAM size: 32 MB
     1.000 ms  [uart0] INFO  PSRAM: 32 MB at 0x48000000
     1.000 ms  [uart0] INFO  PSRAM: first and last words read back: ok
     2.000 ms  [dsi] DCS write 0x11 (sleep out)
     2.000 ms  [uart0] INFO  DSI: D-PHY locked, 2 lanes at 500 Mb/s
  ...
   122.000 ms  [dsi] DCS write 0x3a (pixel format): 55
   122.000 ms  [dsi] DCS write 0x2a (column address): 00 00 01 df
   122.000 ms  [dsi] maximum return packet size 1
   122.000 ms  [dsi] DCS read 0x0a (get power mode)
   122.000 ms  [dsi] answer 98
   122.000 ms  [dsi] DCS write 0x29 (display on)
  ...
   161.000 ms  [uart0] INFO  display: background drawn in both buffers in 39 ms
   161.000 ms  [uart0] INFO  DSI: video mode, 480 x 480 RGB565 at 16 MHz (about 60 frames a second)
   161.000 ms  [uart0] INFO  display: first vsync after 0 us
   177.000 ms  [dsi] frame 1: 480 x 480 RGB565 (RGB565 on the link), 59.90 frames a second
   177.000 ms  [uart0] INFO  display: commit 0 with the square at (0, 0), on screen after 16073 us
   377.000 ms  [uart0] INFO  display: commit 1 with the square at (16, 0), on screen after 38 us
  ...
--
3.000 s virtual in 0.36 s (8.44x real time), 21824656 instructions (61.4 MIPS), 98 % asleep
PSRAM: 32 MB, 7 commands to it
DSI: 6 packets, 170 frames (59.90 a second), 0 underruns, 2 lanes at 500 Mb/s
frame 170 (480 x 480 RGB565) written to screen.png
```

The commits after the first one land just after a frame's block, the firmware's loop sleeping
200 ms after a wait that ends with a block: 200.7 ms + 16.3 ms make 13 frames.

The test firmware does not use the USB OTG. The nebula-miner's control board firmware for the
CoreP4X (built for a pool at 10.0.2.2:3333) does: it puts the OTG on the first full-speed PHY,
starts the host and enumerates what it finds, here the loopback device, which it leaves since it
is not one of its hashboards:

```sh
devenv shell -- cargo run --release --example run -- --ms 3000 --i2c-regs 0x4f --net 1 --dsi \
    --usb-loopback ../../nebula-miner/nebula-cb-p4x/target/emu/riscv32imafc-unknown-none-elf/release/nebula-cb-p4x
```

```text
     9.000 ms  [otg] USB host: a device on the port
   161.000 ms  [otg] USB host: port enabled, full speed
   181.000 ms  [uart0] INFO  USB device connected, speed: Full
   181.000 ms  [uart0] INFO  USB: a device on the root port, Full
   184.000 ms  [uart0] INFO  Device: VID=1209 PID=0001 class=00
   184.000 ms  [uart0] INFO  Device configured (config=1)
   184.000 ms  [uart0] INFO  USB: 1209:0001 at 1 is not a hashboard
  ...
--
3.000 s virtual in 0.42 s (7.07x real time), 20687374 instructions (48.8 MIPS), 98 % asleep
4113 interrupts (line 3: 804, line 16: 434, line 23: 2875), 0 exceptions, 15 defmt frames (UART0 15, USB 0)
USB OTG (full speed): host mode, port enabled, 2839 frames, 16 transactions (0 NAKed), on the first PHY (GPIO24, GPIO25)
```

(the I2C, DSI and network lines left out). The host interrupts once a frame (CLIC line 23, the
start of frame), so the core wakes every millisecond once the port is enabled.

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
- PSRAM: `Config::psram_size` (bytes: 4, 8, 16, 32 or 64 MB, 0 for none; 32 MB by default);
  `periph().psram.size()`, `mode_register(n)`.
- MIPI DSI: `periph().dsi.attach(Box<dyn DsiDevice>)`, where `devices::dsi::DsiDevice` is
  `write(&DsiPacket)` for the packets that ask no answer and `read(&DsiPacket) -> Vec<u8>` for the
  read requests (the device's answer; none leaves the host's read FIFO empty, and the firmware
  waiting); a `DsiPacket` has its `virtual_channel`, `data_type` and `data` (a short packet's two
  bytes, a long one's payload), with `dcs() -> Option<(command, params)>`, `is_read()`,
  `maximum_return_size()`. `devices::dsi::Panel::new(id)` is a generic DCS panel (sleep, display
  on and off, pixel format, READ_ID and GET_POWER_MODE answered), its `state()` shared with the
  board. `dsi.log = Some(Vec::new())` records the packets and answers (`DsiEvent`).
  `dsi.take_frame() -> Option<Frame>` gives the last frame sent since the last call: `number`,
  `time` (ps), `width`, `height`, `format` (the frame buffer's: `PixelFormat::Rgb565`, `Rgb888`,
  ...), `link_format`, `virtual_channel`, `data` (the frame buffer's bytes), `pixel(x, y) ->
  [r, g, b]` and `rgba() -> Vec<u8>` (RGBA8888, each colour as the link carries it). Also
  `dsi.frames`, `dsi.underruns`, `dsi.streaming()`, `dsi.frame_rate()`, `dsi.lane_bit_rate()`,
  `dsi.lanes()`.
- USB host: `periph().otg_fs.attach(Box<dyn UsbBus>)` puts what the full-speed OTG's root port
  reaches there (`detach()` takes it off), where `devices::otg::UsbBus` is, at full speed and
  transaction by transaction, `attached() -> bool` (a pull-up on D+), `reset()` (the port's bus
  reset), `frame(number)` (each start of frame), `setup(address, ep, [u8; 8])`,
  `transact_out(address, ep, &data, data1)` and `transact_in(address, ep)`, each answering a
  `Handshake` (`Ack`, `Nak`, `Stall`, `Data(bytes, data1)`, `Timeout` for no answer): a device, or
  a hub that routes the transactions to its devices. `otg_fs.set_vbus(on)` is the board's VBUS on
  the port: what is there is seen only while it is on, and leaves the port when it goes off (off
  until the board sets it). `devices::otg::Loopback` is a test device. Also
  `otg_fs.take_notes()` (a device on the port or gone, the port enabled, a data toggle mismatch),
  `otg_fs.host_mode()`, `otg_fs.port_enabled()`, `otg_fs.frames`, `otg_fs.transactions`,
  `otg_fs.naks`, and `periph().otg_fs_on_first_phy()`, whether LP_SYS's USB_CTRL puts the OTG on
  the first full-speed PHY (GPIO24 and GPIO25, the USB Serial/JTAG's by default), for a board
  whose connector is wired there.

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

With the feature `display` it starts the PSRAM (esp-hal's `psram`, its size detected), writes and
reads back its first and last words, brings the MIPI DSI up on two lanes at 500 Mb/s (`MipiDsi`
on `VDMA_CH0`), sends a panel's commands in command mode (sleep out, pixel format, a column
address as a long write, GET_POWER_MODE read back, display on), draws a background of gradients
into two 480 x 480 RGB565 frame buffers in PSRAM, starts video mode (`DsiDpi`, a 16 MHz pixel
clock from PLL_F240M, about 60 frames a second), waits for a vsync, then five times a second moves
a white square along the screen's edge in the back buffer, commits it and waits until the DMA
reads it, logging each commit. The panel's read waits for an answer, so it needs a device on the
link (the runner's `--dsi`).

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
  64 KB, each mapped by its MMU entry through SPI0's MMU_ITEM_INDEX and MMU_ITEM_CONTENT), the PSRAM
  window (64 MB at 0x4800_0000, 1024 pages of 64 KB mapped by the PSRAM's own MMU through
  PSRAM_MSPI0's MMU_ITEM_INDEX and MMU_ITEM_CONTENT: VALID bit 11, ACCESS_PSRAM bit 10, the page in
  bits 9:0), the ROM (128 KB at 0x4FC0_0000), the L2 memory (768 KB at 0x4FF0_0000), the LP SRAM
  (32 KB at 0x5010_8000); the non-cacheable views 0x4000_0000 higher (0x8000_0000, 0x8800_0000,
  0x8FF0_0000). An access to an unmapped page faults, but for a data access while HP_SYS's
  CORE_ERR_RESP_DIS turns the data bus's error response off (bit 1): it reads zero.
- **PSRAM** (`devices::psram`): an AP Memory hex PSRAM of 32 MB by default (4 to 64 MB, or none):
  its mode registers (MR1 the vendor, MR2 the generation, known good die and density, the others
  as written), reached through PSRAM_MSPI1's user commands (0x4040 register read, 0xC0C0 register
  write; CMD.USR ends at once); PSRAM_MSPI0's registers kept, its AXI FIFOs reading idle. The
  PSRAM's bytes are read and written through the cache's window, by the core and by the DMAs.
- **MIPI DSI** (`devices::dsi`): the host's generic interface (short and long packets sent at once
  from GEN_HDR and the GEN_PLD_DATA payload FIFO, read requests answered by the board's device into
  the read FIFO, CMD_PKT_STATUS), the D-PHY (up and locked, lanes in their stop state, once
  PHY_RSTZ releases it; its registers behind the test interface, the PLL's N and M giving the lane
  bit rate), the bridge's video stream at the DPI clock (HP_SYS_CLKRST's DPI clock source and
  divider; HTOTAL × VTOTAL pixel clocks a frame), its VSYNC and UNDERRUN interrupts (source 86),
  each frame's pixels taken from the DMA when its last active line is fetched and handed to the
  board while the host is in video mode. RGB565 and RGB888 frame buffers are decoded, RGB565,
  RGB666 and RGB888 links.
- **DMA controller DW_GDMA** (`devices::dw_gdma`, 0x5008_1000): the channels with their linked-list
  items (loaded on enable and after each block, written back with their valid bit cleared, an
  invalid item tried again on the bridge's next request), the channel that feeds the DSI bridge
  giving it a block a frame, SAR0 moving through the block as the bridge fetches it (its 8 KB FIFO
  ahead), BLOCK_TFR_DONE and the other status bits with their enables, the interrupt (source 24),
  enable, disable, abort and reset.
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
- **USB OTG, full speed** (`devices::otg`, USB_FS at 0x5004_0000, a DesignWare DWC2 core) in host
  mode, as software drives it in slave mode: the root port (power, connect detection once a
  frame while powered, reset, enable at full speed, disconnect), the frames (SOF every
  millisecond, HFNUM), the 8 host channels (HCCHAR, HCSPLT, HCINT, HCINTMSK, HCTSIZ) with their
  TX FIFOs and the shared RX FIFO (GRXSTSR, GRXSTSP and its entries: IN data, transfer done,
  channel halted), HAINT, the TX FIFO status (the room the FIFO sizes leave, the request queues'
  4 and 8 entries free), GINTSTS with CMOD as soon as host mode is forced, GRSTCTL's resets and
  flushes ending at once (AHBIDL set), the interrupt (source 103). A transaction takes its bytes'
  time at 12 Mbit/s; a non-periodic channel NAKed waits for software and is tried again at the
  next frame, an IN channel pauses after each data packet until software enables it again, as
  the core does in slave mode. GSNPSID, GHWCFG1 to 4 read as the chip's (8 host channels, a
  200-word FIFO RAM). LP_AON_CLKRST's RST_EN_USB_OTG11 resets the controller; the board's side
  (what is on its port, VBUS) stays across resets.
- Registers that keep what is written, the first access to each reported: the other peripherals
  (IO MUX, LP_SYS and its USB_CTRL, PMU, LP_WDT, LP_PERI, the LP I2C, EFUSE, the high-speed USB
  OTG controller, USB_WRAP, the second core's interrupt matrix and CLIC, ...). The eFuses read as
  a v3.0 chip (RD_MAC_SYS2's wafer version) with the base MAC address 60:55:F9:00:00:04; the
  high-speed OTG's GRSTCTL reads with AHBIDL set, as at reset.

## Status and known gaps

- One core: the second high-power core and the LP core do not run (esp-hal parks the second core
  at start-up; its registers keep what is written).
- Not modelled yet: the high-speed USB OTG controller (a register file, GRSTCTL with AHBIDL set),
  the IO MUX and the GPIO matrix beyond registers, GPIO interrupts, the AHB and AXI GDMAs and the 2D
  DMA, the flash controller's commands (SPI1), the debug triggers (no watchpoint fires), PMP
  checks, the CLINT's timer, receiving on the UARTs, interrupts of the UARTs, the LP I2C (a
  register file).
- PSRAM: the cache's timing (none: the PSRAM answers as fast as the L2 memory), PSRAM_MSPI1's data
  commands (the data is reached through the window), ECC, the timing calibration and the PMU's
  LDOs (registers that keep what is written; the PSRAM's pads in IOMUX_MSPI_PIN likewise). Without
  a PSRAM the window's pages fault once mapped.
- MIPI DSI: commands take no time and go out in video mode as in command mode; the video packets,
  the link's timing beyond the frame rate, the DBI interface, the host's error interrupts and
  timeouts, the D-PHY's ULPS and loopbacks are not modelled; YUV and gray frame buffers are handed
  over undecoded. A frame shows the frame buffer as it is when its last active line is fetched (no
  tearing). The D-PHY's LDO (the PMU's) is a register.
- DW_GDMA: only the transfers to the DSI bridge in linked-list mode; memory-to-memory transfers,
  other handshaking peripherals, suspension and the other multi-block types are not modelled.
- I2C: slave mode, clock stretching, the timeouts, arbitration and 10-bit addresses are not
  modelled.
- USB OTG (full speed): host mode in slave mode only: no DMA, no device mode (its registers keep
  what is written), no low-speed device on the root port (a hub's low-speed devices would need
  the hub's own model), no isochronous transfers, no split transactions; the FIFO RAM's limits
  (the RX FIFO never overflows) and the request queues' use are not modelled; the PHY selection
  is LP_SYS's register, which the board reads (`otg_fs_on_first_phy`), not a routing of the
  pads; USB_WRAP's pad and pull settings keep what is written.
- Ethernet: no checksum is inserted on transmit or checked on receive (esp-hal computes the
  transmit checksums; received frames carry no extended status), no timestamps, MMC counters,
  flow control or MAC interrupts; its DMA reaches the L2 memory and the PSRAM.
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
use of esp-hal and esp-riscv-rt, the I2C master, Ethernet, PSRAM and MIPI DSI drivers); Synopsys's
DesignWare Ethernet MAC (GMAC) and its DMA descriptors, DesignWare MIPI DSI host and D-PHY test
interface, and DesignWare AXI DMA controller with its linked-list items, as the PAC and esp-hal
describe them; the MIPI DSI and DCS data types and commands; esp32s3-rax's I2C model, the same
controller family; Synopsys's DesignWare USB 2.0 OTG core (DWC2) in host mode as
embassy-usb-synopsys-otg 0.5 drives it through esp-hal 1.3's `usb::otg`, and stm32h7-rax's model
of the same core, which `devices::otg` follows; Espressif's QEMU machine for the P4 (`hw/riscv/esp32p4*.c`,
`hw/misc/esp32p4_*.c`, the AP Memory PSRAM's mode registers in `hw/misc/ssi_psram.c`) and its ROM
image.

## License

MIT (`LICENSE`), as rax.

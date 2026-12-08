//! Runs an ESP32-P4 firmware (its ELF) for a while, printing what it says on
//! UART0 and the USB Serial/JTAG port (its defmt frames decoded with the
//! ELF's table), then a summary: the time, the instructions, the interrupts,
//! the exceptions, the clocks.
//!
//! cargo run --release --example run -- [--rom FILE] [--ms N] [--flash MB]
//!     [--psram-mb N] [--i2c-regs ADDR]... [--net PHY_ADDR] [--dsi]
//!     [--screen-png FILE] [--usb-loopback] [--realtime] [--trace-gpio]
//!     [--unmodelled] [--trace-mmio] ELF
//!
//! `--i2c-regs` puts a device of 256 byte registers at a 7-bit address on
//! I2C1 and prints each transfer on that bus. `--net` puts a PHY at an MDIO
//! address (link up, 100 Mb/s full duplex) and connects the Ethernet MAC to
//! a router (DHCP 10.0.2.15, gateway and DNS 10.0.2.2, the host's resolver
//! behind it, UDP and TCP through host sockets). `--dsi` puts a panel on the
//! MIPI DSI link and prints the packets it gets, the first frame and the
//! frames' count; `--screen-png` writes the last frame as a PNG at the end.
//! `--usb-loopback` puts a test device on the full-speed USB OTG's port, its
//! VBUS on, and prints what happens on the port.
//! `--psram-mb` sets the PSRAM's size (32 MB by default, 0 for none).
//! `--realtime` keeps virtual time from running ahead of the wall clock,
//! which host connections need.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use defmt_decoder::{DecodeError, StreamDecoder, Table};
use emu_net::TICK_HZ;
use emu_net::nat::{Router, RouterConfig};
use esp32p4_rax::devices::dsi::{DsiEvent, DsiPacket, Frame, Panel, PixelFormat};
use esp32p4_rax::devices::emac::GenericPhy;
use esp32p4_rax::devices::gpio::PINS;
use esp32p4_rax::devices::i2c::{I2cEvent, Registers};
use esp32p4_rax::devices::otg::Loopback;
use esp32p4_rax::devices::usb_serial_jtag::{Chunk, Frames};
use esp32p4_rax::{Esp32p4, Event};

const PS_PER_MS: u64 = 1_000_000_000;
const PS_PER_S: u64 = 1_000_000_000_000;
/// The I2C bus of `--i2c-regs`.
const I2C_BUS: usize = 1;
/// The identifier the PHY of `--net` answers with (the IP101GRI's).
const PHY_ID: u32 = 0x0243_0C54;
/// The ID bytes the panel of `--dsi` answers READ_ID with.
const PANEL_ID: [u8; 3] = [0x98, 0x81, 0x5C];

struct Options {
    rom: String,
    elf: String,
    ms: u64,
    flash_mb: usize,
    psram_mb: usize,
    i2c_regs: Vec<u8>,
    net: Option<u8>,
    dsi: bool,
    screen_png: Option<String>,
    usb_loopback: bool,
    realtime: bool,
    trace_gpio: bool,
    profile: bool,
    unmodelled: bool,
    trace: bool,
}

fn usage() -> String {
    "usage: run [--rom FILE] [--ms N] [--flash MB] [--psram-mb N] [--i2c-regs ADDR]... \
     [--net PHY_ADDR] [--dsi] [--screen-png FILE] [--usb-loopback] [--realtime] [--trace-gpio] \
     [--profile] [--unmodelled] [--trace-mmio] ELF"
        .into()
}

/// A number in decimal or, after 0x, in hexadecimal.
fn number(s: &str) -> Option<u32> {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(hex) => u32::from_str_radix(hex, 16).ok(),
        None => s.parse().ok(),
    }
}

fn options() -> Result<Options, String> {
    let mut o = Options {
        rom: concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../upstream/qemu-espressif/pc-bios/esp32p4-rom.bin"
        )
        .into(),
        elf: String::new(),
        ms: 1000,
        flash_mb: 16,
        psram_mb: 32,
        i2c_regs: Vec::new(),
        net: None,
        dsi: false,
        screen_png: None,
        usb_loopback: false,
        realtime: false,
        trace_gpio: false,
        profile: false,
        unmodelled: false,
        trace: false,
    };
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or_else(usage);
        match a.as_str() {
            "--rom" => o.rom = value()?,
            "--ms" => o.ms = value()?.parse().map_err(|_| usage())?,
            "--flash" => o.flash_mb = value()?.parse().map_err(|_| usage())?,
            "--psram-mb" => o.psram_mb = value()?.parse().map_err(|_| usage())?,
            "--dsi" => o.dsi = true,
            "--screen-png" => o.screen_png = Some(value()?),
            "--i2c-regs" => {
                let address = number(&value()?).filter(|a| *a < 0x80).ok_or_else(usage)?;
                o.i2c_regs.push(address as u8);
            }
            "--net" => {
                let phy = number(&value()?).filter(|a| *a < 32).ok_or_else(usage)?;
                o.net = Some(phy as u8);
            }
            "--usb-loopback" => o.usb_loopback = true,
            "--realtime" => o.realtime = true,
            "--trace-gpio" => o.trace_gpio = true,
            "--profile" => o.profile = true,
            "--unmodelled" => o.unmodelled = true,
            "--trace-mmio" => o.trace = true,
            "-h" | "--help" => return Err(usage()),
            path => o.elf = path.into(),
        }
    }
    if o.elf.is_empty() {
        return Err(usage());
    }
    Ok(o)
}

/// A byte stream from the firmware: its text and defmt frames, decoded.
struct Port<'t> {
    name: &'static str,
    frames: Frames,
    decoder: Option<Box<dyn StreamDecoder + Send + Sync + 't>>,
    /// The decoded frames.
    frames_seen: u64,
}

impl<'t> Port<'t> {
    fn new(name: &'static str, table: Option<&'t Table>) -> Self {
        Self {
            name,
            frames: Frames::default(),
            decoder: table.map(|t| t.new_stream_decoder()),
            frames_seen: 0,
        }
    }

    fn feed(&mut self, bytes: &[u8], now_ms: f64) {
        for chunk in self.frames.feed(bytes) {
            match (chunk, self.decoder.as_mut()) {
                (Chunk::Text(t), _) => print!("{}", String::from_utf8_lossy(&t)),
                (Chunk::Defmt(f), Some(decoder)) => {
                    decoder.received(&f);
                    loop {
                        match decoder.decode() {
                            Ok(frame) => {
                                let level = frame
                                    .level()
                                    .map(|l| l.as_str().to_uppercase())
                                    .unwrap_or_default();
                                println!(
                                    "{now_ms:>10.3} ms  [{}] {level:<5} {}",
                                    self.name,
                                    frame.display_message()
                                );
                                self.frames_seen += 1;
                            }
                            Err(DecodeError::UnexpectedEof) => break,
                            Err(DecodeError::Malformed) => {
                                println!("[{}] (malformed defmt frame)", self.name);
                                break;
                            }
                        }
                    }
                }
                (Chunk::Defmt(_), None) => {
                    println!("[{}] (a defmt frame, no table in the ELF)", self.name)
                }
            }
        }
    }
}

/// The transfers on an I2C bus, a line from each START to its STOP.
#[derive(Default)]
struct I2cLines {
    line: String,
    transfers: u64,
}

impl I2cLines {
    fn feed(&mut self, events: Vec<I2cEvent>, now_ms: f64) {
        for e in events {
            match e {
                I2cEvent::Start { address, read, ack } => {
                    if self.line.is_empty() {
                        self.line = format!("{address:#04x}");
                    }
                    self.line += if read { " read" } else { " write" };
                    if !ack {
                        self.line += " (no ack)";
                    }
                }
                I2cEvent::Write { byte, ack } => {
                    self.line += &format!(" {byte:02x}");
                    if !ack {
                        self.line += " (no ack)";
                    }
                }
                I2cEvent::Read { byte, .. } => self.line += &format!(" {byte:02x}"),
                I2cEvent::Stop => {
                    println!(
                        "{now_ms:>10.3} ms  [i2c{I2C_BUS}] {}",
                        std::mem::take(&mut self.line)
                    );
                    self.transfers += 1;
                }
            }
        }
    }
}

/// The names of the DCS commands the runner shows.
fn dcs_name(command: u8) -> &'static str {
    match command {
        0x01 => "soft reset",
        0x04 => "read ID",
        0x0A => "get power mode",
        0x0C => "get pixel format",
        0x10 => "sleep in",
        0x11 => "sleep out",
        0x28 => "display off",
        0x29 => "display on",
        0x2A => "column address",
        0x2B => "page address",
        0x2C => "memory write",
        0x36 => "address mode",
        0x3A => "pixel format",
        _ => "",
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// A line for a packet on the DSI link.
fn describe(p: &DsiPacket) -> String {
    let kind = if p.is_read() { "read" } else { "write" };
    match (p.dcs(), p.maximum_return_size()) {
        (Some((command, params)), _) => {
            let mut line = format!("DCS {kind} {command:#04x}");
            let name = dcs_name(command);
            if !name.is_empty() {
                line += &format!(" ({name})");
            }
            if !params.is_empty() {
                line += &format!(": {}", hex(params));
            }
            line
        }
        (None, Some(size)) => format!("maximum return packet size {size}"),
        (None, None) => format!(
            "packet type {:#04x} on channel {}: {}",
            p.data_type,
            p.virtual_channel,
            hex(&p.data)
        ),
    }
}

fn format_name(f: PixelFormat) -> String {
    match f {
        PixelFormat::Rgb888 => "RGB888".into(),
        PixelFormat::Rgb666 => "RGB666".into(),
        PixelFormat::Rgb565 => "RGB565".into(),
        PixelFormat::Other(n) => format!("type {n}"),
    }
}

/// Writes `frame` as an RGBA PNG at `path`.
fn write_png(path: &str, frame: &Frame) -> Result<(), String> {
    let rgba = frame
        .rgba()
        .ok_or_else(|| format!("{}: a frame not decoded", format_name(frame.format)))?;
    let file = std::fs::File::create(path).map_err(|e| format!("{path}: {e}"))?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), frame.width, frame.height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|e| format!("{path}: {e}"))?;
    writer
        .write_image_data(&rgba)
        .map_err(|e| format!("{path}: {e}"))
}

/// The router's time: ticks of `TICK_HZ`.
fn ticks(ps: u64) -> u64 {
    (u128::from(ps) * u128::from(TICK_HZ) / u128::from(PS_PER_S)) as u64
}

fn main() -> Result<(), String> {
    let o = options()?;
    let elf = std::fs::read(&o.elf).map_err(|e| format!("{}: {e}", o.elf))?;
    let rom = std::fs::read(&o.rom).map_err(|e| format!("{}: {e}", o.rom))?;
    let mut cfg = esp32p4_rax::Config::new(rom);
    cfg.flash_size = o.flash_mb << 20;
    cfg.psram_size = o.psram_mb << 20;
    let mut chip = Esp32p4::new(cfg, &elf)?;
    {
        let mut p = chip.periph();
        p.trace = o.trace;
        for &address in &o.i2c_regs {
            p.i2c[I2C_BUS].attach(address, Box::new(Registers::new()));
        }
        if !o.i2c_regs.is_empty() {
            p.i2c[I2C_BUS].log = Some(Vec::new());
        }
        if let Some(phy) = o.net {
            p.emac.phy = Some(Box::new(GenericPhy::new(phy, PHY_ID)));
        }
        if o.dsi {
            p.dsi.attach(Box::new(Panel::new(PANEL_ID)));
            p.dsi.log = Some(Vec::new());
        }
        if o.usb_loopback {
            p.otg_fs.attach(Box::new(Loopback::new()));
            p.otg_fs.set_vbus(true);
        }
    }
    let mut last_frame: Option<Frame> = None;
    let mut router = o.net.map(|_| Router::new(RouterConfig::default(), 0));

    let table = Table::parse(&elf).ok().flatten();
    let mut uart = Port::new("uart0", table.as_ref());
    let mut usb = Port::new("usb", table.as_ref());
    let mut i2c = I2cLines::default();
    let mut levels: Vec<Option<bool>> = vec![None; PINS as usize];
    let mut leased = false;
    let mut samples: HashMap<(u32, u32), u64> = HashMap::new();
    let mut asleep_before = 0;
    let mut unmodelled = 0;
    let started = Instant::now();
    for _ in 0..o.ms {
        let event = chip.run_for(PS_PER_MS);
        let now_ms = chip.now() as f64 / PS_PER_MS as f64;
        let (uart_out, usb_out, log, i2c_log, frames, dsi_log, frame) = {
            let mut p = chip.periph();
            for note in p.otg_fs.take_notes() {
                println!("{now_ms:>10.3} ms  [otg] {note}");
            }
            if o.trace_gpio {
                for (pin, level) in levels.iter_mut().enumerate() {
                    let pin = pin as u32;
                    let now = p.gpio.output_enabled(pin).then(|| p.gpio.output(pin));
                    if now != *level {
                        if let Some(high) = now {
                            let l = if high { "high" } else { "low" };
                            println!("{now_ms:>10.3} ms  [gpio] GPIO{pin} {l}");
                        }
                        *level = now;
                    }
                }
            }
            (
                p.uart[0].take_output(),
                p.usb_serial_jtag.take_output(),
                p.take_log(),
                p.i2c[I2C_BUS].log.as_mut().map(std::mem::take),
                p.emac.take_tx_frames(),
                p.dsi.log.as_mut().map(std::mem::take).unwrap_or_default(),
                p.dsi.take_frame(),
            )
        };
        if let Some(events) = i2c_log {
            i2c.feed(events, now_ms);
        }
        for e in dsi_log {
            match e {
                DsiEvent::Packet(p) => println!("{now_ms:>10.3} ms  [dsi] {}", describe(&p)),
                DsiEvent::Answer(a) => println!("{now_ms:>10.3} ms  [dsi] answer {}", hex(&a)),
            }
        }
        if let Some(f) = frame {
            if f.number == 1 && o.dsi {
                let p = chip.periph();
                println!(
                    "{now_ms:>10.3} ms  [dsi] frame 1: {} x {} {} ({} on the link), {:.2} frames a second",
                    f.width,
                    f.height,
                    format_name(f.format),
                    format_name(f.link_format),
                    p.dsi.frame_rate().unwrap_or(0.0),
                );
            }
            last_frame = Some(f);
        }
        uart.feed(&uart_out, now_ms);
        usb.feed(&usb_out, now_ms);
        if let Some(router) = router.as_mut() {
            let now = ticks(chip.now());
            for frame in &frames {
                router.input(frame, now);
            }
            router.poll(now);
            for e in router.events.drain(..) {
                println!("{now_ms:>10.3} ms  [net] {e}");
            }
            if !leased && let Some(ip) = router.guest_ip() {
                println!("{now_ms:>10.3} ms  [net] the firmware took {ip}");
                leased = true;
            }
            if !router.out.is_empty() {
                let mut p = chip.periph();
                for frame in router.out.drain(..) {
                    p.emac.receive(frame);
                }
            }
        }
        unmodelled += log.len();
        if o.unmodelled {
            for a in log {
                match a.write {
                    Some(v) => println!(
                        "[unmodelled] pc {:#010x} wr {:#010x} = {v:#010x}",
                        a.pc, a.address
                    ),
                    None => println!("[unmodelled] pc {:#010x} rd {:#010x}", a.pc, a.address),
                }
            }
        }
        if o.profile {
            *samples.entry((chip.pc(), chip.registers()[1])).or_default() += 1;
            if chip.now().is_multiple_of(1000 * PS_PER_MS) {
                let asleep = chip.asleep - std::mem::replace(&mut asleep_before, chip.asleep);
                println!(
                    "{now_ms:>10.3} ms  [profile] {:.0} % asleep this second",
                    asleep as f64 / (1000 * PS_PER_MS) as f64 * 100.0
                );
            }
        }
        if let Some(Event::Breakpoint { pc }) = event {
            println!("EBREAK at {pc:#010x}");
            break;
        }
        if o.realtime {
            let virt = Duration::from_nanos(chip.now() / 1000);
            if let Some(ahead) = virt.checked_sub(started.elapsed()) {
                std::thread::sleep(ahead);
            }
        }
    }
    let wall = started.elapsed().as_secs_f64();
    let virt = chip.now() as f64 / 1e12;
    println!("--");
    println!(
        "{virt:.3} s virtual in {wall:.2} s ({:.2}x real time), {} instructions ({:.1} MIPS), {:.0} % asleep",
        virt / wall,
        chip.instructions,
        chip.instructions as f64 / wall / 1e6,
        100.0 * chip.asleep as f64 / chip.now().max(1) as f64,
    );
    let lines: Vec<String> = chip
        .interrupts_by_line
        .iter()
        .enumerate()
        .filter(|(_, n)| **n > 0)
        .map(|(line, n)| format!("line {line}: {n}"))
        .collect();
    println!(
        "{} interrupts ({}), {} exceptions, {} defmt frames (UART0 {}, USB {})",
        chip.interrupts,
        lines.join(", "),
        chip.exception_count,
        uart.frames_seen + usb.frames_seen,
        uart.frames_seen,
        usb.frames_seen,
    );
    let freqs = chip.periph().freqs();
    println!(
        "CPU at {} MHz (memory {}, system {}, APB {} MHz), PC {:#010x}, mstatus {:#x}, MIL {:#x}, MINTTHRESH {:#x}",
        freqs.cpu / 1_000_000,
        freqs.mem / 1_000_000,
        freqs.sys / 1_000_000,
        freqs.apb / 1_000_000,
        chip.pc(),
        chip.csr(0x300),
        chip.csr(0xFB1) >> 24,
        chip.csr(0x347),
    );
    for e in &chip.exceptions {
        println!(
            "exception: pc {:#010x} mcause {} mtval {:#010x}",
            e.pc, e.cause, e.tval
        );
    }
    if !o.i2c_regs.is_empty() {
        println!("I2C{I2C_BUS}: {} transfers", i2c.transfers);
    }
    if let Some(router) = router.as_ref() {
        let p = chip.periph();
        let mac = p.emac.mac_address();
        let mac: Vec<String> = mac.iter().map(|b| format!("{b:02x}")).collect();
        println!(
            "Ethernet: MAC {}, {} frames sent, {} received, {} dropped, {} waiting; {} connections open",
            mac.join(":"),
            p.emac.sent,
            p.emac.received,
            p.emac.dropped,
            p.emac.waiting(),
            router.connections(),
        );
    }
    {
        let p = chip.periph();
        if p.psram.size() > 0 {
            println!(
                "PSRAM: {} MB, {} commands to it",
                p.psram.size() >> 20,
                p.psram.commands
            );
        }
        if o.dsi || p.dsi.packets > 0 || p.dsi.frames > 0 {
            let rate = p.dsi.lane_bit_rate().map_or("its PLL not set".into(), |r| {
                format!("{} Mb/s", r / 1_000_000)
            });
            println!(
                "DSI: {} packets, {} frames ({}), {} underruns, {} lanes at {rate}",
                p.dsi.packets,
                p.dsi.frames,
                p.dsi
                    .frame_rate()
                    .map_or("stopped".into(), |r| format!("{r:.2} a second")),
                p.dsi.underruns,
                p.dsi.lanes(),
            );
        }
        let otg = &p.otg_fs;
        if o.usb_loopback || otg.host_mode() {
            println!(
                "USB OTG (full speed): {}, port {}, {} frames, {} transactions ({} NAKed){}",
                if otg.host_mode() {
                    "host mode"
                } else {
                    "device mode"
                },
                if otg.port_enabled() {
                    "enabled"
                } else {
                    "disabled"
                },
                otg.frames,
                otg.transactions,
                otg.naks,
                if p.otg_fs_on_first_phy() {
                    ", on the first PHY (GPIO24, GPIO25)"
                } else {
                    ""
                },
            );
        }
    }
    if let Some(path) = &o.screen_png {
        match &last_frame {
            Some(f) => {
                write_png(path, f)?;
                println!(
                    "frame {} ({} x {} {}) written to {path}",
                    f.number,
                    f.width,
                    f.height,
                    format_name(f.format)
                );
            }
            None => println!("no frame to write to {path}"),
        }
    }
    if o.profile {
        profile(&elf, samples);
    }
    println!("{unmodelled} registers outside the models accessed (--unmodelled lists them)");
    Ok(())
}

/// The functions the PC was in at the end of each millisecond, the most
/// frequent first; in the ROM, the function its return address is in.
fn profile(elf: &[u8], samples: HashMap<(u32, u32), u64>) {
    let mut functions: Vec<(u32, u32, String)> = goblin::elf::Elf::parse(elf)
        .map(|e| {
            e.syms
                .iter()
                .filter(|s| s.is_function() && s.st_size > 0)
                .map(|s| {
                    let name = e.strtab.get_at(s.st_name).unwrap_or("?").to_string();
                    (s.st_value as u32, s.st_size as u32, name)
                })
                .collect()
        })
        .unwrap_or_default();
    functions.sort();
    let name = |pc: u32| {
        functions
            .iter()
            .rev()
            .find(|(start, size, _)| (*start..start + size).contains(&pc))
            .map_or_else(|| format!("{pc:#010x}"), |(_, _, name)| name.clone())
    };
    let rom = esp32p4_rax::machine::ROM_BASE..esp32p4_rax::machine::ROM_BASE + 0x2_0000;
    let total: u64 = samples.values().sum();
    let mut by_function: HashMap<String, u64> = HashMap::new();
    for ((pc, ra), n) in samples {
        let f = if rom.contains(&pc) {
            format!("ROM, from {}", name(ra))
        } else {
            name(pc)
        };
        *by_function.entry(f).or_default() += n;
    }
    let mut by_count: Vec<(String, u64)> = by_function.into_iter().collect();
    by_count.sort_by_key(|a| std::cmp::Reverse(a.1));
    println!("where the PC was, sampled each millisecond:");
    for (f, n) in by_count.into_iter().take(12) {
        println!("  {:>5.1} %  {f}", 100.0 * n as f64 / total.max(1) as f64);
    }
}

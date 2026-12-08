//! Runs an ESP32-P4 firmware (its ELF) for a while, printing what it says on
//! UART0 and the USB Serial/JTAG port (its defmt frames decoded with the
//! ELF's table), then a summary: the time, the instructions, the interrupts,
//! the exceptions, the clocks.
//!
//! cargo run --release --example run -- [--rom FILE] [--ms N] [--flash MB]
//!     [--unmodelled] [--trace-mmio] ELF

use std::time::Instant;

use defmt_decoder::{DecodeError, StreamDecoder, Table};
use esp32p4_rax::devices::usb_serial_jtag::{Chunk, Frames};
use esp32p4_rax::{Esp32p4, Event};

const PS_PER_MS: u64 = 1_000_000_000;

struct Options {
    rom: String,
    elf: String,
    ms: u64,
    flash_mb: usize,
    unmodelled: bool,
    trace: bool,
}

fn usage() -> String {
    "usage: run [--rom FILE] [--ms N] [--flash MB] [--unmodelled] [--trace-mmio] ELF".into()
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

fn main() -> Result<(), String> {
    let o = options()?;
    let elf = std::fs::read(&o.elf).map_err(|e| format!("{}: {e}", o.elf))?;
    let rom = std::fs::read(&o.rom).map_err(|e| format!("{}: {e}", o.rom))?;
    let mut cfg = esp32p4_rax::Config::new(rom);
    cfg.flash_size = o.flash_mb << 20;
    let mut chip = Esp32p4::new(cfg, &elf)?;
    chip.periph().trace = o.trace;

    let table = Table::parse(&elf).ok().flatten();
    let mut uart = Port::new("uart0", table.as_ref());
    let mut usb = Port::new("usb", table.as_ref());
    let mut unmodelled = 0;
    let started = Instant::now();
    for _ in 0..o.ms {
        let event = chip.run_for(PS_PER_MS);
        let now_ms = chip.now() as f64 / PS_PER_MS as f64;
        let (uart_out, usb_out, log) = {
            let mut p = chip.periph();
            (
                p.uart[0].take_output(),
                p.usb_serial_jtag.take_output(),
                p.take_log(),
            )
        };
        uart.feed(&uart_out, now_ms);
        usb.feed(&usb_out, now_ms);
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
        if let Some(Event::Breakpoint { pc }) = event {
            println!("EBREAK at {pc:#010x}");
            break;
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
    println!("{unmodelled} registers outside the models accessed (--unmodelled lists them)");
    Ok(())
}

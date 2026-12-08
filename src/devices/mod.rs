//! The peripherals and their place in the memory map: the CPU's CLINT
//! (0x2000_0000) and CLIC (0x2080_0000), the cache controller (0x3FF1_0000),
//! the high-power peripherals from 0x5000_0000, the low-power ones from
//! 0x5011_0000.
//!
//! Modelled: the CLIC and the CLINT's software interrupt ([`clic`]), the
//! interrupt matrix ([`intmatrix`]), SYSTIMER, TIMG0 and TIMG1, the clocks
//! (HP_SYS_CLKRST, LP_AON_CLKRST, the analog I2C master), the cache
//! controller, the USB Serial/JTAG port, UART0 to UART4 (sending), the LP
//! timer's counter (the RC slow clock's cycles), the I2C controllers I2C0
//! and I2C1 with the devices on their buses ([`i2c`]), the GPIO levels
//! ([`gpio`]), the Ethernet MAC and its DMA with the PHY on its MDIO bus
//! ([`emac`]). The flash's MMU (SPI0's MMU registers) is the bus's
//! ([`crate::machine`]). The other peripherals (IO MUX, LP_SYS with its
//! USB_CTRL, PMU, LP_WDT, the LP I2C, EFUSE, the USB OTG controllers, ...)
//! are registers that keep what is written, with a few reset values (the
//! eFuses' MAC address and wafer version: a v3.0 chip); the first access to
//! each is reported ([`Peripherals::take_log`]), with the PC that made it,
//! and [`Peripherals::plain_register`] reads them.
//!
//! A register is 32 bits; a narrower write changes its bytes, the other
//! bytes keeping their value (a FIFO takes the byte written).

pub mod cache;
pub mod clic;
pub mod clocks;
pub mod emac;
pub mod gpio;
pub mod i2c;
pub mod intmatrix;
pub mod regfile;
pub mod systimer;
pub mod timg;
pub mod uart;
pub mod usb_serial_jtag;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use cache::Cache;
use clic::Clic;
use clocks::{Clocks, Freqs};
use emac::Emac;
use gpio::Gpio;
use i2c::I2c;
use intmatrix::{IntMatrix, Sources};
use regfile::{RegFile, sub_read, sub_write};
use systimer::Systimer;
use timg::Timg;
use uart::Uart;
use usb_serial_jtag::UsbSerialJtag;

/// Picoseconds in a second: the unit of virtual time.
pub const PS_PER_S: u64 = 1_000_000_000_000;

/// The virtual time in picoseconds and the PC of the instruction running,
/// shared by the machine with the peripherals; `kick` asks the machine to
/// service the peripherals after the instruction (a register was written).
#[derive(Default)]
pub struct Clock {
    pub now: AtomicU64,
    pub pc: AtomicU32,
    pub kick: AtomicBool,
}

impl Clock {
    pub fn now(&self) -> u64 {
        self.now.load(Ordering::Relaxed)
    }

    pub fn pc(&self) -> u32 {
        self.pc.load(Ordering::Relaxed)
    }
}

/// Memory as the DMA sees it.
pub trait Memory {
    /// Reads `buf.len()` bytes at `address`; `false` if nothing is there.
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool;
    /// Writes `data` at `address`; `false` if nothing writable is there.
    fn write(&mut self, address: u32, data: &[u8]) -> bool;
}

/// Interrupt sources.
pub mod source {
    pub const USB_DEVICE: u32 = 22;
    pub const I2C0: u32 = 44;
    pub const I2C1: u32 = 45;
    pub const TG0_T0: u32 = 46;
    pub const TG1_T0: u32 = 49;
    pub const SYSTIMER_TARGET0: u32 = 53;
    pub const ETH_MAC: u32 = 92;
}

pub const CLINT: u32 = 0x2000_0000;
pub const CLIC: u32 = 0x2080_0000;
pub const CACHE: u32 = 0x3FF1_0000;
pub const USB_HS: u32 = 0x5000_0000;
pub const USB_FS: u32 = 0x5004_0000;
pub const SPI0: u32 = 0x5008_C000;
pub const EMAC: u32 = 0x5009_8000;
pub const TIMG0: u32 = 0x500C_2000;
pub const TIMG1: u32 = 0x500C_3000;
pub const I2C0: u32 = 0x500C_4000;
pub const I2C1: u32 = 0x500C_5000;
pub const UART0: u32 = 0x500C_A000;
pub const USB_DEVICE: u32 = 0x500D_2000;
pub const INTERRUPT_CORE0: u32 = 0x500D_6000;
pub const GPIO: u32 = 0x500E_0000;
pub const SYSTIMER: u32 = 0x500E_2000;
pub const HP_SYS: u32 = 0x500E_5000;
pub const HP_SYS_CLKRST: u32 = 0x500E_6000;
pub const LP_SYS: u32 = 0x5011_0000;
pub const LP_AON_CLKRST: u32 = 0x5011_1000;
pub const LP_TIMER: u32 = 0x5011_2000;
pub const LP_I2C_ANA_MST: u32 = 0x5012_4000;
pub const EFUSE: u32 = 0x5012_D000;

/// The LP timer's UPDATE register, whose MAIN_TIMER_UPDATE latches the
/// count (of the RC slow clock) into MAIN_BUF0_LOW and MAIN_BUF0_HIGH
/// (bits 15:0).
const LP_TIMER_UPDATE: u32 = 0x10;
const MAIN_TIMER_UPDATE: u32 = 1 << 28;
const LP_TIMER_BUF0_LOW: u32 = 0x14;
const LP_TIMER_BUF0_HIGH: u32 = 0x18;

/// The UARTs, 0x1000 apart.
pub const UARTS: usize = 5;
/// The I2C controllers' DATA register, their FIFO.
const I2C_DATA: u32 = 0x1C;
/// HP_SYS's CPU_INTR_FROM_CPU_0..3.
const FROM_CPU: u32 = HP_SYS + 0x10;
/// LP_SYS's USB_CTRL: which USB PHY each controller drives.
pub const LP_SYS_USB_CTRL: u32 = LP_SYS + 0x100;

/// The address ranges whose other registers keep what is written: the CPU's
/// local registers, the CPU subsystem's (trace, debug assist, cache), the
/// high-power and low-power peripherals.
const PLAIN: [(u32, u32); 3] = [
    (0x2000_0000, 0x2090_0000),
    (0x3FF0_0000, 0x3FF2_0000),
    (0x5000_0000, 0x5014_0000),
];

/// The reset values of registers outside the models that a firmware reads:
/// (address, value).
const RESETS: &[(u32, u32)] = &[
    // the USB OTG controllers' GRSTCTL: AHBIDL (31), their AHB master idle
    (USB_HS + 0x10, 0x8000_0000),
    (USB_FS + 0x10, 0x8000_0000),
    // eFuse RD_MAC_SYS0 and RD_MAC_SYS1 (15:0): the base MAC address,
    // 60:55:F9:00:00:04 (RD_MAC_SYS1 its first two bytes)
    (EFUSE + 0x44, 0xF900_0004),
    (EFUSE + 0x48, 0x6055),
    // eFuse RD_MAC_SYS2: WAFER_VERSION_MINOR (3:0) 0, WAFER_VERSION_MAJOR
    // (5:4) 3, a v3.0 chip
    (EFUSE + 0x4C, 0x30),
];

/// A first access to a register outside the models.
#[derive(Debug, Clone, Copy)]
pub struct Access {
    pub address: u32,
    pub pc: u32,
    pub write: Option<u32>,
}

pub struct Peripherals {
    clock: Arc<Clock>,
    pub clocks: Clocks,
    pub clic: Clic,
    pub matrix: IntMatrix,
    pub systimer: Systimer,
    pub timg: [Timg; 2],
    pub usb_serial_jtag: UsbSerialJtag,
    pub uart: [Uart; UARTS],
    pub cache: Cache,
    /// I2C0 and I2C1.
    pub i2c: [I2c; 2],
    pub gpio: Gpio,
    pub emac: Emac,
    /// The LP timer's count latched by its UPDATE.
    lp_timer_latch: u64,
    others: RegFile,
    log: Vec<Access>,
    /// Report every access (address, value, PC) on stderr.
    pub trace: bool,
}

fn within(a: u32, base: u32, size: u32) -> bool {
    a.wrapping_sub(base) < size
}

impl Peripherals {
    pub fn new(clock: Arc<Clock>) -> Self {
        Self {
            clock,
            clocks: Clocks::new(),
            clic: Clic::new(),
            matrix: IntMatrix::new(),
            systimer: Systimer::new(),
            timg: [Timg::new(), Timg::new()],
            usb_serial_jtag: UsbSerialJtag::new(),
            uart: std::array::from_fn(|_| Uart::new()),
            cache: Cache::new(),
            i2c: [I2c::new(), I2c::new()],
            gpio: Gpio::new(),
            emac: Emac::new(),
            lp_timer_latch: 0,
            others: RegFile::with(RESETS),
            log: Vec::new(),
            trace: false,
        }
    }

    /// A chip reset at `now`: the peripherals' registers back to their reset
    /// values; the board's side stays.
    pub fn reset(&mut self, now: u64) {
        self.clocks.reset();
        self.clic.reset();
        self.matrix.reset();
        self.systimer.reset(now);
        for t in &mut self.timg {
            t.reset(now);
        }
        self.usb_serial_jtag.reset();
        for u in &mut self.uart {
            u.reset();
        }
        self.cache.reset();
        for i in &mut self.i2c {
            i.reset();
        }
        self.gpio.reset();
        self.emac.reset();
        self.lp_timer_latch = 0;
        self.others = RegFile::with(RESETS);
        self.set_i2c_clocks();
    }

    pub fn freqs(&self) -> Freqs {
        self.clocks.freqs()
    }

    /// The first accesses to registers outside the models since the last
    /// call.
    pub fn take_log(&mut self) -> Vec<Access> {
        std::mem::take(&mut self.log)
    }

    /// The value of a register outside the models (LP_SYS's USB_CTRL, ...).
    pub fn plain_register(&self, address: u32) -> u32 {
        self.others.get(address)
    }

    /// The interrupt sources' levels.
    pub fn sources(&self) -> Sources {
        let mut s = Sources::default();
        self.matrix.software_sources(&mut s);
        s.set(source::USB_DEVICE, self.usb_serial_jtag.irq());
        for (g, t) in self.timg.iter().enumerate() {
            let base = if g == 0 {
                source::TG0_T0
            } else {
                source::TG1_T0
            };
            // T0, T1, the watchdog
            for (i, on) in t.irqs().into_iter().enumerate() {
                s.set(base + i as u32, on);
            }
        }
        for (i, on) in self.systimer.irqs().into_iter().enumerate() {
            s.set(source::SYSTIMER_TARGET0 + i as u32, on);
        }
        s.set(source::I2C0, self.i2c[0].irq());
        s.set(source::I2C1, self.i2c[1].irq());
        s.set(source::ETH_MAC, self.emac.irq());
        s
    }

    /// The CLIC's offer to the core: the pending enabled line of the highest
    /// level, and its level.
    pub fn candidate(&self) -> Option<(u32, u8)> {
        self.clic.candidate()
    }

    fn read_word(&mut self, a: u32, now: u64) -> Option<u32> {
        Some(match a {
            a if within(a, CLINT, 4) => self.clic.msip(),
            a if within(a, CLIC, 0x2000) => self.clic.read(a - CLIC),
            a if within(a, CACHE, 0x1000) => self.cache.read(a - CACHE),
            a if within(a, EMAC, emac::SIZE) => self.emac.read(a - EMAC),
            a if within(a, I2C0, 0x1000) => self.i2c[0].read(a - I2C0),
            a if within(a, I2C1, 0x1000) => self.i2c[1].read(a - I2C1),
            a if within(a, GPIO, 0x1000) => self.gpio.read(a - GPIO),
            a if within(a, TIMG0, 0x1000) => self.timg[0].read(a - TIMG0),
            a if within(a, TIMG1, 0x1000) => self.timg[1].read(a - TIMG1),
            a if within(a, UART0, 0x1000 * UARTS as u32) => {
                self.uart[((a - UART0) / 0x1000) as usize].read((a - UART0) % 0x1000)
            }
            a if within(a, USB_DEVICE, 0x1000) => self.usb_serial_jtag.read(a - USB_DEVICE, now),
            a if within(a, INTERRUPT_CORE0, 0x800) => {
                let sources = self.sources();
                self.matrix.read(a - INTERRUPT_CORE0, &sources)
            }
            a if within(a, SYSTIMER, 0x1000) => self.systimer.read(a - SYSTIMER),
            a if within(a, FROM_CPU, 0x10) => self.matrix.from_cpu_read(a - FROM_CPU),
            a if within(a, HP_SYS_CLKRST, 0x1000) => self.clocks.hp_read(a - HP_SYS_CLKRST),
            a if within(a, LP_AON_CLKRST, 0x400) => self.clocks.aon_read(a - LP_AON_CLKRST),
            a if within(a, LP_I2C_ANA_MST, 0x400) => self.clocks.ana_read(a - LP_I2C_ANA_MST),
            a if within(a, LP_TIMER, 0x400) => match a - LP_TIMER {
                LP_TIMER_BUF0_LOW => self.lp_timer_latch as u32,
                LP_TIMER_BUF0_HIGH => (self.lp_timer_latch >> 32) as u32 & 0xFFFF,
                _ => self.other_read(a),
            },
            a if PLAIN.iter().any(|&(s, e)| (s..e).contains(&a)) => self.other_read(a),
            _ => return None,
        })
    }

    fn other_read(&mut self, a: u32) -> u32 {
        if self.others.first(a) {
            self.log.push(Access {
                address: a,
                pc: self.clock.pc(),
                write: None,
            });
        }
        self.others.get(a)
    }

    fn write_word(&mut self, a: u32, value: u32, now: u64) -> bool {
        match a {
            a if within(a, CLINT, 4) => self.clic.set_msip(value),
            a if within(a, CLIC, 0x2000) => self.clic.write(a - CLIC, value),
            a if within(a, CACHE, 0x1000) => self.cache.write(a - CACHE, value),
            a if within(a, EMAC, emac::SIZE) => self.emac.write(a - EMAC, value),
            a if within(a, I2C0, 0x1000) => self.i2c[0].write(a - I2C0, value, now),
            a if within(a, I2C1, 0x1000) => self.i2c[1].write(a - I2C1, value, now),
            a if within(a, GPIO, 0x1000) => self.gpio.write(a - GPIO, value),
            a if within(a, TIMG0, 0x1000) => self.timg[0].write(a - TIMG0, value, now),
            a if within(a, TIMG1, 0x1000) => self.timg[1].write(a - TIMG1, value, now),
            a if within(a, UART0, 0x1000 * UARTS as u32) => {
                self.uart[((a - UART0) / 0x1000) as usize].write((a - UART0) % 0x1000, value)
            }
            a if within(a, USB_DEVICE, 0x1000) => self.usb_serial_jtag.write(a - USB_DEVICE, value),
            a if within(a, INTERRUPT_CORE0, 0x800) => self.matrix.write(a - INTERRUPT_CORE0, value),
            a if within(a, SYSTIMER, 0x1000) => {
                self.systimer.write(a - SYSTIMER, value, now);
            }
            a if within(a, FROM_CPU, 0x10) => self.matrix.from_cpu_write(a - FROM_CPU, value),
            a if within(a, HP_SYS_CLKRST, 0x1000) => {
                self.clocks.hp_write(a - HP_SYS_CLKRST, value);
                self.retime(now);
                // a controller held in reset stays at its reset state
                for (n, i2c) in self.i2c.iter_mut().enumerate() {
                    if self.clocks.i2c_in_reset(n) {
                        i2c.reset();
                    }
                }
            }
            a if within(a, LP_AON_CLKRST, 0x400) => {
                self.clocks.aon_write(a - LP_AON_CLKRST, value);
                self.retime(now);
                if self.clocks.emac_in_reset() {
                    self.emac.reset();
                }
            }
            a if within(a, LP_I2C_ANA_MST, 0x400) => {
                self.clocks.ana_write(a - LP_I2C_ANA_MST, value);
                self.retime(now);
            }
            a if within(a, LP_TIMER, 0x400) => {
                if a - LP_TIMER == LP_TIMER_UPDATE && value & MAIN_TIMER_UPDATE != 0 {
                    self.lp_timer_latch = (u128::from(now) * u128::from(clocks::RC_SLOW_HZ)
                        / u128::from(PS_PER_S)) as u64;
                }
                self.other_write(a, value);
            }
            a if PLAIN.iter().any(|&(s, e)| (s..e).contains(&a)) => self.other_write(a, value),
            _ => return false,
        }
        true
    }

    /// The timers take their sources' new frequencies from `now` on.
    fn retime(&mut self, now: u64) {
        let freqs = self.freqs();
        for (t, sources) in self.timg.iter_mut().zip(freqs.timg) {
            t.set_sources(sources, freqs.calibration, now);
        }
        self.set_i2c_clocks();
    }

    fn set_i2c_clocks(&mut self) {
        let freqs = self.freqs();
        for (i2c, hz) in self.i2c.iter_mut().zip(freqs.i2c) {
            i2c.set_clock(hz);
        }
    }

    fn other_write(&mut self, a: u32, value: u32) {
        if self.others.first(a) {
            self.log.push(Access {
                address: a,
                pc: self.clock.pc(),
                write: Some(value),
            });
        }
        self.others.set(a, value);
    }

    /// A FIFO register, which a narrow write fills with the byte written.
    fn is_fifo(a: u32) -> bool {
        a == USB_DEVICE
            || (within(a, UART0, 0x1000 * UARTS as u32) && a.is_multiple_of(0x1000))
            || a == I2C0 + I2C_DATA
            || a == I2C1 + I2C_DATA
    }

    /// A read of `size` bytes at `address`; `None` if nothing is there.
    pub fn read(&mut self, address: u32, size: u32, now: u64) -> Option<u32> {
        let word = self.read_word(address & !3, now)?;
        let value = sub_read(word, address, size);
        if self.trace {
            eprintln!(
                "[mmio] {:#010x} rd {address:#010x} = {value:#010x}",
                self.clock.pc()
            );
        }
        Some(value)
    }

    /// A write of `size` bytes at `address`; `false` if nothing is there.
    pub fn write(&mut self, address: u32, size: u32, value: u32, now: u64) -> bool {
        let a = address & !3;
        let word = if size == 4 || Self::is_fifo(a) {
            value
        } else {
            match self.read_word(a, now) {
                Some(old) => sub_write(old, address, size, value),
                None => return false,
            }
        };
        if self.trace {
            eprintln!(
                "[mmio] {:#010x} wr {address:#010x} = {value:#010x}",
                self.clock.pc()
            );
        }
        let ok = self.write_word(a, word, now);
        if ok {
            self.clock.kick.store(true, Ordering::Relaxed);
        }
        ok
    }

    /// Advances the peripherals to `now` (the DMA reaching the memory
    /// through `mem`); the time of their next event.
    pub fn update(&mut self, now: u64, mem: &mut dyn Memory) -> Option<u64> {
        self.systimer.update(now);
        for t in &mut self.timg {
            t.update(now);
        }
        for i in &mut self.i2c {
            i.update(now);
        }
        if self.emac.busy() {
            self.emac.update(mem);
        }
        let sources = self.sources();
        let lines = self.matrix.lines(&sources);
        self.clic.update(lines);
        [
            self.systimer.next_event(),
            self.timg[0].next_event(now),
            self.timg[1].next_event(now),
            self.i2c[0].next_event(),
            self.i2c[1].next_event(),
        ]
        .into_iter()
        .flatten()
        .min()
    }
}

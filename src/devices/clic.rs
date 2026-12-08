//! The first core's CLIC (0x2080_0000) and the machine software interrupt
//! of its CLINT (MSIP, 0x2000_0000).
//!
//! The CLIC has 48 lines. Lines 0 to 15 are the core's own: line 3 is the
//! CLINT's software interrupt (MSIP bit 0). Lines 16 to 47 take the
//! interrupt matrix's outputs, a source mapped to line `n` driving line `n`
//! ([`super::intmatrix`]). Each line has four byte registers at 0x1000 +
//! 4 × line: IP (bit 0, pending), IE (bit 0, enabled), ATTR (SHV bit 0,
//! hardware vectoring; TRIG bits 2:1, 0 positive level, 1 positive edge,
//! 2 negative level, 3 negative edge; MODE bits 7:6, machine) and CTL (the
//! level, of which bits 7:5 are implemented, the others reading as ones).
//! CLICCFG (0x00) holds MNLBITS (bits 3:0), the bits of CTL that are the
//! level; with none, every line is at level 255.
//!
//! A level line is pending while its input is active; an edge line becomes
//! pending when its input becomes active, and stays so until written clear
//! or taken with hardware vectoring. The core is offered the pending enabled
//! line of the highest level, the highest-numbered on a tie
//! ([`Clic::candidate`]); whether it takes it depends on the core's state
//! (see [`crate::machine`]).

use super::regfile::{sub_read, sub_write};

pub const LINES: usize = 48;
/// The CLINT's machine software interrupt.
pub const MSIP_LINE: u32 = 3;

const CLICCFG: u32 = 0x00;
const CLICINFO: u32 = 0x04;
const INT_BASE: u32 = 0x1000;
/// CLICINFO: 48 lines, 3 bits of CTL implemented (CTLBITS, bits 28:21).
const INFO: u32 = (3 << 21) | LINES as u32;
/// CTL's implemented bits.
const CTL_BITS: u8 = 0xE0;
/// ATTR's machine mode (MODE, bits 7:6).
const ATTR_MACHINE: u8 = 0xC0;

#[derive(Debug, Clone, Copy, Default)]
struct Line {
    ip: bool,
    ie: bool,
    attr: u8,
    ctl: u8,
}

impl Line {
    fn edge(&self) -> bool {
        self.attr & 2 != 0
    }

    fn active_low(&self) -> bool {
        self.attr & 4 != 0
    }

    fn shv(&self) -> bool {
        self.attr & 1 != 0
    }
}

pub struct Clic {
    cfg: u32,
    lines: [Line; LINES],
    /// The inputs' activity at the last update, a bit a line.
    active: u64,
    msip: bool,
}

impl Default for Clic {
    fn default() -> Self {
        Self::new()
    }
}

impl Clic {
    pub fn new() -> Self {
        Self {
            cfg: 0,
            lines: [Line {
                attr: ATTR_MACHINE,
                ctl: !CTL_BITS,
                ..Line::default()
            }; LINES],
            active: 0,
            msip: false,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// The level of `line`: its CTL's MNLBITS top bits, the others ones.
    pub fn level(&self, line: u32) -> u8 {
        let nlbits = (self.cfg & 0xF).min(8);
        let mask = (0xFF00u16 >> nlbits) as u8;
        (self.lines[line as usize].ctl & mask) | !mask
    }

    /// Takes the inputs' levels (a bit a line, without the CLINT's): level
    /// lines follow them, edge lines latch their rises.
    pub fn update(&mut self, inputs: u64) {
        let inputs = inputs | (u64::from(self.msip) << MSIP_LINE);
        let mut active = 0;
        for (i, line) in self.lines.iter_mut().enumerate() {
            let on = (inputs >> i) & 1 != 0;
            let on = on != line.active_low();
            active |= u64::from(on) << i;
            if line.edge() {
                if on && (self.active >> i) & 1 == 0 {
                    line.ip = true;
                }
            } else {
                line.ip = on;
            }
        }
        self.active = active;
    }

    /// The pending enabled line of the highest level, and its level.
    pub fn candidate(&self) -> Option<(u32, u8)> {
        let mut best: Option<(u32, u8)> = None;
        for (i, line) in self.lines.iter().enumerate() {
            if !(line.ip && line.ie) {
                continue;
            }
            let level = self.level(i as u32);
            if best.is_none_or(|(_, l)| level >= l) {
                best = Some((i as u32, level));
            }
        }
        best
    }

    /// The core takes `line`: whether it is vectored by hardware. An edge
    /// line vectored by hardware is no longer pending.
    pub fn take(&mut self, line: u32) -> bool {
        let l = &mut self.lines[line as usize];
        let shv = l.shv();
        if shv && l.edge() {
            l.ip = false;
        }
        shv
    }

    fn line_word(&self, line: usize) -> u32 {
        let l = &self.lines[line];
        u32::from(l.ip)
            | (u32::from(l.ie) << 8)
            | (u32::from(l.attr) << 16)
            | (u32::from(l.ctl) << 24)
    }

    /// The CLIC's registers, a word at a time.
    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            CLICCFG => self.cfg,
            CLICINFO => INFO,
            o if (INT_BASE..INT_BASE + 4 * LINES as u32).contains(&o) => {
                self.line_word(((o - INT_BASE) / 4) as usize)
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            CLICCFG => self.cfg = value & 0x0F0F_003F,
            o if (INT_BASE..INT_BASE + 4 * LINES as u32).contains(&o) => {
                let l = &mut self.lines[((o - INT_BASE) / 4) as usize];
                l.ie = (value >> 8) & 1 != 0;
                l.attr = ((value >> 16) as u8 & 0x07) | ATTR_MACHINE;
                l.ctl = ((value >> 24) as u8 & CTL_BITS) | !CTL_BITS;
                // a level line's IP follows its input
                if l.edge() {
                    l.ip = value & 1 != 0;
                }
            }
            _ => {}
        }
    }

    /// A read of `size` bytes at `offset` (the line registers are bytes).
    pub fn read_sized(&self, offset: u32, size: u32) -> u32 {
        sub_read(self.read(offset & !3), offset, size)
    }

    /// A write of `size` bytes at `offset`, the other bytes of the word
    /// kept.
    pub fn write_sized(&mut self, offset: u32, size: u32, value: u32) {
        let word = sub_write(self.read(offset & !3), offset, size, value);
        self.write(offset & !3, word);
    }

    /// CLINT's MSIP.
    pub fn msip(&self) -> u32 {
        u32::from(self.msip)
    }

    pub fn set_msip(&mut self, value: u32) {
        self.msip = value & 1 != 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A line set up as esp-hal does: hardware vectored, level, priority
    /// `p` (1 to 8), enabled.
    fn setup(clic: &mut Clic, line: u32, p: u8) {
        let base = INT_BASE + 4 * line;
        clic.write_sized(base + 2, 1, 1);
        clic.write_sized(base + 3, 1, u32::from(0x1F | ((p - 1) << 5)));
        clic.write_sized(base + 1, 1, 1);
    }

    #[test]
    fn the_highest_level_wins() {
        let mut clic = Clic::new();
        clic.write(CLICCFG, 3);
        setup(&mut clic, 16, 1);
        setup(&mut clic, 17, 2);
        clic.update((1 << 16) | (1 << 17));
        assert_eq!(clic.candidate(), Some((17, 0x3F)));
        clic.update(1 << 16);
        assert_eq!(clic.candidate(), Some((16, 0x1F)));
        clic.update(0);
        assert_eq!(clic.candidate(), None);
    }

    #[test]
    fn the_software_interrupt_drives_line_3() {
        let mut clic = Clic::new();
        clic.write(CLICCFG, 3);
        setup(&mut clic, MSIP_LINE, 1);
        clic.set_msip(1);
        clic.update(0);
        assert_eq!(clic.candidate(), Some((3, 0x1F)));
        assert!(clic.take(3));
        clic.set_msip(0);
        clic.update(0);
        assert_eq!(clic.candidate(), None);
    }

    #[test]
    fn an_edge_line_stays_pending_until_taken() {
        let mut clic = Clic::new();
        clic.write(CLICCFG, 3);
        setup(&mut clic, 20, 1);
        // TRIG positive edge
        clic.write_sized(INT_BASE + 4 * 20 + 2, 1, 1 | 2);
        clic.update(1 << 20);
        clic.update(0);
        assert_eq!(clic.candidate(), Some((20, 0x1F)));
        assert!(clic.take(20));
        assert_eq!(clic.candidate(), None);
    }

    #[test]
    fn without_level_bits_every_line_is_at_255() {
        let mut clic = Clic::new();
        setup(&mut clic, 16, 1);
        assert_eq!(clic.level(16), 255);
    }
}

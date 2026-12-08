//! The GPIO block (0x500E_0000), as far as a board sees the pins: the
//! output levels (OUT for GPIO0-31, OUT1 for GPIO32-56, each with its
//! W1TS and W1TC), the output enables (ENABLE, ENABLE1, the same), and the
//! input levels (IN, IN1): an output-enabled pin reads its output level,
//! another the level the board gives it (low until it does). The other
//! registers (pin configurations, the matrix's selections, the interrupt
//! registers) keep what is written; no interrupt is raised.

use super::regfile::RegFile;

pub const PINS: u32 = 57;

const OUT: u32 = 0x04;
const OUT1: u32 = 0x10;
const ENABLE: u32 = 0x20;
const ENABLE1: u32 = 0x2C;
const IN: u32 = 0x3C;
const IN1: u32 = 0x40;
const MASK1: u32 = (1 << (PINS - 32)) - 1;

pub struct Gpio {
    out: u64,
    enable: u64,
    /// The levels the board drives.
    input: u64,
    regs: RegFile,
}

impl Default for Gpio {
    fn default() -> Self {
        Self::new()
    }
}

/// The bank (0 for GPIO0-31, 1 for GPIO32-56) and the operation of a
/// level or enable register at `offset` from `base`: 0 write, 1 set, 2 clear.
fn bank_op(offset: u32, base: u32, base1: u32) -> Option<(u32, u32)> {
    match offset {
        o if (base..base + 12).contains(&o) => Some((0, (o - base) / 4)),
        o if (base1..base1 + 12).contains(&o) => Some((1, (o - base1) / 4)),
        _ => None,
    }
}

impl Gpio {
    pub fn new() -> Self {
        Self {
            out: 0,
            enable: 0,
            input: 0,
            regs: RegFile::default(),
        }
    }

    /// The registers back to their reset values; the board's levels stay.
    pub fn reset(&mut self) {
        self.out = 0;
        self.enable = 0;
        self.regs = RegFile::default();
    }

    /// The output level of `pin` (its bit of OUT or OUT1).
    pub fn output(&self, pin: u32) -> bool {
        pin < PINS && self.out >> pin & 1 != 0
    }

    /// Whether `pin`'s output is enabled.
    pub fn output_enabled(&self, pin: u32) -> bool {
        pin < PINS && self.enable >> pin & 1 != 0
    }

    /// The level the board drives on `pin`, read when its output is off.
    pub fn set_input(&mut self, pin: u32, high: bool) {
        if pin < PINS {
            self.input = (self.input & !(1 << pin)) | (u64::from(high) << pin);
        }
    }

    /// The level `pin` reads.
    pub fn level(&self, pin: u32) -> bool {
        self.levels() >> pin & 1 != 0
    }

    fn levels(&self) -> u64 {
        (self.out & self.enable) | (self.input & !self.enable)
    }

    pub fn read(&self, offset: u32) -> u32 {
        let word = |v: u64, bank: u32| {
            if bank == 0 {
                v as u32
            } else {
                (v >> 32) as u32 & MASK1
            }
        };
        if let Some((bank, op)) = bank_op(offset, OUT, OUT1) {
            return if op == 0 { word(self.out, bank) } else { 0 };
        }
        if let Some((bank, op)) = bank_op(offset, ENABLE, ENABLE1) {
            return if op == 0 { word(self.enable, bank) } else { 0 };
        }
        match offset {
            IN => self.levels() as u32,
            IN1 => word(self.levels(), 1),
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        let apply = |reg: &mut u64, bank: u32, op: u32| {
            let (shift, mask) = if bank == 0 {
                (0, u64::from(u32::MAX))
            } else {
                (32, u64::from(MASK1) << 32)
            };
            let bits = (u64::from(value) << shift) & mask;
            *reg = match op {
                0 => (*reg & !mask) | bits,
                1 => *reg | bits,
                _ => *reg & !bits,
            };
        };
        if let Some((bank, op)) = bank_op(offset, OUT, OUT1) {
            apply(&mut self.out, bank, op);
        } else if let Some((bank, op)) = bank_op(offset, ENABLE, ENABLE1) {
            apply(&mut self.enable, bank, op);
        } else if offset != IN && offset != IN1 {
            self.regs.set(offset, value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_and_clear_move_the_output_levels_of_both_banks() {
        let mut g = Gpio::new();
        // GPIO52: bit 20 of the second bank
        g.write(ENABLE1 + 4, 1 << 20);
        g.write(OUT1 + 4, 1 << 20);
        assert!(g.output(52) && g.output_enabled(52) && g.level(52));
        assert_eq!(g.read(OUT1), 1 << 20);
        assert_eq!(g.read(IN1), 1 << 20);
        g.write(OUT1 + 8, 1 << 20);
        assert!(!g.output(52));
        g.write(OUT + 4, 1 << 11);
        assert!(g.output(11));
        assert_eq!(g.read(OUT), 1 << 11);
        // an input reads what the board drives
        g.set_input(9, true);
        assert!(g.level(9));
        assert_eq!(g.read(IN), 1 << 9);
    }
}

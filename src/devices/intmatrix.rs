//! The first core's interrupt matrix (INTERRUPT_CORE0, 0x500D_6000), which
//! routes each peripheral interrupt source to a CLIC line, and HP_SYS's
//! CPU_INTR_FROM_CPU registers (0x500E_5010..0x500E_5020), which raise
//! sources 79 to 82 by software.
//!
//! The map register of source `n` (0x000 + 4 × `n`, bits 5:0) names the CLIC
//! line the source drives, 0 for none; the registers of sources 0 to 127 are
//! modelled. INTR_STATUS 0 to 3 (0x200..0x210) and 4 (0x220) show the
//! sources' levels, 32 a word.

use super::regfile::RegFile;

/// The sources the matrix takes.
pub const SOURCES: usize = 136;
/// The sources whose map registers are modelled.
const MAPPED: usize = 128;
/// The software interrupt sources (FROM_CPU_INTR0..3).
const FROM_CPU_SOURCE: u32 = 79;

const STATUS: u32 = 0x200;
const STATUS4: u32 = 0x220;
const DATE: u32 = 0x3FC;

/// The sources' levels, a bit a source.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sources([u64; 3]);

impl Sources {
    pub fn set(&mut self, source: u32, on: bool) {
        if on {
            self.0[(source / 64) as usize] |= 1 << (source % 64);
        }
    }

    pub fn get(&self, source: u32) -> bool {
        (self.0[(source / 64) as usize] >> (source % 64)) & 1 != 0
    }

    /// The 32 levels from source 32 × `word`.
    fn word(&self, word: u32) -> u32 {
        (self.0[(word / 2) as usize] >> (32 * (word % 2))) as u32
    }
}

pub struct IntMatrix {
    map: [u8; MAPPED],
    from_cpu: [bool; 4],
    regs: RegFile,
}

impl Default for IntMatrix {
    fn default() -> Self {
        Self::new()
    }
}

impl IntMatrix {
    pub fn new() -> Self {
        Self {
            map: [0; MAPPED],
            from_cpu: [false; 4],
            regs: RegFile::default(),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// The sources raised by software.
    pub fn software_sources(&self, sources: &mut Sources) {
        for (i, &on) in self.from_cpu.iter().enumerate() {
            sources.set(FROM_CPU_SOURCE + i as u32, on);
        }
    }

    /// The CLIC lines' inputs given the sources' levels, a bit a line.
    pub fn lines(&self, sources: &Sources) -> u64 {
        let mut lines = 0;
        for (source, &line) in self.map.iter().enumerate() {
            if line != 0 && sources.get(source as u32) {
                lines |= 1 << line;
            }
        }
        lines
    }

    /// The CLIC line `source` is mapped to, if any.
    pub fn line_of(&self, source: u32) -> Option<u32> {
        self.map
            .get(source as usize)
            .filter(|&&l| l != 0)
            .map(|&l| u32::from(l))
    }

    /// INTERRUPT_CORE0.
    pub fn read(&self, offset: u32, sources: &Sources) -> u32 {
        match offset {
            o if o < STATUS => u32::from(self.map[(o / 4) as usize]),
            o @ STATUS..0x210 => sources.word((o - STATUS) / 4),
            STATUS4 => sources.word(4),
            DATE => 0x0250_2280,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            o if o < STATUS => self.map[(o / 4) as usize] = (value & 0x3F) as u8,
            STATUS..0x210 | STATUS4 | DATE => {}
            o => self.regs.set(o, value),
        }
    }

    /// HP_SYS's CPU_INTR_FROM_CPU_0..3 (offsets 0 to 0xC from 0x500E_5010).
    pub fn from_cpu_read(&self, offset: u32) -> u32 {
        u32::from(self.from_cpu[(offset / 4) as usize])
    }

    pub fn from_cpu_write(&mut self, offset: u32, value: u32) {
        self.from_cpu[(offset / 4) as usize] = value & 1 != 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_mapped_source_drives_its_line_and_shows_in_the_status() {
        let mut m = IntMatrix::new();
        m.write(4 * 53, 17);
        let mut s = Sources::default();
        s.set(53, true);
        assert_eq!(m.lines(&s), 1 << 17);
        assert_eq!(m.read(STATUS + 4, &s), 1 << (53 - 32));
        assert_eq!(m.line_of(53), Some(17));
        m.write(4 * 53, 0);
        assert_eq!(m.lines(&s), 0);
    }

    #[test]
    fn software_sources_follow_their_registers() {
        let mut m = IntMatrix::new();
        m.from_cpu_write(4, 1);
        let mut s = Sources::default();
        m.software_sources(&mut s);
        assert!(s.get(80));
        assert!(!s.get(79));
    }
}

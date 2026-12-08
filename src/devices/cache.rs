//! The cache controller (CACHE, 0x3FF1_0000). No cache is modelled: every
//! memory access reaches the memory. The operations the firmware starts end
//! at once: a sync (SYNC_CTRL: invalidate, clean, write back) reports
//! SYNC_DONE, a lock LOCK_DONE, a freeze its FREEZE_DONE, a preload
//! PRELOAD_DONE, an autoload AUTOLOAD_DONE. The other registers keep what is
//! written.

use super::regfile::RegFile;

const L1_FREEZE_CTRL: u32 = 0x02C;
const LOCK_CTRL: u32 = 0x088;
const SYNC_CTRL: u32 = 0x098;
const L2_FREEZE_CTRL: u32 = 0x28C;
const DATE: u32 = 0x3FC;

/// The preload controls of the L1 caches and of the L2 cache: ENA (bit 0)
/// clears, DONE (bit 1) sets.
const PRELOAD_CTRL: [u32; 6] = [0x0A8, 0x0B4, 0x0C0, 0x0CC, 0x0D8, 0x2A8];
/// The autoload controls: DONE (bit 1).
const AUTOLOAD_CTRL: [u32; 6] = [0x0E4, 0x0F8, 0x10C, 0x120, 0x134, 0x2B4];

const SYNC_ENA: u32 = 0xF;
const SYNC_DONE: u32 = 1 << 4;
const LOCK_ENA: u32 = 0x3;
const LOCK_DONE: u32 = 1 << 2;
/// L1_CACHE_FREEZE_CTRL: units of 4 bits (the four instruction caches, the
/// data cache), EN bit 0 and DONE bit 2 of each.
const L1_FREEZE_UNITS: u32 = 5;
const L2_FREEZE_EN: u32 = 1 << 20;
const L2_FREEZE_DONE: u32 = 1 << 22;

pub struct Cache {
    regs: RegFile,
}

impl Default for Cache {
    fn default() -> Self {
        Self::new()
    }
}

impl Cache {
    pub fn new() -> Self {
        Self {
            regs: RegFile::with(&[(SYNC_CTRL, SYNC_DONE), (LOCK_CTRL, LOCK_DONE)]),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            DATE => 0x0250_3250,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        let value = match offset {
            SYNC_CTRL => (value & !SYNC_ENA) | SYNC_DONE,
            LOCK_CTRL => (value & !LOCK_ENA) | LOCK_DONE,
            L1_FREEZE_CTRL => {
                let mut v = value;
                for unit in 0..L1_FREEZE_UNITS {
                    let (en, done) = (1 << (4 * unit), 1 << (4 * unit + 2));
                    v = if v & en != 0 { v | done } else { v & !done };
                }
                v
            }
            L2_FREEZE_CTRL => {
                if value & L2_FREEZE_EN != 0 {
                    value | L2_FREEZE_DONE
                } else {
                    value & !L2_FREEZE_DONE
                }
            }
            DATE => return,
            o if PRELOAD_CTRL.contains(&o) => (value & !1) | 2,
            o if AUTOLOAD_CTRL.contains(&o) => value | 2,
            _ => value,
        };
        self.regs.set(offset, value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sync_is_done_at_once() {
        let mut c = Cache::new();
        // write back
        c.write(SYNC_CTRL, 1 << 2);
        assert_eq!(c.read(SYNC_CTRL), SYNC_DONE);
    }

    #[test]
    fn a_freeze_is_done_while_enabled() {
        let mut c = Cache::new();
        c.write(L1_FREEZE_CTRL, 1 << 16);
        assert_eq!(c.read(L1_FREEZE_CTRL), (1 << 16) | (1 << 18));
        c.write(L1_FREEZE_CTRL, 0);
        assert_eq!(c.read(L1_FREEZE_CTRL), 0);
    }
}

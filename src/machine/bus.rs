//! The memory map: the TCM at 0x3010_0000, the flash through the cache at
//! 0x4000_0000, the PSRAM window at 0x4800_0000, the ROM at 0x4FC0_0000, the
//! L2 memory at 0x4FF0_0000, the LP SRAM at 0x5010_8000, and the
//! peripherals ([`Peripherals`]).
//!
//! The memories behind the caches have a non-cacheable view 0x4000_0000
//! higher (the flash window at 0x8000_0000, the L2 memory at 0x8FF0_0000):
//! both views reach the same bytes.
//!
//! The flash window is 1024 pages of 64 KB; each page reaches the flash page
//! its MMU entry names (bits 10:0) when the entry's VALID bit (12) is set.
//! The MMU entries are written and read through SPI0's MMU_ITEM_INDEX
//! (0x380) and MMU_ITEM_CONTENT (0x37C). A page without a valid entry or a
//! store to the window is an access fault.
//!
//! The PSRAM window is 1024 pages of 64 KB too, mapped by the PSRAM's own
//! MMU, whose entries are written and read through PSRAM_MSPI0's
//! MMU_ITEM_INDEX (0x380) and MMU_ITEM_CONTENT (0x37C): an entry with its
//! VALID bit (11) set maps its page onto the PSRAM page it names (bits
//! 9:0) when its ACCESS_PSRAM bit (10) is set, onto that flash page
//! otherwise. The PSRAM is read and written; a page without a valid entry,
//! or beyond the PSRAM, is an access fault.
//!
//! While HP_SYS's CORE_ERR_RESP_DIS (0x500E_51A4) has its bit 1 set, the
//! data bus's error response is off: an access that nothing answers reads
//! zero, and a write there is dropped, where they would fault.

use std::fmt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use rax::isa::riscv::{MemError, MemResult, Memory};

use crate::devices::{Clock, PSRAM_MSPI0, Peripherals, SPI0};

pub const TCM_BASE: u32 = 0x3010_0000;
pub const TCM_SIZE: usize = 0x2000;
pub const FLASH_WINDOW: u32 = 0x4000_0000;
pub const FLASH_WINDOW_SIZE: u32 = 0x400_0000;
pub const PSRAM_WINDOW: u32 = 0x4800_0000;
pub const PSRAM_WINDOW_SIZE: u32 = 0x400_0000;
pub const ROM_BASE: u32 = 0x4FC0_0000;
pub const ROM_SIZE: usize = 0x2_0000;
pub const L2MEM_BASE: u32 = 0x4FF0_0000;
pub const L2MEM_SIZE: usize = 0xC_0000;
pub const LP_SRAM_BASE: u32 = 0x5010_8000;
pub const LP_SRAM_SIZE: usize = 0x8000;
/// The non-cacheable views: 0x8000_0000 to 0x9000_0000, this much above
/// the cached ones.
pub const UNCACHED_OFFSET: u32 = 0x4000_0000;
const UNCACHED: (u32, u32) = (0x8000_0000, 0x9000_0000);
pub const PAGE: u32 = 0x1_0000;
pub const MMU_ENTRIES: usize = (FLASH_WINDOW_SIZE / PAGE) as usize;
pub const MMU_VALID: u32 = 1 << 12;
pub const MMU_PAGE: u32 = 0x7FF;

pub const PSRAM_MMU_VALID: u32 = 1 << 11;
pub const PSRAM_MMU_ACCESS_PSRAM: u32 = 1 << 10;
pub const PSRAM_MMU_PAGE: u32 = 0x3FF;

const MMU_ITEM_CONTENT: u32 = SPI0 + 0x37C;
const MMU_ITEM_INDEX: u32 = SPI0 + 0x380;
const PSRAM_MMU_ITEM_CONTENT: u32 = PSRAM_MSPI0 + 0x37C;
const PSRAM_MMU_ITEM_INDEX: u32 = PSRAM_MSPI0 + 0x380;

pub struct Bus {
    pub rom: Vec<u8>,
    pub l2mem: Vec<u8>,
    pub tcm: Vec<u8>,
    pub lp_sram: Vec<u8>,
    pub flash: Vec<u8>,
    pub mmu: Vec<u32>,
    mmu_index: u32,
    pub psram: Vec<u8>,
    pub psram_mmu: Vec<u32>,
    psram_mmu_index: u32,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// The RAM holding code (start, end, cached view), whose writes
    /// invalidate the core's decoded instructions, as do the MMU's.
    pub code: Vec<(u32, u32)>,
    pub code_written: Arc<AtomicBool>,
}

impl fmt::Debug for Bus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Bus")
            .field("flash", &self.flash.len())
            .finish_non_exhaustive()
    }
}

/// Where an access lands among the memories.
#[derive(Debug, Clone, Copy)]
enum Area {
    Rom(usize),
    L2mem(usize),
    Tcm(usize),
    LpSram(usize),
    Flash(usize),
    Psram(usize),
}

fn fault(addr: u64, size: usize) -> MemError {
    MemError::OutOfBounds { addr, size }
}

/// The cached view of `address`.
fn cached(address: u32) -> u32 {
    if (UNCACHED.0..UNCACHED.1).contains(&address) {
        address - UNCACHED_OFFSET
    } else {
        address
    }
}

impl Bus {
    pub fn new(
        periph: Arc<Mutex<Peripherals>>,
        clock: Arc<Clock>,
        rom: Vec<u8>,
        flash_size: usize,
        psram_size: usize,
    ) -> Self {
        let mut rom = rom;
        rom.resize(ROM_SIZE, 0);
        Self {
            rom,
            l2mem: vec![0; L2MEM_SIZE],
            tcm: vec![0; TCM_SIZE],
            lp_sram: vec![0; LP_SRAM_SIZE],
            flash: vec![0xFF; flash_size],
            mmu: vec![0; MMU_ENTRIES],
            mmu_index: 0,
            psram: vec![0; psram_size],
            psram_mmu: vec![0; MMU_ENTRIES],
            psram_mmu_index: 0,
            periph,
            clock,
            code: Vec::new(),
            code_written: Arc::default(),
        }
    }

    /// The memory `address..address + len` falls in, if all of it does.
    fn area(&self, address: u64, len: usize) -> Option<Area> {
        let a = cached(u32::try_from(address).ok()?);
        let within = |base: u32, size: usize| -> Option<usize> {
            let o = a.wrapping_sub(base) as usize;
            (o < size && o + len <= size).then_some(o)
        };
        if let Some(o) = within(L2MEM_BASE, L2MEM_SIZE) {
            return Some(Area::L2mem(o));
        }
        if a.wrapping_sub(FLASH_WINDOW) < FLASH_WINDOW_SIZE {
            let o = a - FLASH_WINDOW;
            let entry = self.mmu[(o / PAGE) as usize];
            if entry & MMU_VALID == 0 || (o % PAGE) as usize + len > PAGE as usize {
                return None;
            }
            let f = ((entry & MMU_PAGE) * PAGE + o % PAGE) as usize;
            return (f + len <= self.flash.len()).then_some(Area::Flash(f));
        }
        if a.wrapping_sub(PSRAM_WINDOW) < PSRAM_WINDOW_SIZE {
            let o = a - PSRAM_WINDOW;
            let entry = self.psram_mmu[(o / PAGE) as usize];
            if entry & PSRAM_MMU_VALID == 0 || (o % PAGE) as usize + len > PAGE as usize {
                return None;
            }
            let p = ((entry & PSRAM_MMU_PAGE) * PAGE + o % PAGE) as usize;
            return if entry & PSRAM_MMU_ACCESS_PSRAM != 0 {
                (p + len <= self.psram.len()).then_some(Area::Psram(p))
            } else {
                (p + len <= self.flash.len()).then_some(Area::Flash(p))
            };
        }
        if let Some(o) = within(ROM_BASE, ROM_SIZE) {
            return Some(Area::Rom(o));
        }
        if let Some(o) = within(TCM_BASE, TCM_SIZE) {
            return Some(Area::Tcm(o));
        }
        if let Some(o) = within(LP_SRAM_BASE, LP_SRAM_SIZE) {
            return Some(Area::LpSram(o));
        }
        None
    }

    fn bytes(&self, area: Area, len: usize) -> &[u8] {
        match area {
            Area::Rom(o) => &self.rom[o..o + len],
            Area::L2mem(o) => &self.l2mem[o..o + len],
            Area::Tcm(o) => &self.tcm[o..o + len],
            Area::LpSram(o) => &self.lp_sram[o..o + len],
            Area::Flash(o) => &self.flash[o..o + len],
            Area::Psram(o) => &self.psram[o..o + len],
        }
    }

    /// Writes `bytes` at `address` in any memory, the ROM and the flash
    /// (through the MMU) included: loading an image.
    pub fn load(&mut self, address: u32, bytes: &[u8]) -> bool {
        if address.wrapping_sub(FLASH_WINDOW) < FLASH_WINDOW_SIZE
            && (address % PAGE) as usize + bytes.len() > PAGE as usize
        {
            // page by page through the MMU
            let first = (PAGE - address % PAGE) as usize;
            let (head, tail) = bytes.split_at(first);
            return self.load(address, head) && self.load(address + first as u32, tail);
        }
        let target = match self.area(u64::from(address), bytes.len()) {
            Some(Area::Rom(o)) => &mut self.rom[o..],
            Some(Area::L2mem(o)) => &mut self.l2mem[o..],
            Some(Area::Tcm(o)) => &mut self.tcm[o..],
            Some(Area::LpSram(o)) => &mut self.lp_sram[o..],
            Some(Area::Flash(o)) => &mut self.flash[o..],
            Some(Area::Psram(o)) => &mut self.psram[o..],
            None => return false,
        };
        target[..bytes.len()].copy_from_slice(bytes);
        true
    }

    /// Whether `address..address + len` is all in a RAM.
    pub fn is_ram(&self, address: u32, len: usize) -> bool {
        matches!(
            self.area(u64::from(address), len),
            Some(Area::L2mem(_) | Area::Tcm(_) | Area::LpSram(_))
        )
    }

    /// Marks `start..end` as RAM holding code.
    pub fn add_code(&mut self, start: u32, end: u32) {
        self.code
            .push((cached(start), cached(start) + (end - start)));
    }

    /// The MMU registers' value at `a` (word aligned), if `a` is one.
    fn mmu_register(&self, a: u32) -> Option<u32> {
        let entry = |mmu: &[u32], index: u32| mmu.get(index as usize).copied().unwrap_or(0);
        Some(match a {
            MMU_ITEM_CONTENT => entry(&self.mmu, self.mmu_index),
            MMU_ITEM_INDEX => self.mmu_index,
            PSRAM_MMU_ITEM_CONTENT => entry(&self.psram_mmu, self.psram_mmu_index),
            PSRAM_MMU_ITEM_INDEX => self.psram_mmu_index,
            _ => return None,
        })
    }

    fn mmio_read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        let len = buf.len();
        let a = u32::try_from(address).map_err(|_| fault(address, len))?;
        if let Some(word) = self.mmu_register(a & !3) {
            let bytes = word.to_le_bytes();
            let o = (a & 3) as usize;
            if o + len > 4 {
                return Err(fault(address, len));
            }
            buf.copy_from_slice(&bytes[o..o + len]);
            return Ok(());
        }
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let now = self.clock.now();
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let value = match p.read(at, size, now) {
                Some(v) => v,
                None if p.data_errors_off() => 0,
                None => return Err(fault(address, len)),
            };
            buf[done..done + size as usize].copy_from_slice(&value.to_le_bytes()[..size as usize]);
            done += size as usize;
        }
        Ok(())
    }

    fn mmio_write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        let len = data.len();
        let a = u32::try_from(address).map_err(|_| fault(address, len))?;
        if self.mmu_register(a & !3).is_some() {
            if len != 4 || a & 3 != 0 {
                return Err(fault(address, len));
            }
            let value = u32::from_le_bytes(data.try_into().unwrap_or([0; 4]));
            match a {
                MMU_ITEM_INDEX => self.mmu_index = value,
                PSRAM_MMU_ITEM_INDEX => self.psram_mmu_index = value,
                MMU_ITEM_CONTENT => {
                    if let Some(entry) = self.mmu.get_mut(self.mmu_index as usize) {
                        *entry = value & (MMU_VALID | (MMU_VALID - 1));
                    }
                    self.code_written.store(true, Ordering::Relaxed);
                }
                _ => {
                    if let Some(entry) = self.psram_mmu.get_mut(self.psram_mmu_index as usize) {
                        let old = std::mem::replace(entry, value & 0x1FFF);
                        // no instruction was decoded from a page without a valid entry
                        if old & PSRAM_MMU_VALID != 0 && old != *entry {
                            self.code_written.store(true, Ordering::Relaxed);
                        }
                    }
                }
            }
            return Ok(());
        }
        let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
        let now = self.clock.now();
        let mut done = 0;
        while done < len {
            let at = a + done as u32;
            let size = access_size(at, len - done);
            let mut word = [0u8; 4];
            word[..size as usize].copy_from_slice(&data[done..done + size as usize]);
            if !p.write(at, size, u32::from_le_bytes(word), now) && !p.data_errors_off() {
                return Err(fault(address, len));
            }
            done += size as usize;
        }
        Ok(())
    }

    fn note_write(&self, address: u64, len: usize) {
        let a = cached(address as u32);
        let end = a + len as u32;
        if self.code.iter().any(|&(s, e)| a < e && end > s) {
            self.code_written.store(true, Ordering::Relaxed);
        }
    }
}

/// The widest aligned access at `address` for `remaining` bytes.
fn access_size(address: u32, remaining: usize) -> u32 {
    match remaining {
        n if n >= 4 && address.is_multiple_of(4) => 4,
        n if n >= 2 && address.is_multiple_of(2) => 2,
        _ => 1,
    }
}

impl Memory for Bus {
    fn read(&self, address: u64, buf: &mut [u8]) -> MemResult<()> {
        match self.area(address, buf.len()) {
            Some(area) => {
                buf.copy_from_slice(self.bytes(area, buf.len()));
                Ok(())
            }
            None => self.mmio_read(address, buf),
        }
    }

    fn write(&mut self, address: u64, data: &[u8]) -> MemResult<()> {
        let len = data.len();
        match self.area(address, len) {
            Some(Area::L2mem(o)) => {
                self.l2mem[o..o + len].copy_from_slice(data);
                self.note_write(address, len);
                Ok(())
            }
            Some(Area::Tcm(o)) => {
                self.tcm[o..o + len].copy_from_slice(data);
                self.note_write(address, len);
                Ok(())
            }
            Some(Area::LpSram(o)) => {
                self.lp_sram[o..o + len].copy_from_slice(data);
                self.note_write(address, len);
                Ok(())
            }
            Some(Area::Psram(o)) => {
                self.psram[o..o + len].copy_from_slice(data);
                self.note_write(address, len);
                Ok(())
            }
            Some(Area::Rom(_) | Area::Flash(_)) => Err(fault(address, len)),
            None => self.mmio_write(address, data),
        }
    }

    fn probe(&self, address: u64, size: usize, write: bool) -> MemResult<()> {
        match self.area(address, size) {
            Some(Area::L2mem(_) | Area::Tcm(_) | Area::LpSram(_) | Area::Psram(_)) => Ok(()),
            Some(Area::Rom(_) | Area::Flash(_)) if !write => Ok(()),
            Some(_) => Err(fault(address, size)),
            // the peripherals answer what they map
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bus() -> Bus {
        let clock = Arc::new(Clock::default());
        let periph = Arc::new(Mutex::new(Peripherals::new(clock.clone())));
        Bus::new(periph, clock, Vec::new(), 4 << 20, 4 << 20)
    }

    fn mmu_write(b: &mut Bus, index: u32, entry: u32) {
        b.mmio_write(u64::from(PSRAM_MMU_ITEM_INDEX), &index.to_le_bytes())
            .unwrap();
        b.mmio_write(u64::from(PSRAM_MMU_ITEM_CONTENT), &entry.to_le_bytes())
            .unwrap();
    }

    #[test]
    fn the_psram_window_follows_its_mmu() {
        let mut b = bus();
        let mut buf = [0; 4];
        assert!(b.read(0x4800_0010, &mut buf).is_err());
        // window page 0 onto PSRAM page 3, page 1 onto page 0
        mmu_write(&mut b, 0, 3 | PSRAM_MMU_ACCESS_PSRAM | PSRAM_MMU_VALID);
        mmu_write(&mut b, 1, PSRAM_MMU_ACCESS_PSRAM | PSRAM_MMU_VALID);
        b.write(0x4800_0010, &[1, 2, 3, 4]).unwrap();
        assert_eq!(&b.psram[0x3_0010..0x3_0014], &[1, 2, 3, 4]);
        // the uncached view reaches the same bytes
        b.read(0x8800_0010, &mut buf).unwrap();
        assert_eq!(buf, [1, 2, 3, 4]);
        b.write(0x8801_0000, &[9]).unwrap();
        assert_eq!(b.psram[0], 9);
        // a page beyond the PSRAM
        mmu_write(&mut b, 2, 64 | PSRAM_MMU_ACCESS_PSRAM | PSRAM_MMU_VALID);
        assert!(b.read(0x4802_0000, &mut buf).is_err());
        let mut index = [0; 4];
        b.mmio_read(u64::from(PSRAM_MMU_ITEM_INDEX), &mut index)
            .unwrap();
        assert_eq!(u32::from_le_bytes(index), 2);
    }

    #[test]
    fn without_the_data_bus_error_response_nothing_answers_zero() {
        let mut b = bus();
        let mut buf = [0xAA; 4];
        assert!(b.read(0x8800_0000, &mut buf).is_err());
        b.write(0x500E_51A4, &7u32.to_le_bytes()).unwrap();
        b.read(0x8800_0000, &mut buf).unwrap();
        assert_eq!(buf, [0; 4]);
        b.write(0x8800_0000, &[1]).unwrap();
        b.write(0x500E_51A4, &0u32.to_le_bytes()).unwrap();
        assert!(b.read(0x8800_0080, &mut buf).is_err());
    }

    #[test]
    fn both_views_of_the_l2_memory_are_the_same_bytes() {
        let mut b = bus();
        b.write(0x8FF4_0010, &[1, 2, 3, 4]).unwrap();
        let mut buf = [0; 4];
        b.read(0x4FF4_0010, &mut buf).unwrap();
        assert_eq!(buf, [1, 2, 3, 4]);
    }

    #[test]
    fn the_flash_window_follows_the_mmu() {
        let mut b = bus();
        b.flash[0x2_0004] = 0x5A;
        let mut buf = [0; 1];
        assert!(b.read(0x4001_0004, &mut buf).is_err());
        b.mmio_write(u64::from(MMU_ITEM_INDEX), &1u32.to_le_bytes())
            .unwrap();
        b.mmio_write(u64::from(MMU_ITEM_CONTENT), &(2 | MMU_VALID).to_le_bytes())
            .unwrap();
        b.read(0x4001_0004, &mut buf).unwrap();
        assert_eq!(buf, [0x5A]);
        b.read(0x8001_0004, &mut buf).unwrap();
        assert_eq!(buf, [0x5A]);
        assert!(b.write(0x4001_0004, &[0]).is_err());
    }
}

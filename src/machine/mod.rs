//! The chip: the first high-power core, an RV32IMAFC with Zcb, Zcmp and
//! Zcmt, on the bus, running a firmware in virtual time.
//!
//! [`Esp32p4::new`] loads the firmware's ELF as the second-stage boot loader
//! leaves an application: its segments for the RAM copied there, its
//! segments for the flash window (0x4000_0000) written to the flash from
//! [`APP_OFFSET`] and the whole window mapped onto the flash from there,
//! the core at the ELF's entry in machine mode with MSTATUS.MIE set. The ROM
//! image (the P4's boot ROM) serves the ROM functions the firmware calls;
//! its data in the L2 memory is set up as its start-up code does, from the
//! ROM's own tables: the copy table at 0x4FC1_C860 (destination start, end,
//! source: three words an entry) and the zero table at 0x4FC1_C9EC (start,
//! end), up to 0x4FC1_CAEC.
//!
//! Time advances by one cycle of the CPU clock per instruction (40 MHz from
//! the crystal at reset, then the CPU PLL's division the firmware sets).
//! While the core waits for an interrupt (WFI), time jumps to the next
//! peripheral event or the end of the run. The peripherals are serviced
//! between slices of instructions and after any instruction that wrote one
//! of their registers. MCYCLE (0xB00, 0xB80) and MINSTRET (0xB02, 0xB82)
//! are updated between slices.
//!
//! The core's interrupts come from its CLIC, in CLIC mode:
//! - the CLIC offers its pending enabled line of the highest level; the
//!   core takes it when MSTATUS.MIE is set and its level is above both
//!   MINTSTATUS.MIL (0xFB1, bits 31:24, the level being served) and
//!   MINTTHRESH (0x347, bits 7:0);
//! - taking it: MEPC the interrupted PC; MCAUSE bit 31 set, MPP (29:28),
//!   MPIE (27), MPIL (23:16, the level before), the line (11:0); MSTATUS's
//!   MPIE takes MIE, MIE clears, MPP machine; MIL the line's level; the PC
//!   the word at MTVT (0x307, 64-byte aligned) + 4 × line for a line
//!   vectored by hardware, MTVEC's base (64-byte aligned) otherwise;
//! - an exception takes the same steps without the level, and goes to
//!   MTVEC's base;
//! - MRET also restores MIL from MCAUSE's MPIL. MCAUSE's MPP and MPIE are
//!   MSTATUS's: a write to either shows in the other.
//!
//! MTVT, MINTTHRESH, MINTSTATUS, the cycle counters and the other vendor
//! CSRs are plain registers; MIE (the CSR) is not looked at.
//!
//! The core runs each instruction decoded once: the decoded instructions of
//! the ROM, the flash and the RAM holding code (the ELF's executable RAM
//! segments) are kept, and forgotten when that RAM is written or the MMU
//! changes.

mod bus;

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use goblin::elf::{
    Elf,
    program_header::{PF_X, PT_LOAD},
};
use rax::isa::riscv::cpu::{Priv, cause};
use rax::isa::riscv::{Insn, Isa, Op, RiscVConfig, RiscVCpu, RiscVExit, Trap, decode_at};

use bus::Bus;
pub use bus::{
    FLASH_WINDOW, FLASH_WINDOW_SIZE, L2MEM_BASE, L2MEM_SIZE, LP_SRAM_BASE, MMU_VALID, PAGE,
    PSRAM_MMU_ACCESS_PSRAM, PSRAM_MMU_VALID, PSRAM_WINDOW, PSRAM_WINDOW_SIZE, ROM_BASE, ROM_SIZE,
    TCM_BASE, UNCACHED_OFFSET,
};

use crate::devices::clocks::{Freqs, XTAL_HZ};
use crate::devices::psram::{Psram, density};
use crate::devices::{Clock, Memory, Peripherals};

/// Instructions between two looks at the peripherals.
const SLICE: u32 = 256;

/// Where the application sits in the flash.
pub const APP_OFFSET: u32 = 0x1_0000;

/// The ROM's data tables: copy entries (destination start, end, source),
/// then zero entries (start, end).
const ROM_COPY_TABLE: (u32, u32) = (0x4FC1_C860, 0x4FC1_C9EC);
const ROM_ZERO_TABLE: (u32, u32) = (0x4FC1_C9EC, 0x4FC1_CAEC);

const MSTATUS: u16 = 0x300;
const MTVEC: u16 = 0x305;
const MTVT: u16 = 0x307;
const MEPC: u16 = 0x341;
const MCAUSE: u16 = 0x342;
const MTVAL: u16 = 0x343;
const MINTTHRESH: u16 = 0x347;
const MINTSTATUS: u16 = 0xFB1;
const MCYCLE: u16 = 0xB00;
const MINSTRET: u16 = 0xB02;
const MCYCLEH: u16 = 0xB80;
const MINSTRETH: u16 = 0xB82;

const MSTATUS_MIE: u64 = 1 << 3;
const MSTATUS_MPIE: u64 = 1 << 7;
const MSTATUS_MPP: u64 = 3 << 11;
const MCAUSE_INTERRUPT: u64 = 1 << 31;
const MCAUSE_MPP: u64 = 3 << 28;
const MCAUSE_MPIE: u64 = 1 << 27;
/// The trap handlers' bases are 64-byte aligned.
const BASE_MASK: u64 = !0x3F;

pub struct Config {
    /// The ROM image (`esp32p4-rom.bin`, 128 KB); without it the ROM reads
    /// zero.
    pub rom: Vec<u8>,
    /// The flash's size, bytes.
    pub flash_size: usize,
    /// The PSRAM's size, bytes: 4, 8, 16, 32 or 64 MB, or 0 for none.
    pub psram_size: usize,
}

impl Config {
    pub fn new(rom: Vec<u8>) -> Self {
        Self {
            rom,
            flash_size: 16 << 20,
            psram_size: 32 << 20,
        }
    }
}

/// Why a run stopped early.
#[derive(Debug, Clone)]
pub enum Event {
    /// An EBREAK.
    Breakpoint { pc: u32 },
}

/// An exception the core took (not an interrupt): its PC, mcause's code,
/// mtval.
#[derive(Debug, Clone, Copy)]
pub struct Exception {
    pub pc: u32,
    pub cause: u32,
    pub tval: u32,
}

pub struct Esp32p4 {
    cpu: RiscVCpu,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    /// Picoseconds.
    now: u64,
    next_event: Option<u64>,
    /// The CLIC's offer: its pending enabled line of the highest level, and
    /// that level.
    candidate: Option<(u32, u8)>,
    /// One cycle of the CPU clock, picoseconds.
    cycle: u64,
    entry: u32,
    pub instructions: u64,
    /// The core's cycles (one an instruction).
    pub cycles: u64,
    /// Time spent waiting for an interrupt, picoseconds.
    pub asleep: u64,
    /// The interrupts taken.
    pub interrupts: u64,
    /// The interrupts taken, by CLIC line.
    pub interrupts_by_line: [u64; crate::devices::clic::LINES],
    /// The exceptions the core took, the last 16.
    pub exceptions: Vec<Exception>,
    /// The exceptions taken.
    pub exception_count: u64,
    /// The images loaded at power-on: (address, bytes).
    images: Vec<(u32, Vec<u8>)>,
    config: RiscVConfig,
    decoded: Decoded,
    code_written: Arc<AtomicBool>,
}

/// Decoded instructions, by their address (direct-mapped).
struct Decoded {
    tags: Vec<u32>,
    insns: Vec<Option<Insn>>,
}

const DECODED: usize = 1 << 18;
/// No instruction is at an odd address.
const EMPTY: u32 = 1;

impl Decoded {
    fn new() -> Self {
        Self {
            tags: vec![EMPTY; DECODED],
            insns: vec![None; DECODED],
        }
    }

    fn slot(pc: u32) -> usize {
        (pc as usize >> 1) & (DECODED - 1)
    }

    fn get(&self, pc: u32) -> Option<Insn> {
        let s = Self::slot(pc);
        if self.tags[s] == pc {
            self.insns[s]
        } else {
            None
        }
    }

    fn put(&mut self, pc: u32, insn: Insn) {
        let s = Self::slot(pc);
        self.tags[s] = pc;
        self.insns[s] = Some(insn);
    }

    fn clear(&mut self) {
        self.tags.fill(EMPTY);
    }
}

/// The memory as the DMA sees it, through the core's memory: the L2 memory,
/// and the PSRAM through its MMU.
struct DmaMemory<'a> {
    memory: &'a mut dyn rax::isa::riscv::Memory,
}

/// Whether `address..address + len` is all in the window at `base` of
/// `size` bytes, in its cached or its non-cacheable view.
fn within_window(address: u32, len: usize, base: u32, size: u64) -> bool {
    let a = if address >= base + UNCACHED_OFFSET {
        address - UNCACHED_OFFSET
    } else {
        address
    };
    a >= base && u64::from(a) + len as u64 <= u64::from(base) + size
}

fn in_l2mem(address: u32, len: usize) -> bool {
    within_window(address, len, L2MEM_BASE, L2MEM_SIZE as u64)
}

fn in_psram(address: u32, len: usize) -> bool {
    within_window(address, len, PSRAM_WINDOW, u64::from(PSRAM_WINDOW_SIZE))
}

/// `address..address + len` cut at the MMU's pages: (address, range in
/// the buffer).
fn pages(address: u32, len: usize) -> impl Iterator<Item = (u32, std::ops::Range<usize>)> {
    let mut done = 0;
    std::iter::from_fn(move || {
        (done < len).then(|| {
            let at = address + done as u32;
            let n = ((PAGE - at % PAGE) as usize).min(len - done);
            let piece = (at, done..done + n);
            done += n;
            piece
        })
    })
}

impl Memory for DmaMemory<'_> {
    fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
        if in_l2mem(address, buf.len()) {
            return self.memory.read(u64::from(address), buf).is_ok();
        }
        in_psram(address, buf.len())
            && pages(address, buf.len())
                .all(|(at, r)| self.memory.read(u64::from(at), &mut buf[r]).is_ok())
    }

    fn write(&mut self, address: u32, data: &[u8]) -> bool {
        if in_l2mem(address, data.len()) {
            return self.memory.write(u64::from(address), data).is_ok();
        }
        in_psram(address, data.len())
            && pages(address, data.len())
                .all(|(at, r)| self.memory.write(u64::from(at), &data[r]).is_ok())
    }
}

/// The ROM's data, as its start-up code sets it up from its tables: the
/// writes to make, (address, bytes).
fn rom_data(rom: &[u8]) -> Vec<(u32, Vec<u8>)> {
    let word = |a: u32| -> u32 {
        let o = (a - ROM_BASE) as usize;
        rom.get(o..o + 4)
            .map_or(0, |b| u32::from_le_bytes(b.try_into().unwrap_or([0; 4])))
    };
    let mut writes = Vec::new();
    for e in (ROM_COPY_TABLE.0..ROM_COPY_TABLE.1).step_by(12) {
        let (start, end, src) = (word(e), word(e + 4), word(e + 8));
        let o = src.wrapping_sub(ROM_BASE) as usize;
        let len = end.saturating_sub(start) as usize;
        if let Some(bytes) = rom.get(o..o + len).filter(|_| len > 0) {
            writes.push((start, bytes.to_vec()));
        }
    }
    for e in (ROM_ZERO_TABLE.0..ROM_ZERO_TABLE.1).step_by(8) {
        let (start, end) = (word(e), word(e + 4));
        let len = end.saturating_sub(start) as usize;
        if len > 0 && len <= L2MEM_SIZE {
            writes.push((start, vec![0; len]));
        }
    }
    writes
}

impl Esp32p4 {
    /// The chip with `elf` loaded as the boot loader would, about to run its
    /// entry.
    pub fn new(cfg: Config, elf: &[u8]) -> Result<Self, String> {
        if cfg.rom.len() > ROM_SIZE {
            return Err(format!("a ROM of {} bytes: 128 KB at most", cfg.rom.len()));
        }
        if cfg.flash_size < (APP_OFFSET + PAGE) as usize || cfg.flash_size > 64 << 20 {
            return Err("the flash: from 128 KB to 64 MB".into());
        }
        if cfg.psram_size != 0 && density(cfg.psram_size).is_none() {
            return Err("the PSRAM: 4, 8, 16, 32 or 64 MB, or none".into());
        }
        let clock = Arc::new(Clock::default());
        let mut peripherals = Peripherals::new(clock.clone());
        peripherals.psram = Psram::new(cfg.psram_size);
        let periph = Arc::new(Mutex::new(peripherals));
        let mut bus = Bus::new(
            periph.clone(),
            clock.clone(),
            cfg.rom,
            cfg.flash_size,
            cfg.psram_size,
        );
        // the RAM images: the ROM's data, then the application's segments
        let mut images = rom_data(&bus.rom);
        for (address, bytes) in &images {
            if !bus.load(*address, bytes) {
                return Err(format!("the ROM's data at {address:#010x} outside the RAM"));
            }
        }
        // the flash window onto the flash from the application on
        let pages = (cfg.flash_size as u32 - APP_OFFSET) / PAGE;
        for (i, entry) in bus.mmu.iter_mut().enumerate().take(pages as usize) {
            *entry = (APP_OFFSET / PAGE + i as u32) | MMU_VALID;
        }
        let image = Elf::parse(elf).map_err(|e| format!("ELF: {e}"))?;
        for ph in image
            .program_headers
            .iter()
            .filter(|ph| ph.p_type == PT_LOAD && ph.p_filesz > 0)
        {
            let start = ph.p_offset as usize;
            let bytes = elf
                .get(start..start + ph.p_filesz as usize)
                .ok_or("ELF: segment beyond the file")?;
            let address = ph.p_vaddr as u32;
            if !bus.load(address, bytes) {
                return Err(format!(
                    "ELF: segment of {} bytes at {address:#010x} outside the memories",
                    bytes.len()
                ));
            }
            if bus.is_ram(address, bytes.len()) {
                images.push((address, bytes.to_vec()));
                if ph.p_flags & PF_X != 0 {
                    bus.add_code(address, address + bytes.len() as u32);
                }
            }
        }
        let isa = Isa {
            f: true,
            zcb: true,
            zcmp: true,
            zcmt: true,
            // the vendor CSRs as plain registers
            xsoteria: true,
            ..Isa::imac()
        };
        let config = RiscVConfig::rv32(isa);
        let code_written = bus.code_written.clone();
        let mut cpu = RiscVCpu::new(config, Box::new(bus));
        let entry = image.entry as u32;
        cpu.set_pc(u64::from(entry));
        let _ = cpu.csr_write(MSTATUS, MSTATUS_MIE);
        let mut machine = Self {
            cpu,
            periph,
            clock,
            now: 0,
            next_event: None,
            candidate: None,
            cycle: Freqs::period(XTAL_HZ),
            entry,
            instructions: 0,
            cycles: 0,
            asleep: 0,
            interrupts: 0,
            interrupts_by_line: [0; crate::devices::clic::LINES],
            exceptions: Vec::new(),
            exception_count: 0,
            images,
            config,
            decoded: Decoded::new(),
            code_written,
        };
        machine.service();
        Ok(machine)
    }

    /// A chip reset (the RESET button): the peripherals back to their reset
    /// values, the ROM's data and the application's RAM segments loaded
    /// again, the core at the entry. The flash and the board's side stay.
    pub fn reset(&mut self) {
        self.periph().reset(self.now);
        for (address, bytes) in &self.images {
            let _ = self.cpu.memory_mut().write(u64::from(*address), bytes);
        }
        for (csr, value) in [
            (MSTATUS, MSTATUS_MIE),
            (MINTSTATUS, 0),
            (MINTTHRESH, 0),
            (MTVT, 0),
            (MCAUSE, 0),
        ] {
            let _ = self.cpu.csr_write(csr, value);
        }
        self.cpu.set_privilege(Priv::Machine);
        self.cpu.set_pc(u64::from(self.entry));
        self.candidate = None;
        self.service();
    }

    pub fn periph(&self) -> MutexGuard<'_, Peripherals> {
        self.periph.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn cpu(&self) -> &RiscVCpu {
        &self.cpu
    }

    /// Virtual time, picoseconds.
    pub fn now(&self) -> u64 {
        self.now
    }

    pub fn pc(&self) -> u32 {
        self.cpu.pc() as u32
    }

    /// x0-x31.
    pub fn registers(&self) -> [u32; 32] {
        std::array::from_fn(|i| self.cpu.x(i as u8) as u32)
    }

    /// `len` bytes at `address` (memory or peripherals).
    pub fn read_bytes(&self, address: u32, len: usize) -> Option<Vec<u8>> {
        let mut buf = vec![0; len];
        self.cpu
            .memory()
            .read(u64::from(address), &mut buf)
            .ok()
            .map(|_| buf)
    }

    pub fn read_u32(&self, address: u32) -> Option<u32> {
        let bytes = self.read_bytes(address, 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?))
    }

    /// A CSR, 0 if the core has none at `csr`.
    pub fn csr(&self, csr: u16) -> u64 {
        self.cpu.csr_read(csr).unwrap_or(0)
    }

    /// Runs for `duration` picoseconds of virtual time, or until an event.
    /// What the board did since the last run (frames given to the EMAC,
    /// ...) is taken in first.
    pub fn run_for(&mut self, duration: u64) -> Option<Event> {
        let end = self.now.saturating_add(duration);
        self.service();
        while self.now < end {
            let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
            let mut slice = 0;
            while self.now < target && slice < SLICE {
                if self.candidate.is_some() {
                    self.take_interrupt();
                }
                let pc = self.pc();
                self.clock.pc.store(pc, Ordering::Relaxed);
                match self.step(pc) {
                    RiscVExit::Continue => {}
                    RiscVExit::Wfi => {
                        if !self.wakes() {
                            self.tick();
                            self.sleep(target);
                            break;
                        }
                    }
                    RiscVExit::Ecall => {
                        self.enter_trap(cause::ECALL_M, 0, u64::from(pc), None);
                    }
                    RiscVExit::Ebreak => return Some(Event::Breakpoint { pc }),
                    RiscVExit::Trap(trap) => self.note_exception(pc, trap),
                }
                self.tick();
                slice += 1;
                if self.clock.kick.load(Ordering::Relaxed) {
                    break;
                }
            }
            self.clock.kick.store(false, Ordering::Relaxed);
            self.service();
        }
        None
    }

    fn note_exception(&mut self, pc: u32, trap: Trap) {
        if self.exceptions.len() == 16 {
            self.exceptions.remove(0);
        }
        self.exceptions.push(Exception {
            pc,
            cause: trap.cause as u32,
            tval: trap.tval as u32,
        });
        self.exception_count += 1;
    }

    /// One instruction's cycle.
    fn tick(&mut self) {
        self.now += self.cycle;
        self.instructions += 1;
        self.cycles += 1;
        self.clock.now.store(self.now, Ordering::Relaxed);
    }

    /// Runs the instruction at `pc`, decoded once; an exception it raises
    /// is taken.
    fn step(&mut self, pc: u32) -> RiscVExit {
        if self.code_written.swap(false, Ordering::Relaxed) {
            self.decoded.clear();
        }
        let insn = match self.decoded.get(pc) {
            Some(insn) => insn,
            None => {
                let decoded = decode_at(
                    self.cpu.memory(),
                    u64::from(pc),
                    self.config.xlen,
                    &self.config.isa,
                );
                match decoded {
                    Ok(insn) => {
                        self.decoded.put(pc, insn);
                        insn
                    }
                    Err(_) => {
                        let trap = Trap {
                            cause: cause::INSTR_ACCESS_FAULT,
                            tval: u64::from(pc),
                        };
                        self.enter_trap(trap.cause, trap.tval, u64::from(pc), None);
                        return RiscVExit::Trap(trap);
                    }
                }
            }
        };
        // MRET restores the level being served from MCAUSE's MPIL
        let mpil = (insn.op == Op::Mret).then(|| (self.csr(MCAUSE) >> 16) & 0xFF);
        match self.cpu.execute_insn(&insn, u64::from(pc)) {
            Ok(exit) => {
                if let Some(mpil) = mpil {
                    let _ = self.cpu.csr_write(MINTSTATUS, mpil << 24);
                    self.mirror_status();
                } else if is_csr(insn.op) {
                    match insn.csr {
                        MCAUSE => self.mirror_cause(),
                        MSTATUS => self.mirror_status(),
                        _ => {}
                    }
                }
                exit
            }
            Err(trap) => {
                self.enter_trap(trap.cause, trap.tval, u64::from(pc), None);
                RiscVExit::Trap(trap)
            }
        }
    }

    /// MCAUSE's MPP and MPIE into MSTATUS.
    fn mirror_cause(&mut self) {
        let mcause = self.csr(MCAUSE);
        let mstatus = self.csr(MSTATUS);
        let status = (mstatus & !(MSTATUS_MPP | MSTATUS_MPIE))
            | (((mcause & MCAUSE_MPP) >> 28) << 11)
            | (((mcause & MCAUSE_MPIE) >> 27) << 7);
        let _ = self.cpu.csr_write(MSTATUS, status);
    }

    /// MSTATUS's MPP and MPIE into MCAUSE.
    fn mirror_status(&mut self) {
        let mcause = self.csr(MCAUSE);
        let mstatus = self.csr(MSTATUS);
        let cause = (mcause & !(MCAUSE_MPP | MCAUSE_MPIE))
            | (((mstatus & MSTATUS_MPP) >> 11) << 28)
            | (((mstatus & MSTATUS_MPIE) >> 7) << 27);
        let _ = self.cpu.csr_write(MCAUSE, cause);
    }

    /// Enters the machine-mode trap handler at MTVEC's base: MEPC = `epc`,
    /// MCAUSE (with MPP, MPIE and MPIL), MTVAL, MPIE = MIE, MIE clear, MPP
    /// the privilege before; for an interrupt, MIL its `level`.
    fn enter_trap(&mut self, code: u64, tval: u64, epc: u64, level: Option<u8>) {
        let mstatus = self.csr(MSTATUS);
        let mie = u64::from(mstatus & MSTATUS_MIE != 0);
        let mpp = self.cpu.privilege() as u64;
        let mil = (self.csr(MINTSTATUS) >> 24) & 0xFF;
        let status =
            (mstatus & !(MSTATUS_MIE | MSTATUS_MPIE | MSTATUS_MPP)) | (mie << 7) | (mpp << 11);
        let interrupt = if level.is_some() { MCAUSE_INTERRUPT } else { 0 };
        let mcause = interrupt | (mpp << 28) | (mie << 27) | (mil << 16) | (code & 0xFFF);
        let _ = self.cpu.csr_write(MEPC, epc);
        let _ = self.cpu.csr_write(MCAUSE, mcause);
        let _ = self.cpu.csr_write(MTVAL, tval);
        let _ = self.cpu.csr_write(MSTATUS, status);
        if let Some(level) = level {
            let _ = self.cpu.csr_write(MINTSTATUS, u64::from(level) << 24);
        }
        self.cpu.set_privilege(Priv::Machine);
        self.cpu.set_pc(self.csr(MTVEC) & BASE_MASK);
    }

    /// The level an interrupt must exceed to be taken.
    fn threshold(&self) -> u8 {
        let mil = (self.csr(MINTSTATUS) >> 24) as u8;
        let thresh = self.csr(MINTTHRESH) as u8;
        mil.max(thresh)
    }

    /// Whether a WFI ends: the CLIC offers a line above the threshold.
    fn wakes(&self) -> bool {
        self.candidate
            .is_some_and(|(_, level)| level > self.threshold())
    }

    /// Takes the CLIC's offer if MSTATUS.MIE and the level allow.
    fn take_interrupt(&mut self) {
        let Some((line, level)) = self.candidate else {
            return;
        };
        if self.csr(MSTATUS) & MSTATUS_MIE == 0 || level <= self.threshold() {
            return;
        }
        let shv = {
            let mut p = self.periph.lock().unwrap_or_else(|e| e.into_inner());
            let shv = p.clic.take(line);
            self.candidate = p.candidate();
            shv
        };
        let pc = self.cpu.pc();
        self.enter_trap(u64::from(line), 0, pc, Some(level));
        if shv {
            let slot = (self.csr(MTVT) & BASE_MASK) + 4 * u64::from(line);
            let mut word = [0; 4];
            match self.cpu.memory().read(slot, &mut word) {
                Ok(()) => self.cpu.set_pc(u64::from(u32::from_le_bytes(word) & !1)),
                Err(_) => {
                    let trap = Trap {
                        cause: cause::INSTR_ACCESS_FAULT,
                        tval: slot,
                    };
                    self.note_exception(pc as u32, trap);
                }
            }
        }
        self.interrupts += 1;
        self.interrupts_by_line[line as usize] += 1;
    }

    /// Waits for an interrupt until `target`.
    fn sleep(&mut self, target: u64) {
        let wake = target.max(self.now);
        self.asleep += wake - self.now;
        self.cycles += (wake - self.now) / self.cycle;
        self.now = wake;
        self.clock.now.store(self.now, Ordering::Relaxed);
    }

    /// Advances the peripherals, runs the DMA, updates the cycle counters
    /// and the CLIC's offer.
    fn service(&mut self) {
        let periph = self.periph.clone();
        let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
        let mut dma = DmaMemory {
            memory: self.cpu.memory_mut(),
        };
        self.next_event = p.update(self.now, &mut dma);
        self.candidate = p.candidate();
        self.cycle = Freqs::period(p.freqs().cpu);
        drop(p);
        for (lo, hi, value) in [
            (MCYCLE, MCYCLEH, self.cycles),
            (MINSTRET, MINSTRETH, self.instructions),
        ] {
            let _ = self.cpu.csr_write(lo, value & 0xFFFF_FFFF);
            let _ = self.cpu.csr_write(hi, value >> 32);
        }
    }
}

fn is_csr(op: Op) -> bool {
    matches!(
        op,
        Op::Csrrw | Op::Csrrs | Op::Csrrc | Op::Csrrwi | Op::Csrrsi | Op::Csrrci
    )
}

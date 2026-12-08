//! The PSRAM's controllers: PSRAM_MSPI0 (0x5008_E000), the cache's path to
//! the PSRAM, and PSRAM_MSPI1 (0x5008_F000), which sends the PSRAM
//! commands the firmware gives it; and the PSRAM's mode registers. The
//! PSRAM's bytes and the MMU that maps them into the window at 0x4800_0000
//! are the bus's ([`crate::machine`]).
//!
//! The PSRAM is an AP Memory hex (x16) device in the package: its mode
//! registers MR0 to MR8, of which MR1 holds the vendor (0b01101, AP Memory)
//! and MR2 the generation (bits 4:3, 0b10) with the known good die bit (7)
//! and the density (2:0): 0b001 4 MB, 0b011 8 MB, 0b101 16 MB, 0b111
//! 32 MB, 0b110 64 MB.
//!
//! PSRAM_MSPI1 runs a command when CMD.USR (bit 18) is set, the PSRAM
//! selected (MISC.CS1_DIS, bit 1, clear), and clears USR at once: the
//! command phase is USER2's value (15:0) when USER.USR_COMMAND (31) is set,
//! the address phase ADDR when USR_ADDR (30) is; USR_MISO (28) reads one
//! bit more than MISO_DLEN (9:0) into W0..W15, USR_MOSI (27) writes one bit
//! more than MOSI_DLEN from them. The commands the PSRAM takes: 0x4040
//! reads mode registers from the address on (a byte each), 0xC0C0 writes
//! them. Other commands do nothing (the PSRAM's data is reached through the
//! cache), and their data phase, as every one without a PSRAM, reads zero.
//!
//! PSRAM_MSPI0's registers keep what is written, but for SMEM_AXI_ADDR_CTRL,
//! whose AXI FIFO bits (31:26) read idle, and TIMING_CALI, whose
//! TIMING_CLK_ENA (0) reads set.

use super::regfile::RegFile;

/// PSRAM_MSPI1's registers.
const CMD: u32 = 0x00;
const ADDR: u32 = 0x04;
const USER: u32 = 0x18;
const USER2: u32 = 0x20;
const MOSI_DLEN: u32 = 0x24;
const MISO_DLEN: u32 = 0x28;
const MISC: u32 = 0x34;
const W0: u32 = 0x58;
const W_END: u32 = 0x98;

const CMD_USR: u32 = 1 << 18;
const USR_COMMAND: u32 = 1 << 31;
const USR_ADDR: u32 = 1 << 30;
const USR_MISO: u32 = 1 << 28;
const USR_MOSI: u32 = 1 << 27;
const CS1_DIS: u32 = 1 << 1;

/// PSRAM_MSPI0's registers that do not keep what is written.
const SMEM_AXI_ADDR_CTRL: u32 = 0x178;
const TIMING_CALI: u32 = 0x180;
const AXI_IDLE: u32 = 0xFC00_0000;
const TIMING_CLK_ENA: u32 = 1 << 0;

/// The PSRAM's register commands.
pub const REG_READ: u16 = 0x4040;
pub const REG_WRITE: u16 = 0xC0C0;

const MR1_VENDOR_AP: u8 = 0b01101;
const MR2_GOOD_DIE: u8 = 1 << 7;
const MR2_GENERATION_3: u8 = 0b10 << 3;

/// MR2's density field for a PSRAM of `size` bytes, if one exists.
pub fn density(size: usize) -> Option<u8> {
    Some(match size >> 20 {
        4 => 0b001,
        8 => 0b011,
        16 => 0b101,
        32 => 0b111,
        64 => 0b110,
        _ => return None,
    })
}

pub struct Psram {
    /// The PSRAM's size, bytes; 0 for none.
    size: usize,
    /// The mode registers.
    mr: [u8; 256],
    mspi0: RegFile,
    mspi1: RegFile,
    /// The commands run through PSRAM_MSPI1.
    pub commands: u64,
}

impl Psram {
    /// The controllers with a PSRAM of `size` bytes (4, 8, 16, 32 or 64 MB),
    /// or none (0).
    pub fn new(size: usize) -> Self {
        let mut mr = [0; 256];
        if let Some(d) = density(size) {
            mr[1] = MR1_VENDOR_AP;
            mr[2] = MR2_GOOD_DIE | MR2_GENERATION_3 | d;
        }
        Self {
            size: if density(size).is_some() { size } else { 0 },
            mr,
            mspi0: RegFile::default(),
            mspi1: RegFile::default(),
            commands: 0,
        }
    }

    /// The controllers and the mode registers back to their reset state.
    pub fn reset(&mut self) {
        *self = Self::new(self.size);
    }

    /// The controllers' registers back to their reset values; the PSRAM's
    /// mode registers stay.
    pub fn reset_controllers(&mut self) {
        self.mspi0 = RegFile::default();
        self.mspi1 = RegFile::default();
    }

    /// The PSRAM's size, bytes; 0 for none.
    pub fn size(&self) -> usize {
        self.size
    }

    /// Mode register `n`.
    pub fn mode_register(&self, n: u8) -> u8 {
        self.mr[usize::from(n)]
    }

    /// PSRAM_MSPI0.
    pub fn mspi0_read(&self, offset: u32) -> u32 {
        match offset {
            SMEM_AXI_ADDR_CTRL => self.mspi0.get(offset) | AXI_IDLE,
            TIMING_CALI => self.mspi0.get(offset) | TIMING_CLK_ENA,
            o => self.mspi0.get(o),
        }
    }

    pub fn mspi0_write(&mut self, offset: u32, value: u32) {
        self.mspi0.set(offset, value);
    }

    /// PSRAM_MSPI1.
    pub fn mspi1_read(&self, offset: u32) -> u32 {
        self.mspi1.get(offset)
    }

    pub fn mspi1_write(&mut self, offset: u32, value: u32) {
        if offset == CMD && value & CMD_USR != 0 {
            self.mspi1.set(CMD, value & !CMD_USR);
            if self.mspi1.get(MISC) & CS1_DIS == 0 {
                self.run();
            }
        } else {
            self.mspi1.set(offset, value);
        }
    }

    /// The data buffer W0..W15 as bytes.
    fn buffer(&self) -> [u8; 64] {
        let mut b = [0; 64];
        for (i, o) in (W0..W_END).step_by(4).enumerate() {
            b[4 * i..4 * i + 4].copy_from_slice(&self.mspi1.get(o).to_le_bytes());
        }
        b
    }

    fn set_buffer(&mut self, b: &[u8; 64]) {
        for (i, o) in (W0..W_END).step_by(4).enumerate() {
            let word = u32::from_le_bytes(b[4 * i..4 * i + 4].try_into().unwrap_or([0; 4]));
            self.mspi1.set(o, word);
        }
    }

    /// Runs the command PSRAM_MSPI1 holds. Without a PSRAM what is read is
    /// zero, and what is written goes nowhere.
    fn run(&mut self) {
        let user = self.mspi1.get(USER);
        let command = if user & USR_COMMAND != 0 && self.size != 0 {
            self.commands += 1;
            Some(self.mspi1.get(USER2) as u16)
        } else {
            None
        };
        let address = if user & USR_ADDR != 0 {
            self.mspi1.get(ADDR)
        } else {
            0
        };
        let bytes = |dlen: u32| ((self.mspi1.get(dlen) & 0x3FF) as usize + 1).div_ceil(8);
        let (miso, mosi) = (bytes(MISO_DLEN), bytes(MOSI_DLEN));
        if user & USR_MISO != 0 {
            let mut b = self.buffer();
            for (i, byte) in b.iter_mut().take(miso).enumerate() {
                *byte = match command {
                    Some(REG_READ) => self.mr[(address as usize + i) & 0xFF],
                    _ => 0,
                };
            }
            self.set_buffer(&b);
        }
        if command == Some(REG_WRITE) && user & USR_MOSI != 0 {
            let b = self.buffer();
            for (i, &byte) in b.iter().take(mosi).enumerate() {
                self.mr[(address as usize + i) & 0xFF] = byte;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A register command as the ROM sets it up: the command, a 32-bit
    /// address, 16 bits of data.
    fn command(p: &mut Psram, command: u16, address: u32, write: Option<u16>) {
        let data = if write.is_some() { USR_MOSI } else { USR_MISO };
        p.mspi1_write(USER, USR_COMMAND | USR_ADDR | data);
        p.mspi1_write(USER2, (15 << 28) | u32::from(command));
        p.mspi1_write(ADDR, address);
        p.mspi1_write(MISO_DLEN, 15);
        p.mspi1_write(MOSI_DLEN, 15);
        if let Some(w) = write {
            p.mspi1_write(W0, u32::from(w));
        }
        // the PSRAM selected, the flash not
        p.mspi1_write(MISC, 1);
        p.mspi1_write(CMD, CMD_USR);
        assert_eq!(p.mspi1_read(CMD) & CMD_USR, 0);
    }

    #[test]
    fn the_mode_registers_give_the_vendor_and_the_density() {
        for (mb, density) in [(4, 1), (8, 3), (16, 5), (32, 7), (64, 6)] {
            let mut p = Psram::new(mb << 20);
            command(&mut p, REG_READ, 0, None);
            assert_eq!((p.mspi1_read(W0) >> 8) & 0x1F, 0b01101, "MR1 vendor");
            command(&mut p, REG_READ, 2, None);
            let mr2 = p.mspi1_read(W0) & 0xFF;
            assert_eq!(mr2 & 7, density, "{mb} MB");
            assert_eq!(mr2 & 0x80, 0x80, "known good die");
        }
    }

    #[test]
    fn mode_registers_take_writes_in_pairs() {
        let mut p = Psram::new(32 << 20);
        command(&mut p, REG_WRITE, 4, Some(0x1260));
        assert_eq!((p.mode_register(4), p.mode_register(5)), (0x60, 0x12));
        command(&mut p, REG_READ, 4, None);
        assert_eq!(p.mspi1_read(W0) & 0xFFFF, 0x1260);
    }

    #[test]
    fn without_a_psram_the_mode_registers_read_zero() {
        let mut p = Psram::new(0);
        // what a write leaves in the buffer is not read back
        command(&mut p, REG_WRITE, 8, Some(0x4B));
        command(&mut p, REG_READ, 2, None);
        assert_eq!(p.mspi1_read(W0), 0);
        assert_eq!(p.size(), 0);
    }

    #[test]
    fn the_axi_fifos_read_idle() {
        let p = Psram::new(32 << 20);
        assert_eq!(p.mspi0_read(SMEM_AXI_ADDR_CTRL) & AXI_IDLE, AXI_IDLE);
    }
}

//! The UARTs (UART0 0x500C_A000 to UART4 0x500C_E000), transmit side: what
//! the firmware writes to the FIFO goes out at once ([`Uart::take_output`]);
//! the FIFO never fills, nothing is received. A configuration written through
//! REG_UPDATE applies at once.

use super::regfile::RegFile;

const FIFO: u32 = 0x00;
const STATUS: u32 = 0x1C;
const DATE: u32 = 0x8C;
const REG_UPDATE: u32 = 0x98;
const ID: u32 = 0x9C;

/// STATUS: TXFIFO_CNT (23:16) and RXFIFO_CNT (7:0) zero; the lines idle
/// high (TXD 31, RTSN 30, DTRN 29, RXD 15, CTSN 14).
const STATUS_IDLE: u32 = 0xE000_C000;

pub struct Uart {
    output: Vec<u8>,
    regs: RegFile,
}

impl Default for Uart {
    fn default() -> Self {
        Self::new()
    }
}

impl Uart {
    pub fn new() -> Self {
        Self {
            output: Vec::new(),
            regs: RegFile::default(),
        }
    }

    pub fn reset(&mut self) {
        self.regs = RegFile::default();
    }

    /// What the firmware sent since the last call.
    pub fn take_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.output)
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            FIFO => 0,
            STATUS => STATUS_IDLE,
            DATE => 0x0230_5050,
            REG_UPDATE => 0,
            ID => 0x0500,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            FIFO => self.output.push(value as u8),
            STATUS | DATE | REG_UPDATE | ID => {}
            o => self.regs.set(o, value),
        }
    }
}

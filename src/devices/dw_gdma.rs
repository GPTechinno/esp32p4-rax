//! The DesignWare AXI DMA controller (DW_GDMA, 0x5008_1000), four channels,
//! as it feeds the MIPI DSI bridge's pixel FIFO in video mode.
//!
//! A channel is enabled through CHEN0 (CH_EN, bits 3:0, written where their
//! write enables, bits 11:8, are set). With its source and destination in
//! linked-list mode (CFG0's SRC_MULTBLK_TYPE, bits 1:0, and DST_MULTBLK_TYPE,
//! 3:2, both 3) it loads the link-list item (LLI) at LLP0 (bits 31:6): SAR
//! at 0x00, DAR at 0x08, BLOCK_TS at 0x10, LLP at 0x18, CTL at 0x20 (low)
//! and 0x24 (high), status at 0x30, 64 bytes in all. An item whose CTL
//! high word has SHADOWREG_OR_LLI_VALID (31) clear is not taken
//! (SHADOWREG_OR_LLI_INVALID_ERR, status bit 13): the channel tries it
//! again when the bridge next asks for a block. The item's values show in
//! the channel's SAR0, DAR0, BLOCK_TS0, CTL0, CTL1 and LLP0.
//!
//! A channel feeds the DSI bridge when the DMA is its flow controller for
//! a memory-to-peripheral transfer (CFG1's TT_FC, bits 2:0, 1) with a
//! hardware handshake on its destination (HS_SEL_DST, bit 4, clear) from
//! peripheral 0 (DST_PER, bits 13:12). The bridge takes one block a frame:
//! the block's bytes, BLOCK_TS (21:0) + 1 items of SRC_TR_WIDTH (CTL0 bits
//! 10:8, 8 << n bits), are read from SAR when the frame's last active line
//! has been fetched. Meanwhile SAR0 shows the block's first 8 KB, the
//! bridge's FIFO, fetched from the moment the item is loaded while the
//! bridge streams, then stays 8 KB ahead of the share of the frame's active
//! lines the bridge has sent. When a
//! block ends the controller writes the item back (CTL's high word with
//! its valid bit clear, the status word with the block's size), sets
//! STATUS0's CMPLTD_BLK_TFR_SIZE (21:0) and BLOCK_TFR_DONE (status bit 0)
//! when IOC_BLKTFR (CTL bit 58) is set, then loads the next item, from the
//! item's LLP, unless SHADOWREG_OR_LLI_LAST (CTL bit 62) ended the transfer
//! (DMA_TFR_DONE, bit 1, and the channel disabled).
//!
//! A status bit sets only when its bit of INTSTATUS_ENABLE0 is set,
//! INTCLEAR0 clears them, and the interrupt line (source 24) is high when
//! CFG0.INT_EN (bit 1) is set and a channel's status has a bit of its
//! INTSIGNAL_ENABLE0 set. Disabling a channel (CH_DISABLED, bit 30) or
//! aborting it through CHEN1 (CH_ABORTED, bit 31) ends it at once;
//! RESET0.DMAC_RST resets the controller and clears at once. Not modelled:
//! memory-to-memory transfers, other handshaking peripherals, suspension,
//! contiguous and auto-reload multi-block types, the common registers'
//! interrupts.

use super::Memory;
use super::regfile::RegFile;

pub const CHANNELS: usize = 4;

const CFG0: u32 = 0x10;
const CHEN0: u32 = 0x18;
const CHEN1: u32 = 0x1C;
const INTSTATUS0: u32 = 0x30;
const RESET0: u32 = 0x58;
const COMPVER0: u32 = 0x08;
const CH_BASE: u32 = 0x100;
const CH_SIZE: u32 = 0x100;

// a channel's registers, from its base
const SAR0: u32 = 0x00;
const DAR0: u32 = 0x08;
const BLOCK_TS0: u32 = 0x10;
const CTL0: u32 = 0x18;
const CTL1: u32 = 0x1C;
const CH_CFG0: u32 = 0x20;
const CH_CFG1: u32 = 0x24;
const LLP0: u32 = 0x28;
const STATUS0: u32 = 0x30;
const INTSTATUS_ENABLE0: u32 = 0x80;
const CH_INTSTATUS0: u32 = 0x88;
const INTSIGNAL_ENABLE0: u32 = 0x90;
const INTCLEAR0: u32 = 0x98;

const DMAC_EN: u32 = 1 << 0;
const INT_EN: u32 = 1 << 1;

pub const BLOCK_TFR_DONE: u32 = 1 << 0;
pub const DMA_TFR_DONE: u32 = 1 << 1;
pub const SRC_DEC_ERR: u32 = 1 << 5;
pub const LLI_RD_DEC_ERR: u32 = 1 << 9;
pub const LLI_WR_DEC_ERR: u32 = 1 << 10;
pub const LLI_INVALID_ERR: u32 = 1 << 13;
pub const CH_DISABLED: u32 = 1 << 30;
pub const CH_ABORTED: u32 = 1 << 31;

const LLI_VALID: u32 = 1 << 31;
const LLI_LAST: u32 = 1 << 30;
const IOC_BLKTFR: u32 = 1 << 26;
const LINKED_LIST: u32 = 3;
/// The flow control of a memory-to-peripheral transfer with the DMA as
/// flow controller.
const M2P_DMAC: u32 = 1;

// an item's words
const LLI_SAR: u32 = 0x00;
const LLI_DAR: u32 = 0x08;
const LLI_BLOCK_TS: u32 = 0x10;
const LLI_LLP: u32 = 0x18;
const LLI_CTL0: u32 = 0x20;
const LLI_CTL1: u32 = 0x24;
const LLI_STATUS: u32 = 0x30;
const LLI_SIZE: usize = 0x40;

/// The interrupt enables' reset value.
const INT_ENABLE_RESET: u32 = 0xFA3F_7FFB;
/// CFG1's reset value.
const CH_CFG1_RESET: u32 = 0x0006_001B;
/// The controller's version, 2.00a.
const VERSION: u32 = 0x3230_302A;
/// The bytes the DSI bridge's FIFO holds (1024 words of 64 bits), which a
/// block fills as soon as it is loaded while the bridge streams.
const BRIDGE_FIFO: u32 = 8 * 1024;

/// The block a channel has loaded.
#[derive(Debug, Clone, Copy)]
struct Block {
    /// The item it came from.
    lli: u32,
    sar: u32,
    bytes: u32,
    ctl1: u32,
    /// The next item.
    llp: u32,
    /// The frame's active lines the bridge fetches it for: when they start
    /// and when the last of them has been fetched.
    active: Option<(u64, u64)>,
}

struct Channel {
    regs: RegFile,
    enabled: bool,
    status: u32,
    status_enable: u32,
    signal_enable: u32,
    /// An item to load at the next service.
    load: bool,
    /// The item to load did not hold a valid block; tried again on the next
    /// request.
    waiting: bool,
    block: Option<Block>,
}

impl Channel {
    fn new() -> Self {
        Self {
            regs: RegFile::with(&[(CH_CFG1, CH_CFG1_RESET)]),
            enabled: false,
            status: 0,
            status_enable: INT_ENABLE_RESET,
            signal_enable: INT_ENABLE_RESET,
            load: false,
            waiting: false,
            block: None,
        }
    }

    fn raise(&mut self, bits: u32) {
        self.status |= bits & self.status_enable;
    }

    fn linked_list(&self) -> bool {
        let cfg0 = self.regs.get(CH_CFG0);
        cfg0 & 3 == LINKED_LIST && (cfg0 >> 2) & 3 == LINKED_LIST
    }

    /// Whether the channel feeds the DSI bridge.
    fn feeds_dsi(&self) -> bool {
        let cfg1 = self.regs.get(CH_CFG1);
        cfg1 & 7 == M2P_DMAC && cfg1 & (1 << 4) == 0 && (cfg1 >> 12) & 3 == 0
    }

    fn stop(&mut self, bits: u32) {
        if self.enabled {
            self.raise(bits);
        }
        self.enabled = false;
        self.load = false;
        self.waiting = false;
        self.block = None;
    }

    /// SAR0 at `now`: the block's source address, moved on by what fills
    /// the bridge's FIFO, then by the share of the frame's active lines
    /// fetched.
    fn sar(&self, now: u64) -> u32 {
        let Some(b) = self.block else {
            return self.regs.get(SAR0);
        };
        let done = match b.active {
            Some((start, end)) if end > start => {
                let elapsed = now.saturating_sub(start).min(end - start);
                let fetched = u128::from(b.bytes) * u128::from(elapsed) / u128::from(end - start);
                (fetched as u32).saturating_add(BRIDGE_FIFO).min(b.bytes)
            }
            _ => 0,
        };
        b.sar.wrapping_add(done & !7)
    }
}

fn word(bytes: &[u8], offset: u32) -> u32 {
    let o = offset as usize;
    u32::from_le_bytes(bytes[o..o + 4].try_into().unwrap_or([0; 4]))
}

pub struct DwGdma {
    regs: RegFile,
    /// CFG0: DMAC_EN, INT_EN.
    cfg0: u32,
    channels: [Channel; CHANNELS],
    /// The blocks the channels completed.
    pub blocks: u64,
}

impl Default for DwGdma {
    fn default() -> Self {
        Self::new()
    }
}

impl DwGdma {
    pub fn new() -> Self {
        Self {
            regs: RegFile::default(),
            cfg0: 0,
            channels: std::array::from_fn(|_| Channel::new()),
            blocks: 0,
        }
    }

    pub fn reset(&mut self) {
        let blocks = self.blocks;
        *self = Self::new();
        self.blocks = blocks;
    }

    pub fn irq(&self) -> bool {
        self.cfg0 & INT_EN != 0
            && self
                .channels
                .iter()
                .any(|c| c.status & c.signal_enable != 0)
    }

    /// Whether a channel has an item to load.
    pub fn busy(&self) -> bool {
        self.channels.iter().any(|c| c.load)
    }

    pub fn read(&self, offset: u32, now: u64) -> u32 {
        if offset >= CH_BASE && offset < CH_BASE + CH_SIZE * CHANNELS as u32 {
            let c = &self.channels[((offset - CH_BASE) / CH_SIZE) as usize];
            return match (offset - CH_BASE) % CH_SIZE {
                SAR0 => c.sar(now),
                INTSTATUS_ENABLE0 => c.status_enable,
                CH_INTSTATUS0 => c.status,
                INTSIGNAL_ENABLE0 => c.signal_enable,
                INTCLEAR0 => 0,
                o => c.regs.get(o),
            };
        }
        match offset {
            CHEN0 => self
                .channels
                .iter()
                .enumerate()
                .filter(|(_, c)| c.enabled)
                .fold(0, |v, (n, _)| v | 1 << n),
            CHEN1 | RESET0 => 0,
            COMPVER0 => VERSION,
            CFG0 => self.cfg0,
            INTSTATUS0 => self
                .channels
                .iter()
                .enumerate()
                .filter(|(_, c)| c.status & c.signal_enable != 0)
                .fold(0, |v, (n, _)| v | 1 << n),
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        if offset >= CH_BASE && offset < CH_BASE + CH_SIZE * CHANNELS as u32 {
            let c = &mut self.channels[((offset - CH_BASE) / CH_SIZE) as usize];
            match (offset - CH_BASE) % CH_SIZE {
                INTSTATUS_ENABLE0 => c.status_enable = value,
                INTSIGNAL_ENABLE0 => c.signal_enable = value,
                INTCLEAR0 => c.status &= !value,
                CH_INTSTATUS0 | STATUS0 => {}
                o => c.regs.set(o, value),
            }
            return;
        }
        match offset {
            RESET0 if value & 1 != 0 => self.reset(),
            CHEN0 => {
                for (n, c) in self.channels.iter_mut().enumerate() {
                    if value & (1 << (8 + n)) == 0 {
                        continue;
                    }
                    let on = value & (1 << n) != 0;
                    if on && !c.enabled {
                        c.enabled = true;
                        c.status &= !(CH_DISABLED | CH_ABORTED);
                        c.load = c.linked_list();
                    } else if !on {
                        c.stop(CH_DISABLED);
                    }
                }
            }
            CHEN1 => {
                for (n, c) in self.channels.iter_mut().enumerate() {
                    if value & (1 << (8 + n)) != 0 && value & (1 << n) != 0 {
                        c.stop(CH_ABORTED);
                    }
                }
            }
            CFG0 => self.cfg0 = value,
            INTSTATUS0 | COMPVER0 => {}
            o => self.regs.set(o, value),
        }
    }

    /// Loads the items of the channels enabled since the last service,
    /// through `mem`.
    pub fn update(&mut self, mem: &mut dyn Memory) {
        let enabled = self.cfg0 & DMAC_EN != 0;
        for c in &mut self.channels {
            if c.load {
                c.load = false;
                if enabled {
                    let at = c.regs.get(LLP0) & !0x3F;
                    Self::load(c, at, mem);
                }
            }
        }
    }

    /// Loads the item at `at` into channel `c`.
    fn load(c: &mut Channel, at: u32, mem: &mut dyn Memory) {
        let mut item = [0; LLI_SIZE];
        if !mem.read(at, &mut item) {
            c.raise(LLI_RD_DEC_ERR);
            c.stop(0);
            return;
        }
        let ctl1 = word(&item, LLI_CTL1);
        if ctl1 & LLI_VALID == 0 {
            c.raise(LLI_INVALID_ERR);
            c.regs.set(LLP0, at);
            c.waiting = true;
            c.block = None;
            return;
        }
        c.waiting = false;
        let ctl0 = word(&item, LLI_CTL0);
        let block_ts = word(&item, LLI_BLOCK_TS) & 0x3F_FFFF;
        let width = 1u32 << ((ctl0 >> 8) & 7).min(6);
        let block = Block {
            lli: at,
            sar: word(&item, LLI_SAR),
            bytes: (block_ts + 1).saturating_mul(width),
            ctl1,
            llp: word(&item, LLI_LLP) & !0x3F,
            active: None,
        };
        for (reg, value) in [
            (SAR0, block.sar),
            (DAR0, word(&item, LLI_DAR)),
            (BLOCK_TS0, block_ts),
            (CTL0, ctl0),
            (CTL1, ctl1),
            (LLP0, word(&item, LLI_LLP)),
        ] {
            c.regs.set(reg, value);
        }
        c.block = Some(block);
    }

    /// The enabled channel feeding the DSI bridge.
    fn dsi_channel(&mut self) -> Option<&mut Channel> {
        self.channels
            .iter_mut()
            .find(|c| c.enabled && c.feeds_dsi())
    }

    /// The DSI bridge fetches the block of the channel feeding it for the
    /// active lines from `active.0` to `active.1`.
    pub fn pace(&mut self, active: Option<(u64, u64)>) {
        if let Some(b) = self.dsi_channel().and_then(|c| c.block.as_mut()) {
            b.active = active;
        }
    }

    /// The DSI bridge takes the block of the channel feeding it:
    /// its bytes, or `None` when no block is loaded (the channel is
    /// disabled, or waits for a valid item, which it tries again).
    pub fn dsi_block(&mut self, mem: &mut dyn Memory) -> Option<Vec<u8>> {
        let data = Self::take_block(self.dsi_channel()?, mem)?;
        self.blocks += 1;
        Some(data)
    }

    /// Ends channel `c`'s block: its bytes, the item written back, the
    /// next item loaded.
    fn take_block(c: &mut Channel, mem: &mut dyn Memory) -> Option<Vec<u8>> {
        let Some(b) = c.block.take() else {
            if c.waiting {
                let at = c.regs.get(LLP0);
                Self::load(c, at, mem);
            }
            return None;
        };
        let mut data = vec![0; b.bytes as usize];
        if !mem.read(b.sar, &mut data) {
            c.raise(SRC_DEC_ERR);
            c.stop(0);
            return None;
        }
        // the item written back: its CTL's high word without its valid bit,
        // the size of the block done
        let items = c.regs.get(BLOCK_TS0) + 1;
        let ok = mem.write(b.lli + LLI_CTL1, &(b.ctl1 & !LLI_VALID).to_le_bytes())
            && mem.write(b.lli + LLI_STATUS, &items.to_le_bytes());
        if !ok {
            c.raise(LLI_WR_DEC_ERR);
        }
        c.regs.set(STATUS0, items);
        c.regs.set(SAR0, b.sar.wrapping_add(b.bytes));
        if b.ctl1 & IOC_BLKTFR != 0 {
            c.raise(BLOCK_TFR_DONE);
        }
        if b.ctl1 & LLI_LAST != 0 {
            c.raise(DMA_TFR_DONE);
            c.enabled = false;
        } else {
            Self::load(c, b.llp, mem);
        }
        Some(data)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat memory from address 0.
    struct Flat(Vec<u8>);

    impl Memory for Flat {
        fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
            let a = address as usize;
            match self.0.get(a..a + buf.len()) {
                Some(s) => {
                    buf.copy_from_slice(s);
                    true
                }
                None => false,
            }
        }

        fn write(&mut self, address: u32, data: &[u8]) -> bool {
            let a = address as usize;
            match self.0.get_mut(a..a + data.len()) {
                Some(s) => {
                    s.copy_from_slice(data);
                    true
                }
                None => false,
            }
        }
    }

    fn put(mem: &mut Flat, at: u32, offset: u32, value: u32) {
        mem.write(at + offset, &value.to_le_bytes());
    }

    /// An item for a block of `bytes` at `sar`, followed by `next`.
    fn item(mem: &mut Flat, at: u32, sar: u32, bytes: u32, next: u32) {
        put(mem, at, LLI_SAR, sar);
        put(mem, at, LLI_DAR, 0x5010_5000);
        put(mem, at, LLI_BLOCK_TS, bytes / 8 - 1);
        put(mem, at, LLI_LLP, next | 1);
        // 64-bit items
        put(mem, at, LLI_CTL0, 1 | (1 << 6) | (3 << 8) | (3 << 11));
        put(mem, at, LLI_CTL1, LLI_VALID | IOC_BLKTFR);
    }

    /// The controller with channel 0 feeding the DSI bridge from a ring of
    /// two items at 0x100 and 0x140, both reading 64 bytes at 0x1000.
    fn running() -> (DwGdma, Flat) {
        let mut mem = Flat(vec![0; 0x2000]);
        for i in 0..64 {
            mem.0[0x1000 + i] = i as u8;
        }
        item(&mut mem, 0x100, 0x1000, 64, 0x140);
        item(&mut mem, 0x140, 0x1000, 64, 0x100);
        let mut d = DwGdma::new();
        d.write(RESET0, 1);
        d.write(CFG0, DMAC_EN | INT_EN);
        d.write(CH_BASE + CH_CFG0, 3 | (3 << 2));
        d.write(CH_BASE + CH_CFG1, M2P_DMAC);
        d.write(CH_BASE + INTSTATUS_ENABLE0, BLOCK_TFR_DONE);
        d.write(CH_BASE + INTSIGNAL_ENABLE0, BLOCK_TFR_DONE);
        d.write(CH_BASE + LLP0, 0x100 | 1);
        d.write(CHEN0, 0x0101);
        assert!(d.busy());
        d.update(&mut mem);
        (d, mem)
    }

    #[test]
    fn a_block_is_read_for_the_bridge_and_its_item_written_back() {
        let (mut d, mut mem) = running();
        assert_eq!(d.read(CHEN0, 0), 1);
        assert_eq!(d.read(CH_BASE + SAR0, 0), 0x1000);
        let data = d.dsi_block(&mut mem).unwrap();
        assert_eq!(data, (0..64).collect::<Vec<u8>>());
        // the item handed back: valid bit clear, the block's size
        assert_eq!(word(&mem.0, 0x100 + LLI_CTL1) & LLI_VALID, 0);
        assert_eq!(word(&mem.0, 0x100 + LLI_STATUS), 8);
        assert!(d.irq());
        assert_eq!(d.read(CH_BASE + CH_INTSTATUS0, 0), BLOCK_TFR_DONE);
        d.write(CH_BASE + INTCLEAR0, u32::MAX);
        assert!(!d.irq());
        // the next item is loaded; while the bridge does not stream its
        // block does not move
        assert_eq!(d.read(CH_BASE + LLP0, 0), 0x100 | 1);
        assert_eq!(d.read(CH_BASE + SAR0, 600), 0x1000);
        assert_eq!(d.blocks, 1);
    }

    #[test]
    fn sar_moves_through_the_block_as_the_bridge_fetches_it() {
        let (mut d, mut mem) = running();
        // a block larger than the FIFO: its first 8 KB at once, then 8 KB
        // ahead of the active lines the bridge sends
        put(&mut mem, 0x100, LLI_BLOCK_TS, 0x4000 / 8 - 1);
        put(&mut mem, 0x100, LLI_SAR, 0);
        d.write(CHEN0, 0x0100);
        d.write(CH_BASE + LLP0, 0x100 | 1);
        d.write(CHEN0, 0x0101);
        d.update(&mut mem);
        d.pace(Some((1000, 2000)));
        assert_eq!(d.read(CH_BASE + SAR0, 500), 0x2000);
        // a quarter of the active lines sent, the DMA 8 KB ahead of them
        assert_eq!(d.read(CH_BASE + SAR0, 1250), 0x1000 + 0x2000);
        assert_eq!(d.read(CH_BASE + SAR0, 3000), 0x4000);
    }

    #[test]
    fn an_invalid_item_waits_until_rearmed() {
        let (mut d, mut mem) = running();
        // the second item is not valid when the first block ends
        put(&mut mem, 0x140, LLI_CTL1, IOC_BLKTFR);
        assert!(d.dsi_block(&mut mem).is_some());
        assert_eq!(d.read(CH_BASE + CH_INTSTATUS0, 0) & LLI_INVALID_ERR, 0);
        assert!(d.dsi_block(&mut mem).is_none());
        put(&mut mem, 0x140, LLI_CTL1, LLI_VALID | IOC_BLKTFR);
        // taken on the next request, whose block comes on the one after
        assert!(d.dsi_block(&mut mem).is_none());
        assert!(d.dsi_block(&mut mem).is_some());
        assert_eq!(d.blocks, 2);
    }

    #[test]
    fn a_disabled_channel_gives_nothing() {
        let (mut d, mut mem) = running();
        d.write(CHEN0, 0x0100);
        assert_eq!(d.read(CHEN0, 0), 0);
        assert!(d.dsi_block(&mut mem).is_none());
    }
}

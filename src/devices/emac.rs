//! The Ethernet MAC (EMAC): its MAC registers (0x5009_8000) with the MDIO
//! master to the board's PHY, and its DMA (0x5009_9000) moving frames
//! between the descriptor rings in memory and the wire, which is the
//! board's side: the frames the firmware sends come out of
//! [`Emac::take_tx_frames`], the frames the board gives to
//! [`Emac::receive`] go into the firmware's receive buffers.
//!
//! The DMA runs at once when serviced. Descriptors are 16 bytes, 32 with the
//! bus mode's alternate descriptor size (ATDS, bit 7), the descriptor skip
//! length (DSL, bits 6:2, in words) between them in a ring:
//! - transmit: TDES0 OWN (31), IC (30), LS (29), FS (28), DP (26, no
//!   padding), TER (21, end of ring), TCH (20, TDES3 the next descriptor);
//!   TDES1 the buffer sizes (12:0, 28:16); TDES2, TDES3 the buffers. A frame
//!   (FS to LS) goes out padded to 60 bytes, without its FCS; its
//!   descriptors come back to the firmware (OWN clear, no error); TI after a
//!   last descriptor with IC. A descriptor the firmware owns suspends
//!   transmission (TU) until a transmit poll demand;
//! - receive: RDES1 DIC (31, no interrupt), the buffer sizes (12:0, 28:16),
//!   RER (15, end of ring), RCH (14, RDES3 the next descriptor); RDES2,
//!   RDES3 the buffers. A frame is written padded to 60 bytes with its FCS,
//!   from FS to LS, the last descriptor's RDES0 holding its length (29:16)
//!   with the FCS and the frame type bit (5) for a type frame; no error or
//!   extended status. RI after it unless DIC. Without enough descriptors
//!   owned by the DMA for a whole frame, reception suspends (RU) and the
//!   frame waits, none is lost, until the firmware gives descriptors back.
//!
//! Received frames pass the MAC's address filter: those for the MAC
//! addresses enabled (ADDR0 to ADDR7), broadcasts, multicasts with PM (pass
//! all multicast, bit 4 of the frame filter), everything with PR (0) or RA
//! (31); with the receiver off (CONFIG.RE, bit 2) they are dropped, with the
//! receive DMA stopped (OPMODE.SR, bit 1) they wait. Frames go out with the
//! transmitter on (CONFIG.TE, bit 3) and the transmit DMA started
//! (OPMODE.ST, bit 13).
//!
//! STATUS (DMA 0x14) holds the interrupt bits, cleared by writing ones; NIS
//! (16) sets when an enabled normal bit (TI, TU, RI, ERI) sets, AIS (15)
//! when an enabled abnormal one does (TPS, RU, RPS, ...), and the interrupt
//! line is NIS with its enable (INTEN bit 16) or AIS with its own (15);
//! RS (19:17) and TS (22:20) show the processes' states. A software reset
//! (BUSMODE.SWR) puts every register back and clears at once, as do FTF
//! (the transmit FIFO flush) and an MDIO access (GMIIADDR's busy bit).
//! Not modelled: timestamps, the checksum engines (none inserted, none
//! checked), the MMC counters, flow control, the MAC's own interrupts.

use std::collections::VecDeque;

use super::Memory;
use super::regfile::RegFile;

/// The PHYs on the MDIO bus (clause 22).
pub trait Mdio: Send {
    /// Register `reg` of the PHY at address `phy`; all ones when no PHY
    /// answers there.
    fn read(&mut self, phy: u8, reg: u8) -> u16;
    fn write(&mut self, phy: u8, reg: u8, value: u16);
}

/// The DMA's registers, from the MAC's base.
const DMA: u32 = 0x1000;
/// The EMAC's registers: the MAC's 4 KB, then the DMA's.
pub const SIZE: u32 = 0x2000;

const CONFIG: u32 = 0x000;
const FF: u32 = 0x004;
const GMIIADDR: u32 = 0x010;
const MIIDATA: u32 = 0x014;
const INTSTATUS: u32 = 0x038;
const ADDR0_HIGH: u32 = 0x040;

const BUSMODE: u32 = DMA;
const TXPOLL: u32 = DMA + 0x04;
const RXPOLL: u32 = DMA + 0x08;
const RXBASE: u32 = DMA + 0x0C;
const TXBASE: u32 = DMA + 0x10;
const STATUS: u32 = DMA + 0x14;
const OPMODE: u32 = DMA + 0x18;
const INTEN: u32 = DMA + 0x1C;
const MISSED: u32 = DMA + 0x20;
const CUR_TX_DESC: u32 = DMA + 0x48;
const CUR_RX_DESC: u32 = DMA + 0x4C;
const CUR_TX_BUF: u32 = DMA + 0x50;
const CUR_RX_BUF: u32 = DMA + 0x54;

const CONFIG_RE: u32 = 1 << 2;
const CONFIG_TE: u32 = 1 << 3;
const FF_PR: u32 = 1 << 0;
const FF_PM: u32 = 1 << 4;
const FF_DBF: u32 = 1 << 5;
const FF_RA: u32 = 1 << 31;
const ADDR_ENABLE: u32 = 1 << 31;
const MII_BUSY: u32 = 1 << 0;
const MII_WRITE: u32 = 1 << 1;

const BUSMODE_SWR: u32 = 1 << 0;
const BUSMODE_ATDS: u32 = 1 << 7;
const OPMODE_SR: u32 = 1 << 1;
const OPMODE_ST: u32 = 1 << 13;
const OPMODE_FTF: u32 = 1 << 20;

pub const TI: u32 = 1 << 0;
pub const TPS: u32 = 1 << 1;
pub const TU: u32 = 1 << 2;
pub const RI: u32 = 1 << 6;
pub const RU: u32 = 1 << 7;
pub const RPS: u32 = 1 << 8;
pub const AIS: u32 = 1 << 15;
pub const NIS: u32 = 1 << 16;
/// The normal interrupts: TI, TU, RI, ERI.
const NORMAL: u32 = TI | TU | RI | (1 << 14);
/// The abnormal ones: TPS, TJT, OVF, UNF, RU, RPS, RWT, ETI, FBI.
const ABNORMAL: u32 = 0x27BA;
/// STATUS's bits that writing ones clears.
const STATUS_W1C: u32 = 0x1_FFFF;

const OWN: u32 = 1 << 31;
const TDES0_IC: u32 = 1 << 30;
const TDES0_LS: u32 = 1 << 29;
const TDES0_FS: u32 = 1 << 28;
const TDES0_DP: u32 = 1 << 26;
const TDES0_TER: u32 = 1 << 21;
const TDES0_TCH: u32 = 1 << 20;
/// TDES0's status bits, cleared on write-back (no error).
const TDES0_STATUS: u32 = 0x2_FFFF;
const RDES1_DIC: u32 = 1 << 31;
const RDES1_RER: u32 = 1 << 15;
const RDES1_RCH: u32 = 1 << 14;
const RDES0_FS: u32 = 1 << 9;
const RDES0_LS: u32 = 1 << 8;
const RDES0_FT: u32 = 1 << 5;

/// The shortest frame on the wire, without its FCS.
pub const MIN_FRAME: usize = 60;
/// The longest frame taken from the firmware.
const MAX_FRAME: usize = 16 * 1024;
/// Descriptors looked at in one service, at most.
const MAX_DESCRIPTORS: usize = 1024;

/// The DMA processes' states as STATUS shows them.
const STOPPED: u32 = 0;
const RX_WAITING: u32 = 3;
const RX_SUSPENDED: u32 = 4;
const TX_SUSPENDED: u32 = 6;

fn resets() -> RegFile {
    RegFile::with(&[
        (CONFIG, 0x0000_8000),
        (ADDR0_HIGH, 0x8000_FFFF),
        (ADDR0_HIGH + 4, 0xFFFF_FFFF),
        (BUSMODE, 0x0002_0100),
    ])
}

/// The IEEE 802.3 CRC-32 of `data`, as the FCS carries it.
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// A receive descriptor a frame takes: its address, whether it raises RI
/// (DIC clear), the buffers written and how much of each.
struct RxSlot {
    address: u32,
    interrupt: bool,
    buffers: Vec<(u32, usize)>,
}

pub struct Emac {
    regs: RegFile,
    /// The PHYs on the MDIO bus.
    pub phy: Option<Box<dyn Mdio>>,
    status: u32,
    tx_desc: u32,
    tx_buf: u32,
    rx_desc: u32,
    rx_buf: u32,
    /// Transmission to look at (started, poll demand, ring set).
    tx_kick: bool,
    tx_suspended: bool,
    rx_suspended: bool,
    /// A frame being gathered from its descriptors.
    tx_partial: Vec<u8>,
    /// Frames from the board, waiting to be received.
    incoming: VecDeque<Vec<u8>>,
    /// Frames from the firmware, for the board.
    outgoing: VecDeque<Vec<u8>>,
    /// Frames sent, received, and dropped (filtered out, or the receiver
    /// off).
    pub sent: u64,
    pub received: u64,
    pub dropped: u64,
}

impl Default for Emac {
    fn default() -> Self {
        Self::new()
    }
}

impl Emac {
    pub fn new() -> Self {
        Self {
            regs: resets(),
            phy: None,
            status: 0,
            tx_desc: 0,
            tx_buf: 0,
            rx_desc: 0,
            rx_buf: 0,
            tx_kick: false,
            tx_suspended: false,
            rx_suspended: false,
            tx_partial: Vec::new(),
            incoming: VecDeque::new(),
            outgoing: VecDeque::new(),
            sent: 0,
            received: 0,
            dropped: 0,
        }
    }

    /// The registers and the DMA back to their reset state; the PHY and the
    /// frames on the wire stay.
    pub fn reset(&mut self) {
        self.regs = resets();
        self.status = 0;
        (self.tx_desc, self.tx_buf, self.rx_desc, self.rx_buf) = (0, 0, 0, 0);
        self.tx_kick = false;
        self.tx_suspended = false;
        self.rx_suspended = false;
        self.tx_partial.clear();
    }

    /// The frames the firmware sent since the last call, without their FCS.
    pub fn take_tx_frames(&mut self) -> Vec<Vec<u8>> {
        self.outgoing.drain(..).collect()
    }

    /// A frame from the wire (without its FCS), for the firmware.
    pub fn receive(&mut self, frame: Vec<u8>) {
        self.incoming.push_back(frame);
    }

    /// The frames from the wire not received yet.
    pub fn waiting(&self) -> usize {
        self.incoming.len()
    }

    /// The MAC's own address (ADDR0).
    pub fn mac_address(&self) -> [u8; 6] {
        self.address(0)
    }

    fn address(&self, i: u32) -> [u8; 6] {
        let high = self.regs.get(ADDR0_HIGH + 8 * i).to_le_bytes();
        let low = self.regs.get(ADDR0_HIGH + 8 * i + 4).to_le_bytes();
        [low[0], low[1], low[2], low[3], high[0], high[1]]
    }

    pub fn irq(&self) -> bool {
        let enabled = self.regs.get(INTEN);
        (self.status & enabled & NIS != 0) || (self.status & enabled & AIS != 0)
    }

    /// Sets the interrupt bits `bits` and their summaries.
    fn raise(&mut self, bits: u32) {
        let enabled = self.regs.get(INTEN);
        self.status |= bits;
        if bits & NORMAL & enabled != 0 {
            self.status |= NIS;
        }
        if bits & ABNORMAL & enabled != 0 {
            self.status |= AIS;
        }
    }

    fn transmitting(&self) -> bool {
        self.regs.get(CONFIG) & CONFIG_TE != 0 && self.regs.get(OPMODE) & OPMODE_ST != 0
    }

    fn receiver_on(&self) -> bool {
        self.regs.get(CONFIG) & CONFIG_RE != 0
    }

    fn receiving(&self) -> bool {
        self.receiver_on() && self.regs.get(OPMODE) & OPMODE_SR != 0
    }

    /// The step from one descriptor to the next in a ring.
    fn stride(&self) -> u32 {
        let mode = self.regs.get(BUSMODE);
        let size = if mode & BUSMODE_ATDS != 0 { 32 } else { 16 };
        size + 4 * ((mode >> 2) & 0x1F)
    }

    pub fn read(&mut self, offset: u32) -> u32 {
        match offset {
            STATUS => {
                let rs = match (self.receiving(), self.rx_suspended) {
                    (false, _) => STOPPED,
                    (true, true) => RX_SUSPENDED,
                    (true, false) => RX_WAITING,
                };
                let ts = if !self.transmitting() {
                    STOPPED
                } else if self.tx_suspended {
                    TX_SUSPENDED
                } else {
                    // running: fetching a descriptor
                    1
                };
                self.status | (rs << 17) | (ts << 20)
            }
            CUR_TX_DESC => self.tx_desc,
            CUR_RX_DESC => self.rx_desc,
            CUR_TX_BUF => self.tx_buf,
            CUR_RX_BUF => self.rx_buf,
            INTSTATUS | MISSED | TXPOLL | RXPOLL => 0,
            o => self.regs.get(o),
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            BUSMODE if value & BUSMODE_SWR != 0 => self.reset(),
            GMIIADDR => {
                if value & MII_BUSY != 0 {
                    let phy = ((value >> 11) & 0x1F) as u8;
                    let reg = ((value >> 6) & 0x1F) as u8;
                    if value & MII_WRITE != 0 {
                        let data = self.regs.get(MIIDATA) as u16;
                        if let Some(p) = self.phy.as_mut() {
                            p.write(phy, reg, data);
                        }
                    } else {
                        let data = self.phy.as_mut().map_or(0xFFFF, |p| p.read(phy, reg));
                        self.regs.set(MIIDATA, u32::from(data));
                    }
                }
                self.regs.set(GMIIADDR, value & !MII_BUSY);
            }
            TXPOLL => {
                self.tx_kick = true;
                self.tx_suspended = false;
            }
            RXPOLL => self.rx_suspended = false,
            TXBASE => {
                self.regs.set(TXBASE, value & !3);
                self.tx_desc = value & !3;
                self.tx_kick = true;
            }
            RXBASE => {
                self.regs.set(RXBASE, value & !3);
                self.rx_desc = value & !3;
            }
            STATUS => self.status &= !(value & STATUS_W1C),
            OPMODE => {
                let old = self.regs.get(OPMODE);
                self.regs.set(OPMODE, value & !OPMODE_FTF);
                if value & OPMODE_ST != 0 && old & OPMODE_ST == 0 {
                    self.tx_kick = true;
                    self.tx_suspended = false;
                }
                if value & OPMODE_ST == 0 && old & OPMODE_ST != 0 {
                    self.raise(TPS);
                }
                if value & OPMODE_SR != 0 && old & OPMODE_SR == 0 {
                    self.rx_suspended = false;
                }
                if value & OPMODE_SR == 0 && old & OPMODE_SR != 0 {
                    self.raise(RPS);
                }
            }
            CONFIG => {
                let old = self.regs.get(CONFIG);
                self.regs.set(CONFIG, value);
                if value & CONFIG_TE != 0 && old & CONFIG_TE == 0 {
                    self.tx_kick = true;
                }
            }
            INTSTATUS | MISSED | CUR_TX_DESC | CUR_RX_DESC | CUR_TX_BUF | CUR_RX_BUF => {}
            o => self.regs.set(o, value),
        }
    }

    /// Whether the DMA has work.
    pub fn busy(&self) -> bool {
        (self.tx_kick && self.transmitting()) || !self.incoming.is_empty()
    }

    /// Runs the DMA: what the firmware queued goes out, the frames from the
    /// wire go into its buffers, through `mem`.
    pub fn update(&mut self, mem: &mut dyn Memory) {
        if self.tx_kick && self.transmitting() {
            self.tx_kick = false;
            self.transmit(mem);
        }
        if !self.incoming.is_empty() {
            if !self.receiver_on() {
                self.dropped += self.incoming.len() as u64;
                self.incoming.clear();
            } else if self.receiving() {
                self.receive_frames(mem);
            }
        }
    }

    fn descriptor(mem: &mut dyn Memory, address: u32) -> Option<[u32; 4]> {
        let mut bytes = [0; 16];
        mem.read(address, &mut bytes).then(|| {
            std::array::from_fn(|i| u32::from_le_bytes(bytes[4 * i..4 * i + 4].try_into().unwrap()))
        })
    }

    /// The descriptor after the one at `address`.
    fn next(&self, address: u32, d: &[u32; 4], chained: bool, end: bool, base: u32) -> u32 {
        if chained {
            d[3]
        } else if end {
            base
        } else {
            address.wrapping_add(self.stride())
        }
    }

    fn transmit(&mut self, mem: &mut dyn Memory) {
        for _ in 0..MAX_DESCRIPTORS {
            let at = self.tx_desc;
            let Some(d) = Self::descriptor(mem, at) else {
                self.fatal();
                return;
            };
            if d[0] & OWN == 0 {
                self.tx_suspended = true;
                self.raise(TU);
                return;
            }
            let chained = d[0] & TDES0_TCH != 0;
            if d[0] & TDES0_FS != 0 {
                self.tx_partial.clear();
            }
            let sizes = [d[1] & 0x1FFF, (d[1] >> 16) & 0x1FFF];
            let buffers = [d[2], d[3]];
            for (n, (&size, &buffer)) in sizes.iter().zip(&buffers).enumerate() {
                if size == 0 || (n == 1 && chained) {
                    continue;
                }
                let mut bytes = vec![0; size as usize];
                if !mem.read(buffer, &mut bytes) {
                    self.fatal();
                    return;
                }
                self.tx_buf = buffer;
                if self.tx_partial.len() + bytes.len() <= MAX_FRAME {
                    self.tx_partial.extend_from_slice(&bytes);
                }
            }
            if d[0] & TDES0_LS != 0 {
                let mut frame = std::mem::take(&mut self.tx_partial);
                if d[0] & TDES0_DP == 0 && frame.len() < MIN_FRAME {
                    frame.resize(MIN_FRAME, 0);
                }
                self.outgoing.push_back(frame);
                self.sent += 1;
                if d[0] & TDES0_IC != 0 {
                    self.raise(TI);
                }
            }
            let back = d[0] & !(OWN | TDES0_STATUS);
            if !mem.write(at, &back.to_le_bytes()) {
                self.fatal();
                return;
            }
            self.tx_desc = self.next(
                at,
                &d,
                chained,
                d[0] & TDES0_TER != 0,
                self.regs.get(TXBASE),
            );
        }
    }

    /// Whether the MAC takes a frame for `destination`.
    fn accepts(&self, destination: &[u8]) -> bool {
        let filter = self.regs.get(FF);
        if filter & (FF_PR | FF_RA) != 0 {
            return true;
        }
        if destination == [0xFF; 6] {
            return filter & FF_DBF == 0;
        }
        if destination[0] & 1 != 0 {
            return filter & FF_PM != 0;
        }
        (0..8).any(|i| {
            (i == 0 || self.regs.get(ADDR0_HIGH + 8 * i) & ADDR_ENABLE != 0)
                && self.address(i) == destination
        })
    }

    fn receive_frames(&mut self, mem: &mut dyn Memory) {
        while let Some(frame) = self.incoming.front() {
            if frame.len() < 14 || !self.accepts(&frame[..6]) {
                self.incoming.pop_front();
                self.dropped += 1;
                continue;
            }
            let mut wire = frame.clone();
            if wire.len() < MIN_FRAME {
                wire.resize(MIN_FRAME, 0);
            }
            let fcs = crc32(&wire);
            wire.extend_from_slice(&fcs.to_le_bytes());
            let type_frame = u16::from_be_bytes([frame[12], frame[13]]) >= 0x600;
            match self.place(mem, &wire, type_frame) {
                Some(true) => {
                    self.incoming.pop_front();
                    self.received += 1;
                    self.rx_suspended = false;
                }
                Some(false) => {
                    // RU on entering the suspended state
                    if !self.rx_suspended {
                        self.raise(RU);
                    }
                    self.rx_suspended = true;
                    return;
                }
                None => {
                    self.fatal();
                    return;
                }
            }
        }
    }

    /// Writes `wire` into the receive descriptors from the current one,
    /// if those the DMA owns hold it all: `Some(true)` done, `Some(false)`
    /// not enough descriptors, `None` a descriptor or buffer outside memory.
    fn place(&mut self, mem: &mut dyn Memory, wire: &[u8], type_frame: bool) -> Option<bool> {
        let base = self.regs.get(RXBASE);
        let mut plan: Vec<RxSlot> = Vec::new();
        let mut room = 0;
        let mut at = self.rx_desc;
        while room < wire.len() {
            if plan.len() == MAX_DESCRIPTORS {
                return Some(false);
            }
            let d = Self::descriptor(mem, at)?;
            if d[0] & OWN == 0 || plan.iter().any(|s| s.address == at) {
                return Some(false);
            }
            let chained = d[1] & RDES1_RCH != 0;
            let mut buffers = Vec::new();
            for (n, (size, buffer)) in [(d[1] & 0x1FFF, d[2]), ((d[1] >> 16) & 0x1FFF, d[3])]
                .into_iter()
                .enumerate()
            {
                if size > 0 && !(n == 1 && chained) && room < wire.len() {
                    let take = (size as usize).min(wire.len() - room);
                    buffers.push((buffer, take));
                    room += take;
                }
            }
            let next = self.next(at, &d, chained, d[1] & RDES1_RER != 0, base);
            plan.push(RxSlot {
                address: at,
                interrupt: d[1] & RDES1_DIC == 0,
                buffers,
            });
            at = next;
        }
        let mut done = 0;
        let last = plan.len() - 1;
        for (i, slot) in plan.iter().enumerate() {
            for &(buffer, take) in &slot.buffers {
                if !mem.write(buffer, &wire[done..done + take]) {
                    return None;
                }
                self.rx_buf = buffer;
                done += take;
            }
            let mut status = 0;
            if i == 0 {
                status |= RDES0_FS;
            }
            if i == last {
                status |= RDES0_LS | ((wire.len() as u32 & 0x3FFF) << 16);
                if type_frame {
                    status |= RDES0_FT;
                }
                if slot.interrupt {
                    self.raise(RI);
                }
            }
            if !mem.write(slot.address, &status.to_le_bytes()) {
                return None;
            }
        }
        self.rx_desc = at;
        Some(true)
    }

    /// A descriptor or buffer outside memory: a fatal bus error stops both
    /// DMA processes.
    fn fatal(&mut self) {
        self.raise(1 << 13);
        let mode = self.regs.get(OPMODE) & !(OPMODE_SR | OPMODE_ST);
        self.regs.set(OPMODE, mode);
    }
}

/// A PHY with the IEEE 802.3 registers a driver looks at, at one MDIO
/// address, its link up: BMCR (0; RESET and RESTART_AN clear at once), BMSR
/// (1: 10 and 100 Mb/s capable, auto-negotiation complete, link up), the
/// identifier (2, 3), ANAR (4), ANLPAR (5: a partner taking 10 and
/// 100 Mb/s, half and full duplex), ANER (6); the others keep what is
/// written. Auto-negotiation thus settles on 100 Mb/s full duplex.
pub struct GenericPhy {
    address: u8,
    id: u32,
    regs: [u16; 32],
    link: bool,
}

const BMCR: usize = 0;
const BMSR: usize = 1;
const ANAR: usize = 4;
const ANLPAR: usize = 5;
const ANER: usize = 6;
const BMCR_RESET: u16 = 1 << 15;
const BMCR_RESTART_AN: u16 = 1 << 9;
/// BMCR after a reset: auto-negotiation on, 100 Mb/s, full duplex.
const BMCR_DEFAULT: u16 = 0x3100;
/// BMSR: 100BASE-TX and 10BASE-T in both duplexes, preamble suppression,
/// auto-negotiation able, extended capabilities.
const BMSR_ABILITIES: u16 = 0x7849;
const BMSR_AN_COMPLETE: u16 = 1 << 5;
const BMSR_LINK: u16 = 1 << 2;

impl GenericPhy {
    /// The PHY at MDIO address `address`, its identifier `id` (PHYID1 the
    /// high half).
    pub fn new(address: u8, id: u32) -> Self {
        let mut phy = Self {
            address: address & 0x1F,
            id,
            regs: [0; 32],
            link: true,
        };
        phy.reset();
        phy
    }

    fn reset(&mut self) {
        self.regs = [0; 32];
        self.regs[BMCR] = BMCR_DEFAULT;
        self.regs[ANAR] = 0x01E1;
        self.regs[ANLPAR] = 0x45E1;
        self.regs[ANER] = 0x0001;
    }

    /// The cable in or out.
    pub fn set_link(&mut self, up: bool) {
        self.link = up;
    }
}

impl Mdio for GenericPhy {
    fn read(&mut self, phy: u8, reg: u8) -> u16 {
        if phy != self.address {
            return 0xFFFF;
        }
        match usize::from(reg & 0x1F) {
            BMSR => {
                BMSR_ABILITIES
                    | if self.link {
                        BMSR_AN_COMPLETE | BMSR_LINK
                    } else {
                        0
                    }
            }
            2 => (self.id >> 16) as u16,
            3 => self.id as u16,
            ANLPAR if !self.link => 0,
            r => self.regs[r],
        }
    }

    fn write(&mut self, phy: u8, reg: u8, value: u16) {
        if phy != self.address {
            return;
        }
        match usize::from(reg & 0x1F) {
            BMCR if value & BMCR_RESET != 0 => self.reset(),
            BMCR => self.regs[BMCR] = value & !BMCR_RESTART_AN,
            BMSR | 2 | 3 | ANLPAR | ANER => {}
            r => self.regs[r] = value,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A RAM at 0x4FF0_0000 for the DMA.
    struct Ram(Vec<u8>);

    const RAM: u32 = 0x4FF0_0000;

    impl Ram {
        fn word(&self, a: u32) -> u32 {
            let o = (a - RAM) as usize;
            u32::from_le_bytes(self.0[o..o + 4].try_into().unwrap())
        }

        fn set_word(&mut self, a: u32, v: u32) {
            let o = (a - RAM) as usize;
            self.0[o..o + 4].copy_from_slice(&v.to_le_bytes());
        }

        fn bytes(&self, a: u32, len: usize) -> &[u8] {
            let o = (a - RAM) as usize;
            &self.0[o..o + len]
        }
    }

    impl Memory for Ram {
        fn read(&mut self, address: u32, buf: &mut [u8]) -> bool {
            let o = address.wrapping_sub(RAM) as usize;
            match self.0.get(o..o + buf.len()) {
                Some(b) => {
                    buf.copy_from_slice(b);
                    true
                }
                None => false,
            }
        }

        fn write(&mut self, address: u32, data: &[u8]) -> bool {
            let o = address.wrapping_sub(RAM) as usize;
            match self.0.get_mut(o..o + data.len()) {
                Some(b) => {
                    b.copy_from_slice(data);
                    true
                }
                None => false,
            }
        }
    }

    const MAC: [u8; 6] = [0x02, 0x00, 0x00, 0x12, 0x34, 0x56];
    const TX_RING: u32 = RAM;
    const RX_RING: u32 = RAM + 0x100;
    const BUFS: u32 = RAM + 0x1000;
    const BUF: u32 = 0x600;

    /// Chained rings of `n` 32-byte descriptors each, the receive ones owned
    /// by the DMA, as esp-hal sets them up; the MAC and its DMA started.
    fn setup(n: u32) -> (Emac, Ram) {
        let mut ram = Ram(vec![0; 0x8000]);
        for i in 0..n {
            let (t, r) = (TX_RING + 32 * i, RX_RING + 32 * i);
            let next = (i + 1) % n;
            ram.set_word(t, TDES0_TCH);
            ram.set_word(t + 8, BUFS + BUF * i);
            ram.set_word(t + 12, TX_RING + 32 * next);
            ram.set_word(r, OWN);
            ram.set_word(r + 4, RDES1_RCH | 1524);
            ram.set_word(r + 8, BUFS + BUF * (n + i));
            ram.set_word(r + 12, RX_RING + 32 * next);
        }
        let mut emac = Emac::new();
        emac.write(BUSMODE, BUSMODE_SWR);
        assert_eq!(emac.read(BUSMODE) & BUSMODE_SWR, 0);
        emac.write(BUSMODE, BUSMODE_ATDS | (32 << 8));
        emac.write(TXBASE, TX_RING);
        emac.write(RXBASE, RX_RING);
        emac.write(
            ADDR0_HIGH,
            ADDR_ENABLE | u32::from(u16::from_le_bytes([MAC[4], MAC[5]])),
        );
        emac.write(
            ADDR0_HIGH + 4,
            u32::from_le_bytes([MAC[0], MAC[1], MAC[2], MAC[3]]),
        );
        emac.write(INTEN, TI | RI | NIS);
        emac.write(CONFIG, CONFIG_TE | CONFIG_RE);
        emac.write(OPMODE, OPMODE_ST | OPMODE_SR);
        (emac, ram)
    }

    /// Queues `frame` in transmit descriptor `i`, as esp-hal does.
    fn queue(ram: &mut Ram, i: u32, frame: &[u8]) {
        let t = TX_RING + 32 * i;
        let buf = ram.word(t + 8);
        let o = (buf - RAM) as usize;
        ram.0[o..o + frame.len()].copy_from_slice(frame);
        ram.set_word(t + 4, frame.len() as u32);
        ram.set_word(t, OWN | TDES0_TCH | TDES0_FS | TDES0_LS | TDES0_IC);
    }

    fn frame(dst: [u8; 6], len: usize) -> Vec<u8> {
        let mut f = dst.to_vec();
        f.extend_from_slice(&[0x02, 0, 0, 0, 0, 2, 0x08, 0x00]);
        f.extend((0..len - 14).map(|i| i as u8));
        f
    }

    #[test]
    fn the_fcs_is_the_ieee_crc32() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn queued_frames_go_out_and_their_descriptors_come_back() {
        let (mut emac, mut ram) = setup(2);
        let big = frame([0xFF; 6], 300);
        queue(&mut ram, 0, &big);
        emac.write(TXPOLL, 0);
        assert!(emac.busy());
        emac.update(&mut ram);
        assert_eq!(emac.take_tx_frames(), std::slice::from_ref(&big));
        assert_eq!(ram.word(TX_RING) & OWN, 0);
        assert_ne!(ram.word(TX_RING) & TDES0_TCH, 0);
        // the next descriptor is the firmware's: transmission suspends
        assert_eq!(emac.read(STATUS) & (TI | TU | NIS), TI | TU | NIS);
        assert_eq!((emac.read(STATUS) >> 20) & 7, TX_SUSPENDED);
        assert!(emac.irq());
        let status = emac.read(STATUS);
        emac.write(STATUS, status);
        assert!(!emac.irq());
        // a short frame is padded; the ring wraps
        queue(&mut ram, 1, &frame(MAC, 42));
        queue(&mut ram, 0, &big);
        emac.write(TXPOLL, 0);
        emac.update(&mut ram);
        let out = emac.take_tx_frames();
        assert_eq!(out.len(), 2);
        assert_eq!(out[0].len(), MIN_FRAME);
        assert_eq!(out[0][..42], frame(MAC, 42)[..]);
        assert_eq!(emac.read(CUR_TX_DESC), TX_RING + 32);
    }

    #[test]
    fn received_frames_fill_the_descriptors_then_wait_for_more() {
        let (mut emac, mut ram) = setup(2);
        let f = frame(MAC, 100);
        for _ in 0..3 {
            emac.receive(f.clone());
        }
        emac.update(&mut ram);
        // two descriptors: two frames in, the third waits
        assert_eq!(emac.received, 2);
        assert_eq!(emac.waiting(), 1);
        let rdes0 = ram.word(RX_RING);
        assert_eq!(rdes0 & OWN, 0);
        assert_eq!(
            rdes0 & (RDES0_FS | RDES0_LS | RDES0_FT),
            RDES0_FS | RDES0_LS | RDES0_FT
        );
        assert_eq!(((rdes0 >> 16) & 0x3FFF) as usize, f.len() + 4);
        let buf = ram.word(RX_RING + 8);
        assert_eq!(ram.bytes(buf, f.len()), &f[..]);
        let fcs = u32::from_le_bytes(ram.bytes(buf + f.len() as u32, 4).try_into().unwrap());
        assert_eq!(fcs, crc32(&f));
        let status = emac.read(STATUS);
        assert_eq!(status & (RI | RU | NIS), RI | RU | NIS);
        assert_eq!((status >> 17) & 7, RX_SUSPENDED);
        // the firmware gives the first descriptor back
        ram.set_word(RX_RING, OWN);
        emac.write(RXPOLL, 0);
        emac.update(&mut ram);
        assert_eq!(emac.received, 3);
        assert_eq!(emac.waiting(), 0);
        assert_eq!(emac.read(CUR_RX_DESC), RX_RING + 32);
    }

    #[test]
    fn a_frame_spans_descriptors_and_short_frames_are_padded() {
        let (mut emac, mut ram) = setup(3);
        for i in 0..3 {
            ram.set_word(RX_RING + 32 * i + 4, RDES1_RCH | 256);
        }
        let f = frame([0xFF; 6], 600);
        emac.receive(f.clone());
        emac.receive(frame(MAC, 42));
        emac.update(&mut ram);
        // 604 bytes in three buffers of 256: the ring is full, the short
        // frame waits
        assert_eq!(emac.received, 1);
        assert_eq!(emac.waiting(), 1);
        let d: Vec<u32> = (0..3).map(|i| ram.word(RX_RING + 32 * i)).collect();
        assert_eq!(d[0], RDES0_FS);
        assert_eq!(d[1], 0);
        assert_eq!(d[2], RDES0_LS | RDES0_FT | (604 << 16));
        let last = ram.word(RX_RING + 64 + 8);
        assert_eq!(ram.bytes(last, 88), &f[512..]);
        // given back the first descriptor, the short frame lands in it,
        // padded
        ram.set_word(RX_RING, OWN);
        emac.write(RXPOLL, 0);
        emac.update(&mut ram);
        assert_eq!(emac.received, 2);
        let d0 = ram.word(RX_RING);
        assert_eq!(
            d0,
            RDES0_FS | RDES0_LS | RDES0_FT | ((MIN_FRAME as u32 + 4) << 16)
        );
    }

    #[test]
    fn the_address_filter_drops_frames_for_others() {
        let (mut emac, mut ram) = setup(2);
        emac.receive(frame([0x02, 9, 9, 9, 9, 9], 64));
        emac.receive(frame([0x01, 0, 0x5E, 0, 0, 1], 64));
        emac.update(&mut ram);
        assert_eq!((emac.received, emac.dropped), (0, 2));
        emac.write(FF, FF_PM);
        emac.receive(frame([0x01, 0, 0x5E, 0, 0, 1], 64));
        emac.update(&mut ram);
        assert_eq!(emac.received, 1);
    }

    #[test]
    fn mdio_reaches_the_phy() {
        let mut emac = Emac::new();
        emac.phy = Some(Box::new(GenericPhy::new(1, 0x0243_0C54)));
        let read = |emac: &mut Emac, phy: u32, reg: u32| {
            emac.write(GMIIADDR, (phy << 11) | (reg << 6) | (4 << 2) | MII_BUSY);
            assert_eq!(emac.read(GMIIADDR) & MII_BUSY, 0);
            emac.read(MIIDATA)
        };
        assert_eq!(read(&mut emac, 1, 2), 0x0243);
        assert_eq!(read(&mut emac, 1, 3), 0x0C54);
        assert_eq!(read(&mut emac, 0, 2), 0xFFFF);
        let bmsr = read(&mut emac, 1, 1);
        assert_ne!(bmsr & u32::from(BMSR_LINK | BMSR_AN_COMPLETE), 0);
        // a reset clears at once
        emac.write(MIIDATA, u32::from(BMCR_RESET));
        emac.write(GMIIADDR, (1 << 11) | MII_WRITE | MII_BUSY);
        assert_eq!(read(&mut emac, 1, 0) & u32::from(BMCR_RESET), 0);
        let common = read(&mut emac, 1, 4) & read(&mut emac, 1, 5);
        assert_ne!(common & 0x100, 0);
    }
}

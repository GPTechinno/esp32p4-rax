//! The MIPI DSI: the host controller (DSI_HOST, 0x500A_0000, a DesignWare
//! MIPI DSI host), the bridge that feeds it pixels in video mode
//! (DSI_BRIDGE, 0x500A_0800), the D-PHY behind the host's test interface,
//! and the device on the link, the board's [`DsiDevice`].
//!
//! The host's generic interface sends packets at once: a write to GEN_HDR
//! (0x6C: data type 5:0, virtual channel 7:6, then the word count or the
//! two data bytes, 23:8) sends a short packet with its two data bytes, or a
//! long one with as many payload bytes, taken from the payload FIFO that
//! writes to GEN_PLD_DATA (0x70) fill, four bytes a word, low byte first (a
//! packet takes whole words: the bytes of its last word beyond its count go
//! with it). A read request (generic read with 0 to 2 parameters, DCS read)
//! is answered by the device; its answer waits in the read FIFO, which
//! reads from GEN_PLD_DATA give four bytes at a time. CMD_PKT_STATUS (0x74)
//! shows the FIFOs: never full, the command FIFO empty, the payload FIFOs
//! empty when they are, the read command never busy. Packets go out in
//! command mode and in video mode alike.
//!
//! The D-PHY is up while PHY_RSTZ (0xA0) has PHY_SHUTDOWNZ (0) and PHY_RSTZ
//! (1) set: PHY_STATUS (0xB0) then shows its PLL locked and its lanes in
//! their stop state (and not in ULPS). Its registers are reached through
//! the test interface, PHY_TST_CTRL0 (0xB4: TESTCLR 0, TESTCLK 1) and
//! PHY_TST_CTRL1 (0xB8: TESTDIN 7:0, TESTDOUT 15:8, TESTEN 16): a falling
//! TESTCLK edge with TESTEN set latches TESTDIN as the register's address, a
//! rising one with TESTEN clear writes TESTDIN to it, TESTDOUT reads it,
//! TESTCLR clears them. The PLL's input divider N is register 0x17 plus one,
//! its loop divider M register 0x18's two parts plus one (bits 4:0 written
//! with bit 7 clear, bits 8:5 with it set): the lane bit rate is the PLL's
//! reference times M over N.
//!
//! The bridge (EN 0x04: DSI_EN 0, DSI_BRIG_RST 1) takes its video timing
//! when DPI_CONFIG_UPDATE (0x44) is written: DPI_H_CFG0 (0x38: HTOTAL 11:0,
//! HDISP 27:16), DPI_V_CFG0 (0x30: VTOTAL 11:0, VDISP 27:16), DPI_V_CFG1
//! (0x34: VBANK 11:0, VSYNC 27:16), PIXEL_TYPE (0x18: the frame buffer's
//! format in RAW_TYPE 3:0, the link's in DPI_TYPE 10:7; 0 RGB888, 1
//! RGB666, 2 RGB565), and streams while DSI_EN and DPI_MISC_CONFIG's DPI_EN
//! (0x40, bit 0) are set, from that moment, at the DPI clock: a line lasts
//! HTOTAL pixel clocks, a frame VTOTAL lines. Each frame starts with its
//! vertical sync, which raises the VSYNC interrupt (bit 1 of INT_RAW,
//! 0x58); its block of pixels comes from the DMA channel that feeds the
//! bridge when its last active line (VSYNC + VBANK + VDISP lines from the
//! start) has been fetched, and goes to the board as a [`Frame`] when the
//! host is powered (PWR_UP, 0x04, bit 0) and in video mode (MODE_CFG, 0x34,
//! bit 0 clear); without a block the frame underruns (UNDERRUN, bit 0). The
//! bridge's interrupt (source 86) is INT_RAW and INT_ENA (0x50); INT_CLR
//! (0x54) clears, INT_ST (0x5C) shows both. DSI_BRIG_RST stops the stream.
//!
//! A frame buffer's pixel is a little-endian value with red in its high
//! bits: RGB565 two bytes (red 15:11, green 10:5, blue 4:0), RGB888 three
//! (red 23:16, green 15:8, blue 7:0). The other registers keep what is
//! written. Not modelled: the link's timing (commands take no time), the
//! video packets themselves, the DBI interface, the host's error
//! interrupts and timeouts, YUV and gray frame buffers.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};

use super::PS_PER_S;
use super::regfile::RegFile;

/// A device on the DSI link: the panel's controller, as the host sees it.
pub trait DsiDevice: Send {
    /// A packet the host sent that asks no answer (a DCS or generic write,
    /// SET_MAXIMUM_RETURN_PACKET_SIZE, ...).
    fn write(&mut self, packet: &DsiPacket);
    /// A read request (DCS read, generic read): the bytes the device
    /// answers. Without an answer the host's read FIFO stays empty.
    fn read(&mut self, packet: &DsiPacket) -> Vec<u8> {
        let _ = packet;
        Vec::new()
    }
}

/// The data types of the packets a host sends.
pub mod data_type {
    pub const GENERIC_SHORT_WRITE_0: u8 = 0x03;
    pub const GENERIC_SHORT_WRITE_1: u8 = 0x13;
    pub const GENERIC_SHORT_WRITE_2: u8 = 0x23;
    pub const GENERIC_READ_0: u8 = 0x04;
    pub const GENERIC_READ_1: u8 = 0x14;
    pub const GENERIC_READ_2: u8 = 0x24;
    pub const DCS_SHORT_WRITE_0: u8 = 0x05;
    pub const DCS_SHORT_WRITE_1: u8 = 0x15;
    pub const DCS_READ: u8 = 0x06;
    pub const SET_MAXIMUM_RETURN_PACKET_SIZE: u8 = 0x37;
    pub const GENERIC_LONG_WRITE: u8 = 0x29;
    pub const DCS_LONG_WRITE: u8 = 0x39;

    /// Whether a packet of type `dt` is long (a word count and a payload).
    pub const fn is_long(dt: u8) -> bool {
        matches!(dt & 0xF, 0x9..=0xE)
    }

    /// Whether a packet of type `dt` asks the device for an answer.
    pub const fn is_read(dt: u8) -> bool {
        matches!(
            dt,
            GENERIC_READ_0 | GENERIC_READ_1 | GENERIC_READ_2 | DCS_READ
        )
    }
}

/// A packet the host sent.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DsiPacket {
    pub virtual_channel: u8,
    pub data_type: u8,
    /// The two data bytes of a short packet, the payload of a long one.
    pub data: Vec<u8>,
}

impl DsiPacket {
    pub fn is_long(&self) -> bool {
        data_type::is_long(self.data_type)
    }

    pub fn is_read(&self) -> bool {
        data_type::is_read(self.data_type)
    }

    /// A DCS packet's command and parameters.
    pub fn dcs(&self) -> Option<(u8, &[u8])> {
        use data_type::*;
        let params = match self.data_type {
            DCS_SHORT_WRITE_0 | DCS_READ => &self.data[1..1],
            DCS_SHORT_WRITE_1 => &self.data[1..2],
            DCS_LONG_WRITE if !self.data.is_empty() => &self.data[1..],
            _ => return None,
        };
        Some((self.data[0], params))
    }

    /// The value of a SET_MAXIMUM_RETURN_PACKET_SIZE packet.
    pub fn maximum_return_size(&self) -> Option<usize> {
        (self.data_type == data_type::SET_MAXIMUM_RETURN_PACKET_SIZE)
            .then(|| usize::from(u16::from_le_bytes([self.data[0], self.data[1]])))
    }
}

/// What went on the link in command mode, for a board to show.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DsiEvent {
    /// A packet the host sent.
    Packet(DsiPacket),
    /// The device's answer to a read request.
    Answer(Vec<u8>),
}

/// A pixel format of the bridge.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelFormat {
    Rgb888,
    Rgb666,
    Rgb565,
    /// A format not decoded (YUV, gray): its PIXEL_TYPE value.
    Other(u8),
}

impl PixelFormat {
    fn from_type(value: u32) -> Self {
        match value & 0xF {
            0 => Self::Rgb888,
            1 => Self::Rgb666,
            2 => Self::Rgb565,
            n => Self::Other(n as u8),
        }
    }

    /// The bytes a pixel takes in a frame buffer, for the formats decoded.
    pub fn bytes_per_pixel(self) -> Option<usize> {
        match self {
            Self::Rgb888 => Some(3),
            Self::Rgb565 => Some(2),
            _ => None,
        }
    }

    /// The bits red, green and blue keep on the link in this format.
    fn depths(self) -> [u32; 3] {
        match self {
            Self::Rgb565 => [5, 6, 5],
            Self::Rgb666 => [6, 6, 6],
            _ => [8, 8, 8],
        }
    }
}

/// A frame the bridge sent, as the frame buffer held it when the DMA read
/// it.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Its number, from 1.
    pub number: u64,
    /// When its last active line was fetched, picoseconds.
    pub time: u64,
    pub width: u32,
    pub height: u32,
    /// The frame buffer's format.
    pub format: PixelFormat,
    /// The format on the link.
    pub link_format: PixelFormat,
    pub virtual_channel: u8,
    /// The frame buffer's bytes, `width` × `height` pixels.
    pub data: Vec<u8>,
}

/// An RGB565 pixel as RGB888, each colour's high bits repeated in its low
/// ones.
pub fn rgb565_to_rgb888(pixel: u16) -> [u8; 3] {
    let r = ((pixel >> 11) & 0x1F) as u8;
    let g = ((pixel >> 5) & 0x3F) as u8;
    let b = (pixel & 0x1F) as u8;
    [
        (r << 3) | (r >> 2),
        (g << 2) | (g >> 4),
        (b << 3) | (b >> 2),
    ]
}

/// A colour of 8 bits reduced to `bits`, then widened again.
fn reduce(value: u8, bits: u32) -> u8 {
    if bits >= 8 {
        return value;
    }
    let v = value >> (8 - bits);
    (v << (8 - bits)) | (v >> (2 * bits - 8).min(bits))
}

impl Frame {
    /// The pixel at `(x, y)` as RGB888 as the panel receives it (the frame
    /// buffer's colour reduced to the link's format), for the formats
    /// decoded.
    pub fn pixel(&self, x: u32, y: u32) -> Option<[u8; 3]> {
        let bpp = self.format.bytes_per_pixel()?;
        let at = (y as usize * self.width as usize + x as usize) * bpp;
        let p = self.data.get(at..at + bpp)?;
        let rgb = match self.format {
            PixelFormat::Rgb565 => {
                let mut rgb = rgb565_to_rgb888(u16::from_le_bytes([p[0], p[1]]));
                if self.link_format == PixelFormat::Rgb666 {
                    rgb = rgb.map(|c| reduce(c, 6));
                }
                rgb
            }
            _ => {
                let [r, g, b] = self.link_format.depths();
                [reduce(p[2], r), reduce(p[1], g), reduce(p[0], b)]
            }
        };
        Some(rgb)
    }

    /// The frame as RGBA8888, opaque, row after row, for the formats
    /// decoded.
    pub fn rgba(&self) -> Option<Vec<u8>> {
        self.format.bytes_per_pixel()?;
        let mut out = Vec::with_capacity(self.width as usize * self.height as usize * 4);
        for y in 0..self.height {
            for x in 0..self.width {
                let [r, g, b] = self.pixel(x, y).unwrap_or_default();
                out.extend_from_slice(&[r, g, b, 0xFF]);
            }
        }
        Some(out)
    }
}

// the host's registers
const PWR_UP: u32 = 0x04;
const DPI_VCID: u32 = 0x0C;
const MODE_CFG: u32 = 0x34;
const GEN_HDR: u32 = 0x6C;
const GEN_PLD_DATA: u32 = 0x70;
const CMD_PKT_STATUS: u32 = 0x74;
const PHY_RSTZ: u32 = 0xA0;
const PHY_STATUS: u32 = 0xB0;
const PHY_TST_CTRL0: u32 = 0xB4;
const PHY_TST_CTRL1: u32 = 0xB8;

const GEN_CMD_EMPTY: u32 = 1 << 0;
const GEN_PLD_W_EMPTY: u32 = 1 << 2;
const GEN_PLD_R_EMPTY: u32 = 1 << 4;
const GEN_BUFF_CMD_EMPTY: u32 = 1 << 16;
const GEN_BUFF_PLD_EMPTY: u32 = 1 << 18;

/// PHY_STATUS with the D-PHY up: PLL locked, the clock lane and data lanes
/// 0 and 1 in their stop state and not in ULPS.
const PHY_UP: u32 = 1 | (1 << 2) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 7) | (1 << 8);
const TESTCLR: u32 = 1 << 0;
const TESTCLK: u32 = 1 << 1;
const TESTEN: u32 = 1 << 16;

const PLL_N: u8 = 0x17;
const PLL_M: u8 = 0x18;

// the bridge's registers
const EN: u32 = 0x04;
const PIXEL_TYPE: u32 = 0x18;
const DPI_V_CFG0: u32 = 0x30;
const DPI_V_CFG1: u32 = 0x34;
const DPI_H_CFG0: u32 = 0x38;
const DPI_MISC_CONFIG: u32 = 0x40;
const DPI_CONFIG_UPDATE: u32 = 0x44;
const INT_ENA: u32 = 0x50;
const INT_CLR: u32 = 0x54;
const INT_RAW: u32 = 0x58;
const INT_ST: u32 = 0x5C;

const DSI_EN: u32 = 1 << 0;
const DSI_BRIG_RST: u32 = 1 << 1;
const DPI_EN: u32 = 1 << 0;
pub const INT_UNDERRUN: u32 = 1 << 0;
pub const INT_VSYNC: u32 = 1 << 1;

fn bridge_resets() -> RegFile {
    RegFile::with(&[
        (0x08, 0x80),
        (0x0C, 0x0003_8400),
        (DPI_V_CFG0, 0x01E0_020D),
        (DPI_V_CFG1, 0x0002_0021),
        (DPI_H_CFG0, 0x0280_0320),
        (0x3C, 0x0060_0030),
        (DPI_MISC_CONFIG, 0x19D0),
        (0x6C, 0x2000_2409),
        (0x88, 0x11),
        (0x8C, 0x0200),
    ])
}

/// What the video stream does next.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VideoEvent {
    /// A frame starts with its vertical sync.
    Vsync,
    /// A frame's last active line has been fetched, at this time.
    FrameEnd(u64),
}

/// The video stream the bridge runs.
#[derive(Debug, Clone, Copy)]
struct Video {
    /// A frame, picoseconds.
    period: u64,
    /// The active lines' fetch.
    active: u64,
    width: u32,
    height: u32,
    format: PixelFormat,
    link_format: PixelFormat,
    next_vsync: u64,
    next_end: u64,
}

pub struct Dsi {
    host: RegFile,
    bridge: RegFile,
    /// The D-PHY's registers, and the one the test interface addresses.
    phy: [u8; 256],
    phy_address: u8,
    /// Register 0x18's two parts: M's bits 4:0, and 8:5.
    pll_m: [u8; 2],
    payload: VecDeque<u8>,
    answer: VecDeque<u8>,
    device: Option<Box<dyn DsiDevice>>,
    /// What went on the link in command mode, when recorded.
    pub log: Option<Vec<DsiEvent>>,
    /// The packets sent.
    pub packets: u64,
    /// The DPI clock and the D-PHY PLL's reference, Hz.
    dpi_hz: u64,
    phy_ref_hz: u64,
    video: Option<Video>,
    frame: Option<Frame>,
    /// The frames sent to the board.
    pub frames: u64,
    /// The frames that had no pixels from the DMA.
    pub underruns: u64,
    /// The bridge's INT_RAW and INT_ENA.
    int_raw: u32,
    int_ena: u32,
}

impl Default for Dsi {
    fn default() -> Self {
        Self::new()
    }
}

impl Dsi {
    pub fn new() -> Self {
        Self {
            host: RegFile::default(),
            bridge: bridge_resets(),
            phy: [0; 256],
            phy_address: 0,
            pll_m: [0; 2],
            payload: VecDeque::new(),
            answer: VecDeque::new(),
            device: None,
            log: None,
            packets: 0,
            dpi_hz: 0,
            phy_ref_hz: 0,
            video: None,
            frame: None,
            frames: 0,
            underruns: 0,
            int_raw: 0,
            int_ena: 0,
        }
    }

    /// The host, the bridge and the D-PHY back to their reset state; the
    /// device, the clocks and the counts stay.
    pub fn reset(&mut self) {
        self.host = RegFile::default();
        self.reset_bridge();
        self.phy = [0; 256];
        self.phy_address = 0;
        self.pll_m = [0; 2];
        self.payload.clear();
        self.answer.clear();
    }

    /// The bridge back to its reset state: the stream stops.
    pub fn reset_bridge(&mut self) {
        self.bridge = bridge_resets();
        self.video = None;
        self.int_raw = 0;
        self.int_ena = 0;
    }

    /// Puts `device` on the link.
    pub fn attach(&mut self, device: Box<dyn DsiDevice>) {
        self.device = Some(device);
    }

    /// The DPI clock and the D-PHY PLL's reference clock, Hz (0 when
    /// gated); the DPI clock applies to the next stream.
    pub fn set_clocks(&mut self, dpi_hz: u64, phy_ref_hz: u64) {
        self.dpi_hz = dpi_hz;
        self.phy_ref_hz = phy_ref_hz;
    }

    /// The last frame sent since the last call.
    pub fn take_frame(&mut self) -> Option<Frame> {
        self.frame.take()
    }

    /// Whether the bridge streams.
    pub fn streaming(&self) -> bool {
        self.video.is_some()
    }

    /// The stream's frames a second.
    pub fn frame_rate(&self) -> Option<f64> {
        self.video.map(|v| PS_PER_S as f64 / v.period as f64)
    }

    /// The lane bit rate the D-PHY's PLL gives, bits a second.
    pub fn lane_bit_rate(&self) -> Option<u64> {
        let n = u64::from(self.phy[usize::from(PLL_N)]) + 1;
        let m = (u64::from(self.pll_m[0] & 0x1F) | (u64::from(self.pll_m[1] & 0xF) << 5)) + 1;
        (self.pll_m != [0; 2] && self.phy_ref_hz != 0).then(|| self.phy_ref_hz * m / n)
    }

    /// The data lanes PHY_IF_CFG sets.
    pub fn lanes(&self) -> u32 {
        (self.host.get(0xA4) & 3) + 1
    }

    /// A D-PHY register.
    pub fn phy_register(&self, address: u8) -> u8 {
        self.phy[usize::from(address)]
    }

    fn phy_up(&self) -> bool {
        self.host.get(PHY_RSTZ) & 3 == 3
    }

    pub fn irq(&self) -> bool {
        self.int_raw & self.int_ena != 0
    }

    /// When the stream does something next.
    pub fn next_event(&self) -> Option<u64> {
        self.video.map(|v| v.next_vsync.min(v.next_end))
    }

    /// The active lines of the frame the DMA's current block is for: when
    /// their fetch starts, and when the last of them has been fetched.
    pub fn next_fetch(&self) -> Option<(u64, u64)> {
        self.video
            .map(|v| (v.next_end.saturating_sub(v.active), v.next_end))
    }

    /// The stream's next event at or before `now`, the earlier first.
    pub fn due(&mut self, now: u64) -> Option<VideoEvent> {
        let v = self.video.as_mut()?;
        // a stream left behind by more than two frames catches up
        if v.next_end.saturating_add(2 * v.period) < now {
            let skipped = (now - v.next_end) / v.period - 1;
            v.next_end += skipped * v.period;
            v.next_vsync += skipped * v.period;
        }
        if v.next_vsync <= now && v.next_vsync <= v.next_end {
            Some(VideoEvent::Vsync)
        } else if v.next_end <= now {
            Some(VideoEvent::FrameEnd(v.next_end))
        } else {
            None
        }
    }

    /// A frame starts: the vertical sync.
    pub fn vsync(&mut self) {
        if let Some(v) = self.video.as_mut() {
            v.next_vsync += v.period;
            self.int_raw |= INT_VSYNC;
        }
    }

    /// A frame's last active line has been fetched at `time`; `data` the
    /// block the DMA gave, if any.
    pub fn frame_end(&mut self, time: u64, data: Option<Vec<u8>>) {
        let Some(v) = self.video.as_mut() else {
            return;
        };
        v.next_end += v.period;
        let v = *v;
        let Some(mut data) = data else {
            self.underruns += 1;
            self.int_raw |= INT_UNDERRUN;
            return;
        };
        if self.host.get(PWR_UP) & 1 == 0 || self.host.get(MODE_CFG) & 1 != 0 {
            return;
        }
        let bytes = v.format.bytes_per_pixel().unwrap_or(0) * (v.width * v.height) as usize;
        if bytes > 0 {
            data.resize(bytes, 0);
        }
        self.frames += 1;
        self.frame = Some(Frame {
            number: self.frames,
            time,
            width: v.width,
            height: v.height,
            format: v.format,
            link_format: v.link_format,
            virtual_channel: (self.host.get(DPI_VCID) & 3) as u8,
            data,
        });
    }

    /// The bridge's configuration taken at `now`: the stream starts, goes
    /// on with the new timing, or stops.
    fn update_config(&mut self, now: u64) {
        let on = self.bridge.get(EN) & DSI_EN != 0
            && self.bridge.get(DPI_MISC_CONFIG) & DPI_EN != 0
            && self.dpi_hz != 0;
        if !on {
            self.video = None;
            return;
        }
        let h0 = self.bridge.get(DPI_H_CFG0);
        let v0 = self.bridge.get(DPI_V_CFG0);
        let v1 = self.bridge.get(DPI_V_CFG1);
        let htotal = u64::from(h0 & 0xFFF);
        let vtotal = u64::from(v0 & 0xFFF);
        if htotal == 0 || vtotal == 0 {
            self.video = None;
            return;
        }
        let line = (u128::from(htotal) * u128::from(PS_PER_S) / u128::from(self.dpi_hz)) as u64;
        let height = (v0 >> 16) & 0xFFF;
        let before = u64::from((v1 >> 16) & 0xFFF) + u64::from(v1 & 0xFFF);
        let fetch = ((before + u64::from(height)) * line).clamp(1, vtotal * line);
        let pixel_type = self.bridge.get(PIXEL_TYPE);
        let (next_vsync, next_end) = match self.video {
            // a stream under way keeps its frames' times
            Some(v) => (v.next_vsync, v.next_end),
            None => (now, now + fetch),
        };
        self.video = Some(Video {
            period: vtotal * line,
            active: u64::from(height) * line,
            width: (h0 >> 16) & 0xFFF,
            height,
            format: PixelFormat::from_type(pixel_type),
            link_format: PixelFormat::from_type(pixel_type >> 7),
            next_vsync,
            next_end,
        });
    }

    /// DSI_HOST.
    pub fn host_read(&mut self, offset: u32) -> u32 {
        match offset {
            GEN_PLD_DATA => {
                let mut word = [0; 4];
                for b in &mut word {
                    *b = self.answer.pop_front().unwrap_or(0);
                }
                u32::from_le_bytes(word)
            }
            CMD_PKT_STATUS => {
                let mut status = GEN_CMD_EMPTY | GEN_BUFF_CMD_EMPTY | GEN_BUFF_PLD_EMPTY;
                if self.payload.is_empty() {
                    status |= GEN_PLD_W_EMPTY;
                }
                if self.answer.is_empty() {
                    status |= GEN_PLD_R_EMPTY;
                }
                status
            }
            PHY_STATUS => {
                if self.phy_up() {
                    PHY_UP
                } else {
                    0
                }
            }
            PHY_TST_CTRL1 => {
                (self.host.get(offset) & !0xFF00)
                    | (u32::from(self.phy[usize::from(self.phy_address)]) << 8)
            }
            o => self.host.get(o),
        }
    }

    pub fn host_write(&mut self, offset: u32, value: u32) {
        match offset {
            GEN_HDR => {
                self.host.set(offset, value);
                self.send(value);
            }
            GEN_PLD_DATA => self.payload.extend(value.to_le_bytes()),
            PHY_TST_CTRL0 => {
                let old = self.host.get(offset);
                self.host.set(offset, value);
                let test = self.host.get(PHY_TST_CTRL1);
                let din = test as u8;
                if value & TESTCLR != 0 {
                    self.phy = [0; 256];
                    self.pll_m = [0; 2];
                } else if old & TESTCLK != 0 && value & TESTCLK == 0 && test & TESTEN != 0 {
                    self.phy_address = din;
                } else if old & TESTCLK == 0 && value & TESTCLK != 0 && test & TESTEN == 0 {
                    self.phy[usize::from(self.phy_address)] = din;
                    if self.phy_address == PLL_M {
                        self.pll_m[usize::from(din >> 7)] = din & 0x7F;
                    }
                }
            }
            CMD_PKT_STATUS | PHY_STATUS => {}
            o => self.host.set(o, value),
        }
    }

    /// Sends the packet GEN_HDR's `header` describes.
    fn send(&mut self, header: u32) {
        let dt = (header & 0x3F) as u8;
        let virtual_channel = ((header >> 6) & 3) as u8;
        let (b0, b1) = ((header >> 8) as u8, (header >> 16) as u8);
        let data = if data_type::is_long(dt) {
            // the payload FIFO gives whole words: the bytes of the last
            // word beyond the packet go with it
            let count = usize::from(u16::from_le_bytes([b0, b1]));
            let words = count.div_ceil(4) * 4;
            let mut data: Vec<u8> = self
                .payload
                .drain(..words.min(self.payload.len()))
                .collect();
            data.resize(count, 0);
            data
        } else {
            vec![b0, b1]
        };
        let packet = DsiPacket {
            virtual_channel,
            data_type: dt,
            data,
        };
        self.packets += 1;
        if let Some(log) = self.log.as_mut() {
            log.push(DsiEvent::Packet(packet.clone()));
        }
        let Some(device) = self.device.as_mut() else {
            return;
        };
        if packet.is_read() {
            let answer = device.read(&packet);
            if let Some(log) = self.log.as_mut()
                && !answer.is_empty()
            {
                log.push(DsiEvent::Answer(answer.clone()));
            }
            self.answer.extend(answer);
        } else {
            device.write(&packet);
        }
    }

    /// DSI_BRIDGE.
    pub fn bridge_read(&self, offset: u32) -> u32 {
        match offset {
            INT_RAW => self.int_raw,
            INT_ENA => self.int_ena,
            INT_ST => self.int_raw & self.int_ena,
            DPI_CONFIG_UPDATE | INT_CLR => 0,
            o => self.bridge.get(o),
        }
    }

    pub fn bridge_write(&mut self, offset: u32, value: u32, now: u64) {
        match offset {
            EN => {
                if value & DSI_BRIG_RST != 0 {
                    self.reset_bridge();
                    self.bridge.set(EN, value);
                    return;
                }
                self.bridge.set(EN, value);
                if value & DSI_EN == 0 {
                    self.video = None;
                }
            }
            DPI_CONFIG_UPDATE => {
                if value & 1 != 0 {
                    self.update_config(now);
                }
            }
            INT_CLR => self.int_raw &= !value,
            INT_ENA => self.int_ena = value,
            INT_RAW | INT_ST => {}
            o => self.bridge.set(o, value),
        }
    }
}

/// The state of a [`Panel`], shared with the board.
#[derive(Debug, Clone, Default)]
pub struct PanelState {
    /// In sleep mode (the state after a reset, until SLEEP_OUT).
    pub sleeping: bool,
    pub display_on: bool,
    /// The pixel format SET_PIXEL_FORMAT set.
    pub pixel_format: u8,
    /// The DCS commands taken (command, parameters), the last 256.
    pub commands: VecDeque<(u8, Vec<u8>)>,
}

/// A panel controller as most DSI panels have one: it takes the DCS
/// commands (SOFT_RESET 0x01, SLEEP_IN 0x10, SLEEP_OUT 0x11, DISPLAY_OFF
/// 0x28, DISPLAY_ON 0x29, SET_PIXEL_FORMAT 0x3A) and answers the DCS reads
/// GET_POWER_MODE (0x0A: booster on and sleep out when awake, 0x80 and
/// 0x10, normal mode 0x08, display on 0x04), GET_PIXEL_FORMAT (0x0C),
/// READ_ID (0x04: its three ID bytes) and READ_ID1 to READ_ID3 (0xDA to
/// 0xDC), any other read with zeros; the answers are cut to the last
/// SET_MAXIMUM_RETURN_PACKET_SIZE, one byte until there is one. Generic
/// writes are taken and not looked at, generic reads answered with zeros.
pub struct Panel {
    state: Arc<Mutex<PanelState>>,
    id: [u8; 3],
    max_return: usize,
}

impl Default for Panel {
    fn default() -> Self {
        Self::new([0; 3])
    }
}

impl Panel {
    /// A panel with its three ID bytes, asleep.
    pub fn new(id: [u8; 3]) -> Self {
        Self {
            state: Arc::new(Mutex::new(PanelState {
                sleeping: true,
                ..PanelState::default()
            })),
            id,
            max_return: 1,
        }
    }

    /// The panel's state, shared with the device.
    pub fn state(&self) -> Arc<Mutex<PanelState>> {
        self.state.clone()
    }

    fn with<T>(&self, f: impl FnOnce(&mut PanelState) -> T) -> T {
        f(&mut self.state.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

impl DsiDevice for Panel {
    fn write(&mut self, packet: &DsiPacket) {
        if let Some(size) = packet.maximum_return_size() {
            self.max_return = size;
            return;
        }
        let Some((command, params)) = packet.dcs() else {
            return;
        };
        self.with(|s| {
            match command {
                0x01 => {
                    *s = PanelState {
                        sleeping: true,
                        commands: std::mem::take(&mut s.commands),
                        ..PanelState::default()
                    }
                }
                0x10 => s.sleeping = true,
                0x11 => s.sleeping = false,
                0x28 => s.display_on = false,
                0x29 => s.display_on = true,
                0x3A => s.pixel_format = params.first().copied().unwrap_or(0),
                _ => {}
            }
            if s.commands.len() == 256 {
                s.commands.pop_front();
            }
            s.commands.push_back((command, params.to_vec()));
        });
    }

    fn read(&mut self, packet: &DsiPacket) -> Vec<u8> {
        let mut answer = match packet.dcs() {
            Some((command, _)) => self.with(|s| match command {
                0x0A => {
                    let awake = if s.sleeping { 0 } else { 0x90 };
                    let on = if s.display_on { 0x04 } else { 0 };
                    vec![awake | 0x08 | on]
                }
                0x0C => vec![s.pixel_format],
                0x04 => self.id.to_vec(),
                0xDA..=0xDC => vec![self.id[usize::from(command - 0xDA)]],
                _ => vec![0],
            }),
            None => vec![0],
        };
        answer.resize(self.max_return.max(1), 0);
        answer
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The header of a packet.
    fn header(dt: u8, vc: u8, b0: u8, b1: u8) -> u32 {
        u32::from(dt) | (u32::from(vc) << 6) | (u32::from(b0) << 8) | (u32::from(b1) << 16)
    }

    fn with_panel() -> (Dsi, Arc<Mutex<PanelState>>) {
        let mut d = Dsi::new();
        let panel = Panel::new([0x11, 0x22, 0x33]);
        let state = panel.state();
        d.attach(Box::new(panel));
        d.log = Some(Vec::new());
        (d, state)
    }

    #[test]
    fn dcs_short_and_long_writes_reach_the_panel() {
        let (mut d, state) = with_panel();
        d.host_write(GEN_HDR, header(data_type::DCS_SHORT_WRITE_0, 0, 0x11, 0));
        d.host_write(GEN_HDR, header(data_type::DCS_SHORT_WRITE_1, 0, 0x3A, 0x55));
        // a long write: the command and four parameters in two words
        d.host_write(GEN_PLD_DATA, u32::from_le_bytes([0x2A, 0x00, 0x00, 0x01]));
        assert_eq!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_W_EMPTY, 0);
        d.host_write(GEN_PLD_DATA, 0xDF);
        d.host_write(GEN_HDR, header(data_type::DCS_LONG_WRITE, 0, 5, 0));
        assert_ne!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_W_EMPTY, 0);
        d.host_write(GEN_HDR, header(data_type::DCS_SHORT_WRITE_0, 0, 0x29, 0));
        let s = state.lock().unwrap();
        assert!(!s.sleeping && s.display_on);
        assert_eq!(s.pixel_format, 0x55);
        let commands: Vec<_> = s.commands.iter().cloned().collect();
        assert_eq!(
            commands,
            vec![
                (0x11, vec![]),
                (0x3A, vec![0x55]),
                (0x2A, vec![0x00, 0x00, 0x01, 0xDF]),
                (0x29, vec![]),
            ]
        );
        let log = d.log.as_ref().unwrap();
        assert_eq!(log.len(), 4);
        assert_eq!(
            log[2],
            DsiEvent::Packet(DsiPacket {
                virtual_channel: 0,
                data_type: 0x39,
                data: vec![0x2A, 0x00, 0x00, 0x01, 0xDF],
            })
        );
    }

    #[test]
    fn a_dcs_read_is_answered_through_the_read_fifo() {
        let (mut d, _) = with_panel();
        assert_ne!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_R_EMPTY, 0);
        d.host_write(GEN_HDR, header(data_type::DCS_SHORT_WRITE_0, 0, 0x11, 0));
        d.host_write(
            GEN_HDR,
            header(data_type::SET_MAXIMUM_RETURN_PACKET_SIZE, 0, 3, 0),
        );
        d.host_write(GEN_HDR, header(data_type::DCS_READ, 0, 0x04, 0));
        assert_eq!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_R_EMPTY, 0);
        assert_eq!(d.host_read(GEN_PLD_DATA), 0x0033_2211);
        assert_ne!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_R_EMPTY, 0);
        d.host_write(
            GEN_HDR,
            header(data_type::SET_MAXIMUM_RETURN_PACKET_SIZE, 0, 1, 0),
        );
        d.host_write(GEN_HDR, header(data_type::DCS_READ, 0, 0x0A, 0));
        // awake, normal mode, display off
        assert_eq!(d.host_read(GEN_PLD_DATA), 0x98);
        assert_eq!(
            d.log.as_ref().unwrap().last(),
            Some(&DsiEvent::Answer(vec![0x98]))
        );
    }

    #[test]
    fn without_a_device_a_read_gets_no_answer() {
        let mut d = Dsi::new();
        d.host_write(GEN_HDR, header(data_type::DCS_READ, 0, 0x0A, 0));
        assert_ne!(d.host_read(CMD_PKT_STATUS) & GEN_PLD_R_EMPTY, 0);
        assert_eq!(d.packets, 1);
    }

    /// Writes D-PHY register `address` through the test interface.
    fn phy_write(d: &mut Dsi, address: u8, value: u8) {
        d.host_write(PHY_TST_CTRL0, 0);
        d.host_write(PHY_TST_CTRL1, TESTEN | u32::from(address));
        d.host_write(PHY_TST_CTRL0, TESTCLK);
        d.host_write(PHY_TST_CTRL0, 0);
        d.host_write(PHY_TST_CTRL1, u32::from(value));
        d.host_write(PHY_TST_CTRL0, TESTCLK);
        d.host_write(PHY_TST_CTRL0, 0);
    }

    #[test]
    fn the_phy_pll_gives_the_lane_bit_rate_and_locks_when_up() {
        let mut d = Dsi::new();
        d.set_clocks(0, 40_000_000);
        // 40 MHz / 2 × 25 = 500 Mb/s
        phy_write(&mut d, PLL_N, 1);
        // M - 1 = 24: its bits 4:0, then its bits 8:5 (0) with bit 7 set
        phy_write(&mut d, PLL_M, 24);
        phy_write(&mut d, PLL_M, 0x80);
        assert_eq!(d.phy_register(PLL_N), 1);
        assert_eq!(d.host_read(PHY_TST_CTRL1) >> 8 & 0xFF, 0x80);
        assert_eq!(d.lane_bit_rate(), Some(500_000_000));
        assert_eq!(d.host_read(PHY_STATUS), 0);
        d.host_write(PHY_RSTZ, 0xF);
        assert_eq!(d.host_read(PHY_STATUS) & 0x95, 0x95);
    }

    /// A bridge streaming 4 x 2 pixels, a line of 10 pixel clocks, a frame
    /// of 6 lines (vsync 1, back porch 1, 2 active, 2 front porch) at
    /// 1 MHz: frames of 60 us, the active lines fetched 40 us in.
    fn streaming() -> Dsi {
        let mut d = Dsi::new();
        d.set_clocks(1_000_000, 40_000_000);
        d.host_write(PWR_UP, 1);
        d.bridge_write(DPI_H_CFG0, (4 << 16) | 10, 0);
        d.bridge_write(DPI_V_CFG0, (2 << 16) | 6, 0);
        d.bridge_write(DPI_V_CFG1, (1 << 16) | 1, 0);
        // RGB565 in, RGB888 on the link
        d.bridge_write(PIXEL_TYPE, 2, 0);
        d.bridge_write(EN, DSI_EN, 0);
        d.bridge_write(DPI_MISC_CONFIG, DPI_EN, 0);
        d.bridge_write(INT_ENA, INT_VSYNC, 0);
        d.bridge_write(DPI_CONFIG_UPDATE, 1, 1_000);
        d
    }

    const US: u64 = 1_000_000;

    #[test]
    fn the_stream_raises_vsync_and_sends_frames_at_its_rate() {
        let mut d = streaming();
        assert!(d.streaming());
        assert!((d.frame_rate().unwrap() - 1e6 / 60.0).abs() < 1e-6);
        assert_eq!(d.due(999), None);
        assert_eq!(d.due(1_000), Some(VideoEvent::Vsync));
        d.vsync();
        assert!(d.irq());
        d.bridge_write(INT_CLR, INT_VSYNC, 0);
        assert!(!d.irq());
        assert_eq!(d.next_event(), Some(1_000 + 40 * US));
        let end = 1_000 + 40 * US;
        assert_eq!(d.due(end), Some(VideoEvent::FrameEnd(end)));
        let pixels: Vec<u8> = [0xF800u16, 0x07E0, 0x001F, 0xFFFF, 0, 0, 0, 0x8410]
            .iter()
            .flat_map(|p| p.to_le_bytes())
            .collect();
        d.frame_end(end, Some(pixels));
        let f = d.take_frame().unwrap();
        assert_eq!((f.number, f.width, f.height), (1, 4, 2));
        assert_eq!(f.format, PixelFormat::Rgb565);
        let rgba = f.rgba().unwrap();
        assert_eq!(
            &rgba[..16],
            &[
                255, 0, 0, 255, 0, 255, 0, 255, 0, 0, 255, 255, 255, 255, 255, 255
            ]
        );
        assert_eq!(f.pixel(3, 1), Some([0x84, 0x82, 0x84]));
        assert!(d.take_frame().is_none());
        assert_eq!(d.next_event(), Some(1_000 + 60 * US));
        // no block: an underrun
        d.vsync();
        d.frame_end(end + 60 * US, None);
        assert_eq!((d.frames, d.underruns), (1, 1));
        assert_ne!(d.bridge_read(INT_RAW) & INT_UNDERRUN, 0);
    }

    #[test]
    fn the_bridge_reset_stops_the_stream() {
        let mut d = streaming();
        d.bridge_write(EN, DSI_EN | DSI_BRIG_RST, 0);
        assert!(!d.streaming());
        assert_eq!(d.bridge_read(DPI_H_CFG0), 0x0280_0320);
    }

    #[test]
    fn rgb888_frames_keep_what_the_link_carries() {
        let f = Frame {
            number: 1,
            time: 0,
            width: 1,
            height: 1,
            format: PixelFormat::Rgb888,
            link_format: PixelFormat::Rgb565,
            virtual_channel: 0,
            // blue, green, red
            data: vec![0x0F, 0x87, 0xFF],
        };
        // red 0xFF, green 0x87 to 6 bits, blue 0x0F to 5 bits
        assert_eq!(f.pixel(0, 0), Some([0xFF, 0x86, 0x08]));
    }
}

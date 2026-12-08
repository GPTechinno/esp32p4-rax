//! The clocks: HP_SYS_CLKRST (0x500E_6000), whose dividers give the CPU,
//! memory, system and APB clocks, whose selections give the timer groups',
//! the I2C controllers' and the MIPI DSI's clocks, whose HP_RST_EN0 holds
//! the DMA controller DW_GDMA, the DSI bridge and the PSRAM's controllers in
//! reset and whose HP_RST_EN1 holds the I2C controllers; LP_AON_CLKRST
//! (0x5011_1000), whose HP_SDMMC_EMAC_RST_CTRL holds the EMAC in reset,
//! whose HP_USB_CLKRST_CTRL1 the full-speed USB OTG controller, whose
//! HP_CLK_CTRL picks the root of the high-power clocks and whose RESET_CAUSE
//! tells why the chip started;
//! and the analog I2C master (LP_I2C_ANA_MST, 0x5012_4000), through which
//! the firmware sets the PLLs up: its transfers end at once, and the
//! registers of the analog blocks behind it keep what is written.
//!
//! The crystal runs at 40 MHz, RC_FAST at 20 MHz. The CPU PLL (CPLL) runs at
//! the crystal times its feedback divider (block 0x67, register 3) over its
//! reference divider plus one (register 2, bits 3:0); 400 MHz while the
//! divider is zero. The PLL calibrations end at once. Only the frequencies
//! are modelled; the clock gates and resets keep what is written.

use std::collections::HashMap;

use super::regfile::RegFile;

pub const XTAL_HZ: u64 = 40_000_000;
pub const RC_FAST_HZ: u64 = 20_000_000;
pub const PLL_F80M_HZ: u64 = 80_000_000;
pub const SPLL_HZ: u64 = 480_000_000;
pub const RC_SLOW_HZ: u64 = 136_000;
pub const XTAL32K_HZ: u64 = 32_768;
/// The CPU PLL before the firmware sets it.
const CPLL_DEFAULT_HZ: u64 = 400_000_000;

// HP_SYS_CLKRST
const ROOT_CLK_CTRL0: u32 = 0x04;
const ROOT_CLK_CTRL1: u32 = 0x08;
const ROOT_CLK_CTRL2: u32 = 0x0C;
const SOC_CLK_CTRL0: u32 = 0x14;
const PERI_CLK_CTRL10: u32 = 0x40;
const PERI_CLK_CTRL11: u32 = 0x44;
const PERI_CLK_CTRL20: u32 = 0x94;
const PERI_CLK_CTRL21: u32 = 0x98;
const ANA_PLL_CTRL0: u32 = 0xBC;
const PERI_CLK_CTRL03: u32 = 0x3C;
const HP_RST_EN0: u32 = 0xC0;
const HP_RST_EN1: u32 = 0xC4;
/// HP_RST_EN1's RST_EN_I2C0 and RST_EN_I2C1.
const RST_EN_I2C: [u32; 2] = [1 << 22, 1 << 21];
/// HP_RST_EN0's RST_EN_GDMA (the DW_GDMA), RST_EN_DUAL_MSPI_AXI and
/// RST_EN_DUAL_MSPI_APB (the PSRAM's controllers), RST_EN_DSI_BRG.
pub const RST_EN_GDMA: u32 = 1 << 21;
pub const RST_EN_DUAL_MSPI: u32 = (1 << 23) | (1 << 25);
pub const RST_EN_DSI_BRG: u32 = 1 << 26;
/// ROOT_CLK_CTRL0's SOC_CLK_DIV_UPDATE, which clears once the new dividers
/// apply.
const SOC_CLK_DIV_UPDATE: u32 = 1 << 4;
/// ANA_PLL_CTRL0's CAL_END bits: PLLA, the CPU PLL, the SDIO PLL, the
/// system PLL and the MSPI PLL.
const CAL_END: u32 = 0x155;

// LP_AON_CLKRST
const RESET_CAUSE: u32 = 0x10;
const HP_CLK_CTRL: u32 = 0x40;
const HP_USB_CLKRST_CTRL1: u32 = 0x48;
/// HP_USB_CLKRST_CTRL1's RST_EN_USB_OTG11: the full-speed OTG in reset.
const RST_EN_USB_OTG11: u32 = 1 << 3;
const HP_SDMMC_EMAC_RST_CTRL: u32 = 0x4C;
/// HP_SDMMC_EMAC_RST_CTRL's RST_EN_EMAC, and FORCE_NORST_EMAC which
/// overrides it.
const RST_EN_EMAC: u32 = 1 << 30;
const FORCE_NORST_EMAC: u32 = 1 << 31;
/// RESET_CAUSE: a power-on reset (1) for the LP core (bits 5:0), the first
/// HP core (12:7) and the second (19:14).
const POWER_ON: u32 = 1 | (1 << 7) | (1 << 14);

// LP_I2C_ANA_MST
const I2C0_CTRL: u32 = 0x00;
const I2C1_CTRL: u32 = 0x04;
const I2C_BUSY: u32 = 1 << 25;
const I2C_WRITE: u32 = 1 << 24;

/// The CPU PLL's analog block and its registers.
const CPLL_BLOCK: u8 = 0x67;
const CPLL_REF_DIV: u8 = 2;
const CPLL_DIV: u8 = 3;
/// The MSPI PLL's (MPLL) analog block and its divider register: DIV (7:3),
/// REF_DIV (2:0).
const MPLL_BLOCK: u8 = 0x63;
const MPLL_DIV: u8 = 2;

/// The frequencies the clock tree gives, Hz.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Freqs {
    pub cpu: u64,
    pub mem: u64,
    pub sys: u64,
    pub apb: u64,
    /// The sources of the timer groups' timers (group, timer), before their
    /// prescalers.
    pub timg: [[u64; 2]; 2],
    /// The clock the timer groups' RTC calibration measures.
    pub calibration: u64,
    /// The I2C controllers' clocks.
    pub i2c: [u64; 2],
    /// The MIPI DSI's pixel clock (DPI) and the reference of its D-PHY's
    /// PLL, 0 while gated.
    pub dsi_dpi: u64,
    pub dsi_phy_ref: u64,
}

impl Freqs {
    /// One period of `hz`, picoseconds.
    pub fn period(hz: u64) -> u64 {
        super::PS_PER_S / hz.max(1)
    }
}

pub struct Clocks {
    hp: RegFile,
    aon: RegFile,
    ana: RegFile,
    /// The analog blocks' registers: (block, register) to value.
    regi2c: HashMap<(u8, u8), u8>,
}

impl Default for Clocks {
    fn default() -> Self {
        Self::new()
    }
}

fn hp_resets() -> RegFile {
    RegFile::with(&[
        // the CLIC, CPU, TCM and L1 cache clocks of the first core on
        (SOC_CLK_CTRL0, 0xAF),
        // the second core held in reset
        (HP_RST_EN0, 1 << 8),
    ])
}

fn aon_resets() -> RegFile {
    RegFile::with(&[(HP_CLK_CTRL, 0x1FFF_FFFC), (RESET_CAUSE, POWER_ON)])
}

impl Clocks {
    pub fn new() -> Self {
        Self {
            hp: hp_resets(),
            aon: aon_resets(),
            ana: RegFile::default(),
            regi2c: HashMap::new(),
        }
    }

    pub fn reset(&mut self) {
        self.hp = hp_resets();
        self.aon = aon_resets();
        self.ana = RegFile::default();
    }

    /// An analog block's register, 0 until written.
    fn regi2c(&self, block: u8, reg: u8) -> u64 {
        u64::from(self.regi2c.get(&(block, reg)).copied().unwrap_or(0))
    }

    /// The CPU PLL, Hz.
    pub fn cpll(&self) -> u64 {
        let div = self.regi2c(CPLL_BLOCK, CPLL_DIV);
        let ref_div = self.regi2c(CPLL_BLOCK, CPLL_REF_DIV) & 0xF;
        if div == 0 {
            CPLL_DEFAULT_HZ
        } else {
            XTAL_HZ * div / (ref_div + 1)
        }
    }

    /// The MSPI PLL, Hz: the crystal times DIV + 1 over REF_DIV + 1.
    pub fn mpll(&self) -> u64 {
        let v = self.regi2c(MPLL_BLOCK, MPLL_DIV);
        XTAL_HZ * ((v >> 3) + 1) / ((v & 7) + 1)
    }

    pub fn freqs(&self) -> Freqs {
        // HP_ROOT_CLK_SRC_SEL (1:0): 0 the crystal, 1 the CPU PLL, 2 RC_FAST
        let root = match self.aon.get(HP_CLK_CTRL) & 3 {
            1 => self.cpll(),
            2 => RC_FAST_HZ,
            _ => XTAL_HZ,
        };
        let field = |reg: u32, shift: u32| u64::from((self.hp.get(reg) >> shift) & 0xFF) + 1;
        // CPU_CLK_DIV_NUM (12:5); MEM_CLK_DIV_NUM (7:0) and SYS_CLK_DIV_NUM
        // (31:24) of ROOT_CLK_CTRL1; APB_CLK_DIV_NUM (23:16) of ROOT_CLK_CTRL2
        let cpu = root / field(ROOT_CLK_CTRL0, 5);
        let mem = cpu / field(ROOT_CLK_CTRL1, 0);
        let sys = mem / field(ROOT_CLK_CTRL1, 24);
        let apb = sys / field(ROOT_CLK_CTRL2, 16);
        // the timers' source selections: 0 the crystal, 1 RC_FAST, 2 PLL_F80M
        let source = |reg: u32, shift: u32| match (self.hp.get(reg) >> shift) & 3 {
            1 => RC_FAST_HZ,
            2 => PLL_F80M_HZ,
            _ => XTAL_HZ,
        };
        // the calibration's clock, TIMERGRP0_TGRT_CLK_SRC_SEL (3:0): 0 the
        // MSPI PLL, 1 the system PLL, 2 the CPU PLL, 7 RC_FAST,
        // 10 the 32 kHz crystal, RC_SLOW for the other values; its divider
        // is not applied
        let calibration = match self.hp.get(PERI_CLK_CTRL21) & 0xF {
            0 => self.mpll(),
            1 => SPLL_HZ,
            2 => self.cpll(),
            7 => RC_FAST_HZ,
            10 => XTAL32K_HZ,
            _ => RC_SLOW_HZ,
        };
        // the I2C controllers' clocks: I2C0_CLK_SRC_SEL (bit 0 of PERI_CLK_CTRL10)
        // and I2C1_CLK_SRC_SEL (26), 0 the crystal, 1 RC_FAST; divided by
        // I2C0_CLK_DIV_NUM (9:2) and I2C1_CLK_DIV_NUM (7:0 of PERI_CLK_CTRL11)
        // plus one
        let ctrl10 = self.hp.get(PERI_CLK_CTRL10);
        let i2c_source = |bit: u32| {
            if ctrl10 >> bit & 1 != 0 {
                RC_FAST_HZ
            } else {
                XTAL_HZ
            }
        };
        let i2c = [
            i2c_source(0) / (u64::from((ctrl10 >> 2) & 0xFF) + 1),
            i2c_source(26) / (u64::from(self.hp.get(PERI_CLK_CTRL11) & 0xFF) + 1),
        ];
        // the MIPI DSI's clocks in PERI_CLK_CTRL03: the DPI clock's enable
        // (7), source (6:5: 0 the crystal, 1 PLL_F240M, 2 PLL_F160M) and
        // divider (15:8) plus one; the D-PHY PLL reference's enable (1),
        // source (18:16: 0 the crystal, 2 the CPU PLL, 3 the system PLL, 4
        // the MSPI PLL) and divider (26:19) plus one
        let ctrl03 = self.hp.get(PERI_CLK_CTRL03);
        let dsi_dpi = if ctrl03 & (1 << 7) == 0 {
            0
        } else {
            let source = match (ctrl03 >> 5) & 3 {
                0 => XTAL_HZ,
                1 => SPLL_HZ / 2,
                2 => SPLL_HZ / 3,
                _ => 0,
            };
            source / (u64::from((ctrl03 >> 8) & 0xFF) + 1)
        };
        let dsi_phy_ref = if ctrl03 & (1 << 1) == 0 {
            0
        } else {
            let source = match (ctrl03 >> 16) & 7 {
                0 => XTAL_HZ,
                2 => self.cpll(),
                3 => SPLL_HZ,
                4 => self.mpll(),
                _ => 0,
            };
            source / (u64::from((ctrl03 >> 19) & 0xFF) + 1)
        };
        Freqs {
            cpu,
            mem,
            sys,
            apb,
            timg: [
                [source(PERI_CLK_CTRL20, 22), source(PERI_CLK_CTRL20, 25)],
                [source(PERI_CLK_CTRL21, 20), source(PERI_CLK_CTRL21, 23)],
            ],
            calibration,
            i2c,
            dsi_dpi,
            dsi_phy_ref,
        }
    }

    /// Whether HP_RST_EN0 holds in reset what any of `bits` resets.
    pub fn hp_in_reset(&self, bits: u32) -> bool {
        self.hp.get(HP_RST_EN0) & bits != 0
    }

    /// Whether I2C controller `n` is held in reset.
    pub fn i2c_in_reset(&self, n: usize) -> bool {
        self.hp.get(HP_RST_EN1) & RST_EN_I2C[n] != 0
    }

    /// Whether the EMAC is held in reset.
    pub fn emac_in_reset(&self) -> bool {
        self.aon.get(HP_SDMMC_EMAC_RST_CTRL) & (RST_EN_EMAC | FORCE_NORST_EMAC) == RST_EN_EMAC
    }

    /// Whether the full-speed USB OTG controller is held in reset.
    pub fn usb_fs_in_reset(&self) -> bool {
        self.aon.get(HP_USB_CLKRST_CTRL1) & RST_EN_USB_OTG11 != 0
    }

    /// HP_SYS_CLKRST.
    pub fn hp_read(&self, offset: u32) -> u32 {
        match offset {
            ANA_PLL_CTRL0 => self.hp.get(offset) | CAL_END,
            o => self.hp.get(o),
        }
    }

    pub fn hp_write(&mut self, offset: u32, value: u32) {
        match offset {
            ROOT_CLK_CTRL0 => self.hp.set(offset, value & !SOC_CLK_DIV_UPDATE),
            o => self.hp.set(o, value),
        }
    }

    /// LP_AON_CLKRST.
    pub fn aon_read(&self, offset: u32) -> u32 {
        self.aon.get(offset)
    }

    pub fn aon_write(&mut self, offset: u32, value: u32) {
        match offset {
            RESET_CAUSE => {}
            o => self.aon.set(o, value),
        }
    }

    /// LP_I2C_ANA_MST.
    pub fn ana_read(&self, offset: u32) -> u32 {
        match offset {
            // never busy
            I2C0_CTRL | I2C1_CTRL => self.ana.get(offset) & !I2C_BUSY,
            o => self.ana.get(o),
        }
    }

    pub fn ana_write(&mut self, offset: u32, value: u32) {
        match offset {
            I2C0_CTRL | I2C1_CTRL => {
                // SLAVE_ID (7:0), ADDR (15:8), WR_CNTL (24: 1 writes DATA,
                // 23:16); a read leaves the register in DATA
                let block = (value & 0xFF) as u8;
                let reg = ((value >> 8) & 0xFF) as u8;
                let mut word = value & !(I2C_BUSY | I2C_WRITE);
                if value & I2C_WRITE != 0 {
                    self.regi2c
                        .insert((block, reg), ((value >> 16) & 0xFF) as u8);
                } else {
                    let data = self.regi2c.get(&(block, reg)).copied().unwrap_or(0);
                    word = (word & !0x00FF_0000) | (u32::from(data) << 16);
                }
                self.ana.set(offset, word);
            }
            o => self.ana.set(o, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_core_runs_on_the_crystal_at_reset_then_on_the_cpu_pll() {
        let mut clocks = Clocks::new();
        assert_eq!(clocks.freqs().cpu, 40_000_000);
        // the CPU PLL at 40 MHz × 10, the root on it, CPU / 1, memory / 2,
        // system / 1, APB / 2
        clocks.ana_write(I2C0_CTRL, 0x67 | (3 << 8) | I2C_WRITE | (10 << 16));
        clocks.aon_write(HP_CLK_CTRL, 0x1FFF_FFFC | 1);
        clocks.hp_write(ROOT_CLK_CTRL0, SOC_CLK_DIV_UPDATE);
        clocks.hp_write(ROOT_CLK_CTRL1, 1);
        clocks.hp_write(ROOT_CLK_CTRL2, 1 << 16);
        let f = clocks.freqs();
        assert_eq!(
            (f.cpu, f.mem, f.sys, f.apb),
            (400_000_000, 200_000_000, 200_000_000, 100_000_000)
        );
        assert_eq!(clocks.hp_read(ROOT_CLK_CTRL0) & SOC_CLK_DIV_UPDATE, 0);
    }

    #[test]
    fn analog_registers_read_back_what_was_written() {
        let mut clocks = Clocks::new();
        clocks.ana_write(0, 0x66 | (5 << 8) | I2C_WRITE | (0xAB << 16));
        clocks.ana_write(0, 0x66 | (5 << 8));
        assert_eq!((clocks.ana_read(0) >> 16) & 0xFF, 0xAB);
        assert_eq!(clocks.ana_read(0) & I2C_BUSY, 0);
    }

    #[test]
    fn the_i2c_clocks_follow_their_sources_and_dividers() {
        let mut clocks = Clocks::new();
        assert_eq!(clocks.freqs().i2c, [XTAL_HZ, XTAL_HZ]);
        // I2C0 on the crystal over 4, I2C1 on RC_FAST over 2
        clocks.hp_write(PERI_CLK_CTRL10, (3 << 2) | (1 << 26));
        clocks.hp_write(PERI_CLK_CTRL11, 1);
        assert_eq!(clocks.freqs().i2c, [10_000_000, 10_000_000]);
        clocks.hp_write(HP_RST_EN1, RST_EN_I2C[1]);
        assert!(!clocks.i2c_in_reset(0) && clocks.i2c_in_reset(1));
        clocks.aon_write(HP_SDMMC_EMAC_RST_CTRL, RST_EN_EMAC);
        assert!(clocks.emac_in_reset());
        clocks.aon_write(HP_SDMMC_EMAC_RST_CTRL, RST_EN_EMAC | FORCE_NORST_EMAC);
        assert!(!clocks.emac_in_reset());
        assert!(!clocks.usb_fs_in_reset());
        clocks.aon_write(HP_USB_CLKRST_CTRL1, RST_EN_USB_OTG11);
        assert!(clocks.usb_fs_in_reset());
    }
}

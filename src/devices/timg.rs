//! Timer groups (TIMG0 0x500C_2000, TIMG1 0x500C_3000): two 54-bit timers
//! with their alarms, the main watchdog (interrupt stages only) and the RTC
//! calibration.
//!
//! Each timer counts its source (HP_SYS_CLKRST's clock selection,
//! [`Freqs::timg`](super::clocks::Freqs::timg)) divided by its prescaler. A
//! stage of the watchdog that would reset the chip moves it to the next
//! stage instead. The RTC calibration counts the crystal's cycles during MAX
//! cycles of the clock HP_SYS_CLKRST selects for it
//! ([`Freqs::calibration`](super::clocks::Freqs::calibration)), at once.

use super::PS_PER_S;
use super::clocks::{RC_SLOW_HZ, XTAL_HZ};

/// The registers of timer 1 follow timer 0's at this offset.
const TIMER_STRIDE: u32 = 0x24;
const WDTCONFIG0: u32 = 0x48;
const WDTFEED: u32 = 0x60;
const WDTWPROTECT: u32 = 0x64;
const RTCCALICFG: u32 = 0x68;
const RTCCALICFG1: u32 = 0x6C;
const INT_ENA: u32 = 0x70;
const INT_RAW: u32 = 0x74;
const INT_ST: u32 = 0x78;
const INT_CLR: u32 = 0x7C;
const RTCCALICFG2: u32 = 0x80;
const DATE: u32 = 0xF8;
const REGCLK: u32 = 0xFC;

/// INT_RAW bits: timer 0, timer 1, the watchdog.
const INT_WDT: u32 = 1 << 2;
const INT_ALL: u32 = 7;

const WDT_KEY: u32 = 0x50D8_3AA1;
const MASK54: u64 = (1 << 54) - 1;

#[derive(Default)]
struct Timer {
    config: u32,
    /// Count at `base_time`.
    base_value: u64,
    base_time: u64,
    latched: u64,
    alarm: u64,
    load: u64,
    load_lo: u32,
    load_hi: u32,
    alarm_lo: u32,
    alarm_hi: u32,
    /// The source clock, Hz.
    source: u64,
}

impl Timer {
    fn new(now: u64) -> Self {
        Self {
            config: 0x6000_2000,
            base_time: now,
            source: XTAL_HZ,
            ..Self::default()
        }
    }

    fn enabled(&self) -> bool {
        self.config & (1 << 31) != 0
    }

    fn increase(&self) -> bool {
        self.config & (1 << 30) != 0
    }

    fn alarm_en(&self) -> bool {
        self.config & (1 << 10) != 0
    }

    fn rate(&self) -> u64 {
        let div = match (self.config >> 13) & 0xFFFF {
            0 => 65536,
            1 => 2,
            d => u64::from(d),
        };
        (self.source / div).max(1)
    }

    fn value(&self, now: u64) -> u64 {
        if !self.enabled() {
            return self.base_value;
        }
        let ticks = (u128::from(now - self.base_time) * u128::from(self.rate())
            / u128::from(PS_PER_S)) as u64;
        if self.increase() {
            (self.base_value + ticks) & MASK54
        } else {
            self.base_value.wrapping_sub(ticks) & MASK54
        }
    }

    fn rebase(&mut self, now: u64) {
        self.base_value = self.value(now);
        self.base_time = now;
    }

    /// Time the alarm fires, if armed.
    fn alarm_time(&self, now: u64) -> Option<u64> {
        if !self.enabled() || !self.alarm_en() {
            return None;
        }
        let rate = self.rate();
        let value = self.value(now);
        let ticks = if self.increase() {
            self.alarm.wrapping_sub(value) & MASK54
        } else {
            value.wrapping_sub(self.alarm) & MASK54
        };
        if ticks == 0 || ticks > (1 << 53) {
            return Some(now);
        }
        // the first time the count reaches the alarm
        let elapsed =
            (u128::from(now - self.base_time) * u128::from(rate) / u128::from(PS_PER_S)) as u64;
        let target = elapsed + ticks;
        Some(
            self.base_time
                + (u128::from(target) * u128::from(PS_PER_S)).div_ceil(u128::from(rate)) as u64,
        )
    }

    /// Advances to `now`: whether the alarm fired.
    fn update(&mut self, now: u64) -> bool {
        match self.alarm_time(now) {
            Some(t) if t <= now => {
                self.config &= !(1 << 10);
                if self.config & (1 << 29) != 0 {
                    self.base_value = self.load;
                    self.base_time = now;
                }
                true
            }
            _ => false,
        }
    }

    fn read(&self, off: u32) -> u32 {
        match off {
            0x00 => self.config,
            0x04 => self.latched as u32,
            0x08 => (self.latched >> 32) as u32,
            0x10 => self.alarm_lo,
            0x14 => self.alarm_hi,
            0x18 => self.load_lo,
            0x1C => self.load_hi,
            _ => 0,
        }
    }

    fn write(&mut self, off: u32, v: u32, now: u64) {
        match off {
            0x00 => {
                self.rebase(now);
                // DIVCNT_RST (12) acts once
                self.config = v & !(1 << 12);
            }
            0x0C => self.latched = self.value(now),
            0x10 => {
                self.alarm_lo = v;
                self.alarm = (self.alarm & !0xFFFF_FFFF) | u64::from(v);
            }
            0x14 => {
                self.alarm_hi = v & 0x3F_FFFF;
                self.alarm = (self.alarm & 0xFFFF_FFFF) | (u64::from(v & 0x3F_FFFF) << 32);
            }
            0x18 => {
                self.load_lo = v;
                self.load = (self.load & !0xFFFF_FFFF) | u64::from(v);
            }
            0x1C => {
                self.load_hi = v & 0x3F_FFFF;
                self.load = (self.load & 0xFFFF_FFFF) | (u64::from(v & 0x3F_FFFF) << 32);
            }
            0x20 => {
                self.base_value = self.load;
                self.base_time = now;
            }
            _ => {}
        }
    }
}

pub struct Timg {
    timers: [Timer; 2],
    int_ena: u32,
    int_raw: u32,
    wdt_config: [u32; 6],
    wdt_protect: u32,
    wdt_stage: usize,
    wdt_stage_start: u64,
    rtccali: u32,
    rtccali1: u32,
    rtccali2: u32,
    regclk: u32,
    /// The clock the calibration measures, Hz.
    calibrated: u64,
}

impl Default for Timg {
    fn default() -> Self {
        Self::new()
    }
}

impl Timg {
    pub fn new() -> Self {
        let mut t = Timg {
            timers: [Timer::new(0), Timer::new(0)],
            int_ena: 0,
            int_raw: 0,
            wdt_config: [0; 6],
            wdt_protect: WDT_KEY,
            wdt_stage: 0,
            wdt_stage_start: 0,
            // the cycling calibration of reset already done (RDY, 15)
            rtccali: 0x0001_1000 | (1 << 15),
            rtccali1: 0,
            rtccali2: 0xFFFF_FF98,
            regclk: 0,
            calibrated: RC_SLOW_HZ,
        };
        t.reset(0);
        t
    }

    pub fn reset(&mut self, now: u64) {
        self.timers = [Timer::new(now), Timer::new(now)];
        self.int_ena = 0;
        self.int_raw = 0;
        self.wdt_config = [
            0x0004_C000,
            0x0001_0000,
            0x018C_BA80,
            0x07FF_FFFF,
            0x000F_FFFF,
            0x000F_FFFF,
        ];
        self.wdt_protect = WDT_KEY;
        self.wdt_stage = 0;
        self.wdt_stage_start = now;
        self.regclk = 0;
    }

    /// New source clocks for the timers from `now` on, and the clock the
    /// calibration measures.
    pub fn set_sources(&mut self, sources: [u64; 2], calibrated: u64, now: u64) {
        for (t, source) in self.timers.iter_mut().zip(sources) {
            if source != t.source {
                t.rebase(now);
                t.source = source;
            }
        }
        self.calibrated = calibrated.max(1);
    }

    /// Interrupt source levels: timer 0, timer 1, the watchdog.
    pub fn irqs(&self) -> [bool; 3] {
        let st = self.int_raw & self.int_ena;
        [st & 1 != 0, st & 2 != 0, st & INT_WDT != 0]
    }

    fn wdt_enabled(&self) -> bool {
        self.wdt_config[0] & (1 << 31) != 0
    }

    fn wdt_rate(&self) -> u64 {
        // the watchdog's clock (the crystal) divided by its prescaler
        let prescale = u64::from(self.wdt_config[1] >> 16).max(1);
        (XTAL_HZ / prescale).max(1)
    }

    fn wdt_deadline(&self) -> Option<u64> {
        if !self.wdt_enabled() {
            return None;
        }
        let action = (self.wdt_config[0] >> (29 - 2 * self.wdt_stage as u32)) & 3;
        if action == 0 {
            return None;
        }
        let hold = u64::from(self.wdt_config[2 + self.wdt_stage]).max(1);
        Some(self.wdt_stage_start + hold * (PS_PER_S / self.wdt_rate()))
    }

    pub fn next_event(&self, now: u64) -> Option<u64> {
        self.timers
            .iter()
            .filter_map(|t| t.alarm_time(now))
            .chain(self.wdt_deadline())
            .min()
    }

    /// Advances to `now`.
    pub fn update(&mut self, now: u64) {
        for (i, t) in self.timers.iter_mut().enumerate() {
            if t.update(now) {
                self.int_raw |= 1 << i;
            }
        }
        if let Some(t) = self.wdt_deadline()
            && t <= now
        {
            let action = (self.wdt_config[0] >> (29 - 2 * self.wdt_stage as u32)) & 3;
            if action == 1 {
                self.int_raw |= INT_WDT;
            }
            self.wdt_stage = (self.wdt_stage + 1) % 4;
            self.wdt_stage_start = now;
        }
    }

    pub fn read(&self, off: u32) -> u32 {
        match off {
            o if o < WDTCONFIG0 => self.timers[(o / TIMER_STRIDE) as usize].read(o % TIMER_STRIDE),
            WDTCONFIG0..=0x5C => self.wdt_config[((off - WDTCONFIG0) / 4) as usize],
            WDTWPROTECT => self.wdt_protect,
            RTCCALICFG => self.rtccali,
            RTCCALICFG1 => self.rtccali1,
            RTCCALICFG2 => self.rtccali2,
            INT_ENA => self.int_ena,
            INT_RAW => self.int_raw,
            INT_ST => self.int_raw & self.int_ena,
            DATE => 0x0220_9142,
            REGCLK => self.regclk,
            _ => 0,
        }
    }

    pub fn write(&mut self, off: u32, v: u32, now: u64) {
        match off {
            o if o < WDTCONFIG0 => {
                self.timers[(o / TIMER_STRIDE) as usize].write(o % TIMER_STRIDE, v, now)
            }
            WDTCONFIG0 => {
                if self.wdt_protect == WDT_KEY {
                    let was = self.wdt_enabled();
                    // CONF_UPDATE_EN (22) acts once
                    self.wdt_config[0] = v & !(1 << 22);
                    if !was && self.wdt_enabled() {
                        self.wdt_stage = 0;
                        self.wdt_stage_start = now;
                    }
                }
            }
            0x4C..=0x5C => {
                if self.wdt_protect == WDT_KEY {
                    self.wdt_config[((off - WDTCONFIG0) / 4) as usize] = v;
                }
            }
            WDTFEED => {
                self.wdt_stage = 0;
                self.wdt_stage_start = now;
            }
            WDTWPROTECT => self.wdt_protect = v,
            RTCCALICFG => {
                let mut v = v & !(1 << 15);
                if v & ((1 << 31) | (1 << 12)) != 0 {
                    // MAX (30:16) cycles of the calibrated clock counted in
                    // crystal cycles, the result in RTCCALICFG1 (31:7)
                    let max = u64::from((v >> 16) & 0x7FFF);
                    self.rtccali1 = ((XTAL_HZ * max / self.calibrated) << 7) as u32;
                    v |= 1 << 15;
                    self.rtccali2 &= !1;
                }
                self.rtccali = v;
            }
            RTCCALICFG2 => {
                // TIMEOUT when the threshold (crystal cycles) is below what
                // counting MAX cycles of the calibrated clock takes, or as much
                let thres = u64::from(v >> 7);
                let max = u64::from((self.rtccali >> 16) & 0x7FFF);
                let timeout = thres <= max * XTAL_HZ / self.calibrated;
                self.rtccali2 = (v & !1) | u32::from(timeout);
            }
            INT_ENA => self.int_ena = v & INT_ALL,
            INT_CLR => self.int_raw &= !(v & INT_ALL),
            REGCLK => self.regclk = v,
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const US: u64 = 1_000_000;

    #[test]
    fn the_alarm_fires_when_the_count_reaches_it() {
        let mut t = Timg::new();
        // timer 1 enabled, counting up, prescaler 40 (1 MHz from the
        // crystal), alarm
        let base = TIMER_STRIDE;
        t.write(base, (1 << 31) | (1 << 30) | (40 << 13), 0);
        t.write(base + 0x10, 100, 0);
        t.write(base + 0x14, 0, 0);
        t.write(base, (1 << 31) | (1 << 30) | (40 << 13) | (1 << 10), 0);
        t.write(INT_ENA, 2, 0);
        assert_eq!(t.next_event(0), Some(100 * US));
        t.update(100 * US);
        assert_eq!(t.irqs(), [false, true, false]);
        t.write(base + 0x0C, 0, 150 * US);
        assert_eq!(t.read(base + 0x04), 150);
    }

    #[test]
    fn the_watchdog_needs_its_key() {
        let mut t = Timg::new();
        t.write(WDTWPROTECT, 0, 0);
        t.write(WDTCONFIG0, 0, 0);
        assert_ne!(t.read(WDTCONFIG0), 0);
        t.write(WDTWPROTECT, WDT_KEY, 0);
        t.write(WDTCONFIG0, 0, 0);
        assert_eq!(t.read(WDTCONFIG0), 0);
    }
}

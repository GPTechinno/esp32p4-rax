//! A test firmware for the ESP32-P4: esp-hal brings the clocks up, esp-rtos runs embassy on
//! SYSTIMER's first alarm, the main task logs a counter every second and a second task logs a
//! heartbeat every 2.5 s with π from a series computed in single-precision floats, both through
//! defmt on UART0 (or, with the `log-usb` feature, on the USB Serial/JTAG port).
//!
//! At start it tests I2C1 (SDA on GPIO11, SCL on GPIO9, 100 kHz): two registers written at 0x50
//! and read back, then a read at 0x51, where no device should answer. With the `net` feature it
//! also brings Ethernet up (RMII, the PHY at MDIO address 1, its reset on GPIO52), takes an
//! address by DHCP, resolves `TEST_DNS_HOST` (example.com by default) and exchanges a line with
//! a TCP service on the gateway's port `TEST_TCP_PORT` (7777 by default), which should echo it.

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::Async;
use esp_hal::clock::CpuClock;
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::time::Rate;
use esp_hal::timer::systimer::SystemTimer;
use esp_println as _;

esp_bootloader_esp_idf::esp_app_desc!();

/// The terms of the series each heartbeat sums.
const TERMS: u32 = 200_000;

/// The I2C device the test expects, and an address with none.
const I2C_DEVICE: u8 = 0x50;
const I2C_ABSENT: u8 = 0x51;

/// π from the Leibniz series, summed in `f32` from the smallest term up.
fn pi(terms: u32) -> f32 {
    let mut sum = 0.0f32;
    for k in (0..terms).rev() {
        let term = 1.0 / (2 * k + 1) as f32;
        sum += if k % 2 == 0 { term } else { -term };
    }
    4.0 * sum
}

#[embassy_executor::task]
async fn heartbeat() {
    let mut beats = 0u32;
    loop {
        Timer::after(Duration::from_millis(2500)).await;
        beats += 1;
        let start = Instant::now();
        let pi = pi(TERMS);
        let took = Instant::now() - start;
        info!(
            "heartbeat {} at {} ms: pi ~ {} ({} terms in {} us)",
            beats,
            start.as_millis(),
            pi,
            TERMS,
            took.as_micros()
        );
    }
}

/// Writes two registers of the device at [`I2C_DEVICE`], reads them back, then reads at
/// [`I2C_ABSENT`].
async fn i2c_test(i2c: &mut I2c<'_, Async>) {
    match i2c.write_async(I2C_DEVICE, &[0x10, 0xAB, 0xCD]).await {
        Ok(()) => info!("I2C: wrote ab cd at {=u8:#04x} register 0x10", I2C_DEVICE),
        Err(e) => warn!("I2C: write at {=u8:#04x}: {}", I2C_DEVICE, e),
    }
    let mut back = [0; 2];
    match i2c.write_read_async(I2C_DEVICE, &[0x10], &mut back).await {
        Ok(()) if back == [0xAB, 0xCD] => info!("I2C: read back {=[u8]:02x}: ok", back),
        Ok(()) => warn!("I2C: read back {=[u8]:02x}, not ab cd", back),
        Err(e) => warn!("I2C: read at {=u8:#04x}: {}", I2C_DEVICE, e),
    }
    let mut byte = [0; 1];
    match i2c.read_async(I2C_ABSENT, &mut byte).await {
        Ok(()) => warn!("I2C: a device answered at {=u8:#04x}", I2C_ABSENT),
        Err(e) => info!(
            "I2C: read at {=u8:#04x}: {} (no device there)",
            I2C_ABSENT, e
        ),
    }
}

#[cfg(feature = "net")]
mod net {
    use core::net::Ipv4Addr;

    use defmt::{info, unwrap, warn};
    use embassy_executor::Spawner;
    use embassy_net::{Runner, Stack, StackResources, dns::DnsQueryType, tcp::TcpSocket};
    use embassy_time::{Duration, Timer};
    use embedded_io_async::Write;
    use esp_hal::{
        Async,
        ethernet::{
            Ethernet, EthernetDmaStorage, RmiiPinBundle, clock::ExternalRefClock,
            phy::generic::GenericPhy,
        },
        gpio::{Level, Output, OutputConfig},
        peripherals::*,
        rng::Rng,
    };
    use static_cell::StaticCell;

    type Device = Ethernet<'static, Async, GenericPhy>;

    const fn or(value: Option<&'static str>, default: &'static str) -> &'static str {
        match value {
            Some(v) => v,
            None => default,
        }
    }

    const fn parse_u16(s: &str) -> u16 {
        let b = s.as_bytes();
        let mut v: u16 = 0;
        let mut i = 0;
        while i < b.len() {
            v = v * 10 + (b[i] - b'0') as u16;
            i += 1;
        }
        v
    }

    const DNS_HOST: &str = or(option_env!("TEST_DNS_HOST"), "example.com");
    const TCP_PORT: u16 = parse_u16(or(option_env!("TEST_TCP_PORT"), "7777"));
    const GATEWAY: Ipv4Addr = Ipv4Addr::new(10, 0, 2, 2);

    /// The pins of the Ethernet port, as on an M5Stack CoreP4X.
    pub struct Pins {
        pub reset: GPIO52<'static>,
        pub clock: GPIO32<'static>,
        pub rxd0: GPIO29<'static>,
        pub rxd1: GPIO30<'static>,
        pub rx_dv: GPIO28<'static>,
        pub txd0: GPIO41<'static>,
        pub txd1: GPIO35<'static>,
        pub tx_en: GPIO33<'static>,
        pub mdc: GPIO31<'static>,
        pub mdio: GPIO36<'static>,
    }

    #[embassy_executor::task]
    async fn net_task(mut runner: Runner<'static, Device>) -> ! {
        runner.run().await
    }

    #[embassy_executor::task]
    async fn net_test(stack: Stack<'static>) {
        stack.wait_config_up().await;
        if let Some(c) = stack.config_v4() {
            info!("net: DHCP lease {}, gateway {}", c.address, c.gateway);
        }
        match stack.dns_query(DNS_HOST, DnsQueryType::A).await {
            Ok(addrs) => info!("net: DNS {} -> {}", DNS_HOST, addrs.as_slice()),
            Err(e) => warn!("net: DNS {}: {}", DNS_HOST, e),
        }
        let mut rx = [0; 512];
        let mut tx = [0; 512];
        let mut socket = TcpSocket::new(stack, &mut rx, &mut tx);
        socket.set_timeout(Some(Duration::from_secs(10)));
        if let Err(e) = socket.connect((GATEWAY, TCP_PORT)).await {
            warn!("net: TCP connect to {}:{}: {}", GATEWAY, TCP_PORT, e);
            return;
        }
        info!("net: TCP connected to {}:{}", GATEWAY, TCP_PORT);
        let line = b"hello from the esp32-p4\n";
        if let Err(e) = socket.write_all(line).await {
            warn!("net: TCP write: {}", e);
            return;
        }
        let mut reply = [0; 64];
        let mut got = 0;
        while got < line.len() {
            match socket.read(&mut reply[got..]).await {
                Ok(0) => break,
                Ok(n) => got += n,
                Err(e) => {
                    warn!("net: TCP read: {}", e);
                    break;
                }
            }
        }
        match core::str::from_utf8(&reply[..got]) {
            Ok(s) if s.as_bytes() == line => info!("net: TCP echo: {}", s.trim_end()),
            Ok(s) => warn!("net: TCP reply {}, not the line sent", s.trim_end()),
            Err(_) => warn!("net: TCP reply {=[u8]:02x}", reply[..got]),
        }
        socket.close();
        Timer::after(Duration::from_millis(100)).await;
    }

    /// Brings the Ethernet port up and starts the network tasks; the PHY's reset pin, to
    /// keep high.
    pub async fn start(spawner: Spawner, eth: ETH<'static>, pins: Pins) -> Output<'static> {
        let mut reset = Output::new(pins.reset, Level::Low, OutputConfig::default());
        Timer::after(Duration::from_millis(10)).await;
        reset.set_high();
        Timer::after(Duration::from_millis(10)).await;
        let mut mac = [0; 6];
        mac.copy_from_slice(esp_hal::efuse::base_mac_address().as_bytes());
        mac[5] = mac[5].wrapping_add(3);
        static STORAGE: StaticCell<EthernetDmaStorage<4, 4>> = StaticCell::new();
        let device = match Ethernet::new(
            eth,
            STORAGE.init(EthernetDmaStorage::new()),
            mac,
            GenericPhy::new(1),
            RmiiPinBundle {
                clock: ExternalRefClock::new(pins.clock),
                rxd0: pins.rxd0,
                rxd1: pins.rxd1,
                rx_dv: pins.rx_dv,
                txd0: pins.txd0,
                txd1: pins.txd1,
                tx_en: pins.tx_en,
                mdc: pins.mdc,
                mdio: pins.mdio,
            },
        ) {
            Ok(d) => d.into_async(),
            Err(e) => {
                warn!("net: no Ethernet: {}", e);
                return reset;
            }
        };
        info!("net: Ethernet up, MAC {=[u8]:02x}", mac);
        let rng = Rng::new();
        let seed = u64::from(rng.random()) << 32 | u64::from(rng.random());
        static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
        let (stack, runner) = embassy_net::new(
            device,
            embassy_net::Config::dhcpv4(Default::default()),
            RESOURCES.init(StackResources::new()),
            seed,
        );
        spawner.spawn(unwrap!(net_task(runner)));
        spawner.spawn(unwrap!(net_test(stack)));
        reset
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    info!("esp-hal initialised, CPU at {} MHz", CpuClock::max() as u32);

    let systimer = SystemTimer::new(peripherals.SYSTIMER);
    esp_rtos::start(systimer.alarm0);
    info!("esp-rtos started on SYSTIMER alarm 0");

    spawner.spawn(heartbeat().unwrap());

    match I2c::new(
        peripherals.I2C1,
        I2cConfig::default().with_frequency(Rate::from_khz(100)),
    ) {
        Ok(i2c) => {
            let mut i2c = i2c
                .with_sda(peripherals.GPIO11)
                .with_scl(peripherals.GPIO9)
                .into_async();
            i2c_test(&mut i2c).await;
        }
        Err(e) => warn!("I2C: {}", e),
    }

    #[cfg(feature = "net")]
    let _phy_reset = net::start(
        spawner,
        peripherals.ETH,
        net::Pins {
            reset: peripherals.GPIO52,
            clock: peripherals.GPIO32,
            rxd0: peripherals.GPIO29,
            rxd1: peripherals.GPIO30,
            rx_dv: peripherals.GPIO28,
            txd0: peripherals.GPIO41,
            txd1: peripherals.GPIO35,
            tx_en: peripherals.GPIO33,
            mdc: peripherals.GPIO31,
            mdio: peripherals.GPIO36,
        },
    )
    .await;

    let mut counter = 0u32;
    loop {
        info!("counter {} at {} ms", counter, Instant::now().as_millis());
        counter += 1;
        Timer::after(Duration::from_secs(1)).await;
    }
}

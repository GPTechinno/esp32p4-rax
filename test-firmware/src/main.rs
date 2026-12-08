//! A test firmware for the ESP32-P4: esp-hal brings the clocks up, esp-rtos runs embassy on
//! SYSTIMER's first alarm, the main task logs a counter every second and a second task logs a
//! heartbeat every 2.5 s with π from a series computed in single-precision floats, both through
//! defmt on UART0 (or, with the `log-usb` feature, on the USB Serial/JTAG port).

#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::systimer::SystemTimer;
use esp_println as _;

esp_bootloader_esp_idf::esp_app_desc!();

/// The terms of the series each heartbeat sums.
const TERMS: u32 = 200_000;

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

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);
    info!("esp-hal initialised, CPU at {} MHz", CpuClock::max() as u32);

    let systimer = SystemTimer::new(peripherals.SYSTIMER);
    esp_rtos::start(systimer.alarm0);
    info!("esp-rtos started on SYSTIMER alarm 0");

    spawner.spawn(heartbeat().unwrap());

    let mut counter = 0u32;
    loop {
        info!("counter {} at {} ms", counter, Instant::now().as_millis());
        counter += 1;
        Timer::after(Duration::from_secs(1)).await;
    }
}

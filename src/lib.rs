//! An ESP32-P4 emulator on [rax](https://github.com/HexRaysSA/rax)'s RISC-V
//! core: the first high-power core (RV32IMAFC) with its CLIC, the chip's
//! memory map, the flash and the PSRAM behind their MMUs, the ROM, and
//! models of its peripherals; virtual time in picoseconds.
//!
//! [`Esp32p4::new`] loads a firmware's ELF as the second-stage boot loader
//! would (its RAM segments copied, its flash segments in the flash and
//! mapped through the MMU) and starts it at its entry; [`Esp32p4::run_for`]
//! runs it. A board around the chip reads what the firmware prints on
//! UART0 and the USB Serial/JTAG port, puts devices on the I2C buses, a
//! PHY on the Ethernet MAC's MDIO bus, a panel on the MIPI DSI link and a
//! USB device or hub on the full-speed USB OTG's port, carries the MAC's
//! frames, takes the frames the DSI sends, and reads the GPIO levels (see
//! [`devices`]).

pub mod devices;
pub mod machine;

pub use machine::{Config, Esp32p4, Event};

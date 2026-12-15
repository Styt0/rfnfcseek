//! Zero-dependency Linux `spidev` wrapper for Cardputer Zero Cap hardware
//! (`/dev/spidev0.1` = CC1101 Sub-GHz, `/dev/spidev0.2` = ST25R3916 NFC).

use std::fs::{self, File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;
use std::thread;
use std::time::Duration;

const EXT_5V_LED: &str = "/sys/class/leds/ext_5v_out/brightness";

/// Turn the Cardputer Zero HAT/Cap 5V power rail on or off (group `gpio`, no root).
pub fn set_cap_power(on: bool) {
    let val = if on { "1" } else { "0" };
    if fs::write(EXT_5V_LED, val).is_ok() && on {
        thread::sleep(Duration::from_millis(60));
    }
}

// Linux spidev ioctl numbers (stable across aarch64/x86_64).
const SPI_IOC_WR_MODE: libc::c_ulong = 0x4001_6b01;
const SPI_IOC_WR_BITS_PER_WORD: libc::c_ulong = 0x4001_6b03;
const SPI_IOC_WR_MAX_SPEED_HZ: libc::c_ulong = 0x4004_6b04;
// SPI_IOC_MESSAGE(1): _IOW('k', 0, struct spi_ioc_transfer) where sizeof(spi_ioc_transfer) == 32
const SPI_IOC_MESSAGE_1: libc::c_ulong = 0x4020_6b00;

#[repr(C)]
#[derive(Default)]
struct SpiIocTransfer {
    tx_buf: u64,
    rx_buf: u64,
    len: u32,
    speed_hz: u32,
    delay_usecs: u16,
    bits_per_word: u8,
    cs_change: u8,
    tx_nbits: u8,
    rx_nbits: u8,
    word_delay_usecs: u8,
    pad: u8,
}

pub struct SpiDev {
    file: File,
    speed_hz: u32,
}

impl SpiDev {
    pub fn open(path: impl AsRef<Path>, mode: u8, speed_hz: u32) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let fd = file.as_raw_fd();
        let bits: u8 = 8;

        let rc = unsafe { libc::ioctl(fd, SPI_IOC_WR_MODE as _, &mode) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        let rc = unsafe { libc::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD as _, &bits) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        let rc = unsafe { libc::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ as _, &speed_hz) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }

        Ok(Self { file, speed_hz })
    }

    /// Full-duplex SPI transfer (`tx.len() == rx.len()`).
    pub fn transfer(&mut self, tx: &[u8], rx: &mut [u8]) -> io::Result<()> {
        debug_assert_eq!(tx.len(), rx.len());
        let tr = SpiIocTransfer {
            tx_buf: tx.as_ptr() as u64,
            rx_buf: rx.as_mut_ptr() as u64,
            len: tx.len() as u32,
            speed_hz: self.speed_hz,
            bits_per_word: 8,
            ..Default::default()
        };
        let rc = unsafe { libc::ioctl(self.file.as_raw_fd(), SPI_IOC_MESSAGE_1 as _, &tr) };
        if rc < 0 {
            Err(io::Error::last_os_error())
        } else {
            Ok(())
        }
    }
}

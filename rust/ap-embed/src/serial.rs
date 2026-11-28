//! Open a serial port in raw 8N1 mode, on Linux/macOS and Windows.
//!
//! * Unix: `/dev/ttyUSB0`, `/dev/ttyACM0`, ... configured with `stty`.
//! * Windows: `COM5` (or `\\.\COM12`), configured with SetCommState, with
//!   read timeouts set so a read returns as soon as any byte is available.
//!
//! USB CDC ports ignore the baud rate; UART adapters (e.g. on TELEM1) need
//! it to match the flight controller's SERIALn_BAUD.

use std::fs::File;
use std::io;

/// Open `path` for read/write as a raw serial port at `baud`.
pub fn open(path: &str, baud: u32) -> io::Result<File> {
    imp::open(path, baud)
}

/// Normalise a Windows port name: `COM12` -> `\\.\COM12` (needed above COM9).
pub fn windows_device_path(path: &str) -> String {
    if path.starts_with(r"\\.\") {
        path.to_string()
    } else {
        format!(r"\\.\{path}")
    }
}

#[cfg(unix)]
mod imp {
    use super::*;
    use std::process::Command;

    pub fn open(path: &str, baud: u32) -> io::Result<File> {
        let st = Command::new("stty")
            .args(["-F", path, &baud.to_string(), "raw", "-echo", "-hupcl"])
            .status();
        match st {
            Ok(s) if s.success() => {}
            _ => {
                eprintln!("[serial] warning: could not configure {path} with stty; using it as is")
            }
        }
        std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(path)
    }
}

#[cfg(windows)]
mod imp {
    use super::*;
    use std::os::windows::io::AsRawHandle;
    use windows_sys::Win32::Devices::Communication::{
        GetCommState, SetCommState, SetCommTimeouts, COMMTIMEOUTS, DCB, NOPARITY, ONESTOPBIT,
    };

    pub fn open(path: &str, baud: u32) -> io::Result<File> {
        let dev = windows_device_path(path);
        let f = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&dev)?;
        let h = f.as_raw_handle() as windows_sys::Win32::Foundation::HANDLE;
        unsafe {
            let mut dcb: DCB = std::mem::zeroed();
            dcb.DCBlength = std::mem::size_of::<DCB>() as u32;
            if GetCommState(h, &mut dcb) == 0 {
                return Err(io::Error::last_os_error());
            }
            dcb.BaudRate = baud;
            dcb.ByteSize = 8;
            dcb.Parity = NOPARITY;
            dcb.StopBits = ONESTOPBIT;
            // fBinary (bit 0) on, fDtrControl (bits 4-5) = DTR_CONTROL_ENABLE,
            // no parity check, no CTS/DSR/XON flow control
            dcb._bitfield = 0x0001 | (1 << 4);
            if SetCommState(h, &dcb) == 0 {
                return Err(io::Error::last_os_error());
            }
            // return from ReadFile as soon as any bytes arrive (or after 1 s)
            let t = COMMTIMEOUTS {
                ReadIntervalTimeout: u32::MAX,
                ReadTotalTimeoutMultiplier: u32::MAX,
                ReadTotalTimeoutConstant: 1000,
                WriteTotalTimeoutMultiplier: 0,
                WriteTotalTimeoutConstant: 1000,
            };
            if SetCommTimeouts(h, &t) == 0 {
                return Err(io::Error::last_os_error());
            }
        }
        Ok(f)
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn windows_names() {
        assert_eq!(super::windows_device_path("COM12"), r"\\.\COM12");
        assert_eq!(super::windows_device_path(r"\\.\COM3"), r"\\.\COM3");
    }
}

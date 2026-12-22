use crate::EXPECTED_RP2040_FIRMWARE_HASH;
use log::{error, info};
use std::path::Path;
use std::process::Command;
use std::{fs, io, process};

const RP2040_LOG_SERVICE: &str = "tc2-rp2040-logs.service";

/// If this file exists, keep forcing offloads until the rp2040 has no files left,
/// then erase its flash.
const OFFLOAD_ERASE_FILE: &str = "/etc/cacophony/offload_erase";

/// A guard that pauses the RP2040 log capture service so the programmer has the SWD pins to itself.
///
/// [`suspend`](Self::suspend) stops the service and returns the guard. Keep it in scope for as long
/// as the RP2040 is being programmed; when it is dropped, the service is started again.
///
/// The service is always started on drop, even if it wasn't running when the guard was created. An
/// earlier run may have stopped it and been killed before restarting it (tc2-agent restarts on the
/// first boot, for one), and without this it would stay stopped until the next boot.
struct SuspendedRp2040Logging;

impl SuspendedRp2040Logging {
    fn suspend() -> Self {
        let was_active = Command::new("systemctl")
            .args(["is-active", "--quiet", RP2040_LOG_SERVICE])
            .status()
            .is_ok_and(|status| status.success());
        if was_active {
            info!("Pausing {RP2040_LOG_SERVICE} while the RP2040 is programmed");
            // Blocking stop: openocd must be gone before the programmer starts.
            if let Err(e) = Command::new("systemctl").args(["stop", RP2040_LOG_SERVICE]).status() {
                error!("Failed to stop {RP2040_LOG_SERVICE}: {e}");
            }
        }
        Self
    }
}

impl Drop for SuspendedRp2040Logging {
    fn drop(&mut self) {
        let _ =
            Command::new("systemctl").args(["start", "--no-block", RP2040_LOG_SERVICE]).status();
    }
}

pub fn program_rp2040() -> io::Result<()> {
    let bytes: Vec<u8> = fs::read("/etc/cacophony/rp2040-firmware.elf")
        .expect("firmware file should exist at /etc/cacophony/rp2040-firmware.elf");
    let hash = sha256::digest(&bytes);
    let expected_hash = EXPECTED_RP2040_FIRMWARE_HASH.trim();
    if hash != expected_hash {
        return Err(io::Error::other(format!(
            "rp2040-firmware.elf does not match \
        expected hash. Expected: '{expected_hash}', Calculated: '{hash}'",
        )));
    }
    // tc2-rp2040-logs.service holds the SWD pins via openocd, and the programmer
    // needs them exclusively - two processes bit-banging SWD at once corrupts
    // the programming run. Stop logging for the duration and start it again after.
    let _logging = SuspendedRp2040Logging::suspend();

    let status = Command::new("tc2-hat-rp2040")
        .arg("--elf")
        .arg("/etc/cacophony/rp2040-firmware.elf")
        .status()?;

    if !status.success() {
        return Err(io::Error::other("Command execution failed"));
    }

    info!("Updated RP2040 firmware.");
    Ok(())
}

/// How many forced offload boots in a row may make no progress before we give up on
/// offloading and erase the flash anyway.
pub const MAX_STALLED_OFFLOAD_ERASE_ATTEMPTS: u32 = 5;

/// Decides when to give up on offloading before an offload_erase.
///
/// If the rp2040 flash is corrupt, the rp2040 can report files to offload but never manage
/// to send them (e.g. it gets reset by its watchdog while searching for the start of a file).
/// Without a limit we'd keep forcing offloads forever and never erase the flash.
#[derive(Debug, Default)]
pub struct OffloadEraseTracker {
    last_totals: Option<(u16, u16)>,
    file_received: bool,
    stalled_attempts: u32,
}

impl OffloadEraseTracker {
    pub fn new() -> Self {
        Self::default()
    }

    /// Call when a file has been received from the rp2040.
    pub fn file_received(&mut self) {
        self.file_received = true;
    }

    /// Call on each startup handshake that was told to force an offload, with the totals it
    /// reported. Returns true if offloading has stalled and the flash should be erased anyway.
    pub fn forced_offload_handshake(&mut self, num_files: u16, num_blocks: u16) -> bool {
        let totals = (num_files, num_blocks);
        let made_progress = self.file_received
            || self
                .last_totals
                .is_none_or(|(files, blocks)| num_files < files || num_blocks < blocks);
        if made_progress {
            self.stalled_attempts = 0;
        } else {
            self.stalled_attempts += 1;
        }
        self.last_totals = Some(totals);
        self.file_received = false;
        self.stalled_attempts >= MAX_STALLED_OFFLOAD_ERASE_ATTEMPTS
    }

    pub fn stalled_attempts(&self) -> u32 {
        self.stalled_attempts
    }
}

pub fn offload_erase_requested() -> bool {
    Path::new(OFFLOAD_ERASE_FILE).exists()
}

/// Erases the rp2040 2Gb SPI flash, removes the offload_erase file and exits.
/// `tc2-hat-rp2040 --erase-flash` creates /etc/cacophony/program_rp2040, so the normal
/// firmware is programmed back on when tc2-agent restarts.
pub fn erase_rp2040_flash_and_exit(emulated_rp2040: bool) -> ! {
    if emulated_rp2040 {
        // An emulated RP2040 has no SWD pins, so its flash can't be erased this way.
        // Its recordings have still all been offloaded by this point, so treat the
        // erase as done: clear the request and exit, as after a real erase.
        info!("Not erasing emulated RP2040 flash");
        if let Err(e) = fs::remove_file(OFFLOAD_ERASE_FILE) {
            error!("Failed to remove '{OFFLOAD_ERASE_FILE}': {e}");
            process::exit(1);
        }
        process::exit(0);
    }
    info!("All files offloaded, erasing rp2040 2Gb SPI flash");
    let result = {
        // Same as programming, the erase needs the SWD pins to itself.
        let _logging = SuspendedRp2040Logging::suspend();
        Command::new("tc2-hat-rp2040").arg("--erase-flash").status()
    };
    match result {
        Ok(status) if status.success() => {
            if let Err(e) = fs::remove_file(OFFLOAD_ERASE_FILE) {
                error!("Failed to remove '{OFFLOAD_ERASE_FILE}' after erasing flash: {e}");
                process::exit(1);
            }
            info!("Erased rp2040 2Gb SPI flash");
            process::exit(0);
        }
        Ok(status) => {
            error!("Failed to erase rp2040 2Gb SPI flash: {status}");
            process::exit(1);
        }
        Err(e) => {
            error!("Failed to run tc2-hat-rp2040 --erase-flash: {e}");
            process::exit(1);
        }
    }
}

/// Created once per boot (it lives in /run) when we reprogram the RP2040 because it held the
/// I2C lock. If reprogramming doesn't release the lock, this stops tc2-agent from reprogramming
/// the RP2040 again on every restart.
const STUCK_I2C_LOCK_REPROGRAM_MARKER: &str = "/run/tc2-agent-stuck-i2c-lock-reprogram";
const PROGRAM_RP2040_FILE: &str = "/etc/cacophony/program_rp2040";

/// The RP2040 shares the I2C bus to the ATtiny with the Pi, and pulls the lock (GPIO13) low
/// while it is using the bus. If it holds the lock for as long as tc2-agent keeps retrying,
/// its firmware isn't working, and reprogramming fixes that (it resets the RP2040 first). This
/// requests that, once per boot, using the same file that makes the next start program it.
pub fn request_reprogram_for_stuck_i2c_lock() {
    request_reprogram_for_stuck_i2c_lock_at(
        Path::new(STUCK_I2C_LOCK_REPROGRAM_MARKER),
        Path::new(PROGRAM_RP2040_FILE),
    );
}

fn request_reprogram_for_stuck_i2c_lock_at(marker: &Path, program_file: &Path) {
    if marker.exists() {
        error!(
            "The RP2040 is still holding the I2C lock after being asked to be reprogrammed this boot"
        );
        return;
    }
    if let Err(e) = fs::write(marker, b"") {
        error!("Failed to write '{}': {e}", marker.display());
        return;
    }
    match fs::write(program_file, b"") {
        Ok(()) => error!(
            "The RP2040 is holding the I2C lock, so it will be reprogrammed on the next start"
        ),
        Err(e) => error!("Failed to write '{}': {e}", program_file.display()),
    }
}

pub fn check_if_rp2040_needs_programming(emulated_rp2040: bool) {
    // Check if the file indicating that the RP2040 needs to be programmed.
    // This is used to save time when setting up cameras
    // so it will program the RP2040 instead of trying to connect first.
    let program_rp2040_file = Path::new("/etc/cacophony/program_rp2040");
    if program_rp2040_file.exists() && emulated_rp2040 {
        // An emulated RP2040 can't be programmed, and doesn't need to be: the
        // emulator always runs the firmware version this tc2-agent expects. Remove
        // the request so it isn't acted on again.
        info!("Not programming emulated RP2040");
        if let Err(e) = fs::remove_file(program_rp2040_file) {
            error!("Failed to remove 'program_rp2040' file: {e}");
            process::exit(1);
        }
    } else if program_rp2040_file.exists() {
        println!("Program RP2040 because /etc/cacophony/program_rp2040 exists");
        match program_rp2040() {
            Ok(()) => match fs::remove_file(program_rp2040_file) {
                Ok(()) => process::exit(0),
                Err(e) => {
                    error!(
                        "Failed to remove 'program_rp2040' \
                        file after successful reprogram: {e}"
                    );
                    process::exit(1);
                }
            },
            Err(e) => {
                error!("Failed to reprogram RP2040: {e}");
                process::exit(1);
            }
        }
    }
}

#[cfg(test)]
mod stuck_i2c_lock_tests {
    use super::*;

    #[test]
    fn asks_for_a_reprogram_once_per_boot() {
        let dir = std::env::temp_dir().join(format!("tc2-agent-stuck-lock-{}", process::id()));
        fs::create_dir_all(&dir).unwrap();
        let marker = dir.join("marker");
        let program_file = dir.join("program_rp2040");
        let _ = fs::remove_file(&marker);
        let _ = fs::remove_file(&program_file);

        request_reprogram_for_stuck_i2c_lock_at(&marker, &program_file);
        assert!(program_file.exists());

        // Reprogramming (which removes the file) didn't release the lock: don't ask again.
        fs::remove_file(&program_file).unwrap();
        request_reprogram_for_stuck_i2c_lock_at(&marker, &program_file);
        assert!(!program_file.exists());
        fs::remove_dir_all(&dir).unwrap();
    }
}

#[cfg(test)]
mod offload_erase_tests {
    use super::*;

    #[test]
    fn gives_up_when_rp2040_never_sends_files() {
        let mut tracker = OffloadEraseTracker::new();
        // The first attempt is never counted as stalled.
        assert!(!tracker.forced_offload_handshake(2, 1230));
        for _ in 1..MAX_STALLED_OFFLOAD_ERASE_ATTEMPTS {
            assert!(!tracker.forced_offload_handshake(2, 1230));
        }
        assert!(tracker.forced_offload_handshake(2, 1230));
    }

    #[test]
    fn received_file_resets_stall_count() {
        let mut tracker = OffloadEraseTracker::new();
        for _ in 0..MAX_STALLED_OFFLOAD_ERASE_ATTEMPTS {
            assert!(!tracker.forced_offload_handshake(2, 1230));
        }
        tracker.file_received();
        assert!(!tracker.forced_offload_handshake(2, 1230));
        assert_eq!(tracker.stalled_attempts(), 0);
    }

    #[test]
    fn fewer_files_or_blocks_counts_as_progress() {
        let mut tracker = OffloadEraseTracker::new();
        assert!(!tracker.forced_offload_handshake(10, 500));
        assert!(!tracker.forced_offload_handshake(10, 500));
        assert_eq!(tracker.stalled_attempts(), 1);
        assert!(!tracker.forced_offload_handshake(9, 450));
        assert_eq!(tracker.stalled_attempts(), 0);
        assert!(!tracker.forced_offload_handshake(9, 440));
        assert_eq!(tracker.stalled_attempts(), 0);
    }

    #[test]
    fn more_files_is_not_progress() {
        let mut tracker = OffloadEraseTracker::new();
        assert!(!tracker.forced_offload_handshake(2, 100));
        assert!(!tracker.forced_offload_handshake(3, 120));
        assert_eq!(tracker.stalled_attempts(), 1);
    }
}

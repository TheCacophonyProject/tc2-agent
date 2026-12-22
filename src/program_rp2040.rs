use crate::EXPECTED_RP2040_FIRMWARE_HASH;
use log::{error, info};
use std::path::Path;
use std::process::{Command, ExitStatus};
use std::thread::sleep;
use std::time::Duration;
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

/// The transient systemd service the programmer runs in.
const PROGRAMMER_UNIT: &str = "tc2-rp2040-programmer";

/// How long a restarted tc2-agent waits for a programmer that an earlier one started.
const PROGRAMMER_WAIT: Duration = Duration::from_secs(600);

fn booted_with_systemd() -> bool {
    Path::new("/run/systemd/system").is_dir()
}

/// tc2-hat-rp2040 holds an exclusive lock on this for as long as it is programming the RP2040
/// or erasing its flash. The kernel drops it when the process dies, however it dies.
const PROGRAMMING_LOCK: &str = "/run/lock/tc2-rp2040-programming.lock";

/// Whether something holds the programming lock, which covers a programmer that isn't running
/// as `PROGRAMMER_UNIT`, such as one started by hand.
fn programming_lock_held(path: &Path) -> bool {
    let Ok(file) = fs::OpenOptions::new().create(true).write(true).truncate(false).open(path)
    else {
        return false;
    };
    matches!(file.try_lock_shared(), Err(fs::TryLockError::WouldBlock))
}

/// Whether a unit's `ActiveState` means it is still running or finishing. "deactivating" counts:
/// the programmer has exited (and released its lock) by then, but its ExecStopPost, which
/// restarts the log capture and clears the programming request, is still running.
/// `systemctl is-active` exits non-zero for it, so it can't be used.
fn state_is_busy(state: &str) -> bool {
    !matches!(state.trim(), "" | "inactive" | "failed")
}

fn programmer_is_running() -> bool {
    // The service is checked as well as the lock, so that this still works with a
    // tc2-hat-controller that doesn't take the lock yet, and covers the time after the
    // programmer has exited until its service has finished.
    programming_lock_held(Path::new(PROGRAMMING_LOCK))
        || Command::new("systemctl")
            .args(["show", "--property=ActiveState", "--value", PROGRAMMER_UNIT])
            .output()
            .is_ok_and(|out| state_is_busy(&String::from_utf8_lossy(&out.stdout)))
}

/// Calls `pause` and checks `busy` again, up to `max_polls` times, while `busy` says yes.
/// Returns whether it stopped being busy.
fn wait_while(mut busy: impl FnMut() -> bool, mut pause: impl FnMut(), max_polls: u32) -> bool {
    for _ in 0..max_polls {
        if !busy() {
            return true;
        }
        pause();
    }
    !busy()
}

/// Waits for a programmer started by an earlier tc2-agent to finish. The programmer isn't a
/// child of tc2-agent (see [`run_programmer`]), so it keeps going if tc2-agent is restarted
/// while it is writing, and anything that uses the RUN and BOOT pins, as tc2-agent does as
/// soon as it starts, would corrupt it. Call this before using them.
pub fn wait_for_programmer_to_finish() {
    if !booted_with_systemd() || !programmer_is_running() {
        return;
    }
    info!("Waiting for the RP2040 programmer an earlier tc2-agent started to finish");
    let polls = u32::try_from(PROGRAMMER_WAIT.as_secs()).unwrap_or(u32::MAX);
    if !wait_while(programmer_is_running, || sleep(Duration::from_secs(1)), polls) {
        error!("The RP2040 programmer was still running after {PROGRAMMER_WAIT:?}");
    }
}

/// The `systemd-run` arguments that run `tc2-hat-rp2040 <args>` as a service of its own, which
/// stops the RP2040 log capture first (it holds the SWD pins, which the programmer needs
/// exclusively) and starts it again afterwards, whether or not tc2-agent is still around to.
fn programmer_command_line(args: &[&str]) -> Vec<String> {
    let mut line = vec![
        "--wait".to_string(),
        "--collect".to_string(),
        "--quiet".to_string(),
        format!("--unit={PROGRAMMER_UNIT}"),
        format!("--property=ExecStartPre=-/bin/systemctl stop {RP2040_LOG_SERVICE}"),
        format!("--property=ExecStopPost=-/bin/systemctl start --no-block {RP2040_LOG_SERVICE}"),
        "--".to_string(),
        "tc2-hat-rp2040".to_string(),
    ];
    if args.contains(&"--elf") {
        // Once the firmware has been written and verified the request for it is done, and it
        // is the service that knows that: a tc2-agent restarted while it ran is not around to
        // remove it, and the next one would program the RP2040 all over again.
        line.insert(
            6,
            format!(
                "--property=ExecStopPost=-/bin/sh -c 'test \"$SERVICE_RESULT\" = success && \
                 rm -f {PROGRAM_RP2040_FILE}'"
            ),
        );
    }
    line.extend(args.iter().map(|arg| (*arg).to_string()));
    line
}

/// Runs `tc2-hat-rp2040 <args>` and waits for it.
///
/// Under systemd it runs in its own transient service, not as a child of tc2-agent. Restarting
/// or stopping tc2-agent (systemd kills everything in its cgroup) while the programmer is
/// writing the RP2040's flash would otherwise stop it partway, which leaves the RP2040 without
/// a working firmware, holding the I2C lock and unable to be recovered without another
/// reprogram. A tc2-agent that starts while this is still running waits for it first
/// ([`wait_for_programmer_to_finish`]).
fn run_programmer(args: &[&str]) -> io::Result<ExitStatus> {
    if booted_with_systemd() {
        wait_for_programmer_to_finish();
        Command::new("systemd-run").args(programmer_command_line(args)).status()
    } else {
        // tc2-rp2040-logs.service holds the SWD pins via openocd, and the programmer
        // needs them exclusively - two processes bit-banging SWD at once corrupts
        // the programming run. Stop logging for the duration and start it again after.
        let _logging = SuspendedRp2040Logging::suspend();
        Command::new("tc2-hat-rp2040").args(args).status()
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
    let status = run_programmer(&["--elf", "/etc/cacophony/rp2040-firmware.elf"])?;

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
    // Same as programming, the erase needs the SWD pins to itself.
    let result = run_programmer(&["--erase-flash"]);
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
            // The programmer's service removes the request itself once the firmware is
            // verified, so it may already be gone.
            Ok(()) => match fs::remove_file(program_rp2040_file) {
                Ok(()) => process::exit(0),
                Err(e) if e.kind() == io::ErrorKind::NotFound => process::exit(0),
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
mod programmer_tests {
    use super::*;

    #[test]
    fn the_programmer_runs_as_its_own_service() {
        let line = programmer_command_line(&["--elf", "/etc/cacophony/rp2040-firmware.elf"]);
        assert!(line.contains(&"--wait".to_string()));
        assert!(line.contains(&"--collect".to_string()));
        assert!(line.contains(&format!("--unit={PROGRAMMER_UNIT}")));
        // The log capture is stopped before it and started after it, by the service itself.
        assert!(line.iter().any(|a| a.starts_with("--property=ExecStartPre=")
            && a.contains("stop")
            && a.contains(RP2040_LOG_SERVICE)));
        assert!(line.iter().any(|a| a.starts_with("--property=ExecStopPost=")
            && a.contains("start")
            && a.contains(RP2040_LOG_SERVICE)));
        // Firmware programming also clears its own request once it has been verified.
        assert!(line.iter().any(|a| a.starts_with("--property=ExecStopPost=")
            && a.contains("SERVICE_RESULT")
            && a.contains(PROGRAM_RP2040_FILE)));
        // Then the command and its own arguments, in order.
        let command = line.iter().position(|a| a == "tc2-hat-rp2040").unwrap();
        assert_eq!(line[command - 1], "--");
        assert_eq!(
            &line[command + 1..],
            &["--elf".to_string(), "/etc/cacophony/rp2040-firmware.elf".to_string()]
        );
    }

    #[test]
    fn sees_a_programmer_that_holds_the_lock() {
        let dir = std::env::temp_dir().join(format!("tc2-agent-prog-lock-{}", process::id()));
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("programming.lock");
        assert!(!programming_lock_held(&path));

        let programmer =
            fs::OpenOptions::new().create(true).write(true).truncate(false).open(&path).unwrap();
        programmer.lock().unwrap();
        assert!(programming_lock_held(&path));

        // It's released when the holder goes away, as it is if the programmer is killed.
        drop(programmer);
        assert!(!programming_lock_held(&path));
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_service_that_is_stopping_is_still_busy() {
        for state in ["active", "activating", "deactivating", "reloading"] {
            assert!(state_is_busy(state), "{state}");
        }
        for state in ["inactive", "failed", "", "inactive\n"] {
            assert!(!state_is_busy(state), "{state:?}");
        }
    }

    #[test]
    fn erasing_the_flash_does_not_clear_the_firmware_request() {
        // --erase-flash writes the program_rp2040 request itself, for afterwards.
        let line = programmer_command_line(&["--erase-flash"]);
        assert!(!line.iter().any(|a| a.contains(PROGRAM_RP2040_FILE)));
    }

    #[test]
    fn waits_until_the_programmer_has_finished() {
        let mut checks = 0;
        let mut pauses = 0;
        let finished = wait_while(
            || {
                checks += 1;
                checks < 4
            },
            || pauses += 1,
            100,
        );
        assert!(finished);
        assert_eq!(pauses, 3);
    }

    #[test]
    fn gives_up_waiting_for_a_programmer_that_never_finishes() {
        let mut pauses = 0;
        assert!(!wait_while(|| true, || pauses += 1, 5));
        assert_eq!(pauses, 5);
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

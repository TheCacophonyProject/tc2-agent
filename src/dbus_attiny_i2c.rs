use crate::EXPECTED_ATTINY_FIRMWARE_VERSION;
use crate::program_rp2040::request_reprogram_for_stuck_i2c_lock;
use byteorder::{BigEndian, ByteOrder};
use crc::{Algorithm, Crc};
use log::error;
use rustbus::connection::Timeout;
use rustbus::{DuplexConn, MessageBuilder, MessageType};
use std::process;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};
/// What tc2-hat-i2c replies with when it couldn't get the I2C lock (GPIO13), because the
/// RP2040 is holding it.
const I2C_BUSY_ERROR_NAME: &str = "org.cacophony.i2c.BusyTimeout";
const I2C_BUSY: &str = "Dbus error: I2C bus busy";
/// While the lock is held, requests queue up in tc2-hat-i2c and each waits out its own timeout.
/// Most replies therefore arrive after our 1s wait has expired, and only the first is a BusyTimeout.
const DBUS_NO_REPLY: &str = "Timed out waiting for response from Dbus service";
pub const ATTINY_REG_TC2_AGENT_STATE: u8 = 0x07;
pub const ATTINY_REG_VERSION: u8 = 0x01;
const CRC_AUG_CCITT: Algorithm<u16> = Algorithm {
    width: 16,
    poly: 0x1021,
    init: 0x1D0F,
    refin: false,
    refout: false,
    xorout: 0x0000,
    check: 0x0000,
    residue: 0x0000,
};

pub fn dbus_read_attiny_command(conn: &mut DuplexConn, command: u8) -> Result<u8, &'static str> {
    dbus_attiny_command(conn, command, None)
}

pub fn dbus_write_attiny_command(
    conn: &mut DuplexConn,
    command: u8,
    value: u8,
) -> Result<u8, &'static str> {
    dbus_attiny_command(conn, command, Some(value))
}

const COMMAND_RETRY_BUDGET: Duration = Duration::from_secs(20);
const COMMAND_RETRY_DELAY: Duration = Duration::from_millis(200);

pub fn dbus_attiny_command(
    conn: &mut DuplexConn,
    command: u8,
    value: Option<u8>,
) -> Result<u8, &'static str> {
    let started = Instant::now();
    let mut attempt = 0u32;
    let mut lock_stuck_attempts = 0u32;

    loop {
        attempt += 1;
        match dbus_attiny_command_attempt(conn, command, value) {
            Ok(result) => return Ok(result),
            Err(e) => {
                if e == I2C_BUSY || e == DBUS_NO_REPLY {
                    lock_stuck_attempts += 1;
                }
                if started.elapsed() >= COMMAND_RETRY_BUDGET {
                    if lock_stuck_attempts * 2 >= attempt {
                        // The I2C bus has been busy, or not answering, for at least half of the attempts,
                        // which is the RP2040 holding the I2C lock. Nothing here
                        // can talk to the ATtiny until it lets go, and it won't if it isn't
                        // running a working firmware (such as after an interrupted
                        // reprogram), so have the next start program it, which resets it.
                        request_reprogram_for_stuck_i2c_lock();
                    }
                    return Err("Max attempts reached: failed to execute i2c dbus command");
                }
                // The first few failures and then every 10th, so a service that is slow to
                // start doesn't fill the log.
                if attempt <= 3 || attempt.is_multiple_of(10) {
                    error!(
                        "Attempt to call command {command} \
                        with value {value:?} failed. {attempt}: {e}. \
                        Retrying in {COMMAND_RETRY_DELAY:?}...",
                    );
                }
                std::thread::sleep(COMMAND_RETRY_DELAY);
            }
        }
    }
}

pub fn dbus_attiny_command_attempt(
    conn: &mut DuplexConn,
    command: u8,
    value: Option<u8>,
) -> Result<u8, &'static str> {
    let is_read_command = value.is_none();
    let mut payload: Vec<u8> = vec![command];
    if let Some(value) = value {
        payload.push(value);
    }
    let crc = Crc::<u16>::new(&CRC_AUG_CCITT).checksum(&payload);
    payload.push(0);
    payload.push(0);
    let len = payload.len();
    BigEndian::write_u16(&mut payload[len - 2..], crc);
    let mut call = MessageBuilder::new()
        .call("Tx")
        .with_interface("org.cacophony.i2c")
        .on("/org/cacophony/i2c")
        .at("org.cacophony.i2c")
        .build();
    call.body.push_param(0x25u8).unwrap();
    call.body.push_param(payload).unwrap();
    if is_read_command {
        call.body.push_param(3i32).unwrap(); // Num bytes to receive including CRC validation code
    } else {
        call.body.push_param(0i32).unwrap(); // Receive nothing if this was a write.
    }
    call.body.push_param(1000i32).unwrap(); // Timeout ms
    let id = conn.send.send_message(&call).unwrap().write_all().unwrap();
    let mut attempts = 0;
    // Now wait for the reply that matches our call id
    loop {
        if let Ok(message) =
            conn.recv.get_next_message(Timeout::Duration(Duration::from_millis(10)))
        {
            match message.typ {
                MessageType::Reply => {
                    let reply_id = message.dynheader.response_serial.unwrap();
                    if reply_id == id {
                        // Looks like the first 4 bytes are a u32 with the length of the following bytes
                        // which can be ignored.
                        return if is_read_command {
                            let response = &message.get_buf()[4..][0..3];
                            let crc = Crc::<u16>::new(&CRC_AUG_CCITT).checksum(&response[0..1]);
                            let received_crc = BigEndian::read_u16(&response[1..=2]);
                            if received_crc != crc { Err("CRC Mismatch") } else { Ok(response[0]) }
                        } else {
                            // Check that the written value was actually written correctly.
                            let set_value = dbus_attiny_command(conn, command, None);
                            match set_value {
                                Ok(new_value) => {
                                    if new_value != value.unwrap() {
                                        Err("Failed setting state on attiny")
                                    } else {
                                        Ok(0)
                                    }
                                }
                                Err(e) => Err(e),
                            }
                        };
                    }
                }
                MessageType::Error => {
                    let reply_id = message.dynheader.response_serial.unwrap();
                    if reply_id == id {
                        return if message.dynheader.error_name.as_deref()
                            == Some(I2C_BUSY_ERROR_NAME)
                        {
                            Err(I2C_BUSY)
                        } else {
                            Err("Dbus error")
                        };
                    }
                }
                _ => {}
            }
        }
        attempts += 1;
        if attempts == 100 {
            return Err(DBUS_NO_REPLY);
        }
    }
}

pub fn exit_cleanly(_conn: &mut DuplexConn) {
    // NOTE: No longer sure this is correct.  If pi goes to sleep while rp2040 is doing its
    //  thing, this could put the rp2040 in a weird state.
    // let _ = dbus_write_attiny_command(conn, ATTINY_REG_TC2_AGENT_STATE, 0x00);
}

pub fn process_interrupted(term: &Arc<AtomicBool>, conn: &mut DuplexConn) -> bool {
    if term.load(Ordering::Relaxed) {
        // We got terminated - before we exit, clean up the tc2-agent ready state register
        exit_cleanly(conn);
        true
    } else {
        false
    }
}

pub fn read_tc2_agent_state(conn: &mut DuplexConn) -> Result<u8, &'static str> {
    dbus_read_attiny_command(conn, ATTINY_REG_TC2_AGENT_STATE)
}

pub fn read_attiny_firmware_version(conn: &mut DuplexConn) -> Result<u8, &'static str> {
    dbus_read_attiny_command(conn, ATTINY_REG_VERSION)
}

pub fn exit_if_attiny_version_is_not_as_expected(dbus_conn: &mut DuplexConn) {
    let version = read_attiny_firmware_version(dbus_conn);
    match version {
        Ok(version) => match version {
            EXPECTED_ATTINY_FIRMWARE_VERSION => {}
            _ => {
                error!(
                    "Mismatched attiny firmware version, \
                    expected {EXPECTED_ATTINY_FIRMWARE_VERSION}, got {version}",
                );
                exit_cleanly(dbus_conn);
                process::exit(1);
            }
        },
        Err(msg) => {
            error!("{msg}");
            exit_cleanly(dbus_conn);
            process::exit(1);
        }
    }
}

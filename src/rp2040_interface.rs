//! How tc2-agent talks to the RP2040. On a real TC2 that's over SPI and GPIO pins.
//! With `--emulated-rp2040-path <path>`, it's over a socket or device instead, to an emulated
//! RP2040 (the TC2 emulator's tc2-firmware-emu, reached through a virtio-serial port).
//!
//! The link is split into two parts, because two threads use it for different
//! things:
//!
//! - The camera transfer loop owns the [`TransferPort`], for receiving transfers.
//! - The frame socket thread owns the [`Rp2040Control`], for restarting or
//!   reprogramming the RP2040.
//!
//! The emulated link mirrors the hardware: each hardware signal becomes a message,
//! and tc2-agent is still the SPI master, so it starts every read and write. Each
//! message is `[kind: u8][length: u32 LE][payload]`, and is one of:
//!
//! - `PING` (RP2040 -> agent): the RP2040 has a transfer ready. On hardware, this is
//!   a rising edge on GPIO7.
//! - `ACK` (agent -> RP2040): tc2-agent acknowledges the ping. On hardware, it
//!   briefly drives GPIO7 low.
//! - `READ` (agent -> RP2040): tc2-agent clocks bytes in from the RP2040. The
//!   payload is the number of bytes (u32 LE), and the RP2040 answers with `DATA`.
//! - `DATA` (RP2040 -> agent): the bytes for a `READ`.
//! - `WRITE` (agent -> RP2040): tc2-agent clocks bytes out to the RP2040 (its reply
//!   to a transfer).
//! - `RESTART` (agent -> RP2040): restart the RP2040. On hardware, this is toggling
//!   its run pin.

use crate::camera_transfer_state::free_gpio7;
use crate::program_rp2040::program_rp2040;
use log::{debug, error, info};
use rppal::gpio::{Gpio, InputPin, OutputPin, Trigger};
use rppal::spi::{BitOrder, Bus, Mode, Polarity, SlaveSelect, Spi};
use std::fs::{File, OpenOptions};
use std::io::{self, Read, Write};
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, channel};
use std::sync::{Arc, Mutex};
use std::thread::sleep;
use std::time::{Duration, Instant};
use std::{fs, process, thread};

const PING: u8 = 1;
const ACK: u8 = 2;
const READ: u8 = 3;
const DATA: u8 = 4;
const WRITE: u8 = 5;
const RESTART: u8 = 6;

/// How long the emulated RP2040 has to answer a `READ` with `DATA`.
/// The longest payload a valid message can have: a little more than the 65535 byte transfer buffer.
const MAX_MESSAGE_LEN: usize = 128 * 1024;
const READ_TIMEOUT: Duration = Duration::from_secs(5);

/// Opens the link to the RP2040. `emulated` is the `--emulated-rp2040-path` path: if it's
/// given, the link is to an emulated RP2040 at that path; otherwise it's the real
/// SPI bus and GPIO pins. Exits the process if the link can't be opened.
pub fn open(emulated: Option<&Path>, spi_speed_mhz: u32) -> (TransferPort, Rp2040Control) {
    match emulated {
        Some(path) => {
            info!("Using emulated RP2040 at {}", path.display());
            let link = SocketLink::open(path).unwrap_or_else(|e| {
                error!("Failed to open emulated RP2040 link {}: {e}", path.display());
                process::exit(1);
            });
            (TransferPort::Emulated(link.clone()), Rp2040Control::Emulated(link))
        }
        None => {
            // For some reason when running periph.io host.ini function,
            // needed to use the I2C in the attiny-controller, it 'holds/exports' some of the
            // GPIO pins, so we manually 'release/unexport' them with the following.
            let gpio_number = "7";
            let _ = fs::write("/sys/class/gpio/unexport", gpio_number);

            let gpio = Gpio::new().unwrap();
            let mut run_pin = gpio.get(23).unwrap().into_output_high();
            if !run_pin.is_set_high() {
                info!("Setting run pin high to enable rp2040");
                run_pin.set_high();
                sleep(Duration::from_millis(1000));
            }
            (TransferPort::open_hardware(spi_speed_mhz), Rp2040Control::Hardware { run_pin })
        }
    }
}

const RP2040_RESET_PULSE: Duration = Duration::from_millis(100);

/// The part of the link used for transfers: waiting for the RP2040's ping, then
/// reading the transfer and writing the reply.
pub enum TransferPort {
    /// The real SPI bus, with GPIO7 as the ping line. `ping_pin` is `None` only for
    /// the moment during [`TransferPort::wait_for_transfer`] when GPIO7 is switched
    /// to an output to acknowledge a ping.
    Hardware {
        spi: Spi,
        gpio: Gpio,
        ping_pin: Option<InputPin>,
    },
    Emulated(SocketLink),
}

impl TransferPort {
    fn open_hardware(spi_speed_mhz: u32) -> TransferPort {
        let spi_speed = spi_speed_mhz * 1_000_000;
        // rPi3 can handle 12Mhz (@600Mhz), may need to back it off a little to have some slack.
        let spi;
        let attempts = 10;
        let mut attempt = 0;
        loop {
            info!("Initialising SPI at {spi_speed_mhz}Mhz");

            spi = match Spi::new(Bus::Spi0, SlaveSelect::Ss0, spi_speed, Mode::Mode3) {
                Ok(spi) => spi,
                Err(e) => {
                    if attempt == attempts - 1 {
                        error!("Failed to get SPI0: {e}");
                        process::exit(1);
                    }
                    error!("Failed to get SPI0: {e} trying again in 100ms");
                    sleep(Duration::from_millis(100));
                    attempt += 1;
                    continue;
                }
            };
            break;
        }
        if spi.set_bits_per_word(8).is_err() {
            error!("Failed to set SPI bits per word");
            process::exit(1);
        };
        if spi.set_bit_order(BitOrder::MsbFirst).is_err() {
            error!("Failed to set SPI output bit order");
            process::exit(1);
        };
        if spi.set_ss_polarity(Polarity::ActiveLow).is_err() {
            error!("Failed to set SPI SS polarity");
            process::exit(1);
        }
        let gpio = match Gpio::new() {
            Err(e) => {
                error!("Failed to get GPIO: {e}");
                process::exit(1);
            }
            Ok(gpio) => gpio,
        };
        let ping_pin = Some(get_ping_pin(&gpio, PingPinSetup::First));
        TransferPort::Hardware { spi, gpio, ping_pin }
    }

    /// Whether this is a link to an emulated RP2040, which can't be programmed or
    /// erased over SWD.
    pub fn is_emulated(&self) -> bool {
        matches!(self, TransferPort::Emulated(_))
    }

    /// Waits up to `timeout` for the RP2040 to ping that it has a transfer ready.
    /// If it does, acknowledges the ping and returns true; the caller should then
    /// read the transfer. Returns false on timeout.
    pub fn wait_for_transfer(&mut self, timeout: Duration) -> bool {
        match self {
            TransferPort::Hardware { gpio, ping_pin, .. } => {
                let pin = ping_pin.as_mut().expect("ping pin is an input between transfers");
                let poll_result = pin.poll_interrupt(false, Some(timeout));
                if !matches!(poll_result, Ok(Some(_))) {
                    return false;
                }
                // Acknowledge the ping by briefly switching GPIO7 to an output and
                // driving it low, then switch it back to an input, ready for the next
                // ping.
                drop(ping_pin.take());
                let output_pin = match gpio.get(7) {
                    Ok(pin) => pin.into_output_low(),
                    Err(e) => {
                        error!(
                            "Failed to get pi ping interrupt pin ({e}), \
        is 'dtoverlay=spi0-1cs,cs0_pin=8' set in your config.txt?"
                        );
                        process::exit(1);
                    }
                };
                drop(output_pin);
                *ping_pin = Some(get_ping_pin(gpio, PingPinSetup::AfterPing));
                true
            }
            TransferPort::Emulated(link) => link.wait_for_ping(timeout).unwrap_or_else(|e| {
                error!("Emulated RP2040 link failed: {e}");
                process::exit(1);
            }),
        }
    }

    /// Reads (clocks in) exactly `buf.len()` bytes of the transfer from the RP2040.
    pub fn read(&mut self, buf: &mut [u8]) -> io::Result<()> {
        match self {
            TransferPort::Hardware { spi, .. } => {
                spi.read(buf).map(|_| ()).map_err(io::Error::other)
            }
            TransferPort::Emulated(link) => link.read(buf),
        }
    }

    /// Writes (clocks out) `buf` to the RP2040, as the reply to a transfer.
    pub fn write(&mut self, buf: &[u8]) -> io::Result<()> {
        match self {
            TransferPort::Hardware { spi, .. } => {
                spi.write(buf).map(|_| ()).map_err(io::Error::other)
            }
            TransferPort::Emulated(link) => link.send(WRITE, buf),
        }
    }
}

/// Why the ping pin is being set up. This decides how many times setting its
/// interrupt is retried, and how.
enum PingPinSetup {
    /// At startup: up to 10 attempts, freeing GPIO7 between them.
    First,
    /// After acknowledging a ping: up to 100 attempts.
    AfterPing,
}

/// Sets up GPIO7 as an input with an interrupt on its rising edge, which is how the
/// RP2040 pings. Exits the process if that fails.
fn get_ping_pin(gpio: &Gpio, setup: PingPinSetup) -> InputPin {
    let mut pin = match gpio.get(7) {
        Ok(pin) => pin.into_input(),
        Err(e) => {
            error!(
                "Failed to get pi ping interrupt pin ({e}), \
        is 'dtoverlay=spi0-1cs,cs0_pin=8' set in your config.txt?"
            );
            process::exit(1);
        }
    };
    pin.clear_interrupt()
        .map_err(|e| {
            error!("Unable to clear pi ping interrupt pin: {e}");
            process::exit(1);
        })
        .unwrap();

    // NOTE: `rppal` now has a `debounce` option here which may be worth exploring.
    let attempts = match setup {
        PingPinSetup::First => 10,
        // this seems to happen when save_audio fails...
        PingPinSetup::AfterPing => 100,
    };
    for i in 0..attempts {
        match pin.set_interrupt(Trigger::RisingEdge, None) {
            Ok(()) => break,
            Err(e) => {
                if i == attempts - 1 {
                    error!("Unable to set pi ping interrupt: {e}");
                    process::exit(1);
                }
                if let PingPinSetup::First = setup {
                    let _ = free_gpio7();
                }
                info!("Pin interrupts failed, trying again {e} in 100ms");
                sleep(Duration::from_millis(100));
            }
        }
    }
    pin
}

/// The part of the link used to control the RP2040 itself: restarting and
/// reprogramming it.
pub enum Rp2040Control {
    /// The real RP2040, restarted through its run pin (GPIO23).
    Hardware {
        run_pin: OutputPin,
    },
    Emulated(SocketLink),
}

impl Rp2040Control {
    /// Whether this is the link to an emulated RP2040.
    pub fn is_emulated(&self) -> bool {
        matches!(self, Rp2040Control::Emulated(_))
    }

    /// Restarts the RP2040. On hardware, this holds the run pin low for `RP2040_RESET_PULSE`.
    pub fn restart(&mut self) {
        info!("Restarting rp2040");
        match self {
            Rp2040Control::Hardware { run_pin } => {
                if !run_pin.is_set_high() {
                    run_pin.set_high();
                    sleep(Duration::from_millis(1000));
                }
                run_pin.set_low();
                sleep(RP2040_RESET_PULSE);
                run_pin.set_high();
            }
            Rp2040Control::Emulated(link) => {
                if let Err(e) = link.send(RESTART, &[]) {
                    error!("Failed to restart emulated RP2040: {e}");
                }
            }
        }
    }

    /// Programs the RP2040 with the firmware this tc2-agent expects, by running
    /// `tc2-hat-rp2040`. An emulated RP2040 has no SWD, so there it's up to the emulator to
    /// provide the programmer's `openocd` (or `tc2-hat-rp2040`), so that a hung RP2040 is
    /// reprogrammed here as it is on a camera, rather than the agent failing.
    pub fn program(&mut self) -> io::Result<()> {
        program_rp2040()
    }
}

/// A message from the RP2040 (type byte and payload), or the read error that ended the stream.
type LinkMessage = io::Result<(u8, Vec<u8>)>;

/// The connection to an emulated RP2040. It's cloned so that the [`TransferPort`]
/// and the [`Rp2040Control`] can each hold one, and all clones share the same
/// connection. Both send messages on it, but only the transfer loop (through the
/// `TransferPort`) receives them.
#[derive(Clone)]
pub struct SocketLink {
    /// Messages from the RP2040, passed on by the reader thread. A read error is
    /// passed on too, and is the last message.
    messages: Arc<Mutex<Receiver<LinkMessage>>>,
    writer: Arc<Mutex<File>>,
    /// Set when a `PING` arrives while reading a reply. On hardware, an edge on the interrupt
    /// line during a transfer stays pending until the next poll, so this makes the next
    /// [`SocketLink::wait_for_ping`] see it too, instead of waiting for another one.
    pending_ping: Arc<AtomicBool>,
}

impl SocketLink {
    fn open(path: &Path) -> io::Result<SocketLink> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let mut reader = file.try_clone()?;
        let (tx, rx) = channel();
        // Read messages on a separate thread and pass them on through a channel.
        // Reading the file directly would block with no timeout, and waiting for a
        // ping must be able to time out.
        thread::Builder::new().name("rp2040-interface".to_string()).spawn(move || {
            loop {
                let message = read_message(&mut reader);
                let failed = message.is_err();
                if tx.send(message).is_err() || failed {
                    break;
                }
            }
        })?;
        Ok(SocketLink {
            messages: Arc::new(Mutex::new(rx)),
            writer: Arc::new(Mutex::new(file)),
            pending_ping: Arc::new(AtomicBool::new(false)),
        })
    }

    fn send(&self, kind: u8, payload: &[u8]) -> io::Result<()> {
        let mut message = Vec::with_capacity(5 + payload.len());
        message.push(kind);
        message.extend((payload.len() as u32).to_le_bytes());
        message.extend(payload);
        self.writer.lock().unwrap().write_all(&message)
    }

    /// Waits up to `timeout` for the next message from the RP2040. Returns `None`
    /// on timeout, and an error if the link has failed or closed.
    fn receive(&self, timeout: Duration) -> io::Result<Option<(u8, Vec<u8>)>> {
        match self.messages.lock().unwrap().recv_timeout(timeout) {
            Ok(message) => message.map(Some),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => {
                Err(io::Error::other("emulated RP2040 link closed"))
            }
        }
    }

    /// Waits up to `timeout` for a `PING`, and acknowledges it. Returns false on
    /// timeout.
    ///
    /// Any other message is skipped. tc2-agent and the emulated RP2040 can each
    /// restart without the other, which can leave stale messages from an earlier
    /// transfer in the queue.
    fn wait_for_ping(&self, timeout: Duration) -> io::Result<bool> {
        if self.pending_ping.swap(false, Ordering::SeqCst) {
            self.send(ACK, &[])?;
            return Ok(true);
        }
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            match self.receive(remaining)? {
                None => return Ok(false),
                Some((PING, _)) => {
                    self.send(ACK, &[])?;
                    return Ok(true);
                }
                Some((kind, _)) => debug!("Skipping message kind {kind} while waiting for a ping"),
            }
        }
    }

    /// Sends a `READ` for `buf.len()` bytes, and fills `buf` from the `DATA` reply.
    /// Stale messages other than `DATA` are skipped. The emulated RP2040 always
    /// answers a `READ` (with zeros if there's no transfer), so no reply within
    /// [`READ_TIMEOUT`] is an error.
    fn read(&self, buf: &mut [u8]) -> io::Result<()> {
        self.send(READ, &(buf.len() as u32).to_le_bytes())?;
        loop {
            match self.receive(READ_TIMEOUT)? {
                Some((DATA, data)) if data.len() == buf.len() => {
                    buf.copy_from_slice(&data);
                    return Ok(());
                }
                Some((DATA, data)) => {
                    return Err(io::Error::other(format!(
                        "asked for {} bytes, got {}",
                        buf.len(),
                        data.len()
                    )));
                }
                Some((PING, _)) => {
                    debug!("Got a ping while reading, keeping it for the next wait");
                    self.pending_ping.store(true, Ordering::SeqCst);
                }
                Some((kind, _)) => debug!("Skipping message kind {kind} while reading"),
                None => {
                    return Err(io::Error::other(format!(
                        "no response from emulated RP2040 within {READ_TIMEOUT:?}"
                    )));
                }
            }
        }
    }
}

/// Reads one `[kind][length][payload]` message.
fn read_message(reader: &mut File) -> io::Result<(u8, Vec<u8>)> {
    let mut header = [0u8; 5];
    reader.read_exact(&mut header)?;
    let len = u32::from_le_bytes(header[1..5].try_into().unwrap()) as usize;
    if len > MAX_MESSAGE_LEN {
        // A bad length means the stream is out of step. Allocating it could abort the process.
        return Err(io::Error::other(format!("message length {len} is too large")));
    }
    let mut payload = vec![0u8; len];
    reader.read_exact(&mut payload)?;
    Ok((header[0], payload))
}

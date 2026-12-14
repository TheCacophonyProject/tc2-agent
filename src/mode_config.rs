use argh::FromArgs;
use std::path::PathBuf;

fn default_spi_speed_mhz() -> u32 {
    12
}

#[derive(FromArgs)]
/// Agent for `tc2-firmware` to output thermal camera frames to either a local unix domain socket,
/// or a remote viewer application via wifi.
pub struct ModeConfig {
    /// output frames over wifi to `tc2-frames` desktop application
    #[argh(switch)]
    pub(crate) use_wifi: bool,

    /// raspberry pi SPI speed in Mhz, defaults to 12
    #[argh(option, default = "default_spi_speed_mhz()")]
    pub(crate) spi_speed_mhz: u32,

    /// let the rp2040 offload recordings again even if they were already received in full by
    /// medium power streaming, rather than telling it to erase them
    #[argh(switch)]
    pub(crate) offload_medium_power_duplicates: bool,

    /// talk to an emulated RP2040 through this socket or device (e.g. a virtio-serial port) instead of over SPI and GPIO
    #[argh(option)]
    pub(crate) emulated_rp2040_path: Option<PathBuf>,
}

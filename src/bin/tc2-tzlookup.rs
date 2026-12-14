//! Prints the name of the timezone at a location, e.g. `Pacific/Auckland`.
//!
//!     tc2-tzlookup <lat> <lng>
//!     tc2-tzlookup --version
//!
//! Finding the timezone means loading the world's timezone boundaries, which takes about 100MB
//! of memory and several seconds of CPU on the camera. tc2-agent runs this as a separate process
//! so that the memory is given back as soon as the answer is known.
//!
//! `--version` prints an identifier of the timezone data. tc2-agent includes it in the key of its
//! cached lookups, so changing the data causes fresh lookups.

use std::process::ExitCode;

/// Update this whenever the `tzf-rs` dependency (and so its bundled timezone data) is updated.
const DATA_VERSION: &str = "tzf-rs-1.3.3";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.iter().map(String::as_str).collect::<Vec<_>>().as_slice() {
        ["--version"] => {
            println!("{DATA_VERSION}");
            ExitCode::SUCCESS
        }
        [lat, lng] => {
            let (Ok(lat), Ok(lng)) = (lat.parse::<f64>(), lng.parse::<f64>()) else {
                eprintln!("Invalid location: {lat} {lng}");
                return ExitCode::from(2);
            };
            let name = tzf_rs::DefaultFinder::new().get_tz_name(lng, lat).to_string();
            if name.is_empty() {
                eprintln!("No timezone found at {lat} {lng}");
                return ExitCode::FAILURE;
            }
            println!("{name}");
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("Usage: tc2-tzlookup <lat> <lng> | --version");
            ExitCode::from(2)
        }
    }
}

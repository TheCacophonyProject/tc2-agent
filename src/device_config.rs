use core::fmt;
use std::collections::HashMap;
// Read camera config file
use crate::detection_mask::DetectionMask;
use crate::set_system_timezone;
use byteorder::{LittleEndian, WriteBytesExt};
use chrono::{
    DateTime, Duration, FixedOffset, Local, NaiveDate, NaiveDateTime, NaiveTime, TimeZone, Utc,
};
use log::{error, info, warn};
use louvre::triangulate;
use notify::event::{AccessKind, AccessMode};
use notify::{Event, EventKind, RecommendedWatcher, RecursiveMode, Watcher};
use serde::de::Error;
use serde::{Deserialize, Deserializer};
use std::fmt::{Debug, Formatter};
use std::io::{Cursor, Write};
use std::ops::Add;
use std::path::Path;
use std::process::Command;
use std::str::FromStr;
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::{fs, process};
use sun_times::sun_times;
use toml::Value;
use toml::value::Offset;

/// The path of `tc2-tzlookup`, the helper program that finds the timezone at a location. It can
/// be overridden with the `TC2_TZLOOKUP` environment variable.
///
/// The helper (the `tc2-tzlookup` binary in this crate) is shipped in the same package as
/// tc2-agent.
const TZLOOKUP: &str = "/usr/bin/tc2-tzlookup";

/// Where the result of the last timezone lookup is saved, so the lookup can be skipped when the
/// location hasn't changed. It's only a cache, so it's safe to delete.
///
/// The file has two lines: the cache key (the helper's version and the location; see
/// [`timezone_name`]), then the timezone name.
const TIMEZONE_CACHE: &str = "/var/cache/tc2-agent/timezone";

/// The name of the timezone at a location (e.g. `Pacific/Auckland`).
///
/// Finding it means loading the world's timezone boundaries, which takes about 100MB of memory
/// and several seconds of CPU on the camera. tc2-agent used to keep the boundaries loaded for its
/// whole life. That memory then sat idle outside the recording window and got swapped out to the
/// SD card, which on a slow card can stall the whole system.
///
/// So the lookup is now done by a separate process, `tc2-tzlookup`, which exits as soon as it has
/// the answer, giving all that memory back. And because the answer only changes if the camera is
/// moved, it's also cached (see [`TIMEZONE_CACHE`]). The cache key includes the helper's version,
/// so an update to its timezone data causes a fresh lookup.
///
/// If the helper fails, any cached answer is used, even one for another location or helper
/// version, as it's still more likely to be right than no timezone at all. Failing that, the
/// system's current timezone is used, so that a missing helper never stops the agent starting.
pub fn timezone_name(lng: f64, lat: f64) -> Result<String, String> {
    let helper = std::env::var("TC2_TZLOOKUP").unwrap_or_else(|_| TZLOOKUP.to_string());
    let cached = fs::read_to_string(TIMEZONE_CACHE).ok().and_then(|cached| {
        let (key, name) = cached.split_once('\n')?;
        let name = name.trim();
        (!name.is_empty()).then(|| (key.to_string(), name.to_string()))
    });
    let version = Command::new(&helper)
        .arg("--version")
        .output()
        .ok()
        .filter(|output| output.status.success())
        .map(|output| String::from_utf8_lossy(&output.stdout).trim().to_string());
    // The location in the key is rounded to 4 decimal places (about 10m). Without rounding, the
    // same location can arrive as -43.5333 (from the config) or -43.533298 (from the portal, as an
    // f32). As different keys, they'd keep replacing each other in this one-entry cache, costing a
    // lookup each time. Rounding to 10m can't change the answer, unless the camera is within 10m
    // of a timezone border.
    let key = format!("{} {lng:.4} {lat:.4}", version.as_deref().unwrap_or("unknown"));
    if let Some((cached_key, name)) = &cached
        && version.is_some()
        && *cached_key == key
    {
        info!("Using the cached timezone '{name}' for the location");
        return Ok(name.clone());
    }
    let started = std::time::Instant::now();
    let looked_up = Command::new(&helper)
        .arg(format!("{lat}"))
        .arg(format!("{lng}"))
        .output()
        .map_err(|e| format!("Couldn't run {helper}: {e}"))
        .and_then(|output| {
            let name = String::from_utf8_lossy(&output.stdout).trim().to_string();
            if output.status.success() && !name.is_empty() {
                Ok(name)
            } else {
                Err(format!(
                    "{helper} failed ({}): {}",
                    output.status,
                    String::from_utf8_lossy(&output.stderr).trim()
                ))
            }
        });
    match looked_up {
        Ok(name) => {
            info!("Looked up timezone '{name}' for the location in {:?}", started.elapsed());
            if let Some(dir) = Path::new(TIMEZONE_CACHE).parent() {
                let _ = fs::create_dir_all(dir);
            }
            if let Err(e) = fs::write(TIMEZONE_CACHE, format!("{key}\n{name}\n")) {
                warn!("Couldn't cache the timezone lookup: {e}");
            }
            Ok(name)
        }
        Err(e) => match cached {
            Some((_, name)) => {
                warn!("{e}; using the cached timezone '{name}', which may be for another location");
                Ok(name)
            }
            None => match localzone::get_local_zone() {
                Some(name) => {
                    warn!("{e}; using the system's current timezone '{name}'");
                    Ok(name)
                }
                None => Err(format!("{e}; and the system's current timezone is unknown")),
            },
        },
    }
}

fn default_constant_recorder() -> bool {
    false
}
fn default_low_power_mode() -> bool {
    false
}
fn default_instant_classify() -> bool {
    false
}
fn default_mask_regions() -> DetectionMask {
    DetectionMask::new(None)
}

fn default_min_disk_space_mb() -> u32 {
    200
}

fn default_location_timestamp() -> Option<u64> {
    None
}

fn default_location_accuracy() -> Option<f32> {
    None
}
fn default_output_dir() -> String {
    String::from("/var/spool/cptv")
}

fn default_postproccess() -> bool {
    false
}

#[allow(dead_code)]
fn default_activate_thermal_throttler() -> bool {
    false
}

fn default_recording_start_time() -> AbsRelTime {
    AbsRelTime { relative_time_seconds: Some(-(60 * 30)), absolute_time: None }
}

fn default_recording_stop_time() -> AbsRelTime {
    AbsRelTime { relative_time_seconds: Some(60 * 30), absolute_time: None }
}

#[derive(Debug)]
struct TimeUnit(char);

#[derive(Debug)]
struct NumberString(String, Option<TimeUnit>, bool);

fn sign(p1: (f64, f64), p2: (f64, f64), p3: (f64, f64)) -> f64 {
    (p1.0 - p3.0) * (p2.1 - p3.1) - (p2.0 - p3.0) * (p1.1 - p3.1)
}

fn point_in_triangle(triangle: ((f64, f64), (f64, f64), (f64, f64)), point: (f64, f64)) -> bool {
    let d1 = sign(point, triangle.0, triangle.1);
    let d2 = sign(point, triangle.1, triangle.2);
    let d3 = sign(point, triangle.2, triangle.0);

    let has_neg = (d1 < 0.) || (d2 < 0.) || (d3 < 0.);
    let has_pos = (d1 > 0.) || (d2 > 0.) || (d3 > 0.);

    !(has_neg && has_pos)
}

fn deserialize_mask_regions<'de, D>(deserializer: D) -> Result<DetectionMask, D::Error>
where
    D: Deserializer<'de>,
{
    let masks: toml::map::Map<String, Value> = Deserialize::deserialize(deserializer)?;
    let mut regions: HashMap<String, Vec<[f64; 2]>> = HashMap::new();
    for (label, mask_region) in masks {
        let mut region = Vec::new();
        match mask_region {
            Value::Array(val) => {
                for (i, item) in val.iter().enumerate() {
                    match item {
                        Value::Array(coord) => {
                            if coord.len() != 2 {
                                error!(
                                    "Region '{}'[{}]: Expected coord array of length 2, got {}",
                                    label,
                                    i,
                                    coord.len()
                                );
                            } else {
                                let mut x = 0.0;
                                let mut y;
                                for (idx, el) in coord.iter().enumerate() {
                                    let el_val = match &el {
                                        Value::Float(float_val) => Some(*float_val),
                                        Value::Integer(int_val) => Some(*int_val as f64),
                                        _ => {
                                            error!(
                                                "Region '{}'[{}].{}: Unsupported coordinate value, expected Float or Integer",
                                                label,
                                                i,
                                                if idx == 0 { 'x' } else { 'y' }
                                            );
                                            None
                                        }
                                    };
                                    if let Some(val) = el_val {
                                        if idx == 0 {
                                            x = val;
                                        } else {
                                            y = val;
                                            region.push([x, y]);
                                        }
                                    }
                                }
                            }
                        }
                        _ => error!("Region '{label}'[{i}]: Expected array of [x, y] coordinates",),
                    }
                }
            }
            _ => error!("Region '{label}': Must be an array of [[x, y], ...] coordinates"),
        }
        regions.insert(label.clone(), region);
    }
    // Now need to triangulate polygons, and then fill the mask.
    let mut triangles = Vec::new();
    let w = 160.0;
    let h = 120.0;
    for (_label, polygon) in regions {
        let mut polygon = polygon.concat();
        let (polygon, triangulated_indices) = triangulate(&mut polygon, 2);
        for corners in triangulated_indices.chunks_exact(6) {
            // Map each triangle into the frame space, then do 'point-in triangle checks for each pixel of the frame.
            triangles.push((
                (polygon[corners[0]] * w, polygon[corners[1]] * h),
                (polygon[corners[2]] * w, polygon[corners[3]] * h),
                (polygon[corners[4]] * w, polygon[corners[5]] * h),
            ));
        }
    }
    let mut mask = DetectionMask::new(None);
    for y in 0..120 {
        for x in 0..160 {
            for triangle in &triangles {
                if point_in_triangle(*triangle, (x as f64, y as f64)) {
                    mask.set_pos(x, y);
                }
            }
        }
    }
    Ok(mask)
}

fn from_time_abs_or_rel_str<'de, D>(deserializer: D) -> Result<AbsRelTime, D::Error>
where
    D: Deserializer<'de>,
{
    let s: String = Deserialize::deserialize(deserializer)?;

    // NOTE: This is probably not that robust on all possible input strings – but we should solve this
    //  with better validation/UI elsewhere where users are inputting time offsets
    let mut tokens: Vec<NumberString> = Vec::new();
    for char in s.chars() {
        match char {
            '-' | '+' | '0' | '1' | '2' | '3' | '4' | '5' | '6' | '7' | '8' | '9' => {
                if let Some(NumberString(n, _, _)) = tokens.last_mut() {
                    n.push(char);
                } else {
                    tokens.push(NumberString(String::from(char), None, true));
                }
            }
            's' | 'h' | 'm' | 'z' => {
                if let Some(NumberString(_, o, _)) = tokens.last_mut() {
                    *o = Some(TimeUnit(char));
                } else {
                    // Parse error
                    return Err(Error::custom(format!(
                        "Unexpected token in time string '{s}': unit specifier before integer"
                    )));
                }
                tokens.push(NumberString(String::from(""), None, true));
            }
            ':' => {
                let count = tokens.len();
                if let Some(NumberString(_, o, is_relative)) = tokens.last_mut() {
                    if count == 1 {
                        *o = Some(TimeUnit('h'));
                    } else if count == 2 {
                        *o = Some(TimeUnit('m'));
                    } else if count == 3 {
                        *o = Some(TimeUnit('s'));
                    };
                    *is_relative = false;
                } else {
                    // Parse error
                    return Err(Error::custom(format!(
                        "Unexpected token in time string '{s}': ':' before hour specifier"
                    )));
                }
                tokens.push(NumberString(String::from(""), None, false));
            }
            _ => {
                return Err(Error::custom(format!(
                    "Unexpected token in time string '{s}': '{char}'"
                )));
            }
        }
    }
    let mut relative_time_seconds = None;
    let mut absolute_time = None;
    for token in &tokens {
        if token.2 {
            if relative_time_seconds.is_none() {
                relative_time_seconds = Some(0);
            }
        } else if absolute_time.is_none() {
            absolute_time = Some(HourMin { hour: 0, min: 0 });
        }

        if let Some(ref mut seconds) = relative_time_seconds {
            if let Ok(mut num) = token.0.parse::<i32>() {
                if let Some(unit) = &token.1 {
                    let mul = match unit.0 {
                        's' => 1,
                        'm' => 60,
                        'h' => 60 * 60,
                        _ => 1,
                    };
                    num *= mul;
                } else {
                    num *= 60; // Default unit is minutes if none specified
                }
                if *seconds < 0 && num > 0 {
                    *seconds += -num;
                } else {
                    *seconds += num;
                }
            }
        } else if let Some(ref mut hour_min) = absolute_time
            && let Ok(num) = token.0.parse::<i32>()
        {
            if let Some(unit) = &token.1 {
                match unit.0 {
                    'm' => hour_min.min = num as u8,
                    'h' => hour_min.hour = num as u8,
                    _ => {}
                };
            } else {
                hour_min.min = num as u8
            }
        }
    }
    if absolute_time.is_none() && relative_time_seconds.is_none() {
        error!("Failed to parse window time: {s}");
        Err(Error::custom(format!("Failed to parse window time: {s}")))
    } else {
        Ok(AbsRelTime { absolute_time, relative_time_seconds })
    }
}

fn timestamp_to_u64<'de, D>(deserializer: D) -> Result<Option<u64>, D::Error>
where
    D: Deserializer<'de>,
{
    let date_time: toml::value::Datetime = Deserialize::deserialize(deserializer)?;
    let date = date_time.date.expect("Should have date");
    let time = date_time.time.expect("should have time");
    let offset = date_time.offset.expect("should have offset");
    let offset_minutes = match offset {
        Offset::Z => 0,
        Offset::Custom { minutes } => minutes,
    } as i32;
    let fixed_offset = if offset_minutes < 0 {
        FixedOffset::east_opt(offset_minutes * 60)
    } else {
        FixedOffset::west_opt(offset_minutes * 60)
    };
    if let Some(fixed_offset) = fixed_offset {
        let naive_utc = NaiveDateTime::new(
            NaiveDate::from_ymd_opt(date.year as i32, date.month as u32, date.day as u32).unwrap(),
            NaiveTime::from_hms_nano_opt(
                time.hour as u32,
                time.minute as u32,
                time.second as u32,
                time.nanosecond,
            )
            .unwrap(),
        )
        .add(fixed_offset);
        let local = DateTime::<Utc>::from_naive_utc_and_offset(naive_utc, Utc);
        Ok(Some(local.with_timezone(&Utc).timestamp_micros() as u64))
    } else {
        Ok(None)
    }
}

fn location_accuracy_to_f32<'de, D>(deserializer: D) -> Result<Option<f32>, D::Error>
where
    D: Deserializer<'de>,
{
    let location_accuracy: f32 = Deserialize::deserialize(deserializer)?;
    if location_accuracy == 0.0 { Ok(None) } else { Ok(Some(location_accuracy)) }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
struct LocationSettings {
    latitude: Option<f32>,
    longitude: Option<f32>,
    altitude: Option<f32>,

    #[serde(deserialize_with = "timestamp_to_u64", default = "default_location_timestamp")]
    timestamp: Option<u64>,
    #[serde(deserialize_with = "location_accuracy_to_f32", default = "default_location_accuracy")]
    accuracy: Option<f32>,
}

#[derive(Debug, PartialEq, Clone, Copy)]
struct HourMin {
    hour: u8,
    min: u8,
}

fn timezone_offset_seconds() -> i32 {
    // IMPORTANT: This relies on the system timezone being set correctly to the same locale as the
    // devices' GPS coordinates to work out correct absolute start/end recording window times.
    let now = Local::now();
    let local_tz = now.timezone();
    local_tz.offset_from_utc_datetime(&now.naive_utc()).local_minus_utc()
}
#[derive(PartialEq, Clone)]
pub struct AbsRelTime {
    absolute_time: Option<HourMin>,
    relative_time_seconds: Option<i32>,
}

impl Debug for AbsRelTime {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        let absolute_time = self.absolute_time;
        let relative_time = self.relative_time_seconds;
        if let Some(time) = absolute_time {
            return f
                .debug_struct("AbsoluteTime")
                .field("hour", &time.hour)
                .field("min", &time.min)
                .finish();
        }
        if let Some(time) = relative_time {
            return f.debug_struct("RelativeOffset").field("secs", &time).finish();
        }
        Err(fmt::Error)
    }
}

impl AbsRelTime {
    pub fn time_offset(&self) -> (bool, i32) {
        // Absolute or relative time in seconds in the day
        if let Some(abs_time) = &self.absolute_time {
            // NOTE: We need to convert this to UTC offsets, since that's what our timestamp is.
            let seconds_past_midnight =
                (abs_time.hour as i32 * 60 * 60) + (abs_time.min as i32 * 60);
            //info!("Seconds past midnight local {}", seconds_past_midnight);
            let tz_offset = timezone_offset_seconds();
            // info!(
            //     "TZ offset {}, seconds past UTC midnight {}",
            //     tz_offset,
            //     (seconds_past_midnight - tz_offset) % 86_400
            // );
            (true, (seconds_past_midnight - tz_offset) % 86_400)
        } else {
            (false, self.relative_time_seconds.unwrap())
        }
    }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
struct TimeWindow {
    #[serde(
        rename = "start-recording",
        deserialize_with = "from_time_abs_or_rel_str",
        default = "default_recording_start_time"
    )]
    start_recording: AbsRelTime,
    #[serde(
        rename = "stop-recording",
        deserialize_with = "from_time_abs_or_rel_str",
        default = "default_recording_stop_time"
    )]
    stop_recording: AbsRelTime,
}

impl Default for TimeWindow {
    fn default() -> Self {
        TimeWindow {
            start_recording: default_recording_start_time(),
            stop_recording: default_recording_stop_time(),
        }
    }
}

#[repr(u8)]
#[derive(Deserialize, Debug, PartialEq, Clone, Copy)]
pub enum AudioMode {
    Disabled = 0,
    AudioOnly = 1,
    AudioOrThermal = 2,
    AudioAndThermal = 3,
}

impl From<AudioMode> for u8 {
    fn from(audio_mode: AudioMode) -> u8 {
        audio_mode as u8
    }
}

impl FromStr for AudioMode {
    type Err = ();

    fn from_str(input: &str) -> Result<AudioMode, Self::Err> {
        match input {
            "Disabled" => Ok(AudioMode::Disabled),
            "AudioOnly" => Ok(AudioMode::AudioOnly),
            "AudioOrThermal" => Ok(AudioMode::AudioOrThermal),
            "AudioAndThermal" => Ok(AudioMode::AudioAndThermal),
            _ => Err(()),
        }
    }
}

impl TryFrom<u8> for AudioMode {
    type Error = ();

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        use AudioMode::*;

        match value {
            0 => Ok(Disabled),
            1 => Ok(AudioOnly),
            2 => Ok(AudioOrThermal),
            3 => Ok(AudioAndThermal),
            _ => Err(()),
        }
    }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
pub struct AudioSettings {
    #[serde(
        rename = "audio-mode",
        default = "default_audio_mode",
        deserialize_with = "deserialize_audio_mode"
    )]
    pub audio_mode: AudioMode,
    #[serde(rename = "random-seed", default = "default_audio_seed")]
    pub audio_seed: u32,
}

impl Default for AudioSettings {
    fn default() -> Self {
        AudioSettings { audio_mode: default_audio_mode(), audio_seed: 0 }
    }
}

fn default_audio_seed() -> u32 {
    0
}

fn default_audio_mode() -> AudioMode {
    AudioMode::Disabled
}

fn deserialize_audio_mode<'de, D>(deserializer: D) -> Result<AudioMode, D::Error>
where
    D: Deserializer<'de>,
{
    let audio_mode_raw: String = Deserialize::deserialize(deserializer)?;
    if let Ok(mode) = AudioMode::from_str(&audio_mode_raw) {
        Ok(mode)
    } else {
        error!("Failed to parse audio mode: {audio_mode_raw}");
        Err(Error::custom(format!("Failed to parse audio mode: {audio_mode_raw}")))
    }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
struct DeviceRegistration {
    id: Option<u32>,
    group: Option<String>,
    name: Option<String>,
    server: Option<String>,
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
struct ThermalMotionSettings {
    #[serde(rename = "postprocess", default = "default_postproccess")]
    postprocess: bool,
}

impl Default for ThermalMotionSettings {
    fn default() -> Self {
        ThermalMotionSettings { postprocess: default_postproccess() }
    }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
struct ThermalRecordingSettings {
    #[serde(rename = "output-dir", default = "default_output_dir")]
    output_dir: String,
    #[serde(rename = "constant-recorder", default = "default_constant_recorder")]
    constant_recorder: bool,
    #[serde(rename = "use-low-power-mode", default = "default_low_power_mode")]
    use_low_power_mode: bool,
    #[serde(rename = "instant-classify", default = "default_instant_classify")]
    instant_classify: bool,
    #[serde(rename = "min-disk-space-mb", default = "default_min_disk_space_mb")]
    min_disk_space_mb: u32,
    #[serde(
        rename = "mask-regions",
        default = "default_mask_regions",
        deserialize_with = "deserialize_mask_regions"
    )]
    mask_regions: DetectionMask,
}

impl Default for ThermalRecordingSettings {
    fn default() -> Self {
        ThermalRecordingSettings {
            output_dir: default_output_dir(),
            constant_recorder: default_constant_recorder(),
            min_disk_space_mb: default_min_disk_space_mb(),
            use_low_power_mode: default_low_power_mode(),
            instant_classify: default_instant_classify(),
            mask_regions: default_mask_regions(),
        }
    }
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
#[allow(dead_code)]
struct ThermalThrottlerSettings {
    #[serde(default = "default_activate_thermal_throttler")]
    activate: bool,
}

#[derive(Deserialize, Debug, PartialEq, Clone)]
pub struct DeviceConfig {
    #[serde(rename = "audio-recording", default)]
    audio_info: AudioSettings,
    #[serde(rename = "windows", default)]
    recording_window: TimeWindow,
    #[serde(rename = "device")]
    device_info: Option<DeviceRegistration>,
    #[serde(rename = "thermal-recorder", default)]
    recording_settings: ThermalRecordingSettings,
    location: Option<LocationSettings>,

    #[serde(rename = "thermal-motion", default)]
    motion_settings: ThermalMotionSettings,
}

impl DeviceConfig {
    pub fn has_location(&self) -> bool {
        if let Some(location_settings) = &self.location {
            location_settings.longitude.is_some() && location_settings.latitude.is_some()
        } else {
            false
        }
    }
    pub fn is_registered(&self) -> bool {
        if let Some(device) = &self.device_info {
            device.id.is_some() && device.name.is_some() && device.group.is_some()
        } else {
            false
        }
    }

    // Only call these once we know the device is registered
    pub fn device_id(&self) -> u32 {
        self.device_info.as_ref().unwrap().id.unwrap()
    }

    pub fn device_name(&self) -> &[u8] {
        self.device_info.as_ref().unwrap().name.as_ref().unwrap().as_bytes()
    }

    pub fn lat_lng(&self) -> (f32, f32) {
        let location = self.location.as_ref().expect("A device location is required");
        (
            location.latitude.expect("A valid latitude is required"),
            location.longitude.expect("A valid longitude is required"),
        )
    }
    pub fn location_timestamp(&self) -> Option<u64> {
        self.location.as_ref().unwrap().timestamp
    }
    pub fn location_altitude(&self) -> Option<f32> {
        self.location.as_ref().unwrap().altitude
    }
    pub fn location_accuracy(&self) -> Option<f32> {
        self.location.as_ref().unwrap().accuracy
    }
    pub fn recording_window(&self) -> (AbsRelTime, AbsRelTime) {
        (
            self.recording_window.start_recording.clone(),
            self.recording_window.stop_recording.clone(),
        )
    }

    pub fn mask_piece(&self, index: usize) -> &[u8] {
        let piece_length = 100;
        let offset = index * piece_length;
        &self.recording_settings.mask_regions.inner()[offset..2400.min(offset + piece_length)]
    }

    #[allow(unused)]
    pub fn mask(&self) -> &DetectionMask {
        &self.recording_settings.mask_regions
    }

    pub fn output_dir(&self) -> &str {
        &self.recording_settings.output_dir
    }

    pub fn is_postprocessing_enabled(&self) -> bool {
        self.motion_settings.postprocess
    }

    pub fn is_continuous_recorder(&self) -> bool {
        self.recording_settings.constant_recorder
            || (self.recording_window.start_recording.absolute_time.is_some()
                && self.recording_window.stop_recording.absolute_time.is_some()
                && self.recording_window.start_recording == self.recording_window.stop_recording)
    }
    pub fn use_low_power_mode(&self) -> bool {
        self.recording_settings.use_low_power_mode
    }
    pub fn use_medium_power_mode(&self) -> bool {
        self.recording_settings.use_low_power_mode && self.recording_settings.instant_classify
    }
    pub fn use_high_power_mode(&self) -> bool {
        !self.recording_settings.use_low_power_mode
    }

    pub fn load_from_fs() -> Result<DeviceConfig, &'static str> {
        let config_toml =
            fs::read("/etc/cacophony/config.toml").map_err(|_| "Error reading file from disk")?;
        let config_toml_str =
            String::from_utf8(config_toml).map_err(|_| "Error parsing string from utf8")?;
        let device_config: Result<DeviceConfig, toml::de::Error> = toml::from_str(&config_toml_str);
        match device_config {
            Ok(device_config) => {
                // TODO: Make sure device has sane windows etc.
                if !device_config.has_location() {
                    error!(
                        "No location set for this device. To enter recording mode, a location must be set."
                    );
                    // TODO: Event log error?
                    process::exit(1);
                }
                if !device_config.is_registered() {
                    error!(
                        "This device is not yet registered.  \
                    To enter recording mode the device must be named assigned to a project."
                    );
                    // TODO: Event log error?
                    process::exit(1);
                }
                info!("Got config {device_config:?}");
                if device_config.audio_info.audio_mode != AudioMode::AudioOnly {
                    let inside_recording_window =
                        device_config.time_is_in_recording_window(&Utc::now().naive_utc());
                    info!("Inside recording window: {inside_recording_window}");
                    if !inside_recording_window {
                        device_config.print_next_recording_window(&Utc::now().naive_utc());
                    }
                }
                Ok(device_config)
            }
            Err(msg) => {
                error!("Toml parse error: {msg:?}");
                Err("Error deserializing TOML config")
            }
        }
    }

    pub fn next_recording_window(&self, now_utc: &NaiveDateTime) -> (NaiveDateTime, NaiveDateTime) {
        let (is_absolute_start, mut start_offset) =
            self.recording_window.start_recording.time_offset();
        let (is_absolute_end, mut end_offset) = self.recording_window.stop_recording.time_offset();
        if is_absolute_end && end_offset < 0 {
            end_offset += 86_400;
        }
        if is_absolute_start && start_offset < 0 {
            start_offset += 86_400;
        }
        let (window_start, window_end) = if !is_absolute_start || !is_absolute_end {
            let location =
                self.location.as_ref().expect("Relative recording windows require a location");
            let (lat, lng) = (
                location.latitude.expect("Relative recording windows require a valid latitude"),
                location.longitude.expect("Relative recording windows require a valid longitude"),
            );
            let altitude = location.altitude;
            let yesterday_utc = *now_utc - Duration::days(1);
            let (_, yesterday_sunset) = sun_times(
                yesterday_utc.date(),
                lat as f64,
                lng as f64,
                altitude.unwrap_or(0.0) as f64,
            )
            .unwrap();
            let yesterday_sunset =
                yesterday_sunset.naive_utc() + Duration::seconds(start_offset as i64);
            let (today_sunrise, today_sunset) =
                sun_times(now_utc.date(), lat as f64, lng as f64, altitude.unwrap_or(0.0) as f64)
                    .unwrap();
            let today_sunrise = today_sunrise.naive_utc() + Duration::seconds(end_offset as i64);
            let today_sunset = today_sunset.naive_utc() + Duration::seconds(start_offset as i64);
            let tomorrow_utc = *now_utc + Duration::days(1);
            let (tomorrow_sunrise, tomorrow_sunset) = sun_times(
                tomorrow_utc.date(),
                lat as f64,
                lng as f64,
                altitude.unwrap_or(0.0) as f64,
            )
            .unwrap();
            let tomorrow_sunrise =
                tomorrow_sunrise.naive_utc() + Duration::seconds(end_offset as i64);
            let tomorrow_sunset =
                tomorrow_sunset.naive_utc() + Duration::seconds(start_offset as i64);

            if *now_utc > today_sunset && *now_utc > tomorrow_sunrise {
                let two_days_from_now_utc = *now_utc + Duration::days(2);
                let (two_days_sunrise, _) = sun_times(
                    two_days_from_now_utc.date(),
                    lat as f64,
                    lng as f64,
                    altitude.unwrap_or(0.0) as f64,
                )
                .unwrap();
                let two_days_sunrise =
                    two_days_sunrise.naive_utc() + Duration::seconds(end_offset as i64);
                (Some(tomorrow_sunset), Some(two_days_sunrise))
            } else if (*now_utc > today_sunset && *now_utc < tomorrow_sunrise)
                || (*now_utc < today_sunset && *now_utc > today_sunrise)
            {
                (Some(today_sunset), Some(tomorrow_sunrise))
            } else if *now_utc < tomorrow_sunset && *now_utc < today_sunrise {
                (Some(yesterday_sunset), Some(today_sunrise))
            } else {
                panic!("Unable to calculate relative time window");
            }
        } else {
            (None, None)
        };

        let mut start_time = if !is_absolute_start {
            window_start.unwrap()
        } else {
            NaiveDateTime::new(
                now_utc.date(),
                NaiveTime::from_num_seconds_from_midnight_opt(start_offset as u32, 0).unwrap(),
            )
        };
        let mut end_time = if !is_absolute_end {
            window_end.unwrap()
        } else {
            NaiveDateTime::new(
                now_utc.date(),
                NaiveTime::from_num_seconds_from_midnight_opt(end_offset as u32, 0).unwrap(),
            )
        };

        if is_absolute_start || is_absolute_end {
            let start_minus_one_day = start_time - Duration::days(1);
            let mut start_plus_one_day = start_time + Duration::days(1);
            let mut end_minus_one_day = end_time - Duration::days(1);
            let end_plus_one_day = end_time + Duration::days(1);

            if start_minus_one_day > end_minus_one_day {
                end_minus_one_day += Duration::days(1);
            }
            if start_plus_one_day > end_plus_one_day {
                start_plus_one_day = start_time;
            }
            if end_minus_one_day > *now_utc {
                if is_absolute_start {
                    start_time = start_minus_one_day;
                }
                if is_absolute_end {
                    end_time = end_minus_one_day;
                }
            }
            if end_time < start_time && is_absolute_end {
                end_time = end_plus_one_day;
            }
            if *now_utc > end_time {
                if is_absolute_start {
                    start_time = start_plus_one_day;
                }
                if is_absolute_end {
                    end_time = end_plus_one_day;
                }
            }
        }
        (start_time, end_time)
    }

    #[allow(unused)]
    pub fn next_recording_window_start(&self, now_utc: &NaiveDateTime) -> NaiveDateTime {
        self.next_recording_window(now_utc).0
    }

    pub fn print_next_recording_window(&self, date_time_utc: &NaiveDateTime) {
        let (start_time, end_time) = self.next_recording_window(date_time_utc);
        let starts_in = start_time - *date_time_utc;
        let starts_in_hours = starts_in.num_hours();
        let starts_in_mins = starts_in.num_minutes() - (starts_in_hours * 60);
        let ends_in = end_time - *date_time_utc;
        let ends_in_hours = ends_in.num_hours();
        let ends_in_mins = ends_in.num_minutes() - (ends_in_hours * 60);
        let window = end_time - start_time;
        let window_hours = window.num_hours();
        let window_mins = window.num_minutes() - (window_hours * 60);
        info!(
            "Next recording window will start in {starts_in_hours}h{starts_in_mins}m \
            and end in {ends_in_hours}h{ends_in_mins}m, \
            window duration {window_hours}h{window_mins}m",
        );
    }
    pub fn time_is_in_recording_window(&self, date_time_utc: &NaiveDateTime) -> bool {
        if self.is_continuous_recorder() {
            return true;
        }
        let (start_time, end_time) = self.next_recording_window(date_time_utc);
        *date_time_utc >= start_time && *date_time_utc <= end_time
    }

    pub fn is_audio_device(&self) -> bool {
        self.audio_info.audio_mode != AudioMode::Disabled
    }

    pub fn is_thermal_device(&self) -> bool {
        self.audio_info.audio_mode != AudioMode::AudioOnly
    }

    pub fn write_to_slice(
        &self,
        output: &mut [u8],
        prefer_not_to_offload_files_now: bool,
        force_offload_files_now: bool,
    ) -> u8 {
        let mut buf = Cursor::new(output);
        let device_id = self.device_id();
        buf.write_u32::<LittleEndian>(device_id).unwrap();
        let audio_mode: u8 = self.audio_info.audio_mode.into();
        buf.write_u8(audio_mode).unwrap();
        let (latitude, longitude) = self.lat_lng();
        buf.write_f32::<LittleEndian>(latitude).unwrap();
        buf.write_f32::<LittleEndian>(longitude).unwrap();
        let (has_loc_timestamp, timestamp) = if let Some(timestamp) = self.location_timestamp() {
            (1u8, timestamp)
        } else {
            (0u8, 0)
        };
        buf.write_u8(has_loc_timestamp).unwrap();
        buf.write_u64::<LittleEndian>(timestamp).unwrap();
        let (has_loc_altitude, altitude) = if let Some(altitude) = self.location_altitude() {
            (1u8, altitude)
        } else {
            (0u8, 0.0)
        };
        buf.write_u8(has_loc_altitude).unwrap();
        buf.write_f32::<LittleEndian>(altitude).unwrap();
        let (has_loc_accuracy, accuracy) = if let Some(accuracy) = self.location_accuracy() {
            (1u8, accuracy)
        } else {
            (0u8, 0.0)
        };
        buf.write_u8(has_loc_accuracy).unwrap();
        buf.write_f32::<LittleEndian>(accuracy).unwrap();
        let (abs_rel_start, abs_rel_end) = self.recording_window();
        let (start_is_abs, start_seconds_offset) = abs_rel_start.time_offset();
        let (end_is_abs, end_seconds_offset) = abs_rel_end.time_offset();
        buf.write_u8(if start_is_abs { 1 } else { 0 }).unwrap();
        buf.write_i32::<LittleEndian>(start_seconds_offset).unwrap();
        buf.write_u8(if end_is_abs { 1 } else { 0 }).unwrap();
        buf.write_i32::<LittleEndian>(end_seconds_offset).unwrap();
        buf.write_u8(if self.is_continuous_recorder() { 1 } else { 0 }).unwrap();
        buf.write_u8(if self.use_low_power_mode() { 1 } else { 0 }).unwrap();
        let device_name = self.device_name();
        let device_name_length = device_name.len().min(63);
        buf.write_u8(device_name_length as u8).unwrap();
        buf.write_all(&device_name[0..device_name_length]).unwrap();
        buf.write_u32::<LittleEndian>(self.audio_info.audio_seed).unwrap();
        buf.write_u8(if self.use_medium_power_mode() { 1 } else { 0 }).unwrap();

        buf.write_u8(if prefer_not_to_offload_files_now { 5 } else { 0 }).unwrap();
        buf.write_u8(if force_offload_files_now { 1 } else { 0 }).unwrap();

        // ignore the last two non-config bytes
        buf.position() as u8 - 2
    }
}

pub fn watch_local_config_file_changes(
    mut current_config: DeviceConfig,
    config_tx: &Sender<DeviceConfig>,
) -> RecommendedWatcher {
    let config_tx = config_tx.clone();
    let mut watcher = notify::recommended_watcher(move |res| match res {
        Ok(Event { kind, .. }) => {
            if let EventKind::Access(AccessKind::Close(AccessMode::Write)) = kind {
                // File got written to
                // Send event to
                match DeviceConfig::load_from_fs() {
                    Ok(config) => {
                        // Send to rp2040 to write via a channel somehow.
                        // Maybe we have to restart the rp2040 here so that it re-handshakes
                        // and picks up the new info
                        if config != current_config {
                            current_config = config;
                            warn!("Config updated");

                            let (lat, lng) = current_config.lat_lng();
                            if let Err(e) = timezone_name(lng as f64, lat as f64)
                                .and_then(|timezone| set_system_timezone(&timezone))
                            {
                                error!("{e}");
                                process::exit(1);
                            }

                            let _ = config_tx.send(current_config.clone());
                        }
                    }
                    Err(msg) => {
                        error!("Load config error: {msg}");
                        process::exit(1);
                    }
                }
            }
        }
        Err(e) => error!("file watch error for /etc/cacophony/config.toml: {e:?}"),
    })
    .map_err(|e| {
        error!("{e}");
        process::exit(1);
    })
    .unwrap();
    // Add a path to be watched. All files and directories at that path and
    // below will be monitored for changes.
    watcher
        .watch(Path::new("/etc/cacophony/config.toml"), RecursiveMode::NonRecursive)
        .map_err(|e| {
            error!("File watcher setup error: {e}");
            process::exit(1);
        })
        .unwrap();
    watcher
}

// FIXME: Use RecordingModeState here?
pub fn check_for_device_config_changes(
    device_config_change_channel_rx: &Receiver<DeviceConfig>,
    device_config: &mut DeviceConfig,
    is_audio_device: &mut bool,
    is_thermal_device: &mut bool,
    rp2040_needs_reset: &mut bool,
) {
    let mut channel_empty = false;
    // Check once per frame to see if the config file may have been changed
    // NOTE: We wait till the channel is empty since there could be multiple
    //  device config changes queued up if the user makes a lot of config changes rapidly.
    while !channel_empty {
        match device_config_change_channel_rx.try_recv() {
            Ok(config) => {
                // NOTE: Defer this till a time we know the rp2040 isn't writing to flash memory.
                if *device_config != config {
                    info!("Config updated, should update rp2040");
                    *device_config = config;
                    *is_audio_device = device_config.is_audio_device();
                    *is_thermal_device = device_config.is_thermal_device();
                }
                *rp2040_needs_reset = true;
            }
            Err(kind) => match kind {
                TryRecvError::Empty => {
                    channel_empty = true;
                }
                TryRecvError::Disconnected => {
                    warn!("Disconnected from config file watcher channel");
                    channel_empty = true;
                }
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rp2040_reset::{RP2040_RESET_TIMEOUT, Rp2040ResetRequest};
    use std::sync::mpsc::channel;
    use std::time::{Duration, Instant};

    fn config(use_low_power_mode: bool, instant_classify: bool) -> DeviceConfig {
        toml::from_str(&format!(
            r#"
            [device]
            id = 14891
            group = "test-group"
            name = "test-device"

            [location]
            latitude = -45.854
            longitude = 170.5068
            altitude = 53.2

            [thermal-recorder]
            use-low-power-mode = {use_low_power_mode}
            instant-classify = {instant_classify}
            "#
        ))
        .expect("test config parses")
    }

    /// The device config bytes sent to the rp2040 in the startup handshake response.
    fn handshake_payload(config: &DeviceConfig) -> Vec<u8> {
        let mut buf = [0u8; 136 - 14];
        let len = config.write_to_slice(&mut buf, false, false);
        buf[..usize::from(len)].to_vec()
    }

    /// Everything the camera transfer loop tracks for config changes and resets.
    struct CameraTransferLoop {
        config_rx: Receiver<DeviceConfig>,
        device_config: DeviceConfig,
        is_audio_device: bool,
        is_thermal_device: bool,
        rp2040_needs_reset: bool,
        reset_request: Rp2040ResetRequest,
        restarts_requested: u32,
    }

    impl CameraTransferLoop {
        fn new(initial: DeviceConfig) -> (Self, Sender<DeviceConfig>) {
            let (tx, rx) = channel();
            let l = CameraTransferLoop {
                config_rx: rx,
                is_audio_device: initial.is_audio_device(),
                is_thermal_device: initial.is_thermal_device(),
                device_config: initial,
                rp2040_needs_reset: false,
                reset_request: Rp2040ResetRequest::new(RP2040_RESET_TIMEOUT),
                restarts_requested: 0,
            };
            (l, tx)
        }

        /// Mirrors the top of the `'transfer` loop in camera_transfer_state.rs.
        fn top_of_loop(&mut self, is_recording: bool, now: Instant) {
            check_for_device_config_changes(
                &self.config_rx,
                &mut self.device_config,
                &mut self.is_audio_device,
                &mut self.is_thermal_device,
                &mut self.rp2040_needs_reset,
            );
            if !is_recording && self.rp2040_needs_reset {
                self.rp2040_needs_reset = false;
                if self.reset_request.should_send_request(now) {
                    self.restarts_requested += 1;
                }
            }
        }

        /// Mirrors the CAMERA_STARTUP_HANDSHAKE handling: returns the config sent to the rp2040.
        fn handshake(&mut self) -> Vec<u8> {
            self.reset_request.handshake_received();
            handshake_payload(&self.device_config)
        }
    }

    #[test]
    fn instant_classify_toggles_medium_power_mode() {
        assert!(config(true, true).use_medium_power_mode());
        assert!(!config(true, false).use_medium_power_mode());
        // instant-classify only matters in low power mode.
        assert!(!config(false, true).use_medium_power_mode());
        assert!(config(false, true).use_high_power_mode());
    }

    #[test]
    fn instant_classify_change_changes_handshake_payload() {
        // The rp2040 only learns about medium power mode through the handshake payload,
        // and the config CRC check relies on the payload differing.
        assert_ne!(handshake_payload(&config(true, false)), handshake_payload(&config(true, true)));
    }

    #[test]
    fn config_change_is_applied_and_requests_reset() {
        let (mut l, tx) = CameraTransferLoop::new(config(true, false));
        tx.send(config(true, true)).unwrap();
        check_for_device_config_changes(
            &l.config_rx,
            &mut l.device_config,
            &mut l.is_audio_device,
            &mut l.is_thermal_device,
            &mut l.rp2040_needs_reset,
        );
        assert!(l.rp2040_needs_reset);
        assert_eq!(l.device_config, config(true, true));
    }

    #[test]
    fn queued_config_changes_apply_the_last_one() {
        let (mut l, tx) = CameraTransferLoop::new(config(true, false));
        tx.send(config(true, true)).unwrap();
        tx.send(config(true, false)).unwrap();
        tx.send(config(true, true)).unwrap();
        l.top_of_loop(false, Instant::now());
        assert_eq!(l.device_config, config(true, true));
        assert_eq!(l.restarts_requested, 1);
    }

    #[test]
    fn reset_sends_new_config_in_handshake() {
        let (mut l, tx) = CameraTransferLoop::new(config(true, false));
        tx.send(config(true, true)).unwrap();
        l.top_of_loop(false, Instant::now());
        assert_eq!(l.restarts_requested, 1);
        assert_eq!(l.handshake(), handshake_payload(&config(true, true)));
    }

    #[test]
    fn config_changes_still_apply_after_handshake_races_reset() {
        // Reproduces the bug seen on a medium power device: a reset was requested, and the
        // rp2040 restarted and handshook before the transfer loop saw the restart ack. The
        // loop then marked a reset as in progress with no handshake coming to clear it, so
        // every later instant-classify toggle was ignored.
        let (mut l, tx) = CameraTransferLoop::new(config(true, false));
        let start = Instant::now();
        l.rp2040_needs_reset = true;
        l.top_of_loop(false, start);
        assert_eq!(l.restarts_requested, 1);
        // The handshake arrives (in the same poll_interrupt wait as the restart).
        l.handshake();

        // Toggle instant-classify on and off; each change must reach the rp2040.
        for (i, instant_classify) in [true, false, true].into_iter().enumerate() {
            let now = start + Duration::from_secs(60 * (i as u64 + 1));
            tx.send(config(true, instant_classify)).unwrap();
            l.top_of_loop(false, now);
            assert_eq!(l.restarts_requested, i as u32 + 2, "change {i} requested a reset");
            assert_eq!(l.device_config.use_medium_power_mode(), instant_classify);
            assert_eq!(l.handshake(), handshake_payload(&config(true, instant_classify)));
        }
    }

    #[test]
    fn config_change_during_pending_reset_rides_along_with_it() {
        let (mut l, tx) = CameraTransferLoop::new(config(true, false));
        let start = Instant::now();
        l.rp2040_needs_reset = true;
        l.top_of_loop(false, start);
        assert_eq!(l.restarts_requested, 1);

        // Config changes before the rp2040 has handshook.
        tx.send(config(true, true)).unwrap();
        l.top_of_loop(false, start + Duration::from_secs(1));
        // It's applied straight away, but doesn't cause a second reset...
        assert_eq!(l.device_config, config(true, true));
        assert_eq!(l.restarts_requested, 1);
        // ...because the pending reset's handshake carries it.
        assert_eq!(l.handshake(), handshake_payload(&config(true, true)));

        // Nothing left over to cause another reset.
        l.top_of_loop(false, start + Duration::from_secs(2));
        assert_eq!(l.restarts_requested, 1);
    }

    #[test]
    fn reset_is_deferred_while_recording() {
        let (mut l, tx) = CameraTransferLoop::new(config(false, false));
        let start = Instant::now();
        tx.send(config(false, true)).unwrap();
        l.top_of_loop(true, start);
        l.top_of_loop(true, start + Duration::from_secs(1));
        assert_eq!(l.restarts_requested, 0);
        assert!(l.rp2040_needs_reset);
        l.top_of_loop(false, start + Duration::from_secs(2));
        assert_eq!(l.restarts_requested, 1);
    }

    #[test]
    fn reset_is_retried_if_rp2040_never_handshakes() {
        let (mut l, _tx) = CameraTransferLoop::new(config(true, false));
        let start = Instant::now();
        l.rp2040_needs_reset = true;
        l.top_of_loop(false, start);
        // Something keeps asking for a reset, but no handshake arrives.
        l.rp2040_needs_reset = true;
        l.top_of_loop(false, start + Duration::from_secs(5));
        assert_eq!(l.restarts_requested, 1);
        l.rp2040_needs_reset = true;
        l.top_of_loop(false, start + RP2040_RESET_TIMEOUT);
        assert_eq!(l.restarts_requested, 2);
    }
}

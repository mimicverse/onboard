// SPDX-FileCopyrightText: 2026 mimicverse.ai
// SPDX-License-Identifier: GPL-3.0-only

//! Board health and BMS system telemetry (`onboard-board-monitor` proxy with local Linux fallback).

use std::{
    ffi::CString,
    fs,
    os::unix::ffi::OsStrExt,
    path::{Path, PathBuf},
    sync::Mutex,
    time::Instant,
};

use onboard_realtime_wire::{PowerReading, ThermalZoneReading, ToolResultData};
use serde_json::{Value, json};

use crate::control::EmergencyStop;

pub(crate) struct SystemSelfTest {
    pub(crate) ok: bool,
    pub(crate) detail: String,
}

pub(crate) struct SystemMonitor {
    socket: Option<PathBuf>,
    prev_cpu: Mutex<Option<(u64, u64)>>,
    prev_net: Mutex<Option<(Instant, u64, u64)>>,
    seq: Mutex<u64>,
    emergency_stop: EmergencyStop,
}

impl SystemMonitor {
    pub(crate) fn new(socket: Option<PathBuf>, emergency_stop: EmergencyStop) -> Self {
        Self {
            socket,
            prev_cpu: Mutex::new(None),
            prev_net: Mutex::new(None),
            seq: Mutex::new(0),
            emergency_stop,
        }
    }

    pub(crate) fn sample(&self, deadline: Instant) -> Value {
        let board_monitor_configured = self.socket.is_some();
        let (mut snap, source, board_monitor_available, board_monitor_error) =
            match self.socket.as_deref() {
                Some(sock) => match onboard_operator_client::system::sample(sock, deadline) {
                    Ok(val) if val.get("ok").and_then(Value::as_bool) == Some(true) => {
                        (val, "board-monitor", Some(true), None)
                    }
                    other => {
                        let err = match other {
                            Ok(val) => val
                                .get("error")
                                .and_then(Value::as_str)
                                .unwrap_or("board-monitor returned non-ok response")
                                .to_owned(),
                            Err(err) => err.to_string(),
                        };
                        (
                            self.local_fallback(),
                            "host-fallback",
                            Some(false),
                            Some(err),
                        )
                    }
                },
                None => (self.local_fallback(), "host-fallback", None, None),
            };
        let degraded = board_monitor_configured && board_monitor_available == Some(false);
        if let Some(obj) = snap.as_object_mut() {
            obj.insert("source".into(), json!(source));
            obj.insert(
                "board_monitor_configured".into(),
                json!(board_monitor_configured),
            );
            obj.insert(
                "board_monitor_available".into(),
                json!(board_monitor_available),
            );
            obj.insert("degraded".into(), json!(degraded));
            obj.insert("board_monitor_error".into(), json!(board_monitor_error));
            obj.insert("emergency_stop".into(), self.emergency_stop.status_json());
        }
        snap
    }

    pub(crate) fn self_test(&self, deadline: Instant) -> SystemSelfTest {
        let system = self.sample(deadline);
        let degraded = system.get("degraded").and_then(Value::as_bool) == Some(true);
        let ok = system.get("ok").and_then(Value::as_bool) == Some(true) && !degraded;
        let cpu = system["cpu_usage_percent"].as_f64().unwrap_or(0.0);
        let detail = if degraded {
            format!(
                "Board monitor unavailable (host fallback: {}); CPU {:.1}%",
                system["board_monitor_error"]
                    .as_str()
                    .unwrap_or("IPC error"),
                cpu
            )
        } else {
            format!(
                "CPU {:.1}% ({})",
                cpu,
                system["source"].as_str().unwrap_or("host-fallback")
            )
        };
        SystemSelfTest { ok, detail }
    }

    pub(crate) fn voice_status(&self, deadline: Instant) -> Option<ToolResultData> {
        let sample = self.sample(deadline);
        if sample.get("ok").and_then(Value::as_bool) != Some(true) {
            return None;
        }
        let thermal_zones = sample
            .get("thermal_zones")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|zone| {
                        Some(ThermalZoneReading {
                            name: zone.get("name")?.as_str()?.to_owned(),
                            temperature_c: zone.get("temperature_c")?.as_f64()?,
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        let power = sample
            .get("power")
            .and_then(Value::as_object)
            .map(|obj| PowerReading {
                voltage_v: obj.get("voltage_v").and_then(Value::as_f64),
                current_a: obj.get("current_a").and_then(Value::as_f64),
                power_w: obj.get("power_w").and_then(Value::as_f64),
                soc_percent: obj.get("soc_percent").and_then(Value::as_f64),
            });
        Some(ToolResultData::SystemStatus {
            cpu_usage_percent: sample.get("cpu_usage_percent").and_then(Value::as_f64),
            memory_total_bytes: sample.get("memory_total_bytes").and_then(Value::as_u64),
            memory_available_bytes: sample.get("memory_available_bytes").and_then(Value::as_u64),
            disk_available_bytes: sample.get("disk_available_bytes").and_then(Value::as_u64),
            uptime_secs: sample.get("uptime_secs").and_then(Value::as_u64),
            thermal_zones,
            power,
        })
    }

    fn local_fallback(&self) -> Value {
        let sequence = {
            let mut s = self.seq.lock().unwrap_or_else(|e| e.into_inner());
            *s = s.wrapping_add(1);
            *s
        };
        let hostname = fs::read_to_string("/proc/sys/kernel/hostname")
            .map(|s| s.trim().to_owned())
            .unwrap_or_else(|_| "unknown".into());
        let kernel_release = fs::read_to_string("/proc/sys/kernel/osrelease")
            .map(|s| s.trim().to_owned())
            .unwrap_or_default();
        let os_release = read_os_pretty_name().unwrap_or_else(|| "Linux".into());
        let uptime_secs = fs::read_to_string("/proc/uptime")
            .ok()
            .and_then(|s| s.split_whitespace().next()?.parse::<f64>().ok())
            .map(|v| v.max(0.0) as u64)
            .unwrap_or(0);
        let load_average = read_loadavg();
        let cpu_usage_percent = self.read_cpu_percent();
        let (memory_total_bytes, memory_available_bytes) = read_meminfo();
        let (disk_total_bytes, disk_available_bytes) = read_disk_stats(Path::new("/"));
        let (net_rx_bytes_per_sec, net_tx_bytes_per_sec) = self.read_net_bytes_per_sec();
        let thermal_zones = read_thermal_zones();
        let wireless = read_wireless();
        json!({
            "ok": true,
            "sequence": sequence,
            "hostname": hostname,
            "os_release": os_release,
            "kernel_release": kernel_release,
            "uptime_secs": uptime_secs,
            "cpu_usage_percent": cpu_usage_percent,
            "load_average": load_average,
            "memory_total_bytes": memory_total_bytes,
            "memory_available_bytes": memory_available_bytes,
            "disk_total_bytes": disk_total_bytes,
            "disk_available_bytes": disk_available_bytes,
            "net_rx_bytes_per_sec": net_rx_bytes_per_sec,
            "net_tx_bytes_per_sec": net_tx_bytes_per_sec,
            "thermal_zones": thermal_zones,
            "wireless": wireless,
            "power": Value::Null,
        })
    }

    fn read_cpu_percent(&self) -> f64 {
        let Ok(raw) = fs::read_to_string("/proc/stat") else {
            return 0.0;
        };
        let Some(line) = raw.lines().next() else {
            return 0.0;
        };
        let vals: Vec<u64> = line
            .split_whitespace()
            .skip(1)
            .filter_map(|s| s.parse().ok())
            .collect();
        if vals.len() < 4 {
            return 0.0;
        }
        let idle = vals[3].saturating_add(vals.get(4).copied().unwrap_or(0));
        let total: u64 = vals.iter().copied().sum();
        let mut prev = self.prev_cpu.lock().unwrap_or_else(|e| e.into_inner());
        let pct = match *prev {
            Some((p_total, p_idle)) => {
                let dt = total.saturating_sub(p_total);
                let di = idle.saturating_sub(p_idle);
                if dt > 0 {
                    ((dt.saturating_sub(di)) as f64 / dt as f64) * 100.0
                } else {
                    0.0
                }
            }
            None => 0.0,
        };
        *prev = Some((total, idle));
        (pct * 100.0).round() / 100.0
    }

    fn read_net_bytes_per_sec(&self) -> (f64, f64) {
        let Ok(raw) = fs::read_to_string("/proc/net/dev") else {
            return (0.0, 0.0);
        };
        let mut rx_total = 0u64;
        let mut tx_total = 0u64;
        for line in raw.lines().skip(2) {
            let Some((iface, rest)) = line.split_once(':') else {
                continue;
            };
            if iface.trim() == "lo" {
                continue;
            }
            let cols: Vec<u64> = rest
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            if cols.len() >= 9 {
                rx_total = rx_total.saturating_add(cols[0]);
                tx_total = tx_total.saturating_add(cols[8]);
            }
        }
        let now = Instant::now();
        let mut prev = self.prev_net.lock().unwrap_or_else(|e| e.into_inner());
        let rates = match *prev {
            Some((at, prx, ptx)) => {
                let dt = now.duration_since(at).as_secs_f64();
                if dt > 0.01 {
                    let rx = (rx_total.saturating_sub(prx) as f64) / dt;
                    let tx = (tx_total.saturating_sub(ptx) as f64) / dt;
                    ((rx * 100.0).round() / 100.0, (tx * 100.0).round() / 100.0)
                } else {
                    (0.0, 0.0)
                }
            }
            None => (0.0, 0.0),
        };
        *prev = Some((now, rx_total, tx_total));
        rates
    }
}

fn read_os_pretty_name() -> Option<String> {
    let raw = fs::read_to_string("/etc/os-release").ok()?;
    for line in raw.lines() {
        if let Some(val) = line.strip_prefix("PRETTY_NAME=") {
            return Some(val.trim_matches('"').to_owned());
        }
    }
    None
}

fn read_loadavg() -> [f64; 3] {
    let Ok(raw) = fs::read_to_string("/proc/loadavg") else {
        return [0.0; 3];
    };
    let mut parts = raw.split_whitespace();
    let parse = |s: Option<&str>| s.and_then(|v| v.parse().ok()).unwrap_or(0.0);
    [
        parse(parts.next()),
        parse(parts.next()),
        parse(parts.next()),
    ]
}

fn read_meminfo() -> (u64, u64) {
    let Ok(raw) = fs::read_to_string("/proc/meminfo") else {
        return (0, 0);
    };
    let mut total = 0u64;
    let mut avail = 0u64;
    for line in raw.lines() {
        if let Some(rest) = line.strip_prefix("MemTotal:") {
            total = rest
                .split_whitespace()
                .next()
                .and_then(|v| v.parse::<u64>().ok())
                .unwrap_or(0)
                * 1024;
        } else if let Some(rest) = line.strip_prefix("MemAvailable:") {
            avail = rest
                .split_whitespace()
                .next()
                .and_then(|v| v.parse::<u64>().ok())
                .unwrap_or(0)
                * 1024;
        }
    }
    (total, avail)
}

fn read_disk_stats(path: &Path) -> (u64, u64) {
    let Ok(c_path) = CString::new(path.as_os_str().as_bytes()) else {
        return (0, 0);
    };
    // SAFETY: libc::statvfs is plain old data and written by statvfs on success.
    let mut stat: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: `c_path` is a valid NUL-terminated string and `stat` is valid writable storage.
    if unsafe { libc::statvfs(c_path.as_ptr(), &raw mut stat) } != 0 {
        return (0, 0);
    }
    (
        stat.f_blocks.saturating_mul(stat.f_frsize),
        stat.f_bavail.saturating_mul(stat.f_frsize),
    )
}

fn read_thermal_zones() -> Vec<Value> {
    let Ok(entries) = fs::read_dir("/sys/class/thermal") else {
        return Vec::new();
    };
    let mut zones = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name();
        if !name.to_string_lossy().starts_with("thermal_zone") {
            continue;
        }
        let path = entry.path();
        let kind = fs::read_to_string(path.join("type"))
            .map(|s| s.trim().to_owned())
            .unwrap_or_else(|_| name.to_string_lossy().into_owned());
        if let Ok(raw) = fs::read_to_string(path.join("temp"))
            && let Ok(mc) = raw.trim().parse::<i64>()
        {
            zones.push(json!({
                "name": kind,
                "temperature_c": ((mc as f64 / 1000.0) * 100.0).round() / 100.0
            }));
        }
    }
    zones
}

fn read_wireless() -> Value {
    let Ok(raw) = fs::read_to_string("/proc/net/wireless") else {
        return Value::Null;
    };
    for line in raw.lines().skip(2) {
        let Some((iface, rest)) = line.split_once(':') else {
            continue;
        };
        let cols: Vec<&str> = rest.split_whitespace().collect();
        if let Some(level) = cols
            .get(2)
            .and_then(|s| s.trim_end_matches('.').parse::<i32>().ok())
        {
            return json!({
                "interface": iface.trim(),
                "rssi_dbm": level
            });
        }
    }
    Value::Null
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn system_monitor_distinguishes_host_fallback_from_degraded_board_monitor() {
        let host_only = SystemMonitor::new(None, EmergencyStop::default());
        let snap = host_only.sample(Instant::now() + Duration::from_secs(1));
        assert_eq!(snap["ok"], true);
        assert_eq!(snap["source"], "host-fallback");
        assert_eq!(snap["board_monitor_configured"], false);
        assert!(snap["board_monitor_available"].is_null());
        assert_eq!(snap["degraded"], false);

        let missing_board = SystemMonitor::new(
            Some(PathBuf::from(
                "/nonexistent/onboard-board-monitor-test.sock",
            )),
            EmergencyStop::default(),
        );
        let degraded = missing_board.sample(Instant::now() + Duration::from_secs(1));
        assert_eq!(degraded["ok"], true);
        assert_eq!(degraded["source"], "host-fallback");
        assert_eq!(degraded["board_monitor_configured"], true);
        assert_eq!(degraded["board_monitor_available"], false);
        assert_eq!(degraded["degraded"], true);
        assert!(degraded["board_monitor_error"].as_str().is_some());
    }
}

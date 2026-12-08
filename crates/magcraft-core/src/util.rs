//! Small helpers: number formatting, lists, timestamps, folders, process priority.
use std::path::{Path, PathBuf};

use crate::project::Priority;
use crate::{Error, Result};

/// C-like `%g`: 6 significant digits, no trailing zeros, exponent for very large/small values.
pub fn fmt_g(v: f64) -> String {
    fmt_gp(v, 6)
}

/// `%.<prec>g`
pub fn fmt_gp(v: f64, prec: usize) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return "0".into();
    }
    let p = prec.max(1);
    let exp = v.abs().log10().floor() as i32;
    // rounding may bump the exponent (9.9999995 -> 10)
    let s = format!("{:.*e}", p - 1, v);
    let (mant, e) = s.split_once('e').unwrap();
    let exp_r: i32 = e.parse().unwrap_or(exp);
    if exp_r < -4 || exp_r >= p as i32 {
        let m = trim_zeros(mant);
        format!("{}e{}{:02}", m, if exp_r < 0 { '-' } else { '+' }, exp_r.abs())
    } else {
        let decimals = (p as i32 - 1 - exp_r).max(0) as usize;
        trim_zeros(&format!("{:.*}", decimals, v)).to_string()
    }
}

fn trim_zeros(s: &str) -> &str {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        s
    }
}

pub fn read_text(p: &Path) -> Result<String> {
    std::fs::read_to_string(p).map_err(|e| Error(format!("cannot open {}: {e}", p.display())))
}

pub fn write_text(p: &Path, s: &str) -> Result<()> {
    if let Some(d) = p.parent() {
        if !d.as_os_str().is_empty() {
            std::fs::create_dir_all(d)?;
        }
    }
    std::fs::write(p, s).map_err(|e| Error(format!("cannot write {}: {e}", p.display())))
}

pub fn timestamp_compact() -> String {
    chrono::Local::now().format("%Y%m%d_%H%M%S").to_string()
}

pub fn timestamp_readable() -> String {
    chrono::Local::now().format("%Y-%m-%d %H:%M:%S").to_string()
}

pub fn clock_time() -> String {
    chrono::Local::now().format("%H:%M:%S").to_string()
}

/// "12 s", "3 min 05 s", "2 h 07 min"; "--" when unknown
pub fn duration_text(s: f64) -> String {
    if !(s >= 0.0) || !s.is_finite() {
        return "--".into();
    }
    let t = s.round() as i64;
    if t >= 3600 {
        format!("{} h {:02} min", t / 3600, (t % 3600) / 60)
    } else if t >= 60 {
        format!("{} min {:02} s", t / 60, t % 60)
    } else {
        format!("{t} s")
    }
}

pub fn executable_dir() -> PathBuf {
    std::env::current_exe()
        .ok()
        .and_then(|p| p.canonicalize().ok().or(Some(p)))
        .and_then(|p| p.parent().map(|d| d.to_path_buf()))
        .unwrap_or_else(|| PathBuf::from("."))
}

/// Per-user settings folder (created on demand).
pub fn user_config_dir() -> PathBuf {
    let base: Option<PathBuf> = if cfg!(windows) {
        std::env::var_os("APPDATA").map(PathBuf::from)
    } else if cfg!(target_os = "macos") {
        std::env::var_os("HOME").map(|h| PathBuf::from(h).join("Library").join("Application Support"))
    } else {
        std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".config")))
    };
    let d = base.unwrap_or_else(std::env::temp_dir).join("MagCraft");
    let _ = std::fs::create_dir_all(&d);
    d
}

/// Folders that may hold the example projects (next to the program, in a macOS bundle, in the source tree).
pub fn example_dirs() -> Vec<PathBuf> {
    let e = executable_dir();
    let mut v = vec![e.join("examples"), e.join("..").join("Resources").join("examples"), e.join("..").join("examples")];
    v.push(e.join("..").join("..").join("examples"));
    v.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("..").join("..").join("examples"));
    v.into_iter().filter(|p| p.is_dir()).collect()
}

/// "1, 2, 3" or "start:step:stop" ranges, separated by commas or semicolons.
pub fn parse_list(text: &str) -> Result<Vec<f64>> {
    let mut out = Vec::new();
    for tok in text.split([',', ';']) {
        let tok = tok.trim();
        if tok.is_empty() {
            continue;
        }
        if tok.matches(':').count() == 2 {
            let parts: Vec<Option<f64>> = tok.split(':').map(|s| s.trim().parse::<f64>().ok()).collect();
            if let [Some(a), Some(b), Some(c)] = parts[..] {
                if b != 0.0 && (c - a) / b >= 0.0 && (c - a) / b < 10000.0 {
                    let n = ((c - a) / b + 1e-9).floor() as i64;
                    for i in 0..=n {
                        out.push(a + i as f64 * b);
                    }
                    continue;
                }
            }
            return Err(Error(format!("bad range '{tok}' (use start:step:stop)")));
        }
        match tok.parse::<f64>() {
            Ok(v) => out.push(v),
            Err(_) => return Err(Error(format!("not a number: '{tok}'"))),
        }
    }
    Ok(out)
}

pub fn join_list(v: &[f64]) -> String {
    v.iter().map(|x| fmt_g(*x)).collect::<Vec<_>>().join(", ")
}

/// logical cores - 2 (at least 1)
pub fn default_threads() -> usize {
    std::thread::available_parallelism().map(|n| n.get()).unwrap_or(2).saturating_sub(2).max(1)
}

#[cfg(windows)]
mod prio {
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentProcess() -> isize;
        fn SetPriorityClass(process: isize, class: u32) -> i32;
    }
    pub fn set(class: u32) {
        unsafe {
            SetPriorityClass(GetCurrentProcess(), class);
        }
    }
}

#[cfg(unix)]
mod prio {
    extern "C" {
        fn setpriority(which: i32, who: u32, prio: i32) -> i32;
    }
    pub fn nice(v: i32) {
        unsafe {
            setpriority(0, 0, v);
        }
    }
}

/// Low keeps the computer usable during long sweeps. On macOS / Linux raising the priority
/// needs privileges, so only Low changes anything there.
pub fn set_process_priority(p: Priority) {
    #[cfg(windows)]
    {
        const BELOW_NORMAL: u32 = 0x4000;
        const NORMAL: u32 = 0x20;
        const ABOVE_NORMAL: u32 = 0x8000;
        prio::set(match p {
            Priority::Low => BELOW_NORMAL,
            Priority::Normal => NORMAL,
            Priority::High => ABOVE_NORMAL,
        });
    }
    #[cfg(unix)]
    {
        if p == Priority::Low {
            prio::nice(10);
        }
    }
}

/// A name usable in file names.
pub fn file_safe(s: &str) -> String {
    s.chars().map(|c| if c.is_ascii_alphanumeric() || c == '.' || c == '-' { c } else { '_' }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn g_format() {
        assert_eq!(fmt_g(13.0), "13");
        assert_eq!(fmt_g(0.5), "0.5");
        assert_eq!(fmt_g(-160.0), "-160");
        assert_eq!(fmt_g(1e-7), "1e-07");
        assert_eq!(fmt_g(123456789.0), "1.23457e+08");
        assert_eq!(fmt_gp(0.0251, 3), "0.0251");
        assert_eq!(fmt_g(2.25), "2.25");
    }
    #[test]
    fn lists() {
        assert_eq!(parse_list("1, 2;3").unwrap(), vec![1.0, 2.0, 3.0]);
        assert_eq!(parse_list("10:2:14").unwrap(), vec![10.0, 12.0, 14.0]);
        assert!(parse_list("a").is_err());
    }
}

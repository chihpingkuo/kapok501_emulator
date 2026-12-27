use std::collections::HashMap;
use std::fs;
use std::path::Path;

use anyhow::{Context, Result, anyhow, bail};

/// Built-in fallback `.alog` profile (`data/sample1.alog`) so the emulator works out of the box.
pub const DEFAULT_EMBEDDED_ALOG: &str = include_str!("../data/sample1.alog");

/// Default relative path checked first when `--file` is not specified.
pub const DEFAULT_ALOG_REL_PATH: &str = "data/sample1.alog";

/// Python literal value parsed from an Artisan `.alog` file.
#[derive(Debug, Clone, PartialEq)]
pub enum PyValue {
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    List(Vec<PyValue>),
    Dict(HashMap<String, PyValue>),
}

impl PyValue {
    pub fn as_dict(&self) -> Option<&HashMap<String, PyValue>> {
        match self {
            PyValue::Dict(d) => Some(d),
            _ => None,
        }
    }

    pub fn as_list(&self) -> Option<&[PyValue]> {
        match self {
            PyValue::List(l) => Some(l),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            PyValue::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        match self {
            PyValue::Float(f) => Some(*f),
            PyValue::Int(i) => Some(*i as f64),
            _ => None,
        }
    }
}

/// Parse a Python literal expression (subset matching `ast.literal_eval` used by Artisan `.alog`).
pub fn parse_py_literal(input: &str) -> Result<PyValue> {
    let stripped = input.strip_prefix('\u{feff}').unwrap_or(input);
    let mut parser = PyLiteralParser::new(stripped);
    let value = parser.parse_value()?;
    parser.skip_ws_and_comments();
    if !parser.is_eof() {
        bail!(
            "unexpected trailing characters at byte offset {}",
            parser.pos
        );
    }
    Ok(value)
}

struct PyLiteralParser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> PyLiteralParser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
        }
    }

    fn is_eof(&self) -> bool {
        self.pos >= self.bytes.len()
    }

    fn peek_byte(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn skip_ws_and_comments(&mut self) {
        while let Some(b) = self.peek_byte() {
            if b.is_ascii_whitespace() {
                self.pos += 1;
            } else if b == b'#' {
                while let Some(c) = self.peek_byte() {
                    self.pos += 1;
                    if c == b'\n' {
                        break;
                    }
                }
            } else {
                break;
            }
        }
    }

    fn parse_value(&mut self) -> Result<PyValue> {
        self.skip_ws_and_comments();
        let b = self
            .peek_byte()
            .ok_or_else(|| anyhow!("unexpected end of input at offset {}", self.pos))?;

        match b {
            b'{' => self.parse_dict(),
            b'[' => self.parse_sequence(b'[', b']'),
            b'(' => self.parse_paren(),
            b'\'' | b'"' => self.parse_string(false).map(PyValue::Str),
            b'+' | b'-' | b'.' | b'0'..=b'9' => self.parse_number_or_signed_ident(),
            b'a'..=b'z' | b'A'..=b'Z' | b'_' => self.parse_ident_or_prefixed_string(),
            _ => bail!(
                "unexpected character {:?} at byte offset {}",
                b as char,
                self.pos
            ),
        }
    }

    fn parse_dict(&mut self) -> Result<PyValue> {
        self.pos += 1; // '{'
        let mut map = HashMap::new();
        loop {
            self.skip_ws_and_comments();
            match self.peek_byte() {
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(PyValue::Dict(map));
                }
                None => bail!("unterminated dict literal"),
                _ => {}
            }

            let key_val = self.parse_value()?;
            let key = match key_val {
                PyValue::Str(s) => s,
                PyValue::Int(i) => i.to_string(),
                PyValue::Bool(b) => b.to_string(),
                PyValue::None => "None".to_string(),
                other => bail!("unsupported dict key {:?} at offset {}", other, self.pos),
            };

            self.skip_ws_and_comments();
            if self.peek_byte() != Some(b':') {
                bail!("expected ':' in dict at byte offset {}", self.pos);
            }
            self.pos += 1;

            let val = self.parse_value()?;
            map.insert(key, val);

            self.skip_ws_and_comments();
            match self.peek_byte() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(PyValue::Dict(map));
                }
                _ => bail!("expected ',' or '}}' in dict at byte offset {}", self.pos),
            }
        }
    }

    fn parse_sequence(&mut self, _open: u8, close: u8) -> Result<PyValue> {
        self.pos += 1;
        let mut items = Vec::new();
        loop {
            self.skip_ws_and_comments();
            match self.peek_byte() {
                Some(b) if b == close => {
                    self.pos += 1;
                    return Ok(PyValue::List(items));
                }
                None => bail!("unterminated list literal"),
                _ => {}
            }

            items.push(self.parse_value()?);

            self.skip_ws_and_comments();
            match self.peek_byte() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b) if b == close => {
                    self.pos += 1;
                    return Ok(PyValue::List(items));
                }
                _ => bail!(
                    "expected ',' or {:?} in sequence at byte offset {}",
                    close as char,
                    self.pos
                ),
            }
        }
    }

    fn parse_paren(&mut self) -> Result<PyValue> {
        self.pos += 1; // '('
        self.skip_ws_and_comments();
        if self.peek_byte() == Some(b')') {
            self.pos += 1;
            return Ok(PyValue::List(Vec::new()));
        }

        let first = self.parse_value()?;
        self.skip_ws_and_comments();
        match self.peek_byte() {
            Some(b')') => {
                self.pos += 1;
                Ok(first)
            }
            Some(b',') => {
                self.pos += 1;
                let mut items = vec![first];
                loop {
                    self.skip_ws_and_comments();
                    if self.peek_byte() == Some(b')') {
                        self.pos += 1;
                        return Ok(PyValue::List(items));
                    }
                    items.push(self.parse_value()?);
                    self.skip_ws_and_comments();
                    match self.peek_byte() {
                        Some(b',') => self.pos += 1,
                        Some(b')') => {
                            self.pos += 1;
                            return Ok(PyValue::List(items));
                        }
                        _ => bail!("expected ',' or ')' in tuple at byte offset {}", self.pos),
                    }
                }
            }
            _ => bail!("expected ',' or ')' at byte offset {}", self.pos),
        }
    }

    fn parse_ident_or_prefixed_string(&mut self) -> Result<PyValue> {
        let start = self.pos;
        while let Some(b) = self.peek_byte() {
            if b.is_ascii_alphanumeric() || b == b'_' {
                self.pos += 1;
            } else {
                break;
            }
        }
        let ident = &self.src[start..self.pos];

        // Check for Python string prefixes like u'...', r'...', b'...', br'...'
        if matches!(self.peek_byte(), Some(b'\'' | b'"'))
            && ident.len() <= 2
            && ident
                .bytes()
                .all(|c| matches!(c, b'u' | b'U' | b'r' | b'R' | b'b' | b'B'))
        {
            let is_raw = ident.bytes().any(|c| c == b'r' || c == b'R');
            return self.parse_string(is_raw).map(PyValue::Str);
        }

        match ident {
            "True" | "true" => Ok(PyValue::Bool(true)),
            "False" | "false" => Ok(PyValue::Bool(false)),
            "None" | "null" => Ok(PyValue::None),
            "nan" | "NaN" => Ok(PyValue::Float(f64::NAN)),
            "inf" | "Infinity" => Ok(PyValue::Float(f64::INFINITY)),
            _ => bail!(
                "unexpected identifier {:?} at byte offset {}",
                ident,
                start
            ),
        }
    }

    fn parse_string(&mut self, is_raw: bool) -> Result<String> {
        let quote = self
            .peek_byte()
            .ok_or_else(|| anyhow!("expected string quote at offset {}", self.pos))?;
        let triple = self.bytes.get(self.pos..self.pos + 3) == Some(&[quote, quote, quote]);
        self.pos += if triple { 3 } else { 1 };

        let mut out = String::new();
        loop {
            if self.is_eof() {
                bail!("unterminated string literal");
            }
            if triple {
                if self.bytes.get(self.pos..self.pos + 3) == Some(&[quote, quote, quote]) {
                    self.pos += 3;
                    return Ok(out);
                }
            } else if self.bytes[self.pos] == quote {
                self.pos += 1;
                return Ok(out);
            }

            let ch = self.next_char()?;
            if ch == '\\' {
                if self.is_eof() {
                    bail!("unterminated escape sequence in string");
                }
                if is_raw {
                    let escaped = self.next_char()?;
                    out.push('\\');
                    out.push(escaped);
                    continue;
                }
                let esc = self.next_char()?;
                match esc {
                    '\\' => out.push('\\'),
                    '\'' => out.push('\''),
                    '"' => out.push('"'),
                    'n' => out.push('\n'),
                    'r' => out.push('\r'),
                    't' => out.push('\t'),
                    'a' => out.push('\x07'),
                    'b' => out.push('\x08'),
                    'f' => out.push('\x0C'),
                    'v' => out.push('\x0B'),
                    '\n' => {}
                    '\r' => {
                        if self.peek_byte() == Some(b'\n') {
                            self.pos += 1;
                        }
                    }
                    'x' => {
                        let code = self.read_hex_escape(2)?;
                        out.push(char::from_u32(code).unwrap_or('\u{FFFD}'));
                    }
                    'u' => {
                        let code = self.read_hex_escape(4)?;
                        out.push(char::from_u32(code).unwrap_or('\u{FFFD}'));
                    }
                    'U' => {
                        let code = self.read_hex_escape(8)?;
                        out.push(char::from_u32(code).unwrap_or('\u{FFFD}'));
                    }
                    '0'..='7' => {
                        let mut val = (esc as u32) - ('0' as u32);
                        for _ in 0..2 {
                            if let Some(b @ b'0'..=b'7') = self.peek_byte() {
                                self.pos += 1;
                                val = val * 8 + u32::from(b - b'0');
                            } else {
                                break;
                            }
                        }
                        out.push(char::from_u32(val).unwrap_or('\u{FFFD}'));
                    }
                    other => {
                        out.push('\\');
                        out.push(other);
                    }
                }
            } else {
                if !triple && (ch == '\n' || ch == '\r') {
                    bail!("unterminated single-line string at offset {}", self.pos);
                }
                out.push(ch);
            }
        }
    }

    fn next_char(&mut self) -> Result<char> {
        let rest = &self.src[self.pos..];
        let ch = rest
            .chars()
            .next()
            .ok_or_else(|| anyhow!("unexpected EOF at offset {}", self.pos))?;
        self.pos += ch.len_utf8();
        Ok(ch)
    }

    fn read_hex_escape(&mut self, digits: usize) -> Result<u32> {
        let end = self.pos + digits;
        if end > self.bytes.len() {
            bail!("incomplete hex escape in string at offset {}", self.pos);
        }
        let slice = &self.src[self.pos..end];
        let val = u32::from_str_radix(slice, 16)
            .with_context(|| format!("invalid hex escape {:?} at offset {}", slice, self.pos))?;
        self.pos = end;
        Ok(val)
    }

    fn parse_number_or_signed_ident(&mut self) -> Result<PyValue> {
        let start = self.pos;
        if matches!(self.peek_byte(), Some(b'+' | b'-')) {
            let sign = self.bytes[self.pos];
            self.pos += 1;
            // Handle -inf / +inf / -nan / +nan
            if let Some(b'a'..=b'z' | b'A'..=b'Z') = self.peek_byte() {
                let id_start = self.pos;
                while let Some(b) = self.peek_byte() {
                    if b.is_ascii_alphabetic() {
                        self.pos += 1;
                    } else {
                        break;
                    }
                }
                let word = &self.src[id_start..self.pos];
                return match word {
                    "inf" | "Infinity" => Ok(PyValue::Float(if sign == b'-' {
                        f64::NEG_INFINITY
                    } else {
                        f64::INFINITY
                    })),
                    "nan" | "NaN" => Ok(PyValue::Float(f64::NAN)),
                    _ => bail!("invalid signed token {:?} at offset {}", &self.src[start..self.pos], start),
                };
            }
        }

        let mut is_float = false;
        while let Some(b'0'..=b'9') = self.peek_byte() {
            self.pos += 1;
        }
        if self.peek_byte() == Some(b'.') {
            is_float = true;
            self.pos += 1;
            while let Some(b'0'..=b'9') = self.peek_byte() {
                self.pos += 1;
            }
        }
        if matches!(self.peek_byte(), Some(b'e' | b'E')) {
            is_float = true;
            self.pos += 1;
            if matches!(self.peek_byte(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            while let Some(b'0'..=b'9') = self.peek_byte() {
                self.pos += 1;
            }
        }

        let token = &self.src[start..self.pos];
        if is_float {
            let f: f64 = token
                .parse()
                .with_context(|| format!("invalid float {:?} at offset {}", token, start))?;
            Ok(PyValue::Float(f))
        } else if let Ok(i) = token.parse::<i64>() {
            Ok(PyValue::Int(i))
        } else {
            let f: f64 = token
                .parse()
                .with_context(|| format!("invalid number {:?} at offset {}", token, start))?;
            Ok(PyValue::Float(f))
        }
    }
}

/// A single `(time_secs, temperature)` point in a channel's timeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SamplePoint {
    pub time: f64,
    pub temp: f64,
}

/// Cleaned, time-ordered temperature series for a single channel.
#[derive(Debug, Clone)]
pub struct TimeSeries {
    points: Vec<SamplePoint>,
}

impl TimeSeries {
    /// Build a `TimeSeries` from parallel time and temperature arrays, filtering out
    /// Artisan's `-1.0` missing-reading sentinel and non-finite values.
    pub fn from_raw(times: &[f64], temps: &[f64]) -> Self {
        let len = times.len().min(temps.len());
        let mut points = Vec::with_capacity(len);
        for i in 0..len {
            let t = times[i];
            let temp = temps[i];
            if t.is_finite() && temp.is_finite() && (temp - (-1.0)).abs() > 1e-9 {
                points.push(SamplePoint { time: t, temp });
            }
        }
        points.sort_by(|a, b| a.time.total_cmp(&b.time));
        Self { points }
    }

    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn len(&self) -> usize {
        self.points.len()
    }

    pub fn sample_at(&self, profile_time: f64, interpolate: bool) -> f64 {
        if self.points.is_empty() {
            return 0.0;
        }
        let first = self.points[0];
        if self.points.len() == 1 || profile_time <= first.time {
            return first.temp;
        }
        let last = *self.points.last().unwrap();
        if profile_time >= last.time {
            return last.temp;
        }

        let idx = self.points.partition_point(|p| p.time <= profile_time);
        let p0 = self.points[idx - 1];
        let p1 = self.points[idx];
        if !interpolate {
            return p0.temp;
        }
        let span = p1.time - p0.time;
        if span <= 1e-9 {
            p1.temp
        } else {
            p0.temp + (p1.temp - p0.temp) * ((profile_time - p0.time) / span)
        }
    }
}

/// Snapshot of the 3 Kapok 501 temperature channels at a given playback instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TemperatureReadings {
    /// Effective elapsed playback time within the profile (seconds).
    pub elapsed_secs: f64,
    /// Whether playback has reached the end of the `.alog` profile (when not looping).
    pub finished: bool,
    /// Exhaust / Environmental temperature (ET, Slave ID 1).
    pub exhaust: f64,
    /// Bean temperature (BT, Slave ID 2).
    pub bean: f64,
    /// Inlet temperature (Slave ID 3).
    pub inlet: f64,
}

/// Parsed Artisan Scope `.alog` roast profile containing Exhaust (ET), Bean (BT), and Inlet curves.
#[derive(Debug, Clone)]
pub struct RoastProfile {
    pub source_name: String,
    pub unit: String,
    pub roaster_type: Option<String>,
    pub sampling_interval: f64,
    pub start_time: f64,
    pub end_time: f64,
    pub sample_count: usize,
    pub inlet_channel_name: Option<String>,
    pub exhaust_series: TimeSeries,
    pub bean_series: TimeSeries,
    pub inlet_series: TimeSeries,
}

impl RoastProfile {
    /// Load a roast profile from a user-specified `.alog` file path, or fall back to
    /// `data/sample1.alog` (on disk if present, otherwise embedded).
    pub fn load_or_default(path: Option<&Path>) -> Result<Self> {
        if let Some(p) = path {
            return Self::from_file(p);
        }
        let default_path = Path::new(DEFAULT_ALOG_REL_PATH);
        if default_path.is_file() {
            return Self::from_file(default_path);
        }
        Self::from_alog_str(DEFAULT_EMBEDDED_ALOG, "embedded:sample1.alog")
    }

    /// Load a roast profile from an `.alog` file on disk.
    pub fn from_file(path: &Path) -> Result<Self> {
        let content = fs::read_to_string(path)
            .with_context(|| format!("failed to read .alog file '{}'", path.display()))?;
        Self::from_alog_str(&content, path.display().to_string())
    }

    /// Parse a roast profile from `.alog` text content.
    pub fn from_alog_str(content: &str, source_name: impl Into<String>) -> Result<Self> {
        let source_name = source_name.into();
        let root = parse_py_literal(content)
            .with_context(|| format!("failed to parse .alog content from '{}'", source_name))?;
        let dict = root
            .as_dict()
            .ok_or_else(|| anyhow!("expected top-level dictionary in '{}'", source_name))?;

        let timex = extract_f64_list(dict, "timex")
            .ok_or_else(|| anyhow!("missing or invalid 'timex' array in '{}'", source_name))?;
        if timex.is_empty() {
            bail!("'timex' array is empty in '{}'", source_name);
        }

        // In Artisan Scope .alog files:
        //   temp1 = ET (Environmental / Exhaust Temperature)
        //   temp2 = BT (Bean Temperature)
        let temp1 = extract_f64_list(dict, "temp1")
            .ok_or_else(|| anyhow!("missing or invalid 'temp1' (ET) array in '{}'", source_name))?;
        let temp2 = extract_f64_list(dict, "temp2")
            .ok_or_else(|| anyhow!("missing or invalid 'temp2' (BT) array in '{}'", source_name))?;

        let exhaust_series = TimeSeries::from_raw(&timex, &temp1);
        let bean_series = TimeSeries::from_raw(&timex, &temp2);

        let (inlet_series, inlet_channel_name) = extract_inlet_series(dict, &timex);

        let unit = dict
            .get("mode")
            .and_then(PyValue::as_str)
            .unwrap_or("C")
            .to_string();
        let roaster_type = dict
            .get("roastertype")
            .and_then(PyValue::as_str)
            .filter(|s| !s.is_empty())
            .map(ToOwned::to_owned);
        let sampling_interval = dict
            .get("samplinginterval")
            .and_then(PyValue::as_f64)
            .unwrap_or(3.0);

        let start_time = timex[0];
        let end_time = *timex.last().unwrap();

        Ok(Self {
            source_name,
            unit,
            roaster_type,
            sampling_interval,
            start_time,
            end_time,
            sample_count: timex.len(),
            inlet_channel_name,
            exhaust_series,
            bean_series,
            inlet_series,
        })
    }

    /// Total duration of the roast profile in seconds.
    pub fn duration_secs(&self) -> f64 {
        (self.end_time - self.start_time).max(0.0)
    }

    /// Compute the 3 temperature readings at `elapsed_secs` since playback started.
    pub fn readings_at(
        &self,
        elapsed_secs: f64,
        loop_playback: bool,
        interpolate: bool,
    ) -> TemperatureReadings {
        let duration = self.duration_secs();
        let clamped_non_neg = elapsed_secs.max(0.0);
        let (eff_elapsed, finished) = if duration <= 1e-9 {
            (0.0, !loop_playback && clamped_non_neg > 0.0)
        } else if loop_playback {
            (clamped_non_neg.rem_euclid(duration), false)
        } else if clamped_non_neg >= duration {
            (duration, true)
        } else {
            (clamped_non_neg, false)
        };

        let profile_time = self.start_time + eff_elapsed;
        TemperatureReadings {
            elapsed_secs: eff_elapsed,
            finished,
            exhaust: self.exhaust_series.sample_at(profile_time, interpolate),
            bean: self.bean_series.sample_at(profile_time, interpolate),
            inlet: self.inlet_series.sample_at(profile_time, interpolate),
        }
    }
}

fn extract_f64_list(dict: &HashMap<String, PyValue>, key: &str) -> Option<Vec<f64>> {
    let list = dict.get(key)?.as_list()?;
    list.iter().map(PyValue::as_f64).collect()
}

fn extract_nested_f64_lists(dict: &HashMap<String, PyValue>, key: &str) -> Vec<Vec<f64>> {
    let Some(outer) = dict.get(key).and_then(PyValue::as_list) else {
        return Vec::new();
    };
    outer
        .iter()
        .filter_map(|item| {
            let inner = item.as_list()?;
            inner.iter().map(PyValue::as_f64).collect::<Option<Vec<f64>>>()
        })
        .collect()
}

fn extract_string_list(dict: &HashMap<String, PyValue>, key: &str) -> Vec<String> {
    let Some(list) = dict.get(key).and_then(PyValue::as_list) else {
        return Vec::new();
    };
    list.iter()
        .map(|v| v.as_str().unwrap_or("").to_string())
        .collect()
}

fn extract_inlet_series(
    dict: &HashMap<String, PyValue>,
    fallback_timex: &[f64],
) -> (TimeSeries, Option<String>) {
    let extraname1 = extract_string_list(dict, "extraname1");
    let extraname2 = extract_string_list(dict, "extraname2");
    let extratimex = extract_nested_f64_lists(dict, "extratimex");
    let extratemp1 = extract_nested_f64_lists(dict, "extratemp1");
    let extratemp2 = extract_nested_f64_lists(dict, "extratemp2");

    let max_devs = extratemp1
        .len()
        .max(extratemp2.len())
        .max(extraname1.len())
        .max(extraname2.len());

    // 1. Prefer an extra channel explicitly named "Inlet" (case-insensitive).
    for idx in 0..max_devs {
        let times = extratimex
            .get(idx)
            .map(Vec::as_slice)
            .unwrap_or(fallback_timex);

        if let Some(name) = extraname1.get(idx)
            && name.to_ascii_lowercase().contains("inlet")
            && let Some(temps) = extratemp1.get(idx)
        {
            let series = TimeSeries::from_raw(times, temps);
            if !series.is_empty() {
                return (series, Some(name.clone()));
            }
        }

        if let Some(name) = extraname2.get(idx)
            && name.to_ascii_lowercase().contains("inlet")
            && let Some(temps) = extratemp2.get(idx)
        {
            let series = TimeSeries::from_raw(times, temps);
            if !series.is_empty() {
                return (series, Some(name.clone()));
            }
        }
    }

    // 2. Fallback to the first extra channel with valid non-sentinel temperature data.
    for idx in 0..max_devs {
        let times = extratimex
            .get(idx)
            .map(Vec::as_slice)
            .unwrap_or(fallback_timex);

        if let Some(temps) = extratemp1.get(idx) {
            let series = TimeSeries::from_raw(times, temps);
            if !series.is_empty() {
                let name = extraname1
                    .get(idx)
                    .filter(|s| !s.is_empty())
                    .cloned()
                    .unwrap_or_else(|| format!("extratemp1[{}]", idx));
                return (series, Some(name));
            }
        }

        if let Some(temps) = extratemp2.get(idx) {
            let series = TimeSeries::from_raw(times, temps);
            if !series.is_empty() {
                let name = extraname2
                    .get(idx)
                    .filter(|s| !s.is_empty())
                    .cloned()
                    .unwrap_or_else(|| format!("extratemp2[{}]", idx));
                return (series, Some(name));
            }
        }
    }

    (TimeSeries { points: Vec::new() }, None)
}

//! A map from its file, as Nav2's `map_server` reads it: a YAML that says
//! how, and its image (PGM, as `map_saver` writes it).

use std::fs;
use std::path::Path;

/// Cells row by row from `origin`: wall (100), free (0), unknown (-1), or
/// what lies between in the modes `scale` and `raw`.
#[derive(Clone, Debug, PartialEq)]
pub struct MapFile {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    /// Its first cell's corner: x, y (m), and the turn (rad).
    pub origin: [f64; 3],
    pub cells: Vec<i8>,
}

/// What a shade means, by the YAML's `mode`.
#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Trinary,
    Scale,
    Raw,
}

struct Shades {
    mode: Mode,
    negate: bool,
    free: f64,
    occupied: f64,
}

impl Shades {
    /// A pixel's cell: `shade` from black (0) to white (1).
    fn cell(&self, shade: f64) -> i8 {
        let dark = if self.negate { shade } else { 1.0 - shade };
        match self.mode {
            Mode::Raw => {
                let v = (255.0 * shade).round_ties_even();
                if (0.0..=100.0).contains(&v) {
                    v as i8
                } else {
                    -1
                }
            }
            _ if self.occupied < dark => 100,
            _ if dark < self.free => 0,
            Mode::Trinary => -1,
            Mode::Scale => {
                let part = (dark - self.free) / (self.occupied - self.free);
                (part * 100.0).round_ties_even() as i8
            }
        }
    }
}

/// The map whose YAML is at `path`; or what is wrong with it.
pub fn load(path: &str) -> Result<MapFile, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("map {path}: {e}"))?;
    let of = |e: String| format!("map {path}: {e}");
    let (image, resolution, origin, shades) = described(&text).map_err(of)?;
    // Beside the YAML, unless it says from the root.
    let image = Path::new(path).with_file_name(image);
    let of = |e: String| format!("map image {}: {e}", image.display());
    let bytes = fs::read(&image).map_err(|e| of(e.to_string()))?;
    let (width, height, pixels) = pgm(&bytes).map_err(of)?;
    let cell: Vec<i8> = (0..=u8::MAX)
        .map(|v| shades.cell(f64::from(v) / 255.0))
        .collect();
    // An image's first row is the top.
    let rows = pixels.chunks(width).rev();
    let cells = rows.flatten().map(|v| cell[usize::from(*v)]).collect();
    Ok(MapFile {
        width,
        height,
        resolution,
        origin,
        cells,
    })
}

/// The YAML's image, resolution, origin and what its shades mean.
fn described(text: &str) -> Result<(String, f64, [f64; 3], Shades), String> {
    let find =
        |key: &str| -> Result<String, String> { field(text, key)?.ok_or(format!("no {key}")) };
    let number = |key: &str| -> Result<f64, String> {
        let v = find(key)?;
        v.parse().map_err(|_| format!("{key}: {v} is no number"))
    };
    let resolution = number("resolution")?;
    if resolution <= 0.0 {
        return Err(format!("resolution: {resolution}"));
    }
    let given = find("origin")?;
    let origin: Vec<f64> = given
        .trim_matches(['[', ']'])
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    let origin = origin
        .try_into()
        .map_err(|_| format!("origin: {given} is not [x, y, yaw]"))?;
    let shades = Shades {
        mode: match field(text, "mode")?.as_deref() {
            None | Some("trinary") => Mode::Trinary,
            Some("scale") => Mode::Scale,
            Some("raw") => Mode::Raw,
            Some(other) => return Err(format!("mode: {other}")),
        },
        negate: matches!(find("negate")?.as_str(), "1" | "true" | "True"),
        free: number("free_thresh")?,
        occupied: number("occupied_thresh")?,
    };
    Ok((find("image")?, resolution, origin, shades))
}

/// The value of `key` at the top of a YAML; a list written an item a line as
/// `[a, b]`.
fn field(text: &str, key: &str) -> Result<Option<String>, String> {
    let mut lines = text
        .lines()
        .map(|l| l.split(" #").next().unwrap_or(l).trim_end());
    let is_it = |l: &str| {
        Some(
            l.strip_prefix(key)?
                .trim_start()
                .strip_prefix(':')?
                .trim()
                .to_owned(),
        )
    };
    let Some(value) = lines.by_ref().find_map(is_it) else {
        return Ok(None);
    };
    if value.is_empty() {
        let items = lines.map_while(|l| Some(l.trim_start().strip_prefix("- ")?.trim().to_owned()));
        return Ok(Some(format!("[{}]", items.collect::<Vec<_>>().join(", "))));
    }
    if value.starts_with('[') && !value.ends_with(']') {
        return Err(format!("{key}: a list over several lines"));
    }
    let quoted = ['"', '\'']
        .into_iter()
        .find_map(|q| value.strip_prefix(q).and_then(|v| v.strip_suffix(q)));
    Ok(Some(quoted.map_or_else(|| value.clone(), str::to_owned)))
}

/// A PGM's width, height and pixels, a byte each, 255 white.
fn pgm(bytes: &[u8]) -> Result<(usize, usize, Vec<u8>), String> {
    let mut at = 0;
    let mut word = || -> Option<&[u8]> {
        loop {
            while bytes.get(at)?.is_ascii_whitespace() {
                at += 1;
            }
            if bytes[at] != b'#' {
                break;
            }
            while *bytes.get(at)? != b'\n' {
                at += 1;
            }
        }
        let from = at;
        while bytes.get(at).is_some_and(|b| !b.is_ascii_whitespace()) {
            at += 1;
        }
        Some(&bytes[from..at])
    };
    let plain = match word() {
        Some(b"P5") => false,
        Some(b"P2") => true,
        _ => return Err("not a PGM (convert it, or run Nav2's map_server)".into()),
    };
    let mut number = || -> Result<usize, String> {
        let digits = word().and_then(|w| std::str::from_utf8(w).ok());
        digits
            .and_then(|d| d.parse().ok())
            .ok_or_else(|| "cut short or not numbers".into())
    };
    let (width, height, white) = (number()?, number()?, number()?);
    let size = width.checked_mul(height).filter(|n| *n > 0);
    let size = size.ok_or("no pixels")?;
    if !(1..=255).contains(&white) {
        return Err(format!("{white} shades: more than a byte a pixel"));
    }
    let scaled = |v: usize| ((v.min(white) * 255 + white / 2) / white) as u8;
    let pixels: Vec<u8> = if plain {
        (0..size)
            .map(|_| number().map(scaled))
            .collect::<Result<_, _>>()?
    } else {
        // One blank ends the header.
        let rest = bytes.get(at + 1..).unwrap_or_default();
        let rest = rest.get(..size).ok_or("cut short")?;
        rest.iter().map(|v| scaled(usize::from(*v))).collect()
    };
    Ok((width, height, pixels))
}

#[cfg(test)]
mod tests {
    use super::*;

    const YAML: &str = "image: \"a.pgm\"  # beside it\nresolution: 0.05\norigin: [-1.0, 2, 0.5]\n\
                        negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";

    fn loaded(name: &str, yaml: &str, image: &[u8]) -> Result<MapFile, String> {
        let dir = std::env::temp_dir().join(format!("map_file_{name}_{}", std::process::id()));
        fs::create_dir_all(&dir).expect("a directory");
        fs::write(dir.join("a.pgm"), image).expect("the image");
        fs::write(dir.join("a.yaml"), yaml).expect("the yaml");
        let map = load(dir.join("a.yaml").to_str().expect("its path"));
        fs::remove_dir_all(&dir).expect("removed");
        map
    }

    #[test]
    fn black_is_wall_and_the_images_last_row_comes_first() {
        let image = b"P5\n# made by hand\n3 2\n255\n\x00\xfe\xcd\xfe\xfe\x00";
        let map = loaded("binary", YAML, image).expect("a map");
        assert_eq!((map.width, map.height), (3, 2));
        assert_eq!(map.origin, [-1.0, 2.0, 0.5]);
        assert_eq!(map.cells, [0, 0, 100, 100, 0, -1]);
    }

    #[test]
    fn written_out_in_other_ways_it_is_the_same() {
        let yaml = YAML.replace("[-1.0, 2, 0.5]", "\n- -1.0\n- 2\n- 0.5");
        let map = loaded("plain", &yaml, b"P2 3 2 255 0 254 205 254 254 0");
        let same = loaded("same", YAML, b"P5 3 2 255 \x00\xfe\xcd\xfe\xfe\x00");
        assert_eq!(map.expect("a map"), same.expect("a map"));
    }

    #[test]
    fn what_it_cannot_read_it_says() {
        let short = loaded("short", YAML, b"P5 3 2 255 \x00");
        assert!(short.expect_err("cut short").contains("cut short"));
        let png = loaded("png", YAML, b"\x89PNG\r\n");
        assert!(png.expect_err("a PNG").contains("not a PGM"));
        let bare = loaded("bare", "image: a.pgm\n", b"P5 1 1 255 \x00");
        assert!(bare.expect_err("no resolution").contains("no resolution"));
    }
}

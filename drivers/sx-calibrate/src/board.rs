//! A ChArUco board (OpenCV's `CharucoBoard`, `DICT_4X4_50`) sighted in an 8-bit grey image:
//! its ArUco markers through the layer's own detector (`sx_jaw::detect`), then each inner
//! chessboard corner placed from the markers beside it and refined to the saddle point.
//!
//! The corners, not the markers, carry the measurement: a chessboard saddle is found to a
//! few hundredths of a pixel where a marker's corner is found to a few tenths.

use sx_jaw::detect::{Detector, Luma, Marker, Region};
use sx_jaw::lens::Lens;

use crate::pose::{Sighted, homography, planar_pose, through};

/// A grey image, row-major, one byte a pixel.
#[derive(Clone, Debug)]
pub struct Grey {
    pub width: usize,
    pub height: usize,
    pub data: Vec<u8>,
}

impl Grey {
    /// Bilinear sample; the edge value outside.
    fn at(&self, x: f64, y: f64) -> f64 {
        let x = x.clamp(0.0, (self.width - 1) as f64);
        let y = y.clamp(0.0, (self.height - 1) as f64);
        let (x0, y0) = (x.floor() as usize, y.floor() as usize);
        let (x1, y1) = ((x0 + 1).min(self.width - 1), (y0 + 1).min(self.height - 1));
        let (fx, fy) = (x - x0 as f64, y - y0 as f64);
        let p = |x: usize, y: usize| f64::from(self.data[y * self.width + x]);
        (1.0 - fy) * ((1.0 - fx) * p(x0, y0) + fx * p(x1, y0))
            + fy * ((1.0 - fx) * p(x0, y1) + fx * p(x1, y1))
    }
}

/// The board's geometry, as OpenCV lays it out: squares `across` by `down`, the top-left
/// square black, a marker centred in every white square, IDs counting row by row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Board {
    pub across: usize,
    pub down: usize,
    /// A square's side, m.
    pub square: f64,
    /// A marker's side, m.
    pub marker: f64,
}

/// One inner corner found in an image.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Corner {
    /// Row-major among the inner corners: `y * (across - 1) + x`.
    pub id: usize,
    pub pixel: [f64; 2],
}

/// The fewest corners a pose is solved from.
pub const MIN_CORNERS: usize = 6;

impl std::str::FromStr for Board {
    type Err = String;

    /// `<across>x<down>:<square m>:<marker m>`, as `5x7:0.025:0.018`.
    fn from_str(text: &str) -> Result<Self, String> {
        let refuse = || format!("{text}: a board is <across>x<down>:<square m>:<marker m>");
        let mut parts = text.split(':');
        let (across, down) = parts
            .next()
            .and_then(|size| size.split_once('x'))
            .ok_or_else(refuse)?;
        let mut metres = || parts.next().and_then(|m| m.parse::<f64>().ok());
        let board = Self {
            across: across.parse().map_err(|_| refuse())?,
            down: down.parse().map_err(|_| refuse())?,
            square: metres().ok_or_else(refuse)?,
            marker: metres().ok_or_else(refuse)?,
        };
        if board.across < 3
            || board.down < 3
            || !(board.marker > 0.0 && board.marker < board.square)
        {
            return Err(format!(
                "{text}: a board has three squares or more each way and a marker smaller than its square"
            ));
        }
        // The layer's detector reads `DICT_4X4_50`, whose fifty markers bound the board.
        if board.markers() > 50 {
            return Err(format!(
                "{text}: {} markers, and the detector's dictionary (DICT_4X4_50) has 50",
                board.markers()
            ));
        }
        Ok(board)
    }
}

impl Board {
    /// A 5 x 7 board of 25 mm squares and 18 mm markers.
    pub const BENCH: Self = Self {
        across: 5,
        down: 7,
        square: 0.025,
        marker: 0.018,
    };

    /// How many markers the board carries.
    #[must_use]
    pub fn markers(&self) -> usize {
        (0..self.down)
            .flat_map(|y| (0..self.across).map(move |x| (x, y)))
            .filter(|(x, y)| x % 2 != y % 2)
            .count()
    }

    /// The marker in square `(x, y)`, if that square is white.
    fn marker_in(&self, x: usize, y: usize) -> Option<u32> {
        (x < self.across && y < self.down && x % 2 != y % 2).then(|| {
            (0..y * self.across + x)
                .filter(|i| (i % self.across) % 2 != (i / self.across) % 2)
                .count() as u32
        })
    }

    /// Marker `id`'s four corners on the board (m), OpenCV's order.
    fn marker_corners(&self, id: u32) -> Option<[[f64; 2]; 4]> {
        let (x, y) = (0..self.down)
            .flat_map(|y| (0..self.across).map(move |x| (x, y)))
            .filter(|(x, y)| x % 2 != y % 2)
            .nth(id as usize)?;
        let inset = (self.square - self.marker) / 2.0;
        let (x0, y0) = (
            x as f64 * self.square + inset,
            y as f64 * self.square + inset,
        );
        Some([
            [x0, y0],
            [x0 + self.marker, y0],
            [x0 + self.marker, y0 + self.marker],
            [x0, y0 + self.marker],
        ])
    }

    /// How many inner corners the board has.
    #[must_use]
    pub fn corners(&self) -> usize {
        (self.across - 1) * (self.down - 1)
    }

    /// Inner corner `id` on the board, m, `z = 0`.
    #[must_use]
    pub fn corner(&self, id: usize) -> [f64; 3] {
        let (x, y) = (id % (self.across - 1), id / (self.across - 1));
        [
            (x + 1) as f64 * self.square,
            (y + 1) as f64 * self.square,
            0.0,
        ]
    }

    /// The board's inner corners in `image`: each one beside at least one sighted marker.
    pub fn sight(&self, image: &Grey, detector: &mut Detector) -> Vec<Corner> {
        let Ok(luma) = Luma::new(&image.data, image.width, image.height, image.width) else {
            return Vec::new();
        };
        let wanted: Vec<u32> = (0..self.markers() as u32).collect();
        let markers = detector.detect(&luma, Region::whole(image.width, image.height), &wanted);
        let found = |id: u32| markers.iter().find(|marker| marker.id == id);
        let mut corners = Vec::new();
        for id in 0..self.corners() {
            let (x, y) = (id % (self.across - 1), id / (self.across - 1));
            // The four squares meeting at this corner; two of them are white.
            let beside: Vec<&Marker> = [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)]
                .into_iter()
                .filter_map(|(x, y)| self.marker_in(x, y))
                .filter_map(found)
                .collect();
            if beside.is_empty() {
                continue;
            }
            let (mut on_board, mut in_image) = (Vec::new(), Vec::new());
            for marker in &beside {
                let Some(placed) = self.marker_corners(marker.id) else {
                    continue;
                };
                on_board.extend(placed);
                in_image.extend(marker.corners);
            }
            let Some(h) = homography(&on_board, &in_image) else {
                continue;
            };
            let at = self.corner(id);
            let guess = through(&h, [at[0], at[1]]);
            // The window stays inside the black and white squares: half the way to the
            // nearest marker corner.
            let nearest = in_image
                .iter()
                .map(|p| ((p[0] - guess[0]).powi(2) + (p[1] - guess[1]).powi(2)).sqrt())
                .fold(f64::INFINITY, f64::min);
            let window = ((nearest * 0.5).floor() as usize).clamp(2, 7);
            let margin = (window + 2) as f64;
            if guess[0] < margin
                || guess[1] < margin
                || guess[0] > image.width as f64 - 1.0 - margin
                || guess[1] > image.height as f64 - 1.0 - margin
            {
                continue;
            }
            if let Some(pixel) = saddle(image, guess, window) {
                corners.push(Corner { id, pixel });
            }
        }
        corners
    }

    /// The board's pose in the camera from its sighted corners, and the corners it stands
    /// on; `None` under [`MIN_CORNERS`]. A corner that reprojects far from the rest (a
    /// saddle found on a cable or a shadow's edge) is dropped and the pose solved again.
    #[must_use]
    pub fn pose(&self, lens: &Lens, corners: &[Corner]) -> Option<(Sighted, Vec<Corner>)> {
        let mut kept = corners.to_vec();
        for _ in 0..3 {
            if kept.len() < MIN_CORNERS {
                return None;
            }
            let target: Vec<[f64; 3]> = kept.iter().map(|c| self.corner(c.id)).collect();
            let pixels: Vec<[f64; 2]> = kept.iter().map(|c| c.pixel).collect();
            let sighted = planar_pose(lens, &target, &pixels)?;
            let errors: Vec<f64> = target
                .iter()
                .zip(&pixels)
                .map(|(point, pixel)| {
                    let p = sighted.camera_from_target
                        * nalgebra::Point3::new(point[0], point[1], point[2]);
                    lens.project([p.x, p.y, p.z]).map_or(f64::INFINITY, |q| {
                        ((q[0] - pixel[0]).powi(2) + (q[1] - pixel[1]).powi(2)).sqrt()
                    })
                })
                .collect();
            let mut sorted = errors.clone();
            sorted.sort_by(f64::total_cmp);
            let bound = (4.0 * sorted[sorted.len() / 2]).max(1.0);
            if errors.iter().all(|error| *error <= bound) {
                return Some((sighted, kept));
            }
            kept = kept
                .into_iter()
                .zip(&errors)
                .filter(|(_, error)| **error <= bound)
                .map(|(corner, _)| corner)
                .collect();
        }
        None
    }
}

/// The chessboard saddle near `guess`: the point every image gradient in the window is
/// perpendicular to its offset from (OpenCV's `cornerSubPix`), Gaussian weighted. `None`
/// when it leaves the window, so a corner that is not there is not invented.
fn saddle(image: &Grey, guess: [f64; 2], window: usize) -> Option<[f64; 2]> {
    let w = window as i32;
    let sigma = f64::from(w) / 2.0 + 0.5;
    let mut at = guess;
    for _ in 0..30 {
        let (mut a, mut b, mut c, mut bx, mut by) = (0.0, 0.0, 0.0, 0.0, 0.0);
        for dy in -w..=w {
            for dx in -w..=w {
                let (px, py) = (f64::from(dx), f64::from(dy));
                let (x, y) = (at[0] + px, at[1] + py);
                let gx = (image.at(x + 1.0, y) - image.at(x - 1.0, y)) * 0.5;
                let gy = (image.at(x, y + 1.0) - image.at(x, y - 1.0)) * 0.5;
                let weight = (-(px * px + py * py) / (2.0 * sigma * sigma)).exp();
                let (gxx, gxy, gyy) = (weight * gx * gx, weight * gx * gy, weight * gy * gy);
                a += gxx;
                b += gxy;
                c += gyy;
                bx += gxx * px + gxy * py;
                by += gxy * px + gyy * py;
            }
        }
        let determinant = a * c - b * b;
        if determinant.abs() < 1e-9 {
            return None;
        }
        let shift = [
            (c * bx - b * by) / determinant,
            (a * by - b * bx) / determinant,
        ];
        at = [at[0] + shift[0], at[1] + shift[1]];
        if (at[0] - guess[0]).abs() > f64::from(w) || (at[1] - guess[1]).abs() > f64::from(w) {
            return None;
        }
        if shift[0] * shift[0] + shift[1] * shift[1] < 1e-6 {
            return Some(at);
        }
    }
    Some(at)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bench_board_is_laid_out_as_opencv_lays_it() {
        let board = Board::BENCH;
        assert_eq!(board.markers(), 17);
        assert_eq!(board.corners(), 24);
        // The top-left square is black; the first marker is in the square to its right.
        assert_eq!(board.marker_in(0, 0), None);
        assert_eq!(board.marker_in(1, 0), Some(0));
        assert_eq!(board.marker_in(0, 1), Some(2));
        assert_eq!(board.marker_in(4, 6), None);
        assert_eq!(board.marker_in(3, 6), Some(16));
        let first = board.marker_corners(0).expect("marker 0");
        assert!((first[0][0] - 0.0285).abs() < 1e-12 && (first[0][1] - 0.0035).abs() < 1e-12);
        assert!((first[2][0] - 0.0465).abs() < 1e-12 && (first[2][1] - 0.0215).abs() < 1e-12);
        assert_eq!(board.corner(0), [0.025, 0.025, 0.0]);
        let last = board.corner(23);
        assert!((last[0] - 0.1).abs() < 1e-12 && (last[1] - 0.15).abs() < 1e-12);
    }

    #[test]
    fn a_saddle_is_found_to_a_few_hundredths_of_a_pixel() {
        // Four quadrants meeting at (40.3, 31.6), smoothed as a lens smooths them.
        let (width, height) = (80, 64);
        let (cx, cy) = (40.3, 31.6);
        let data: Vec<u8> = (0..height)
            .flat_map(|y| (0..width).map(move |x| (x, y)))
            .map(|(x, y)| {
                let (sx, sy) = (
                    ((f64::from(x) - cx) / 1.2).tanh(),
                    ((f64::from(y) - cy) / 1.2).tanh(),
                );
                (127.5 + 100.0 * sx * sy).round() as u8
            })
            .collect();
        let image = Grey {
            width: width as usize,
            height: height as usize,
            data,
        };
        let found = saddle(&image, [42.0, 30.0], 5).expect("a saddle");
        assert!(
            (found[0] - cx).abs() < 0.05 && (found[1] - cy).abs() < 0.05,
            "{found:?}"
        );
    }
}

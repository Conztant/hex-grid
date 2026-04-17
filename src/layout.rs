use crate::{CubeCoord, Orientation};

pub type PixelCoord = (f32, f32);

/// Layout parameters for converting between hex and pixel space.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct HexLayout {
    pub orientation: Orientation,
    pub size: f32,
    pub origin: PixelCoord,
}

impl HexLayout {
    pub fn new(orientation: Orientation, size: f32, origin: PixelCoord) -> Self {
        Self {
            orientation,
            size,
            origin,
        }
    }

    pub fn hex_to_pixel(&self, coord: CubeCoord) -> PixelCoord {
        let q = coord.q as f32;
        let r = coord.r as f32;

        let (x, y) = match self.orientation {
            Orientation::PointyTop => (
                self.size * ((3.0_f32).sqrt() * q + (3.0_f32).sqrt() * 0.5 * r),
                self.size * (1.5 * r),
            ),
            Orientation::FlatTop => (
                self.size * (1.5 * q),
                self.size * ((3.0_f32).sqrt() * 0.5 * q + (3.0_f32).sqrt() * r),
            ),
        };

        (x + self.origin.0, y + self.origin.1)
    }

    pub fn pixel_to_hex(&self, x: f32, y: f32) -> CubeCoord {
        let px = (x - self.origin.0) / self.size;
        let py = (y - self.origin.1) / self.size;

        let (qf, rf) = match self.orientation {
            Orientation::PointyTop => {
                let q = ((3.0_f32).sqrt() / 3.0) * px - (1.0 / 3.0) * py;
                let r = (2.0 / 3.0) * py;
                (q, r)
            }
            Orientation::FlatTop => {
                let q = (2.0 / 3.0) * px;
                let r = (-(1.0 / 3.0) * px) + ((3.0_f32).sqrt() / 3.0) * py;
                (q, r)
            }
        };

        let sf = -qf - rf;
        CubeCoord::round_fractional(qf as f64, rf as f64, sf as f64)
    }

    pub fn hex_corners(&self, coord: CubeCoord) -> [PixelCoord; 6] {
        let center = self.hex_to_pixel(coord);
        let mut corners = [(0.0, 0.0); 6];

        for i in 0..6 {
            let angle_deg = match self.orientation {
                Orientation::PointyTop => 60.0 * i as f32 - 30.0,
                Orientation::FlatTop => 60.0 * i as f32,
            };
            let angle = angle_deg.to_radians();
            corners[i] = (
                center.0 + self.size * angle.cos(),
                center.1 + self.size * angle.sin(),
            );
        }

        corners
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_flat_top() {
        let layout = HexLayout::new(Orientation::FlatTop, 24.0, (10.0, 12.0));
        let coord = CubeCoord::from_axial(3, -2);
        let (x, y) = layout.hex_to_pixel(coord);
        let converted = layout.pixel_to_hex(x, y);
        assert_eq!(coord, converted);
    }

    #[test]
    fn roundtrip_pointy_top() {
        let layout = HexLayout::new(Orientation::PointyTop, 18.0, (0.0, 0.0));
        let coord = CubeCoord::from_axial(-4, 5);
        let (x, y) = layout.hex_to_pixel(coord);
        let converted = layout.pixel_to_hex(x, y);
        assert_eq!(coord, converted);
    }
}

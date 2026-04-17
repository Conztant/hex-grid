use std::ops::{Add, Mul, Neg, Sub};

/// Represents a single hex tile in cube coordinate system (q, r, s).
/// Valid cube coordinates satisfy q + r + s = 0.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug, Ord, PartialOrd)]
pub struct CubeCoord {
    /// Cube-axis q component.
    pub q: i32,
    /// Cube-axis r component.
    pub r: i32,
    /// Cube-axis s component. The invariant is q + r + s = 0.
    pub s: i32,
}

/// The 6 unit step vectors in cube coordinates, ordered:
/// E, NE, NW, W, SW, SE (index 0-5).
pub const DIRECTIONS: [CubeCoord; 6] = [
    CubeCoord { q: 1, r: 0, s: -1 },  // 0: E
    CubeCoord { q: 1, r: -1, s: 0 },  // 1: NE
    CubeCoord { q: 0, r: -1, s: 1 },  // 2: NW
    CubeCoord { q: -1, r: 0, s: 1 },  // 3: W
    CubeCoord { q: -1, r: 1, s: 0 },  // 4: SW
    CubeCoord { q: 0, r: 1, s: -1 },  // 5: SE
];

/// The 6 diagonal step vectors in cube coordinates, ordered to interleave
/// between the primary directions.
pub const DIAGONAL_DIRECTIONS: [CubeCoord; 6] = [
    CubeCoord { q: 2, r: -1, s: -1 }, // 0
    CubeCoord { q: 1, r: -2, s: 1 },  // 1
    CubeCoord { q: -1, r: -1, s: 2 }, // 2
    CubeCoord { q: -2, r: 1, s: 1 },  // 3
    CubeCoord { q: -1, r: 2, s: -1 }, // 4
    CubeCoord { q: 1, r: 1, s: -2 },  // 5
];

const LINEDRAW_NUDGE_Q: f64 = 1e-6;
const LINEDRAW_NUDGE_R: f64 = 2e-6;
const LINEDRAW_NUDGE_S: f64 = -3e-6;

#[derive(Copy, Clone, Debug)]
struct FloatCubeCoord {
    q: f64,
    r: f64,
    s: f64,
}

impl FloatCubeCoord {
    fn lerp(a: Self, b: Self, t: f64) -> Self {
        Self {
            q: a.q + (b.q - a.q) * t,
            r: a.r + (b.r - a.r) * t,
            s: a.s + (b.s - a.s) * t,
        }
    }

    fn round(self) -> CubeCoord {
        let mut q = self.q.round() as i32;
        let mut r = self.r.round() as i32;
        let mut s = self.s.round() as i32;

        let q_diff = (q as f64 - self.q).abs();
        let r_diff = (r as f64 - self.r).abs();
        let s_diff = (s as f64 - self.s).abs();

        if q_diff > r_diff && q_diff > s_diff {
            q = -r - s;
        } else if r_diff > s_diff {
            r = -q - s;
        } else {
            s = -q - r;
        }

        CubeCoord { q, r, s }
    }
}

impl From<CubeCoord> for FloatCubeCoord {
    fn from(c: CubeCoord) -> Self {
        Self {
            q: c.q as f64,
            r: c.r as f64,
            s: c.s as f64,
        }
    }
}

impl CubeCoord {
    pub fn new(q: i32, r: i32, s: i32) -> Self {
        debug_assert_eq!(q + r + s, 0, "invalid cube coordinate");
        Self { q, r, s }
    }

    pub fn from_axial(q: i32, r: i32) -> Self {
        Self::new(q, r, -q - r)
    }

    /// Returns the unit step vector for a primary direction (0-5).
    ///
    /// Panics if `dir >= 6`.
    pub fn direction(dir: usize) -> Self {
        DIRECTIONS[dir]
    }

    /// Returns the unit step vector for a diagonal direction (0-5).
    ///
    /// Panics if `dir >= 6`.
    pub fn diagonal_direction(dir: usize) -> Self {
        DIAGONAL_DIRECTIONS[dir]
    }

    /// Returns the neighbor of this hex in a primary direction (0-5).
    pub fn neighbor(self, dir: usize) -> Self {
        self + Self::direction(dir)
    }

    /// Returns the neighbor of this hex in a diagonal direction (0-5).
    pub fn diagonal_neighbor(self, dir: usize) -> Self {
        self + Self::diagonal_direction(dir)
    }

    /// Returns all 6 primary neighbors.
    pub fn neighbors(self) -> [Self; 6] {
        DIRECTIONS.map(|d| self + d)
    }

    /// Returns all 6 diagonal neighbors.
    pub fn diagonal_neighbors(self) -> [Self; 6] {
        DIAGONAL_DIRECTIONS.map(|d| self + d)
    }

    /// Manhattan distance on the hex grid (cube-coordinate formula).
    pub fn distance(self, other: Self) -> i32 {
        let d = self - other;
        d.q.abs().max(d.r.abs()).max(d.s.abs())
    }

    /// Rotates this coordinate 60 degrees clockwise around the origin.
    pub fn rotate_right(self) -> Self {
        Self::new(-self.r, -self.s, -self.q)
    }

    /// Rotates this coordinate 60 degrees counter-clockwise around the origin.
    pub fn rotate_left(self) -> Self {
        Self::new(-self.s, -self.q, -self.r)
    }

    /// Rotates this coordinate 60 degrees clockwise around `center`.
    pub fn rotate_right_around(self, center: Self) -> Self {
        (self - center).rotate_right() + center
    }

    /// Rotates this coordinate 60 degrees counter-clockwise around `center`.
    pub fn rotate_left_around(self, center: Self) -> Self {
        (self - center).rotate_left() + center
    }

    /// Reflects across the q axis (r<->s swap): `(q, r, s) -> (q, s, r)`.
    pub fn reflect_q(self) -> Self {
        Self::new(self.q, self.s, self.r)
    }

    /// Reflects across the r axis (q<->s swap): `(q, r, s) -> (s, r, q)`.
    pub fn reflect_r(self) -> Self {
        Self::new(self.s, self.r, self.q)
    }

    /// Reflects across the s axis (q<->r swap): `(q, r, s) -> (r, q, s)`.
    pub fn reflect_s(self) -> Self {
        Self::new(self.r, self.q, self.s)
    }

    /// Returns an ordered list of hexes forming a straight line from `self`
    /// to `other` (both endpoints inclusive).
    ///
    /// Uses float lerp + cube rounding. A tiny asymmetric epsilon nudge is
    /// applied to the start coordinate to break edge-tie rounding consistently.
    pub fn linedraw(self, other: Self) -> Vec<Self> {
        let n = self.distance(other);
        if n == 0 {
            return vec![self];
        }

        let a = FloatCubeCoord {
            q: self.q as f64 + LINEDRAW_NUDGE_Q,
            r: self.r as f64 + LINEDRAW_NUDGE_R,
            s: self.s as f64 + LINEDRAW_NUDGE_S,
        };
        let b = FloatCubeCoord::from(other);

        let step = 1.0 / n as f64;
        (0..=n)
            .map(|i| FloatCubeCoord::lerp(a, b, step * i as f64).round())
            .collect()
    }
}

impl Add for CubeCoord {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.q + rhs.q, self.r + rhs.r, self.s + rhs.s)
    }
}

impl Sub for CubeCoord {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.q - rhs.q, self.r - rhs.r, self.s - rhs.s)
    }
}

impl Mul<i32> for CubeCoord {
    type Output = Self;
    fn mul(self, factor: i32) -> Self {
        Self::new(self.q * factor, self.r * factor, self.s * factor)
    }
}

impl Mul<CubeCoord> for i32 {
    type Output = CubeCoord;
    fn mul(self, rhs: CubeCoord) -> CubeCoord {
        rhs * self
    }
}

impl Neg for CubeCoord {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.q, -self.r, -self.s)
    }
}

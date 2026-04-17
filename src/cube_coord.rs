use std::ops::{Add, Mul, Neg, Sub};

/// Hex orientation used to interpret directional indexing and wrapping axis semantics.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug, Ord, PartialOrd)]
pub enum Orientation {
    FlatTop,
    PointyTop,
}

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

/// The 6 unit step vectors for pointy-top orientation (clockwise order).
pub const POINTY_DIRECTIONS: [CubeCoord; 6] = [
    CubeCoord { q: 1, r: -1, s: 0 },  // 0
    CubeCoord { q: 0, r: -1, s: 1 },  // 1
    CubeCoord { q: -1, r: 0, s: 1 },  // 2
    CubeCoord { q: -1, r: 1, s: 0 },  // 3
    CubeCoord { q: 0, r: 1, s: -1 },  // 4
    CubeCoord { q: 1, r: 0, s: -1 },  // 5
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

/// The 6 diagonal vectors for pointy-top orientation (clockwise order).
pub const POINTY_DIAGONAL_DIRECTIONS: [CubeCoord; 6] = [
    CubeCoord { q: 1, r: -2, s: 1 },  // 0
    CubeCoord { q: -1, r: -1, s: 2 }, // 1
    CubeCoord { q: -2, r: 1, s: 1 },  // 2
    CubeCoord { q: -1, r: 2, s: -1 }, // 3
    CubeCoord { q: 1, r: 1, s: -2 },  // 4
    CubeCoord { q: 2, r: -1, s: -1 }, // 5
];

pub fn directions_for(orientation: Orientation) -> &'static [CubeCoord; 6] {
    match orientation {
        Orientation::FlatTop => &DIRECTIONS,
        Orientation::PointyTop => &POINTY_DIRECTIONS,
    }
}

pub fn diagonal_directions_for(orientation: Orientation) -> &'static [CubeCoord; 6] {
    match orientation {
        Orientation::FlatTop => &DIAGONAL_DIRECTIONS,
        Orientation::PointyTop => &POINTY_DIAGONAL_DIRECTIONS,
    }
}

/// Small nudge values for line rasterization to break ties in Bresenham-style line drawing.
/// These asymmetric values ensure consistent behavior when a point lies exactly on a grid boundary.
/// See the `linedraw` method for usage details.
const LINEDRAW_NUDGE_Q: f64 = 1e-6;
const LINEDRAW_NUDGE_R: f64 = 2e-6;
const LINEDRAW_NUDGE_S: f64 = -3e-6;

/// Floating-point version of cube coordinates used for intermediate calculations.
///
/// This struct is used internally during line-drawing and interpolation operations
/// where fractional coordinates are necessary before rounding back to integer cube coordinates.
/// It maintains the cube coordinate invariant that q + r + s ≈ 0 (within floating-point precision).
#[derive(Copy, Clone, Debug)]
struct FloatCubeCoord {
    /// Floating-point q-axis component.
    q: f64,
    /// Floating-point r-axis component.
    r: f64,
    /// Floating-point s-axis component.
    s: f64,
}

impl FloatCubeCoord {
    /// Linear interpolation between two floating-point coordinates.
    ///
    /// Computes `a + t * (b - a)` for each axis, where t=0 gives `a` and t=1 gives `b`.
    /// Used during line-drawing to compute intermediate points along a line.
    fn lerp(a: Self, b: Self, t: f64) -> Self {
        Self {
            q: a.q + (b.q - a.q) * t,
            r: a.r + (b.r - a.r) * t,
            s: a.s + (b.s - a.s) * t,
        }
    }

    /// Rounds fractional coordinates to the nearest integer cube coordinate.
    ///
    /// Uses a tie-breaking strategy: rounds each axis independently, then corrects
    /// the axis with the largest rounding error to maintain the cube invariant (q + r + s = 0).
    /// This ensures a valid integer cube coordinate is always returned.
    fn round(self) -> CubeCoord {
        CubeCoord::round_fractional(self.q, self.r, self.s)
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

    /// Rounds fractional cube coordinates while preserving cube invariant.
    pub fn round_fractional(qf: f64, rf: f64, sf: f64) -> Self {
        let mut q = qf.round() as i32;
        let mut r = rf.round() as i32;
        let mut s = sf.round() as i32;

        let q_diff = (q as f64 - qf).abs();
        let r_diff = (r as f64 - rf).abs();
        let s_diff = (s as f64 - sf).abs();

        if q_diff > r_diff && q_diff > s_diff {
            q = -r - s;
        } else if r_diff > s_diff {
            r = -q - s;
        } else {
            s = -q - r;
        }

        Self { q, r, s }
    }

    /// Returns a coordinate translated in axial components.
    pub fn offset_axial(self, dq: i32, dr: i32) -> Self {
        Self::from_axial(self.q + dq, self.r + dr)
    }

    /// Returns minimum hex distance across a single wrapped axis.
    pub fn cylindrical_distance(self, other: Self, width: i32, wrap_q_axis: bool) -> i32 {
        debug_assert!(width > 0, "width must be positive");

        let mut best = self.distance(other);
        for k in [-1, 1] {
            let shifted = if wrap_q_axis {
                other.offset_axial(k * width, 0)
            } else {
                other.offset_axial(0, k * width)
            };
            best = best.min(self.distance(shifted));
        }
        best
    }

    /// Returns minimum hex distance across two wrapped axes.
    pub fn toroidal_distance(self, other: Self, width: i32, height: i32) -> i32 {
        debug_assert!(width > 0, "width must be positive");
        debug_assert!(height > 0, "height must be positive");

        let mut best = self.distance(other);
        for dq in [-1, 0, 1] {
            for dr in [-1, 0, 1] {
                if dq == 0 && dr == 0 {
                    continue;
                }
                let shifted = other.offset_axial(dq * width, dr * height);
                best = best.min(self.distance(shifted));
            }
        }
        best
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

    /// Returns the unit step vector for a primary direction (0-5) in a specific orientation.
    pub fn direction_for(orientation: Orientation, dir: usize) -> Self {
        directions_for(orientation)[dir]
    }

    /// Returns the unit step vector for a diagonal direction (0-5) in a specific orientation.
    pub fn diagonal_direction_for(orientation: Orientation, dir: usize) -> Self {
        diagonal_directions_for(orientation)[dir]
    }

    /// Returns the neighbor of this hex in a primary direction (0-5).
    pub fn neighbor(self, dir: usize) -> Self {
        self + Self::direction(dir)
    }

    /// Returns the neighbor of this hex in a diagonal direction (0-5).
    pub fn diagonal_neighbor(self, dir: usize) -> Self {
        self + Self::diagonal_direction(dir)
    }

    /// Returns the neighbor of this hex in a primary direction (0-5) for the given orientation.
    pub fn neighbor_for(self, orientation: Orientation, dir: usize) -> Self {
        self + Self::direction_for(orientation, dir)
    }

    /// Returns the neighbor of this hex in a diagonal direction (0-5) for the given orientation.
    pub fn diagonal_neighbor_for(self, orientation: Orientation, dir: usize) -> Self {
        self + Self::diagonal_direction_for(orientation, dir)
    }

    /// Returns all 6 primary neighbors.
    pub fn neighbors(self) -> [Self; 6] {
        DIRECTIONS.map(|d| self + d)
    }

    /// Returns all 6 diagonal neighbors.
    pub fn diagonal_neighbors(self) -> [Self; 6] {
        DIAGONAL_DIRECTIONS.map(|d| self + d)
    }

    /// Returns all 6 primary neighbors for the given orientation.
    pub fn neighbors_for(self, orientation: Orientation) -> [Self; 6] {
        directions_for(orientation).map(|d| self + d)
    }

    /// Returns all 6 diagonal neighbors for the given orientation.
    pub fn diagonal_neighbors_for(self, orientation: Orientation) -> [Self; 6] {
        diagonal_directions_for(orientation).map(|d| self + d)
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
    /// Uses floating-point linear interpolation followed by cube coordinate rounding.
    /// An asymmetric epsilon nudge (see `LINEDRAW_NUDGE_*` constants) is applied to the
    /// start coordinate to consistently break ties when a point lies exactly on the boundary
    /// between two hexes. This ensures deterministic behavior across different coordinate
    /// systems and for bidirectional line queries.
    ///
    /// # Algorithm
    /// 1. Compute the distance (cubic) between start and end
    /// 2. If distance is 0, return just the start coordinate
    /// 3. Otherwise, interpolate n+1 points from nudged start toward end
    /// 4. Round each floating-point coordinate to the nearest integer cube coordinate
    ///
    /// # Complexity
    /// O(distance(self, other)) due to the linear interpolation and rounding.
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

    /// Wraps this coordinate on the q-axis for cylindrical wrapping.
    /// The q-coordinate is normalized to [0, width), while r and s remain unchanged.
    /// 
    /// This is useful for toroidal/cylindrical map wrapping where the horizontal
    /// axis (q) wraps around but the vertical axis (r) is bounded.
    ///
    /// # Panics
    /// Panics if `width <= 0`.
    pub fn wrap_cylindrical(self, width: i32) -> Self {
        debug_assert!(width > 0, "width must be positive");
        
        let wrapped_q = if self.q < 0 {
            self.q.rem_euclid(width)
        } else {
            self.q % width
        };
        
        // Maintain the invariant q + r + s = 0 by recalculating s
        Self::new(wrapped_q, self.r, -wrapped_q - self.r)
    }
}

impl Add for CubeCoord {
    /// Vector addition of two cube coordinates.
    /// Adds each component (q, r, s) separately.
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self::new(self.q + rhs.q, self.r + rhs.r, self.s + rhs.s)
    }
}

impl Sub for CubeCoord {
    /// Vector subtraction of two cube coordinates.
    /// Subtracts each component (q, r, s) separately.
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        Self::new(self.q - rhs.q, self.r - rhs.r, self.s - rhs.s)
    }
}

impl Mul<i32> for CubeCoord {
    /// Scalar multiplication of a coordinate by an integer factor.
    /// Scales each component (q, r, s) by the given factor.
    /// Multiplication by 0 yields the origin (0, 0, 0).
    type Output = Self;
    fn mul(self, factor: i32) -> Self {
        Self::new(self.q * factor, self.r * factor, self.s * factor)
    }
}

impl Mul<CubeCoord> for i32 {
    /// Commutative scalar multiplication: factor * coordinate.
    /// Equivalent to coordinate * factor.
    type Output = CubeCoord;
    fn mul(self, rhs: CubeCoord) -> CubeCoord {
        rhs * self
    }
}

impl Neg for CubeCoord {
    /// Negation of a coordinate, equivalent to 180-degree rotation around the origin.
    /// The result is (-q, -r, -s).
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.q, -self.r, -self.s)
    }
}

#[cfg(test)]
mod tests {
    use super::CubeCoord;

    #[test]
    fn add_coords() {
        let a = CubeCoord::new(1, -2, 1);
        let b = CubeCoord::new(-1, 3, -2);
        assert_eq!(a + b, CubeCoord::new(0, 1, -1));
    }

    #[test]
    fn sub_coords() {
        let a = CubeCoord::new(3, -1, -2);
        let b = CubeCoord::new(1, 0, -1);
        assert_eq!(a - b, CubeCoord::new(2, -1, -1));
    }

    #[test]
    fn scale_coord() {
        let a = CubeCoord::new(1, -2, 1);
        assert_eq!(a * 3, CubeCoord::new(3, -6, 3));
        assert_eq!(3 * a, CubeCoord::new(3, -6, 3));
    }

    #[test]
    fn negate_coord() {
        let a = CubeCoord::new(1, -2, 1);
        assert_eq!(-a, CubeCoord::new(-1, 2, -1));
    }

    #[test]
    fn distance_adjacent_is_one() {
        let origin = CubeCoord::new(0, 0, 0);
        for dir in 0..6 {
            assert_eq!(origin.distance(origin.neighbor(dir)), 1);
        }
    }

    #[test]
    fn distance_symmetric() {
        let a = CubeCoord::new(2, -3, 1);
        let b = CubeCoord::new(-1, 4, -3);
        assert_eq!(a.distance(b), b.distance(a));
    }

    #[test]
    fn distance_to_self_is_zero() {
        let a = CubeCoord::new(5, -2, -3);
        assert_eq!(a.distance(a), 0);
    }

    #[test]
    fn distance_known_values() {
        let origin = CubeCoord::new(0, 0, 0);
        assert_eq!(origin.distance(CubeCoord::new(3, -3, 0)), 3);
        assert_eq!(origin.distance(CubeCoord::new(2, -1, -1)), 2);
    }

    #[test]
    fn neighbors_all_distance_one() {
        let origin = CubeCoord::new(0, 0, 0);
        for n in origin.neighbors() {
            assert_eq!(origin.distance(n), 1);
        }
    }

    #[test]
    fn diagonal_neighbors_all_distance_two() {
        let origin = CubeCoord::new(0, 0, 0);
        for n in origin.diagonal_neighbors() {
            assert_eq!(origin.distance(n), 2);
        }
    }

    #[test]
    fn six_right_rotations_return_to_origin() {
        let hex = CubeCoord::new(1, -2, 1);
        let mut current = hex;
        for _ in 0..6 {
            current = current.rotate_right();
        }
        assert_eq!(current, hex);
    }

    #[test]
    fn six_left_rotations_return_to_origin() {
        let hex = CubeCoord::new(2, -1, -1);
        let mut current = hex;
        for _ in 0..6 {
            current = current.rotate_left();
        }
        assert_eq!(current, hex);
    }

    #[test]
    fn rotate_right_then_left_is_identity() {
        let hex = CubeCoord::new(3, -1, -2);
        assert_eq!(hex.rotate_right().rotate_left(), hex);
    }

    #[test]
    fn rotate_around_center() {
        let hex = CubeCoord::new(2, 0, -2);
        let center = CubeCoord::new(1, 0, -1);
        let rotated = hex
            .rotate_right_around(center)
            .rotate_right_around(center)
            .rotate_right_around(center);
        assert_eq!(rotated.distance(center), hex.distance(center));
    }

    #[test]
    fn reflect_q_twice_is_identity() {
        let hex = CubeCoord::new(1, -3, 2);
        assert_eq!(hex.reflect_q().reflect_q(), hex);
    }

    #[test]
    fn reflect_r_twice_is_identity() {
        let hex = CubeCoord::new(1, -3, 2);
        assert_eq!(hex.reflect_r().reflect_r(), hex);
    }

    #[test]
    fn reflect_s_twice_is_identity() {
        let hex = CubeCoord::new(1, -3, 2);
        assert_eq!(hex.reflect_s().reflect_s(), hex);
    }

    #[test]
    fn reflect_q_preserves_q() {
        let hex = CubeCoord::new(2, -1, -1);
        assert_eq!(hex.reflect_q().q, hex.q);
    }

    #[test]
    fn linedraw_endpoints() {
        let a = CubeCoord::new(0, 0, 0);
        let b = CubeCoord::new(4, -2, -2);
        let line = a.linedraw(b);
        assert_eq!(*line.first().unwrap(), a);
        assert_eq!(*line.last().unwrap(), b);
    }

    #[test]
    fn linedraw_length_equals_distance_plus_one() {
        let a = CubeCoord::new(0, 0, 0);
        let b = CubeCoord::new(3, -1, -2);
        let line = a.linedraw(b);
        assert_eq!(line.len(), (a.distance(b) + 1) as usize);
    }

    #[test]
    fn linedraw_consecutive_steps_are_adjacent() {
        let a = CubeCoord::new(0, 0, 0);
        let b = CubeCoord::new(5, -3, -2);
        let line = a.linedraw(b);
        for w in line.windows(2) {
            assert_eq!(w[0].distance(w[1]), 1);
        }
    }

    #[test]
    fn linedraw_same_point_returns_single_element() {
        let a = CubeCoord::new(1, -2, 1);
        let line = a.linedraw(a);
        assert_eq!(line, vec![a]);
    }

    #[test]
    fn wrap_cylindrical_within_bounds() {
        let coord = CubeCoord::from_axial(2, 3);
        let wrapped = coord.wrap_cylindrical(5);
        assert_eq!(wrapped, coord);
    }

    #[test]
    fn wrap_cylindrical_positive_overflow() {
        let coord = CubeCoord::from_axial(7, 2);
        let wrapped = coord.wrap_cylindrical(5);
        assert_eq!(wrapped.q, 2);
        assert_eq!(wrapped.r, 2);
    }

    #[test]
    fn wrap_cylindrical_negative_underflow() {
        let coord = CubeCoord::from_axial(-3, 1);
        let wrapped = coord.wrap_cylindrical(5);
        assert_eq!(wrapped.q, 2);
        assert_eq!(wrapped.r, 1);
    }

    #[test]
    fn wrap_cylindrical_preserves_invariant() {
        let coord = CubeCoord::from_axial(7, 3);
        let wrapped = coord.wrap_cylindrical(5);
        assert_eq!(wrapped.q + wrapped.r + wrapped.s, 0);
    }
}

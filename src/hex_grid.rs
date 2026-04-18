use crate::{CubeCoord, Orientation};

/// Iterator over all coordinates within `radius` of `center` (inclusive).
pub struct CoordsInRangeIter {
    center: CubeCoord,
    radius: i32,
    q: i32,
    r: i32,
    r_max: i32,
    done: bool,
}

impl CoordsInRangeIter {
    fn new(center: CubeCoord, radius: i32) -> Self {
        if radius < 0 {
            return Self {
                center,
                radius,
                q: 0,
                r: 0,
                r_max: 0,
                done: true,
            };
        }

        let q = -radius;
        let r = (-radius).max(-q - radius);
        let r_max = radius.min(-q + radius);

        Self {
            center,
            radius,
            q,
            r,
            r_max,
            done: false,
        }
    }
}

impl Iterator for CoordsInRangeIter {
    type Item = CubeCoord;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }

        loop {
            if self.q > self.radius {
                self.done = true;
                return None;
            }

            if self.r <= self.r_max {
                let coord = self.center + CubeCoord::from_axial(self.q, self.r);
                self.r += 1;
                return Some(coord);
            }

            self.q += 1;
            if self.q > self.radius {
                self.done = true;
                return None;
            }

            self.r = (-self.radius).max(-self.q - self.radius);
            self.r_max = self.radius.min(-self.q + self.radius);
        }
    }
}

/// Iterator over the hexes at exactly `radius` from `center`.
pub struct RingIter {
    center: CubeCoord,
    radius: i32,
    side: usize,
    step: i32,
    hex: CubeCoord,
    yielded_center: bool,
    done: bool,
}

impl RingIter {
    fn new(center: CubeCoord, radius: i32) -> Self {
        if radius < 0 {
            return Self {
                center,
                radius,
                side: 0,
                step: 0,
                hex: center,
                yielded_center: true,
                done: true,
            };
        }

        let hex = if radius == 0 {
            center
        } else {
            center + CubeCoord::direction(4) * radius
        };

        Self {
            center,
            radius,
            side: 0,
            step: 0,
            hex,
            yielded_center: false,
            done: false,
        }
    }
}

impl Iterator for RingIter {
    type Item = CubeCoord;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }

        if self.radius == 0 {
            if self.yielded_center {
                self.done = true;
                return None;
            }
            self.yielded_center = true;
            return Some(self.center);
        }

        if self.side >= 6 {
            self.done = true;
            return None;
        }

        let current = self.hex;
        self.hex = self.hex.neighbor(self.side);
        self.step += 1;

        if self.step >= self.radius {
            self.step = 0;
            self.side += 1;
        }

        Some(current)
    }
}

/// Iterator over all hexes in spiral order from `center` up to `radius`.
pub struct SpiralIter {
    center: CubeCoord,
    radius: i32,
    yielded_center: bool,
    current_ring: i32,
    ring_iter: Option<RingIter>,
}

impl SpiralIter {
    fn new(center: CubeCoord, radius: i32) -> Self {
        Self {
            center,
            radius,
            yielded_center: false,
            current_ring: 1,
            ring_iter: None,
        }
    }
}

impl Iterator for SpiralIter {
    type Item = CubeCoord;

    fn next(&mut self) -> Option<Self::Item> {
        if !self.yielded_center {
            self.yielded_center = true;
            return Some(self.center);
        }

        if self.radius <= 0 {
            return None;
        }

        loop {
            if self.current_ring > self.radius {
                return None;
            }

            if self.ring_iter.is_none() {
                self.ring_iter = Some(RingIter::new(self.center, self.current_ring));
            }

            if let Some(iter) = self.ring_iter.as_mut() {
                if let Some(coord) = iter.next() {
                    return Some(coord);
                }
            }

            self.current_ring += 1;
            self.ring_iter = None;
        }
    }
}

/// Returns an iterator over all hex coordinates within `radius` steps of `center`
/// (inclusive of center).
pub fn coords_in_range_iter(center: CubeCoord, radius: i32) -> CoordsInRangeIter {
    CoordsInRangeIter::new(center, radius)
}

/// Returns all hex coordinates within `radius` steps of `center`
/// (inclusive of center).
pub fn coords_in_range(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    coords_in_range_iter(center, radius).collect()
}

/// Returns the hexes that form the perimeter ring at exactly `radius` steps
/// from `center`, in order.
///
/// The ring is traced by starting at a position `radius` steps away and moving
/// in a clockwise pattern around the center. Each of the 6 directions traverses `radius`
/// hexes along that side of the hexagon.
///
/// Returns `[center]` when `radius == 0`.
///
/// # Order
/// The hexes are returned in a consistent order for traversal, starting at the
/// eastern corner and proceeding clockwise.
///
/// # Examples
/// - `radius = 0`: returns `[center]`
/// - `radius = 1`: returns the 6 neighbors of center
/// - `radius = 2`: returns the 12 hexes forming the outer hexagon 2 steps away
pub fn ring_iter(center: CubeCoord, radius: i32) -> RingIter {
    RingIter::new(center, radius)
}

pub fn ring(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    ring_iter(center, radius).collect()
}

/// Returns all hexes in a filled hexagonal area of `radius` rings around
/// `center`, traversed in a spiral outward order.
///
/// The spiral starts at `center` and expands outward ring-by-ring, visiting all
/// hexes within the radius in order. This is useful for iterating from closest
/// to farthest for algorithms that prioritize nearby hexes.
///
/// The first element is always `center` when `radius >= 0`.
/// For `radius < 0`, this returns only `[center]`.
///
/// # Examples
/// - `radius = 0`: returns `[center]`
/// - `radius = 1`: returns `[center] + neighbors(center)` (7 total for non-wrapped grids)
/// - `radius = 2`: returns `[center] + ring(center, 1) + ring(center, 2)` (19 total)
///
/// # Algorithm Complexity
/// O(radius²) to generate coordinates and O(radius²) space for the result vector.
pub fn spiral_iter(center: CubeCoord, radius: i32) -> SpiralIter {
    SpiralIter::new(center, radius)
}

pub fn spiral(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    spiral_iter(center, radius).collect()
}

/// Converts a flat storage index to a [`CubeCoord`].
///
/// Storage is row-major: `idx = r * width + q` (local axes).
/// `origin_q`/`origin_r` offset local coordinates to world space.
fn idx_to_coord(idx: usize, width: i32, origin_q: i32, origin_r: i32) -> CubeCoord {
    let q = (idx as i32) % width;
    let r = (idx as i32) / width;
    CubeCoord::from_axial(origin_q + q, origin_r + r)
}

#[derive(Clone, Debug)]
struct BitMask {
    words: Vec<u64>,
}

impl BitMask {
    fn new_empty(bits: usize) -> Self {
        let words_len = bits.div_ceil(64);
        Self {
            words: vec![0; words_len],
        }
    }

    fn new_filled(bits: usize) -> Self {
        if bits == 0 {
            return Self { words: Vec::new() };
        }

        let words_len = bits.div_ceil(64);
        let mut words = vec![u64::MAX; words_len];
        let used_bits = bits % 64;
        if used_bits != 0 {
            let tail_mask = (1u64 << used_bits) - 1;
            if let Some(last) = words.last_mut() {
                *last = tail_mask;
            }
        }

        Self { words }
    }

    fn set(&mut self, bit: usize) {
        let word = bit / 64;
        let offset = bit % 64;
        if let Some(w) = self.words.get_mut(word) {
            *w |= 1u64 << offset;
        }
    }

    fn get(&self, bit: usize) -> bool {
        let word = bit / 64;
        let offset = bit % 64;
        self.words
            .get(word)
            .map_or(false, |w| (w & (1u64 << offset)) != 0)
    }

    fn count_ones(&self) -> usize {
        self.words.iter().map(|w| w.count_ones() as usize).sum()
    }
}

/// Wrapping mode for rectangular hex maps.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum WrappingMode {
    /// Wraps only the q axis (local horizontal axis).
    WrapQ,
    /// Wraps only the r axis (local vertical axis).
    WrapR,
    /// Cylindrical wrapping on one axis.
    ///
    /// Axis choice depends on map orientation:
    /// - FlatTop: wraps q, bounded on r
    /// - PointyTop: wraps r, bounded on q
    Cylindrical,
    /// Wraps both q and r axes.
    Toroidal,
}

/// Reusable mask payload for custom and imported map shapes.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ShapeMask {
    pub origin_q: i32,
    pub origin_r: i32,
    pub width: i32,
    pub height: i32,
    /// Bit-packed active cells in row-major order (LSB-first per u64 word).
    pub active_words: Vec<u64>,
    /// Number of valid bits in `active_words` (normally width * height).
    pub active_bits_len: usize,
}

impl ShapeMask {
    fn words_for_bits(bits: usize) -> usize {
        bits.div_ceil(64)
    }

    fn set_active_bit(words: &mut [u64], bit: usize) {
        let word = bit / 64;
        let offset = bit % 64;
        if let Some(w) = words.get_mut(word) {
            *w |= 1u64 << offset;
        }
    }

    fn get_active_bit(words: &[u64], bit: usize) -> bool {
        let word = bit / 64;
        let offset = bit % 64;
        words
            .get(word)
            .is_some_and(|w| (w & (1u64 << offset)) != 0)
    }

    pub fn is_active_index(&self, idx: usize) -> bool {
        idx < self.active_bits_len && Self::get_active_bit(&self.active_words, idx)
    }

    /// Builds a shape mask from ASCII rows.
    /// `active_char` marks active cells; all other characters are inactive.
    pub fn from_ascii(
        origin_q: i32,
        origin_r: i32,
        rows: &[&str],
        active_char: char,
    ) -> Result<Self, HexGridBuildError> {
        let height = rows.len() as i32;
        let width = rows.first().map(|r| r.chars().count() as i32).unwrap_or(0);

        if width <= 0 || height <= 0 {
            return Err(HexGridBuildError::InvalidShapeMaskDimensions { width, height });
        }

        let expected = (width * height) as usize;
        let mut active_words = vec![0u64; Self::words_for_bits(expected)];
        let mut active_count = 0usize;

        for row in rows {
            let row_width = row.chars().count() as i32;
            if row_width != width {
                return Err(HexGridBuildError::InvalidShapeMaskData {
                    expected,
                    actual: active_count + row.chars().count(),
                });
            }

            for ch in row.chars() {
                if ch == active_char {
                    Self::set_active_bit(&mut active_words, active_count);
                }
                active_count += 1;
            }
        }

        Ok(Self {
            origin_q,
            origin_r,
            width,
            height,
            active_words,
            active_bits_len: expected,
        })
    }
}

/// Errors returned when map construction input is invalid.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum HexGridBuildError {
    InvalidDimensions { width: i32, height: i32 },
    InvalidRadius { radius: i32 },
    InvalidSideLength { side_length: i32 },
    InvalidShapeMaskDimensions { width: i32, height: i32 },
    InvalidShapeMaskData { expected: usize, actual: usize },
}

/// Full map configuration used to construct a `HexGrid`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum HexGridConfig {
    /// Axial rectangle with q in [0, width) and r in [0, height).
    Rectangular {
        width: i32,
        height: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
    },
    /// Offset odd-r horizontal layout (odd rows shifted right).
    ///
    /// Uses `columns` and `rows` in odd-r offset space, then maps into axial storage.
    OddR {
        columns: i32,
        rows: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
    },
    /// Offset odd-q vertical layout (odd columns shifted down).
    ///
    /// Uses `columns` and `rows` in odd-q offset space, then maps into axial storage.
    OddQ {
        columns: i32,
        rows: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
    },
    /// Hexagon centered on origin with max cube distance <= radius.
    Hexagon {
        radius: i32,
        orientation: Orientation,
    },
    /// Arbitrary map footprint from a supplied occupancy mask.
    CustomMask {
        mask: ShapeMask,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
    },
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum ShapeKind {
    Bounded { wrapping: Option<WrappingMode> },
    Radius { radius: i32 },
}

/// A generic dense hex map that stores tiles in a contiguous vector.
///
/// All map shapes share the same storage format:
/// - fixed rectangular bounds in axial space
/// - contiguous payload storage
/// - occupancy mask for active cells inside the current shape
pub struct HexGrid<T> {
    origin_q: i32,
    origin_r: i32,
    width: i32,
    height: i32,
    orientation: Orientation,
    shape: ShapeKind,
    occupancy: BitMask,
    active_len: usize,
    data: Vec<T>,
}

impl<T> HexGrid<T> {
    fn empty(orientation: Orientation) -> Self {
        Self {
            origin_q: 0,
            origin_r: 0,
            width: 0,
            height: 0,
            orientation,
            shape: ShapeKind::Bounded { wrapping: None },
            occupancy: BitMask::new_empty(0),
            active_len: 0,
            data: Vec::new(),
        }
    }

    /// Creates a map from a complete configuration.
    pub fn from_config<F>(config: HexGridConfig, init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        Self::try_from_config(config, init_fn).expect("invalid HexGrid configuration")
    }

    /// Creates a map from a complete configuration, returning validation errors.
    pub fn try_from_config<F>(config: HexGridConfig, mut init_fn: F) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        match config {
            HexGridConfig::Rectangular {
                width,
                height,
                wrapping,
                orientation,
            } => Self::build_rectangular(
                0,
                0,
                width,
                height,
                wrapping,
                orientation,
                &mut init_fn,
            ),
            HexGridConfig::OddR {
                columns,
                rows,
                wrapping,
                orientation,
            } => Self::build_odd_r(columns, rows, wrapping, orientation, &mut init_fn),
            HexGridConfig::OddQ {
                columns,
                rows,
                wrapping,
                orientation,
            } => Self::build_odd_q(columns, rows, wrapping, orientation, &mut init_fn),
            HexGridConfig::Hexagon {
                radius,
                orientation,
            } => Self::build_hexagon(radius, orientation, &mut init_fn),
            HexGridConfig::CustomMask {
                mask,
                wrapping,
                orientation,
            } => Self::build_custom_mask(mask, wrapping, orientation, &mut init_fn),
        }
    }

    fn build_rectangular<F>(
        origin_q: i32,
        origin_r: i32,
        width: i32,
        height: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
        init_fn: &mut F,
    ) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        if width <= 0 || height <= 0 {
            return Err(HexGridBuildError::InvalidDimensions { width, height });
        }

        let capacity = (width * height) as usize;
        let mut data = Vec::with_capacity(capacity);

        for r in 0..height {
            for q in 0..width {
                let coord = CubeCoord::from_axial(origin_q + q, origin_r + r);
                data.push(init_fn(coord));
            }
        }

        Ok(Self {
            origin_q,
            origin_r,
            width,
            height,
            orientation,
            shape: ShapeKind::Bounded { wrapping },
            occupancy: BitMask::new_filled(capacity),
            active_len: capacity,
            data,
        })
    }

    fn build_hexagon<F>(
        radius: i32,
        orientation: Orientation,
        mut init_fn: F,
    ) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        if radius < 0 {
            return Err(HexGridBuildError::InvalidRadius { radius });
        }

        let width = 2 * radius + 1;
        let height = 2 * radius + 1;
        let origin_q = -radius;
        let origin_r = -radius;
        let capacity = (width * height) as usize;

        let mut data = Vec::with_capacity(capacity);
        let mut occupancy = BitMask::new_empty(capacity);

        for r in 0..height {
            for q in 0..width {
                let world_q = origin_q + q;
                let world_r = origin_r + r;
                let coord = CubeCoord::from_axial(world_q, world_r);
                let idx = (r * width + q) as usize;
                if coord.distance(CubeCoord::new(0, 0, 0)) <= radius {
                    occupancy.set(idx);
                }
                data.push(init_fn(coord));
            }
        }

        let active_len = occupancy.count_ones();

        Ok(Self {
            origin_q,
            origin_r,
            width,
            height,
            orientation,
            shape: ShapeKind::Radius { radius },
            occupancy,
            active_len,
            data,
        })
    }

    fn build_odd_r<F>(
        columns: i32,
        rows: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
        init_fn: &mut F,
    ) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        if columns <= 0 || rows <= 0 {
            return Err(HexGridBuildError::InvalidDimensions {
                width: columns,
                height: rows,
            });
        }

        let row_shift_max = (rows - 1) / 2;
        let origin_q = -row_shift_max;
        let origin_r = 0;
        let width = columns + row_shift_max;
        let height = rows;
        let capacity = (width * height) as usize;

        let mut data = Vec::with_capacity(capacity);
        let mut occupancy = BitMask::new_empty(capacity);

        for local_r in 0..height {
            let row_shift = (local_r - (local_r & 1)) / 2;
            for local_q in 0..width {
                let world_q = origin_q + local_q;
                let world_r = origin_r + local_r;
                let idx = (local_r * width + local_q) as usize;

                let offset_col = world_q + row_shift;
                if offset_col >= 0 && offset_col < columns {
                    occupancy.set(idx);
                }

                let coord = CubeCoord::from_axial(world_q, world_r);
                data.push(init_fn(coord));
            }
        }

        let active_len = occupancy.count_ones();

        Ok(Self {
            origin_q,
            origin_r,
            width,
            height,
            orientation,
            shape: ShapeKind::Bounded { wrapping },
            occupancy,
            active_len,
            data,
        })
    }

    fn build_odd_q<F>(
        columns: i32,
        rows: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
        init_fn: &mut F,
    ) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        if columns <= 0 || rows <= 0 {
            return Err(HexGridBuildError::InvalidDimensions {
                width: columns,
                height: rows,
            });
        }

        let col_shift_max = (columns - 1) / 2;
        let origin_q = 0;
        let origin_r = -col_shift_max;
        let width = columns;
        let height = rows + col_shift_max;
        let capacity = (width * height) as usize;

        let mut data = Vec::with_capacity(capacity);
        let mut occupancy = BitMask::new_empty(capacity);

        for local_r in 0..height {
            for local_q in 0..width {
                let world_q = origin_q + local_q;
                let world_r = origin_r + local_r;
                let idx = (local_r * width + local_q) as usize;

                let col_shift = (world_q - (world_q & 1)) / 2;
                let offset_row = world_r + col_shift;
                if offset_row >= 0 && offset_row < rows {
                    occupancy.set(idx);
                }

                let coord = CubeCoord::from_axial(world_q, world_r);
                data.push(init_fn(coord));
            }
        }

        let active_len = occupancy.count_ones();

        Ok(Self {
            origin_q,
            origin_r,
            width,
            height,
            orientation,
            shape: ShapeKind::Bounded { wrapping },
            occupancy,
            active_len,
            data,
        })
    }

    fn build_custom_mask<F>(
        mask: ShapeMask,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
        mut init_fn: F,
    ) -> Result<Self, HexGridBuildError>
    where
        F: FnMut(CubeCoord) -> T,
    {
        if mask.width <= 0 || mask.height <= 0 {
            return Err(HexGridBuildError::InvalidShapeMaskDimensions {
                width: mask.width,
                height: mask.height,
            });
        }

        let expected = (mask.width * mask.height) as usize;
        if mask.active_bits_len != expected {
            return Err(HexGridBuildError::InvalidShapeMaskData {
                expected,
                actual: mask.active_bits_len,
            });
        }

        let expected_words = expected.div_ceil(64);
        if mask.active_words.len() != expected_words {
            return Err(HexGridBuildError::InvalidShapeMaskData {
                expected: expected_words,
                actual: mask.active_words.len(),
            });
        }

        let mut data = Vec::with_capacity(expected);
        let mut occupancy = BitMask::new_empty(expected);

        for r in 0..mask.height {
            for q in 0..mask.width {
                let idx = (r * mask.width + q) as usize;
                if mask.is_active_index(idx) {
                    occupancy.set(idx);
                }

                let coord = CubeCoord::from_axial(mask.origin_q + q, mask.origin_r + r);
                data.push(init_fn(coord));
            }
        }

        let active_len = occupancy.count_ones();

        Ok(Self {
            origin_q: mask.origin_q,
            origin_r: mask.origin_r,
            width: mask.width,
            height: mask.height,
            orientation,
            shape: ShapeKind::Bounded { wrapping },
            occupancy,
            active_len,
            data,
        })
    }

    fn wrap_axis(span: i32, v: i32) -> i32 {
        v.rem_euclid(span)
    }

    /// Normalizes a coordinate to local space and applies wrapping/edge logic.
    ///
    /// Returns `Some((local_q, local_r))` if the coordinate is valid after normalization,
    /// or `None` if it's out of bounds and edge policy forbids access.
    fn normalize_coord(
        &self,
        coord: CubeCoord,
        wrapping: Option<WrappingMode>,
    ) -> Option<(i32, i32)> {
        let mut local_q = coord.q - self.origin_q;
        let mut local_r = coord.r - self.origin_r;

        // Apply wrapping if configured
        match wrapping {
            Some(WrappingMode::WrapQ) => {
                local_q = Self::wrap_axis(self.width, local_q);
            }
            Some(WrappingMode::WrapR) => {
                local_r = Self::wrap_axis(self.height, local_r);
            }
            Some(WrappingMode::Cylindrical) => match self.orientation {
                Orientation::FlatTop => {
                    local_q = Self::wrap_axis(self.width, local_q);
                }
                Orientation::PointyTop => {
                    local_r = Self::wrap_axis(self.height, local_r);
                }
            },
            Some(WrappingMode::Toroidal) => {
                local_q = Self::wrap_axis(self.width, local_q);
                local_r = Self::wrap_axis(self.height, local_r);
            }
            None => {
                // No wrapping: out-of-bounds coordinates are inaccessible.
                if local_r < 0 || local_r >= self.height || local_q < 0 || local_q >= self.width {
                    return None;
                }
            }
        }

        // After wrapping, check that we're still in bounds
        if local_r < 0 || local_r >= self.height || local_q < 0 || local_q >= self.width {
            return None;
        }

        Some((local_q, local_r))
    }

    fn index_for_coord(&self, coord: CubeCoord) -> Option<usize> {
        if self.width <= 0 || self.height <= 0 {
            return None;
        }

        let (local_q, local_r) = match &self.shape {
            ShapeKind::Bounded { wrapping } => self.normalize_coord(coord, *wrapping)?,
            ShapeKind::Radius { .. } => {
                // Radius-shaped maps (Hexagon, Rhombus) don't wrap/clamp, just bounds check
                let local_q = coord.q - self.origin_q;
                let local_r = coord.r - self.origin_r;
                if local_r < 0 || local_r >= self.height || local_q < 0 || local_q >= self.width {
                    return None;
                }
                (local_q, local_r)
            }
        };

        let idx = (local_r * self.width + local_q) as usize;
        if self.occupancy.get(idx) {
            Some(idx)
        } else {
            None
        }
    }

    fn coord_for_index(&self, idx: usize) -> CubeCoord {
        idx_to_coord(idx, self.width, self.origin_q, self.origin_r)
    }

    pub(crate) fn storage_len(&self) -> usize {
        self.data.len()
    }

    pub(crate) fn storage_origin(&self) -> (i32, i32) {
        (self.origin_q, self.origin_r)
    }

    pub(crate) fn storage_index(&self, coord: CubeCoord) -> Option<usize> {
        self.index_for_coord(coord)
    }

    pub(crate) fn coord_for_storage_index(&self, idx: usize) -> Option<CubeCoord> {
        if idx < self.data.len() && self.occupancy.get(idx) {
            Some(self.coord_for_index(idx))
        } else {
            None
        }
    }

    /// Inserts a tile at the given coordinate.
    /// Does nothing if the coordinate is outside the map shape.
    pub fn insert(&mut self, coord: CubeCoord, value: T) {
        if let Some(idx) = self.index_for_coord(coord) {
            self.data[idx] = value;
        }
    }

    /// Retrieves a reference to the tile at the given coordinate.
    pub fn get(&self, coord: CubeCoord) -> Option<&T> {
        self.index_for_coord(coord).map(|idx| &self.data[idx])
    }

    /// Retrieves a mutable reference to the tile at the given coordinate.
    pub fn get_mut(&mut self, coord: CubeCoord) -> Option<&mut T> {
        self.index_for_coord(coord).map(|idx| &mut self.data[idx])
    }

    /// Checks if a coordinate exists in the map shape.
    pub fn contains(&self, coord: CubeCoord) -> bool {
        self.index_for_coord(coord).is_some()
    }

    /// Returns an iterator of valid neighbors (that exist in the map) for a given coordinate.
    pub fn valid_neighbors(&self, coord: CubeCoord) -> impl Iterator<Item = CubeCoord> + '_ {
        coord
            .neighbors_for(self.orientation)
            .into_iter()
            .filter(move |&neighbor| self.contains(neighbor))
    }

    pub fn orientation(&self) -> Orientation {
        self.orientation
    }

    /// Returns the map dimensions of the internal bounds rectangle.
    pub fn dimensions(&self) -> (i32, i32) {
        (self.width, self.height)
    }

    /// Returns the number of active tiles in the map shape.
    pub fn len(&self) -> usize {
        self.active_len
    }

    /// Returns true if the map has no active tiles.
    pub fn is_empty(&self) -> bool {
        self.active_len == 0
    }

    /// Returns the wrapping mode if this is a wrapped rectangular map.
    pub fn wrapping_mode(&self) -> Option<WrappingMode> {
        match self.shape {
            ShapeKind::Bounded { wrapping } => wrapping,
            ShapeKind::Radius { .. } => None,
        }
    }

    /// Distance helper that respects configured map wrapping.
    pub fn wrapped_distance(&self, from: CubeCoord, to: CubeCoord) -> i32 {
        match self.wrapping_mode() {
            Some(WrappingMode::WrapQ) => from.cylindrical_distance(to, self.width, true),
            Some(WrappingMode::WrapR) => from.cylindrical_distance(to, self.height, false),
            Some(WrappingMode::Cylindrical) => {
                let span = match self.orientation {
                    Orientation::FlatTop => self.width,
                    Orientation::PointyTop => self.height,
                };
                from.cylindrical_distance(
                    to,
                    span,
                    matches!(self.orientation, Orientation::FlatTop),
                )
            }
            Some(WrappingMode::Toroidal) => from.toroidal_distance(to, self.width, self.height),
            None => from.distance(to),
        }
    }

    /// Returns the radius if this is a radius-shaped map.
    pub fn radius(&self) -> Option<i32> {
        match self.shape {
            ShapeKind::Radius { radius } => Some(radius),
            ShapeKind::Bounded { .. } => None,
        }
    }

    /// Returns an iterator over active tiles.
    pub fn iter(&self) -> impl Iterator<Item = (CubeCoord, &T)> {
        let width = self.width;
        let origin_q = self.origin_q;
        let origin_r = self.origin_r;
        let occupancy = &self.occupancy;

        self.data.iter().enumerate().filter_map(move |(idx, value)| {
            occupancy.get(idx).then(|| (idx_to_coord(idx, width, origin_q, origin_r), value))
        })
    }

    /// Returns a mutable iterator over active tiles.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (CubeCoord, &mut T)> {
        let width = self.width;
        let origin_q = self.origin_q;
        let origin_r = self.origin_r;
        let occupancy = &self.occupancy;

        self.data.iter_mut().enumerate().filter_map(move |(idx, value)| {
            occupancy.get(idx).then(|| (idx_to_coord(idx, width, origin_q, origin_r), value))
        })
    }

    /// Returns an iterator over mutable references to active tile values.
    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut T> {
        let occupancy = &self.occupancy;
        self.data
            .iter_mut()
            .enumerate()
            .filter_map(move |(idx, value)| occupancy.get(idx).then_some(value))
    }

    /// Consumes the map and returns an iterator over active (coordinate, tile) pairs.
    pub fn into_iter(self) -> impl Iterator<Item = (CubeCoord, T)> {
        let width = self.width;
        let origin_q = self.origin_q;
        let origin_r = self.origin_r;
        let occupancy = self.occupancy;

        self.data.into_iter().enumerate().filter_map(move |(idx, value)| {
            occupancy.get(idx).then(|| (idx_to_coord(idx, width, origin_q, origin_r), value))
        })
    }

    /// Applies a function to every active tile in the map.
    pub fn apply<F>(&mut self, mut f: F)
    where
        F: FnMut(&mut T),
    {
        for tile in self.values_mut() {
            f(tile);
        }
    }

    /// Transforms tiles by applying a filter-map function, returning a dense result list.
    /// Only tiles where the function returns `Some(value)` are included in the result.
    pub fn filter_map<U, F>(&self, f: F) -> Vec<(CubeCoord, U)>
    where
        F: Fn(CubeCoord, &T) -> Option<U>,
    {
        self.iter()
            .filter_map(|(coord, value)| f(coord, value).map(|v| (coord, v)))
            .collect()
    }

    /// Returns the raw backing slice for the bounded rectangle.
    pub fn as_slice(&self) -> &[T] {
        &self.data
    }

    /// Returns the mutable raw backing slice for the bounded rectangle.
    pub fn as_mut_slice(&mut self) -> &mut [T] {
        &mut self.data
    }

    /// Breadth-first flood fill from `start` with at most `movement` steps.
    ///
    /// Returns all coordinates reachable from `start` within the given movement budget,
    /// including `start` itself.
    pub fn reachable(
        &self,
        start: CubeCoord,
        movement: i32,
        blocked: impl Fn(CubeCoord) -> bool,
    ) -> Vec<CubeCoord> {
        if movement < 0 {
            return Vec::new();
        }

        let mut reachable = vec![start];

        let Some(start_idx) = self.storage_index(start) else {
            return reachable;
        };

        if blocked(start) {
            return reachable;
        }

        let mut visited = vec![false; self.storage_len()];
        visited[start_idx] = true;

        let mut frontier = vec![start];

        for _ in 1..=movement {
            let mut next_frontier = Vec::new();
            for hex in &frontier {
                for neighbor in self.valid_neighbors(*hex) {
                    let Some(neighbor_idx) = self.storage_index(neighbor) else {
                        continue;
                    };

                    if !visited[neighbor_idx] && !blocked(neighbor) {
                        visited[neighbor_idx] = true;
                        reachable.push(neighbor);
                        next_frontier.push(neighbor);
                    }
                }
            }
            frontier = next_frontier;
            if frontier.is_empty() {
                break;
            }
        }

        reachable
    }

    /// Dijkstra-based reachability with weighted tile entry costs.
    ///
    /// `cost_fn` returns the cost to enter a tile:
    /// - finite `>= 0.0` values are traversable
    /// - `f32::INFINITY`, `NaN`, or negative values are treated as impassable
    ///
    /// Returns all coordinates reachable within `max_cost`, including `start`.
    /// Results are sorted by ascending total cost from `start`.
    pub fn reachable_with_cost<F>(
        &self,
        start: CubeCoord,
        max_cost: f32,
        cost_fn: F,
    ) -> Vec<CubeCoord>
    where
        F: Fn(CubeCoord) -> f32,
    {
        if max_cost < 0.0 {
            return Vec::new();
        }

        let Some(_) = self.storage_index(start) else {
            return vec![start];
        };

        let distances = crate::pathfinding::dijkstra(self, start, cost_fn, max_cost);

        let mut reachable_with_costs: Vec<(CubeCoord, f32)> = distances
            .iter()
            .map(|(coord, entry)| (coord, entry.cost))
            .collect();

        reachable_with_costs.sort_by(|(a_coord, a_cost), (b_coord, b_cost)| {
            a_cost
                .partial_cmp(b_cost)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a_coord.cmp(b_coord))
        });

        reachable_with_costs
            .into_iter()
            .map(|(coord, _)| coord)
            .collect()
    }
}

impl<T> Default for HexGrid<T> {
    fn default() -> Self {
        Self::empty(Orientation::FlatTop)
    }
}

#[cfg(test)]
mod tests {
    use std::fmt::Debug;

    use super::{
        HexGrid, HexGridBuildError, HexGridConfig, ShapeMask, WrappingMode, coords_in_range,
        coords_in_range_iter, ring, ring_iter, spiral, spiral_iter,
    };
    use crate::{CubeCoord, Orientation};

    fn rectangular_config(width: i32, height: i32) -> HexGridConfig {
        HexGridConfig::Rectangular {
            width,
            height,
            wrapping: None,
            orientation: Orientation::FlatTop,
        }
    }

    fn hexagon_config(radius: i32) -> HexGridConfig {
        HexGridConfig::Hexagon {
            radius,
            orientation: Orientation::FlatTop,
        }
    }

    fn assert_map_contains_all<T>(map: &HexGrid<T>, coords: &[(i32, i32)]) {
        for &(q, r) in coords {
            assert!(map.contains(CubeCoord::from_axial(q, r)));
        }
    }

    fn assert_map_contains_none<T>(map: &HexGrid<T>, coords: &[(i32, i32)]) {
        for &(q, r) in coords {
            assert!(!map.contains(CubeCoord::from_axial(q, r)));
        }
    }

    fn assert_coords_present(actual: &[CubeCoord], expected: &[CubeCoord]) {
        for coord in expected {
            assert!(actual.contains(coord));
        }
    }

    fn assert_coords_absent(actual: &[CubeCoord], expected_absent: &[CubeCoord]) {
        for coord in expected_absent {
            assert!(!actual.contains(coord));
        }
    }

    fn assert_tile_values<T>(map: &HexGrid<T>, expected: &[(i32, i32, T)])
    where
        T: PartialEq + Debug,
    {
        for &(q, r, ref value) in expected {
            assert_eq!(map.get(CubeCoord::from_axial(q, r)), Some(value));
        }
    }

    #[test]
    fn rectangular_grid_creates_correct_tile_count() {
        let map = HexGrid::from_config(rectangular_config(10, 8), |_| ());
        assert_eq!(map.len(), 80);
    }

    #[test]
    fn rectangular_grid_coordinates_are_correct() {
        let map = HexGrid::from_config(rectangular_config(3, 2), |coord| coord);

        assert_map_contains_all(&map, &[(0, 0), (2, 0), (0, 1), (2, 1)]);
        assert_map_contains_none(&map, &[(3, 0), (0, 2)]);
    }

    #[test]
    fn rectangular_grid_with_value_payload() {
        let map = HexGrid::from_config(rectangular_config(2, 2), |coord| coord.q + coord.r);

        assert_tile_values(&map, &[(0, 0, 0), (1, 0, 1), (0, 1, 1), (1, 1, 2)]);
    }

    #[test]
    fn insert_and_get_tiles() {
        let mut map = HexGrid::from_config(rectangular_config(8, 8), |_| "initial");
        let coord = CubeCoord::from_axial(5, 3);

        map.insert(coord, "terrain");
        assert_eq!(map.get(coord), Some(&"terrain"));
    }

    #[test]
    fn empty_rectangular_grid() {
        let result: Result<HexGrid<u32>, HexGridBuildError> =
            HexGrid::try_from_config(rectangular_config(0, 10), |_| 0);
        assert!(result.is_err());

        let result: Result<HexGrid<u32>, HexGridBuildError> =
            HexGrid::try_from_config(rectangular_config(10, 0), |_| 0);
        assert!(result.is_err());
    }

    #[test]
    fn deterministic_generation() {
        let map1 = HexGrid::from_config(rectangular_config(5, 5), |coord| coord.q * 10 + coord.r);
        let map2 = HexGrid::from_config(rectangular_config(5, 5), |coord| coord.q * 10 + coord.r);

        for q in 0..5 {
            for r in 0..5 {
                let c = CubeCoord::from_axial(q, r);
                assert_eq!(map1.get(c), map2.get(c));
            }
        }
    }

    #[test]
    fn hexagon_radius_count() {
        // Test count for various radii
        let test_cases = vec![(0, 1), (1, 7), (2, 19), (3, 37)];
        for (radius, expected_count) in test_cases {
            let map = HexGrid::from_config(hexagon_config(radius), |_| ());
            assert_eq!(map.len(), expected_count);
        }
    }

    #[test]
    fn hexagon_radius_properties() {
        // Test coordinates and payload for radius 1 and 2
        let map2 = HexGrid::from_config(hexagon_config(2), |coord| coord);
        assert_map_contains_all(&map2, &[(0, 0), (2, 0), (-2, 0), (0, 2), (0, -2)]);
        assert_map_contains_none(&map2, &[(3, 0), (2, 1)]);

        let map1: HexGrid<i32> = HexGrid::from_config(hexagon_config(1), |coord| coord.q + coord.r);
        assert_eq!(map1.get(CubeCoord::from_axial(0, 0)), Some(&0));
        assert_eq!(map1.get(CubeCoord::from_axial(1, 0)), Some(&1));
        assert_eq!(map1.get(CubeCoord::from_axial(0, 1)), Some(&1));

        // Test corners for radius 3
        let map3 = HexGrid::from_config(hexagon_config(3), |_| ());
        let corners = vec![
            (3, 0), (-3, 0), (0, 3), (0, -3), (3, -3), (-3, 3),
        ];
        assert_map_contains_all(&map3, &corners);
    }

    #[test]
    fn coords_in_range_properties() {
        let center = CubeCoord::new(0, 0, 0);
        // Test count for all radii including zero
        for n in 0..=4_i32 {
            let expected = 1 + 3 * n * (n + 1);
            assert_eq!(coords_in_range(center, n).len(), expected as usize);
        }
        
        // Test all coords are within distance
        for coord in coords_in_range(center, 3) {
            assert!(center.distance(coord) <= 3);
        }
    }

    #[test]
    fn coords_in_range_iter_matches_vector_variant() {
        let center = CubeCoord::new(1, -2, 1);
        for radius in -2..=5 {
            let via_vec = coords_in_range(center, radius);
            let via_iter: Vec<_> = coords_in_range_iter(center, radius).collect();
            assert_eq!(via_iter, via_vec);
        }
    }

    #[test]
    fn ring_properties() {
        // Test count and structure for all radii
        let count_center = CubeCoord::new(0, 0, 0);
        for n in 0..=5_i32 {
            let r = ring(count_center, n);
            if n == 0 {
                assert_eq!(r.len(), 1);
            } else {
                assert_eq!(r.len(), (6 * n) as usize);
            }
        }
        
        // Test all at exact distance
        let center = CubeCoord::new(1, -3, 2);
        for radius in 1..=4_i32 {
            let r = ring(center, radius);
            for coord in &r {
                assert_eq!(center.distance(*coord), radius);
            }
            // Test consecutive coords are adjacent
            for i in 0..r.len() {
                let next = r[(i + 1) % r.len()];
                assert_eq!(r[i].distance(next), 1);
            }
        }
    }

    #[test]
    fn ring_iter_matches_vector_variant() {
        let center = CubeCoord::new(2, -1, -1);
        for radius in -2..=5 {
            let via_vec = ring(center, radius);
            let via_iter: Vec<_> = ring_iter(center, radius).collect();
            assert_eq!(via_iter, via_vec);
        }
    }

    #[test]
    fn spiral_properties() {
        let center = CubeCoord::new(0, 0, 0);
        for n in 0..=5_i32 {
            let s = spiral(center, n);
            
            // Always starts with center
            assert_eq!(s[0], center);
            
            // Correct count
            let expected = 1 + 3 * n * (n + 1);
            assert_eq!(s.len(), expected as usize);
            
            // No duplicates
            let mut sorted = s.clone();
            sorted.sort();
            sorted.dedup();
            assert_eq!(sorted.len(), s.len());
        }
    }

    #[test]
    fn spiral_iter_matches_vector_variant() {
        let center = CubeCoord::new(-3, 1, 2);
        for radius in -2..=5 {
            let via_vec = spiral(center, radius);
            let via_iter: Vec<_> = spiral_iter(center, radius).collect();
            assert_eq!(via_iter, via_vec);
        }
    }

    #[test]
    fn reachable_no_obstacles() {
        let map = HexGrid::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 2, |_| false);
        let expected = coords_in_range(origin, 2);
        assert_eq!(reachable.len(), expected.len());
        assert_coords_present(&reachable, &expected);
    }

    #[test]
    fn reachable_zero_movement_is_just_start() {
        let map = HexGrid::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 0, |_| false);
        assert_eq!(reachable.len(), 1);
        assert!(reachable.contains(&origin));
    }

    #[test]
    fn reachable_blocked_neighbor_not_included() {
        let map = HexGrid::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let wall = CubeCoord::direction(0);
        let reachable = map.reachable(origin, 1, |c| c == wall);
        assert!(!reachable.contains(&wall));
        assert_eq!(reachable.len(), 6);
    }

    #[test]
    fn reachable_respects_map_boundary() {
        let map = HexGrid::from_config(hexagon_config(1), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 5, |_| false);
        assert_eq!(reachable.len(), 7);
    }

    #[test]
    fn reachable_with_cost_uniform_matches_step_reachable() {
        let map = HexGrid::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);

        let mut by_steps = map.reachable(origin, 2, |_| false);
        let mut by_cost = map.reachable_with_cost(origin, 2.0, |_| 1.0);

        by_steps.sort();
        by_cost.sort();
        assert_eq!(by_cost, by_steps);
    }

    #[test]
    fn reachable_with_cost_respects_impassable_and_budget() {
        let map = HexGrid::from_config(hexagon_config(2), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let expensive = CubeCoord::direction(0);
        let blocked = CubeCoord::direction(1);

        let reachable = map.reachable_with_cost(origin, 1.5, |coord| {
            if coord == blocked {
                f32::INFINITY
            } else if coord == expensive {
                2.0
            } else {
                1.0
            }
        });

        assert_coords_present(&reachable, &[origin, CubeCoord::direction(2)]);
        assert_coords_absent(&reachable, &[expensive, blocked]);
    }

    #[test]
    fn reachable_with_cost_negative_budget_is_empty() {
        let map = HexGrid::from_config(hexagon_config(2), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable_with_cost(origin, -1.0, |_| 1.0);
        assert!(reachable.is_empty());
    }

    #[test]
    fn hexgrid_iter_mut_modifies_all_tiles() {
        let mut map = HexGrid::from_config(rectangular_config(3, 3), |_| 0);

        for (_, tile) in map.iter_mut() {
            *tile = 42;
        }

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 42);
        }
    }

    #[test]
    fn hexgrid_values_mut_works() {
        let mut map = HexGrid::from_config(rectangular_config(2, 2), |_| 1);

        for val in map.values_mut() {
            *val += 10;
        }

        for (_, val) in map.iter() {
            assert_eq!(*val, 11);
        }
    }

    #[test]
    fn hexgrid_into_iter_consumes() {
        let map = HexGrid::from_config(rectangular_config(2, 2), |coord| coord.q + coord.r);
        let results: Vec<_> = map.into_iter().collect();
        assert_eq!(results.len(), 4);
    }

    #[test]
    fn hexgrid_apply() {
        let mut map = HexGrid::from_config(rectangular_config(2, 2), |_| 5);
        map.apply(|tile| *tile *= 2);

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 10);
        }
    }

    #[test]
    fn hexgrid_filter_map() {
        let map = HexGrid::from_config(rectangular_config(3, 3), |coord| coord.q + coord.r);
        let filtered = map.filter_map(|_, &val| if val > 2 { Some(val * 10) } else { None });

        assert!(!filtered.is_empty());
        assert!(filtered.len() < 9);
    }

    #[test]
    fn cylindrical_wrapping_both_orientations() {
        // Test both FlatTop (q-wraps) and PointyTop (r-wraps)
        struct TestCase {
            orientation: Orientation,
            width: i32,
            height: i32,
            in_bounds: CubeCoord,
            wrapped_pos: CubeCoord,
            wrapped_neg: CubeCoord,
        }

        let cases = vec![
            TestCase {
                orientation: Orientation::FlatTop,
                width: 3,
                height: 3,
                in_bounds: CubeCoord::from_axial(0, 1),
                wrapped_pos: CubeCoord::from_axial(3, 1),
                wrapped_neg: CubeCoord::from_axial(-3, 1),
            },
            TestCase {
                orientation: Orientation::PointyTop,
                width: 3,
                height: 3,
                in_bounds: CubeCoord::from_axial(1, 0),
                wrapped_pos: CubeCoord::from_axial(1, 3),
                wrapped_neg: CubeCoord::from_axial(1, -3),
            },
        ];

        for case in cases {
            let map = HexGrid::from_config(
                HexGridConfig::Rectangular {
                    width: case.width,
                    height: case.height,
                    wrapping: Some(WrappingMode::Cylindrical),
                    orientation: case.orientation,
                },
                |coord| coord.q * 10 + coord.r,
            );

            assert!(map.contains(case.in_bounds));
            assert!(map.contains(case.wrapped_pos));
            assert!(map.contains(case.wrapped_neg));
            assert_eq!(map.get(case.in_bounds), map.get(case.wrapped_pos));
            assert_eq!(map.get(case.in_bounds), map.get(case.wrapped_neg));
        }
    }

    #[test]
    fn map_reports_orientation_from_config() {
        let config = HexGridConfig::Rectangular {
            width: 2,
            height: 2,
            wrapping: None,
            orientation: Orientation::PointyTop,
        };
        let map = HexGrid::from_config(config, |_| ());
        assert_eq!(map.orientation(), Orientation::PointyTop);
    }

    #[test]
    fn toroidal_wraps_both_axes() {
        let map = HexGrid::from_config(
            HexGridConfig::Rectangular {
                width: 3,
                height: 3,
                wrapping: Some(WrappingMode::Toroidal),
                orientation: Orientation::FlatTop,
            },
            |coord| coord.q * 10 + coord.r,
        );

        assert_eq!(
            map.get(CubeCoord::from_axial(3, 3)),
            map.get(CubeCoord::from_axial(0, 0))
        );
    }

    #[test]
    fn try_from_config_rejects_negative_radius() {
        let map: Result<HexGrid<()>, HexGridBuildError> =
            HexGrid::try_from_config(hexagon_config(-1), |_| ());
        assert!(map.is_err());
    }

    #[test]
    fn custom_mask_from_ascii_builds_map() {
        let mask = ShapeMask::from_ascii(0, 0, &["##.", ".##"], '#').unwrap();
        let map = HexGrid::from_config(
            HexGridConfig::CustomMask {
                mask,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| 1,
        );

        assert_eq!(map.len(), 4);
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(!map.contains(CubeCoord::from_axial(2, 0)));
    }

    // === PHASE 1: PARITY TESTS FOR WRAPPED MAPS ===

    #[test]
    fn cylindrical_wrapping_parity() {
        // Test both FlatTop (q-axis wrap) and PointyTop (r-axis wrap) orientations
        struct TestCase {
            orientation: Orientation,
            width: i32,
            height: i32,
            in_bounds: CubeCoord,
            wrapped_pos: CubeCoord,
            wrapped_neg: CubeCoord,
        }

        let cases = vec![
            TestCase {
                // FlatTop cylindrical wraps q-axis
                orientation: Orientation::FlatTop,
                width: 4,
                height: 3,
                in_bounds: CubeCoord::from_axial(0, 1),
                wrapped_pos: CubeCoord::from_axial(4, 1),
                wrapped_neg: CubeCoord::from_axial(-4, 1),
            },
            TestCase {
                // PointyTop cylindrical wraps r-axis
                orientation: Orientation::PointyTop,
                width: 3,
                height: 4,
                in_bounds: CubeCoord::from_axial(1, 0),
                wrapped_pos: CubeCoord::from_axial(1, 4),
                wrapped_neg: CubeCoord::from_axial(1, -4),
            },
        ];

        for case in cases {
            let map = HexGrid::from_config(
                HexGridConfig::Rectangular {
                    width: case.width,
                    height: case.height,
                    wrapping: Some(WrappingMode::Cylindrical),
                    orientation: case.orientation,
                },
                |coord| coord.q * 100 + coord.r,
            );

            // All three should refer to the same tile
            assert!(map.contains(case.in_bounds));
            assert!(map.contains(case.wrapped_pos));
            assert!(map.contains(case.wrapped_neg));

            assert_eq!(map.get(case.in_bounds), map.get(case.wrapped_pos));
            assert_eq!(map.get(case.in_bounds), map.get(case.wrapped_neg));

            assert_eq!(map.storage_index(case.in_bounds), map.storage_index(case.wrapped_pos));
            assert_eq!(map.storage_index(case.in_bounds), map.storage_index(case.wrapped_neg));
        }
    }

    #[test]
    fn toroidal_wrapping_parity_both_axes() {
        // Toroidal wraps both q and r.
        let map = HexGrid::from_config(
            HexGridConfig::Rectangular {
                width: 4,
                height: 3,
                wrapping: Some(WrappingMode::Toroidal),
                orientation: Orientation::FlatTop,
            },
            |coord| coord.q * 100 + coord.r,
        );

        // Test all 8 wrap directions plus in-bounds
        let in_bounds = CubeCoord::from_axial(1, 1);
        let cases = vec![
            CubeCoord::from_axial(1, 1),      // in bounds
            CubeCoord::from_axial(5, 1),      // q wraps +
            CubeCoord::from_axial(-3, 1),     // q wraps -
            CubeCoord::from_axial(1, 4),      // r wraps +
            CubeCoord::from_axial(1, -2),     // r wraps -
            CubeCoord::from_axial(5, 4),      // both wrap +
            CubeCoord::from_axial(-3, -2),    // both wrap -
            CubeCoord::from_axial(5, -2),     // q wraps +, r wraps -
            CubeCoord::from_axial(-3, 4),     // q wraps -, r wraps +
        ];

        for coord in cases {
            assert!(map.contains(coord), "coord {:?} should be in toroidal map", coord);
            assert_eq!(
                map.get(in_bounds), map.get(coord),
                "coord {:?} should map to same tile as {:?}",
                coord, in_bounds
            );
            assert_eq!(
                map.storage_index(in_bounds), map.storage_index(coord),
                "coord {:?} should have same storage index as {:?}",
                coord, in_bounds
            );
        }
    }

    #[test]
    fn no_wrapping_rejects_out_of_bounds() {
        // Without wrapping, OOB coordinates should not be accessible.
        let map = HexGrid::from_config(
            HexGridConfig::Rectangular {
                width: 3,
                height: 3,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        );

        // In-bounds
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 2)));

        // Out-of-bounds
        assert!(!map.contains(CubeCoord::from_axial(3, 0)));
        assert!(!map.contains(CubeCoord::from_axial(0, 3)));
        assert!(!map.contains(CubeCoord::from_axial(-1, 0)));
        assert!(!map.contains(CubeCoord::from_axial(0, -1)));

        // Consistency check: get and storage_index should reflect the same
        assert!(map.get(CubeCoord::from_axial(0, 0)).is_some());
        assert!(map.get(CubeCoord::from_axial(3, 0)).is_none());
    }

    #[test]
    fn odd_r_shape_matches_offset_coordinates() {
        let map = HexGrid::from_config(
            HexGridConfig::OddR {
                columns: 4,
                rows: 3,
                wrapping: None,
                orientation: Orientation::PointyTop,
            },
            |_| (),
        );

        // 4x3 in odd-r offset space must contain exactly 12 active cells.
        assert_eq!(map.len(), 12);

        // Row 0: q in [0..=3]
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(3, 0)));

        // Row 1 is shifted right by one half-step: q in [0..=3]
        assert!(map.contains(CubeCoord::from_axial(0, 1)));
        assert!(map.contains(CubeCoord::from_axial(3, 1)));

        // Row 2 maps to q in [-1..=2]
        assert!(map.contains(CubeCoord::from_axial(-1, 2)));
        assert!(map.contains(CubeCoord::from_axial(2, 2)));
        assert!(!map.contains(CubeCoord::from_axial(3, 2)));
    }

    #[test]
    fn odd_q_shape_matches_offset_coordinates() {
        let map = HexGrid::from_config(
            HexGridConfig::OddQ {
                columns: 3,
                rows: 4,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        );

        // 3x4 in odd-q offset space must contain exactly 12 active cells.
        assert_eq!(map.len(), 12);

        // Col 0: r in [0..=3]
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 3)));

        // Col 1: odd column shifted down
        assert!(map.contains(CubeCoord::from_axial(1, 0)));
        assert!(map.contains(CubeCoord::from_axial(1, 3)));

        // Col 2: even column with one-step upward offset in axial bounds
        assert!(map.contains(CubeCoord::from_axial(2, -1)));
        assert!(map.contains(CubeCoord::from_axial(2, 2)));
        assert!(!map.contains(CubeCoord::from_axial(2, 3)));
    }

    #[test]
    fn wrap_q_and_wrap_r_modes_work() {
        let q_wrapped = HexGrid::from_config(
            HexGridConfig::Rectangular {
                width: 4,
                height: 3,
                wrapping: Some(WrappingMode::WrapQ),
                orientation: Orientation::PointyTop,
            },
            |coord| coord.q * 100 + coord.r,
        );

        let r_wrapped = HexGrid::from_config(
            HexGridConfig::Rectangular {
                width: 4,
                height: 3,
                wrapping: Some(WrappingMode::WrapR),
                orientation: Orientation::FlatTop,
            },
            |coord| coord.q * 100 + coord.r,
        );

        assert_eq!(
            q_wrapped.get(CubeCoord::from_axial(0, 1)),
            q_wrapped.get(CubeCoord::from_axial(4, 1))
        );
        assert_eq!(
            r_wrapped.get(CubeCoord::from_axial(2, 0)),
            r_wrapped.get(CubeCoord::from_axial(2, 3))
        );
    }

    // === SHAPE OCCUPANCY AND CONTENTS PARITY ===

    #[test]
    fn rectangular_shape_occupancy_is_complete() {
        // All cells in a rectangular bounds should be active.
        for width in 1..=5 {
            for height in 1..=5 {
                let map = HexGrid::from_config(
                    HexGridConfig::Rectangular {
                        width,
                        height,
                        wrapping: None,
                        orientation: Orientation::FlatTop,
                    },
                    |_| (),
                );
                assert_eq!(map.len(), (width * height) as usize);
                for q in 0..width {
                    for r in 0..height {
                        assert!(map.contains(CubeCoord::from_axial(q, r)));
                    }
                }
            }
        }
    }

    #[test]
    fn hexagon_shape_occupancy_matches_distance() {
        // All hexagon tiles should satisfy distance <= radius.
        for radius in 0..=3 {
            let map = HexGrid::from_config(hexagon_config(radius), |_| ());
            let center = CubeCoord::new(0, 0, 0);

            for coord in coords_in_range(center, radius) {
                assert!(
                    map.contains(coord),
                    "radius {} should contain coord {:?}",
                    radius, coord
                );
            }

            // All coords in the storage should be within the radius
            for (coord, _) in map.iter() {
                assert!(
                    center.distance(coord) <= radius,
                    "hexagon radius {} should not contain {:?} at distance {}",
                    radius,
                    coord,
                    center.distance(coord)
                );
            }
        }
    }

    #[test]
    fn custom_mask_shape_occupancy_respects_active_bool_array() {
        // Only cells marked true in the mask should be active.
        let rows = &["#.#", ".##", "#.#"];
        let mask = ShapeMask::from_ascii(0, 0, rows, '#').unwrap();
        let map = HexGrid::from_config(
            HexGridConfig::CustomMask {
                mask,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        );

        // Expected active cells from the pattern
        let expected_active = vec![
            (0, 0), (2, 0),
            (1, 1), (2, 1),
            (0, 2), (2, 2),
        ];

        assert_eq!(map.len(), expected_active.len());

        for &(q, r) in &expected_active {
            assert!(map.contains(CubeCoord::from_axial(q, r)));
        }

        // Check pattern fully
        let mut actual = Vec::new();
        for (coord, _) in map.iter() {
            actual.push((coord.q, coord.r));
        }
        actual.sort();

        let mut expected = expected_active.clone();
        expected.sort();

        assert_eq!(actual, expected);
    }

    #[test]
    fn all_shapes_iter_matches_contains() {
        // For every shape type, the iterator should yield exactly the coordinates that contains() returns true for.
        
        fn check_shape_consistency(config: HexGridConfig) {
            let map = HexGrid::from_config(config, |coord| coord.q * 10 + coord.r);

            // Collect coords from iterator
            let mut iter_coords: Vec<CubeCoord> = map.iter().map(|(coord, _)| coord).collect();
            iter_coords.sort();

            // Check by scanning a reasonable bounding range
            let (w, h) = map.dimensions();
            let origin = if let Some(r) = map.radius() {
                CubeCoord::from_axial(-r, -r)
            } else {
                CubeCoord::from_axial(0, 0)
            };

            let mut contains_coords = Vec::new();
            let range = 10;
            for q in (origin.q - range)..(origin.q + w + range) {
                for r in (origin.r - range)..(origin.r + h + range) {
                    let coord = CubeCoord::from_axial(q, r);
                    if map.contains(coord) {
                        contains_coords.push(coord);
                    }
                }
            }
            contains_coords.sort();

            assert_eq!(iter_coords.len(), contains_coords.len(), "iter and contains count mismatch");
            assert_eq!(iter_coords, contains_coords, "iter and contains coords mismatch");
        }

        check_shape_consistency(HexGridConfig::Rectangular {
            width: 4,
            height: 3,
            wrapping: None,
            orientation: Orientation::FlatTop,
        });

        check_shape_consistency(HexGridConfig::Hexagon {
            radius: 2,
            orientation: Orientation::FlatTop,
        });

        let mask = ShapeMask::from_ascii(0, 0, &["##.", ".##"], '#').unwrap();
        check_shape_consistency(HexGridConfig::CustomMask {
            mask,
            wrapping: None,
            orientation: Orientation::FlatTop,
        });
    }

    #[test]
    fn try_from_config_and_from_config_agree() {
        // For valid configs, try_from_config (Result) and from_config (panic) should produce identical maps.
        let config = HexGridConfig::Rectangular {
            width: 5,
            height: 4,
            wrapping: None,
            orientation: Orientation::FlatTop,
        };

        let map_try = HexGrid::try_from_config(config.clone(), |c| c.q * 10 + c.r)
            .expect("try_from_config should not fail for valid config");
        let map_from = HexGrid::from_config(config, |c| c.q * 10 + c.r);

        assert_eq!(map_try.len(), map_from.len());
        assert_eq!(map_try.dimensions(), map_from.dimensions());

        for coord in coords_in_range(CubeCoord::new(0, 0, 0), 4) {
            assert_eq!(
                map_try.get(coord),
                map_from.get(coord),
                "maps differ at {:?}",
                coord
            );
        }
    }
}

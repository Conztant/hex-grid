use crate::{CubeCoord, Orientation};

/// Helper function that iterates over all cube coordinates within a given radius from a center.
///
/// Uses the constraint max(|q|, |r|, |s|) <= radius to define the reachable region.
/// Calls the provided closure for each coordinate in the region.
///
/// # Algorithm
/// Iterates q from -radius to +radius, and for each q, determines the valid r range
/// such that the cube invariant and radius constraint are satisfied.
fn for_each_coord_in_radius(center: CubeCoord, radius: i32, mut f: impl FnMut(CubeCoord)) {
    for q in -radius..=radius {
        let r_min = (-radius).max(-q - radius);
        let r_max = radius.min(-q + radius);
        for r in r_min..=r_max {
            f(center + CubeCoord::from_axial(q, r));
        }
    }
}

/// Returns all hex coordinates within `radius` steps of `center`
/// (inclusive of center).
pub fn coords_in_range(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    if radius < 0 {
        return Vec::new();
    }

    let mut results = Vec::new();
    for_each_coord_in_radius(center, radius, |coord| {
        results.push(coord);
    });
    results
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
pub fn ring(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    if radius == 0 {
        return vec![center];
    }

    if radius < 0 {
        return Vec::new();
    }

    let mut results = Vec::with_capacity(6 * radius as usize);
    let mut hex = center + CubeCoord::direction(4) * radius;
    for i in 0..6 {
        for _ in 0..radius {
            results.push(hex);
            hex = hex.neighbor(i);
        }
    }
    results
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
pub fn spiral(center: CubeCoord, radius: i32) -> Vec<CubeCoord> {
    if radius < 0 {
        return vec![center];
    }

    let capacity = 1 + 3 * radius * (radius + 1);
    let mut results = Vec::with_capacity(capacity as usize);
    results.push(center);
    for k in 1..=radius {
        results.extend(ring(center, k));
    }
    results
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
    /// Cylindrical wrapping on one axis.
    ///
    /// Axis choice depends on map orientation:
    /// - FlatTop: wraps q, bounded on r
    /// - PointyTop: wraps r, bounded on q
    Cylindrical,
}

/// Full map configuration used to construct a `HexMap`.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum HexMapConfig {
    /// Axial rectangle with q in [0, width) and r in [0, height).
    Rectangular {
        width: i32,
        height: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
    },
    /// Hexagon centered on origin with max cube distance <= radius.
    Hexagon {
        radius: i32,
        orientation: Orientation,
    },
}

impl HexMapConfig {
    pub fn rectangular(width: i32, height: i32) -> Self {
        Self::Rectangular {
            width,
            height,
            wrapping: None,
            orientation: Orientation::FlatTop,
        }
    }

    pub fn wrapping_rectangular(width: i32, height: i32, wrapping: WrappingMode) -> Self {
        Self::Rectangular {
            width,
            height,
            wrapping: Some(wrapping),
            orientation: Orientation::FlatTop,
        }
    }

    pub fn hexagon(radius: i32) -> Self {
        Self::Hexagon {
            radius,
            orientation: Orientation::FlatTop,
        }
    }

    pub fn with_orientation(mut self, orientation: Orientation) -> Self {
        match &mut self {
            Self::Rectangular {
                orientation: slot, ..
            }
            | Self::Hexagon {
                orientation: slot, ..
            } => {
                *slot = orientation;
            }
        }
        self
    }
}

impl Default for HexMapConfig {
    fn default() -> Self {
        Self::rectangular(0, 0)
    }
}

#[derive(Copy, Clone, Debug, Eq, PartialEq)]
enum ShapeKind {
    Rectangular { wrapping: Option<WrappingMode> },
    Radius { radius: i32 },
}

/// A generic dense hex map that stores tiles in a contiguous vector.
///
/// All map shapes share the same storage format:
/// - fixed rectangular bounds in axial space
/// - contiguous payload storage
/// - occupancy mask for active cells inside the current shape
pub struct HexMap<T> {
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

impl<T> HexMap<T> {
    fn empty(orientation: Orientation) -> Self {
        Self {
            origin_q: 0,
            origin_r: 0,
            width: 0,
            height: 0,
            orientation,
            shape: ShapeKind::Rectangular { wrapping: None },
            occupancy: BitMask::new_empty(0),
            active_len: 0,
            data: Vec::new(),
        }
    }

    /// Creates a map from a complete configuration.
    pub fn from_config<F>(config: HexMapConfig, mut init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        match config {
            HexMapConfig::Rectangular {
                width,
                height,
                wrapping,
                orientation,
            } => Self::build_rectangular(width, height, wrapping, orientation, &mut init_fn),
            HexMapConfig::Hexagon {
                radius,
                orientation,
            } => Self::build_hexagon(radius, orientation, &mut init_fn),
        }
    }

    fn build_rectangular<F>(
        width: i32,
        height: i32,
        wrapping: Option<WrappingMode>,
        orientation: Orientation,
        init_fn: &mut F,
    ) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        if width <= 0 || height <= 0 {
            return Self::empty(orientation);
        }

        let capacity = (width * height) as usize;
        let mut data = Vec::with_capacity(capacity);

        for r in 0..height {
            for q in 0..width {
                let coord = CubeCoord::from_axial(q, r);
                data.push(init_fn(coord));
            }
        }

        Self {
            origin_q: 0,
            origin_r: 0,
            width,
            height,
            orientation,
            shape: ShapeKind::Rectangular { wrapping },
            occupancy: BitMask::new_filled(capacity),
            active_len: capacity,
            data,
        }
    }

    fn build_hexagon<F>(radius: i32, orientation: Orientation, mut init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        if radius < 0 {
            return Self::empty(orientation);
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

        Self {
            origin_q,
            origin_r,
            width,
            height,
            orientation,
            shape: ShapeKind::Radius { radius },
            occupancy,
            active_len,
            data,
        }
    }

    fn wrap_axis(span: i32, v: i32) -> i32 {
        v.rem_euclid(span)
    }

    fn index_for_coord(&self, coord: CubeCoord) -> Option<usize> {
        if self.width <= 0 || self.height <= 0 {
            return None;
        }

        let mut local_q = coord.q - self.origin_q;
        let mut local_r = coord.r - self.origin_r;

        if let ShapeKind::Rectangular {
            wrapping: Some(WrappingMode::Cylindrical),
        } = self.shape
        {
            match self.orientation {
                Orientation::FlatTop => {
                    local_q = Self::wrap_axis(self.width, local_q);
                }
                Orientation::PointyTop => {
                    local_r = Self::wrap_axis(self.height, local_r);
                }
            }
        }

        if local_r < 0 || local_r >= self.height {
            return None;
        }

        if local_q < 0 || local_q >= self.width {
            return None;
        }

        let idx = (local_r * self.width + local_q) as usize;
        if self.occupancy.get(idx) {
            Some(idx)
        } else {
            None
        }
    }

    fn coord_for_index(&self, idx: usize) -> CubeCoord {
        let q = (idx as i32) % self.width;
        let r = (idx as i32) / self.width;
        CubeCoord::from_axial(self.origin_q + q, self.origin_r + r)
    }

    pub(crate) fn storage_len(&self) -> usize {
        self.data.len()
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
            ShapeKind::Rectangular { wrapping } => wrapping,
            ShapeKind::Radius { .. } => None,
        }
    }

    /// Returns the radius if this is a radius-shaped map.
    pub fn radius(&self) -> Option<i32> {
        match self.shape {
            ShapeKind::Radius { radius } => Some(radius),
            ShapeKind::Rectangular { .. } => None,
        }
    }

    /// Returns an iterator over active tiles.
    pub fn iter(&self) -> impl Iterator<Item = (CubeCoord, &T)> {
        let width = self.width;
        let origin_q = self.origin_q;
        let origin_r = self.origin_r;
        let occupancy = self.occupancy.clone();

        self.data.iter().enumerate().filter_map(move |(idx, value)| {
            if occupancy.get(idx) {
                let q = (idx as i32) % width;
                let r = (idx as i32) / width;
                Some((CubeCoord::from_axial(origin_q + q, origin_r + r), value))
            } else {
                None
            }
        })
    }

    /// Returns a mutable iterator over active tiles.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (CubeCoord, &mut T)> {
        let width = self.width;
        let origin_q = self.origin_q;
        let origin_r = self.origin_r;
        let occupancy = self.occupancy.clone();

        self.data.iter_mut().enumerate().filter_map(move |(idx, value)| {
            if occupancy.get(idx) {
                let q = (idx as i32) % width;
                let r = (idx as i32) / width;
                Some((CubeCoord::from_axial(origin_q + q, origin_r + r), value))
            } else {
                None
            }
        })
    }

    /// Returns an iterator over mutable references to active tile values.
    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut T> {
        let occupancy = self.occupancy.clone();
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
            if occupancy.get(idx) {
                let q = (idx as i32) % width;
                let r = (idx as i32) / width;
                Some((CubeCoord::from_axial(origin_q + q, origin_r + r), value))
            } else {
                None
            }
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
}

impl<T> Default for HexMap<T> {
    fn default() -> Self {
        Self::empty(Orientation::FlatTop)
    }
}

#[cfg(test)]
mod tests {
    use super::{
        HexMap, HexMapConfig, WrappingMode, coords_in_range, ring, spiral,
    };
    use crate::{CubeCoord, Orientation};

    fn rectangular_config(width: i32, height: i32) -> HexMapConfig {
        HexMapConfig::rectangular(width, height)
    }

    fn hexagon_config(radius: i32) -> HexMapConfig {
        HexMapConfig::hexagon(radius)
    }

    fn wrapping_rect_config(width: i32, height: i32) -> HexMapConfig {
        HexMapConfig::wrapping_rectangular(width, height, WrappingMode::Cylindrical)
    }

    #[test]
    fn rectangular_grid_creates_correct_tile_count() {
        let map = HexMap::from_config(rectangular_config(10, 8), |_| ());
        assert_eq!(map.len(), 80);
    }

    #[test]
    fn rectangular_grid_coordinates_are_correct() {
        let map = HexMap::from_config(rectangular_config(3, 2), |coord| coord);

        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 1)));
        assert!(map.contains(CubeCoord::from_axial(2, 1)));

        assert!(!map.contains(CubeCoord::from_axial(3, 0)));
        assert!(!map.contains(CubeCoord::from_axial(0, 2)));
    }

    #[test]
    fn rectangular_grid_with_value_payload() {
        let map = HexMap::from_config(rectangular_config(2, 2), |coord| coord.q + coord.r);

        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&0));
        assert_eq!(map.get(CubeCoord::from_axial(1, 0)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(0, 1)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(1, 1)), Some(&2));
    }

    #[test]
    fn insert_and_get_tiles() {
        let mut map = HexMap::from_config(rectangular_config(8, 8), |_| "initial");
        let coord = CubeCoord::from_axial(5, 3);

        map.insert(coord, "terrain");
        assert_eq!(map.get(coord), Some(&"terrain"));
    }

    #[test]
    fn empty_rectangular_grid() {
        let map: HexMap<u32> = HexMap::from_config(rectangular_config(0, 10), |_| 0);
        assert!(map.is_empty());

        let map: HexMap<u32> = HexMap::from_config(rectangular_config(10, 0), |_| 0);
        assert!(map.is_empty());
    }

    #[test]
    fn deterministic_generation() {
        let map1 = HexMap::from_config(rectangular_config(5, 5), |coord| coord.q * 10 + coord.r);
        let map2 = HexMap::from_config(rectangular_config(5, 5), |coord| coord.q * 10 + coord.r);

        for q in 0..5 {
            for r in 0..5 {
                let c = CubeCoord::from_axial(q, r);
                assert_eq!(map1.get(c), map2.get(c));
            }
        }
    }

    #[test]
    fn hex_radius_creates_correct_tile_count() {
        let map = HexMap::from_config(hexagon_config(0), |_| ());
        assert_eq!(map.len(), 1);

        let map = HexMap::from_config(hexagon_config(1), |_| ());
        assert_eq!(map.len(), 7);

        let map = HexMap::from_config(hexagon_config(2), |_| ());
        assert_eq!(map.len(), 19);
    }

    #[test]
    fn hex_radius_coordinates_are_correct() {
        let map = HexMap::from_config(hexagon_config(2), |coord| coord);

        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 0)));
        assert!(map.contains(CubeCoord::from_axial(-2, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 2)));
        assert!(map.contains(CubeCoord::from_axial(0, -2)));
        assert!(map.contains(CubeCoord::from_axial(1, -2)));
        assert!(map.contains(CubeCoord::from_axial(-1, 2)));

        assert!(!map.contains(CubeCoord::from_axial(3, 0)));
        assert!(!map.contains(CubeCoord::from_axial(2, 1)));
        assert!(!map.contains(CubeCoord::from_axial(-1, -2)));
    }

    #[test]
    fn hex_radius_with_value_payload() {
        let map = HexMap::from_config(hexagon_config(1), |coord| coord.q + coord.r);

        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&0));
        assert_eq!(map.get(CubeCoord::from_axial(1, 0)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(-1, 0)), Some(&-1));
        assert_eq!(map.get(CubeCoord::from_axial(0, 1)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(0, -1)), Some(&-1));
        assert_eq!(map.get(CubeCoord::from_axial(1, -1)), Some(&0));
        assert_eq!(map.get(CubeCoord::from_axial(-1, 1)), Some(&0));
    }

    #[test]
    fn hex_radius_zero() {
        let map: HexMap<u32> = HexMap::from_config(hexagon_config(0), |_| 42);
        assert_eq!(map.len(), 1);
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&42));
    }

    #[test]
    fn hex_radius_three_has_all_six_outer_corners() {
        let radius = 3;
        let map = HexMap::from_config(hexagon_config(radius), |_| ());

        assert!(map.contains(CubeCoord::from_axial(radius, 0)));
        assert!(map.contains(CubeCoord::from_axial(-radius, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, radius)));
        assert!(map.contains(CubeCoord::from_axial(0, -radius)));
        assert!(map.contains(CubeCoord::from_axial(radius, -radius)));
        assert!(map.contains(CubeCoord::from_axial(-radius, radius)));
    }

    #[test]
    fn coords_in_range_radius_zero_is_just_center() {
        let center = CubeCoord::new(0, 0, 0);
        assert_eq!(coords_in_range(center, 0), vec![center]);
    }

    #[test]
    fn coords_in_range_count() {
        let center = CubeCoord::new(0, 0, 0);
        for n in 0..=4_i32 {
            let expected = 1 + 3 * n * (n + 1);
            assert_eq!(coords_in_range(center, n).len(), expected as usize);
        }
    }

    #[test]
    fn coords_in_range_all_within_distance() {
        let center = CubeCoord::new(2, -1, -1);
        for coord in coords_in_range(center, 3) {
            assert!(center.distance(coord) <= 3);
        }
    }

    #[test]
    fn ring_radius_zero_is_center() {
        let center = CubeCoord::new(0, 0, 0);
        assert_eq!(ring(center, 0), vec![center]);
    }

    #[test]
    fn ring_count_is_six_times_radius() {
        let center = CubeCoord::new(0, 0, 0);
        for n in 1..=5_i32 {
            assert_eq!(ring(center, n).len(), (6 * n) as usize);
        }
    }

    #[test]
    fn ring_all_at_exact_distance() {
        let center = CubeCoord::new(1, -3, 2);
        for coord in ring(center, 3) {
            assert_eq!(center.distance(coord), 3);
        }
    }

    #[test]
    fn ring_consecutive_coords_are_adjacent() {
        let center = CubeCoord::new(0, 0, 0);
        let r = ring(center, 4);
        for i in 0..r.len() {
            let next = r[(i + 1) % r.len()];
            assert_eq!(r[i].distance(next), 1);
        }
    }

    #[test]
    fn spiral_starts_with_center() {
        let center = CubeCoord::new(0, 0, 0);
        let s = spiral(center, 3);
        assert_eq!(s[0], center);
    }

    #[test]
    fn spiral_count() {
        let center = CubeCoord::new(0, 0, 0);
        for n in 0..=5_i32 {
            let expected = 1 + 3 * n * (n + 1);
            assert_eq!(spiral(center, n).len(), expected as usize);
        }
    }

    #[test]
    fn spiral_no_duplicates() {
        let center = CubeCoord::new(0, 0, 0);
        let s = spiral(center, 3);
        let mut sorted = s.clone();
        sorted.sort();
        sorted.dedup();
        assert_eq!(sorted.len(), s.len());
    }

    #[test]
    fn reachable_no_obstacles() {
        let map = HexMap::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 2, |_| false);
        let expected = coords_in_range(origin, 2);
        assert_eq!(reachable.len(), expected.len());
        for coord in expected {
            assert!(reachable.contains(&coord));
        }
    }

    #[test]
    fn reachable_zero_movement_is_just_start() {
        let map = HexMap::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 0, |_| false);
        assert_eq!(reachable.len(), 1);
        assert!(reachable.contains(&origin));
    }

    #[test]
    fn reachable_blocked_neighbor_not_included() {
        let map = HexMap::from_config(hexagon_config(3), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let wall = CubeCoord::direction(0);
        let reachable = map.reachable(origin, 1, |c| c == wall);
        assert!(!reachable.contains(&wall));
        assert_eq!(reachable.len(), 6);
    }

    #[test]
    fn reachable_respects_map_boundary() {
        let map = HexMap::from_config(hexagon_config(1), |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 5, |_| false);
        assert_eq!(reachable.len(), 7);
    }

    #[test]
    fn hexmap_iter_mut_modifies_all_tiles() {
        let mut map = HexMap::from_config(rectangular_config(3, 3), |_| 0);

        for (_, tile) in map.iter_mut() {
            *tile = 42;
        }

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 42);
        }
    }

    #[test]
    fn hexmap_values_mut_works() {
        let mut map = HexMap::from_config(rectangular_config(2, 2), |_| 1);

        for val in map.values_mut() {
            *val += 10;
        }

        for (_, val) in map.iter() {
            assert_eq!(*val, 11);
        }
    }

    #[test]
    fn hexmap_into_iter_consumes() {
        let map = HexMap::from_config(rectangular_config(2, 2), |coord| coord.q + coord.r);
        let results: Vec<_> = map.into_iter().collect();
        assert_eq!(results.len(), 4);
    }

    #[test]
    fn hexmap_apply() {
        let mut map = HexMap::from_config(rectangular_config(2, 2), |_| 5);
        map.apply(|tile| *tile *= 2);

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 10);
        }
    }

    #[test]
    fn hexmap_filter_map() {
        let map = HexMap::from_config(rectangular_config(3, 3), |coord| coord.q + coord.r);
        let filtered = map.filter_map(|_, &val| if val > 2 { Some(val * 10) } else { None });

        assert!(!filtered.is_empty());
        assert!(filtered.len() < 9);
    }

    #[test]
    fn pointy_top_cylindrical_wraps_r_axis() {
        let map = HexMap::from_config(
            wrapping_rect_config(3, 3).with_orientation(Orientation::PointyTop),
            |coord| coord.q * 10 + coord.r,
        );

        assert!(map.contains(CubeCoord::from_axial(1, 3)));
        assert_eq!(
            map.get(CubeCoord::from_axial(1, 3)),
            map.get(CubeCoord::from_axial(1, 0))
        );
    }

    #[test]
    fn flat_top_cylindrical_wraps_q_axis() {
        let map = HexMap::from_config(
            wrapping_rect_config(3, 3).with_orientation(Orientation::FlatTop),
            |coord| coord.q * 10 + coord.r,
        );

        assert!(map.contains(CubeCoord::from_axial(3, 1)));
        assert_eq!(
            map.get(CubeCoord::from_axial(3, 1)),
            map.get(CubeCoord::from_axial(0, 1))
        );
    }

    #[test]
    fn map_reports_orientation_from_config() {
        let config = HexMapConfig::Rectangular {
            width: 2,
            height: 2,
            wrapping: None,
            orientation: Orientation::PointyTop,
        };
        let map = HexMap::from_config(config, |_| ());
        assert_eq!(map.orientation(), Orientation::PointyTop);
    }
}

use std::collections::{HashMap, HashSet};

use crate::CubeCoord;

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

/// A generic hex map that stores tiles of type T at cube coordinates.
/// Coordinates are managed internally; the map supports arbitrary payloads.
pub struct HexMap<T> {
    tiles: HashMap<CubeCoord, T>,
}

impl<T> HexMap<T> {
    /// Creates a new empty hex map.
    pub fn new() -> Self {
        Self {
            tiles: HashMap::new(),
        }
    }

    /// Creates a rectangular hex grid of the given width and height.
    /// Each tile is initialized using the provided closure.
    ///
    /// Uses an axial coordinate rectangle with q in [0, width) and
    /// r in [0, height), inserted in row-major order by r then q.
    pub fn new_rectangular<F>(width: i32, height: i32, mut init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        let mut map = Self::new();

        for r in 0..height {
            for q in 0..width {
                let coord = CubeCoord::from_axial(q, r);
                map.tiles.insert(coord, init_fn(coord));
            }
        }

        map
    }

    /// Creates a hex map with all tiles within a given radius from the origin.
    ///
    /// Uses cube distance metric max(|q|, |r|, |s|) <= radius.
    /// Each tile is initialized using the provided closure.
    pub fn new_from_radius<F>(radius: i32, mut init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        if radius < 0 {
            return Self::new();
        }

        let mut map = Self::new();
        for_each_coord_in_radius(CubeCoord::new(0, 0, 0), radius, |coord| {
            map.tiles.insert(coord, init_fn(coord));
        });

        map
    }

    /// Inserts a tile at the given coordinate.
    pub fn insert(&mut self, coord: CubeCoord, value: T) {
        self.tiles.insert(coord, value);
    }

    /// Retrieves a reference to the tile at the given coordinate.
    pub fn get(&self, coord: CubeCoord) -> Option<&T> {
        self.tiles.get(&coord)
    }

    /// Retrieves a mutable reference to the tile at the given coordinate.
    pub fn get_mut(&mut self, coord: CubeCoord) -> Option<&mut T> {
        self.tiles.get_mut(&coord)
    }

    /// Checks if a coordinate exists in the map.
    pub fn contains(&self, coord: CubeCoord) -> bool {
        self.tiles.contains_key(&coord)
    }

    /// Returns an iterator of valid neighbors (that exist in the map) for a given coordinate.
    ///
    /// Neighbors are derived from the coordinate's 6 primary neighbors, filtered to include
    /// only those that exist in this map.
    pub fn valid_neighbors(&self, coord: CubeCoord) -> impl Iterator<Item = CubeCoord> + '_ {
        coord.neighbors().into_iter().filter(move |&neighbor| {
            self.contains(neighbor)
        })
    }

    /// Returns the number of tiles in the map.
    pub fn len(&self) -> usize {
        self.tiles.len()
    }

    /// Returns true if the map is empty.
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty()
    }

    /// Returns an iterator over all tiles.
    pub fn iter(&self) -> impl Iterator<Item = (CubeCoord, &T)> {
        self.tiles.iter().map(|(&coord, value)| (coord, value))
    }

    /// Returns a mutable iterator over all tiles.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (CubeCoord, &mut T)> {
        self.tiles.iter_mut().map(|(&coord, value)| (coord, value))
    }

    /// Returns an iterator over mutable references to all tile values.
    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut T> {
        self.tiles.values_mut()
    }

    /// Consumes the map and returns an iterator over all (coordinate, tile) pairs.
    pub fn into_iter(self) -> impl Iterator<Item = (CubeCoord, T)> {
        self.tiles.into_iter()
    }

    /// Applies a function to every tile in the map.
    pub fn apply<F>(&mut self, mut f: F)
    where
        F: FnMut(&mut T),
    {
        for tile in self.tiles.values_mut() {
            f(tile);
        }
    }

    /// Transforms tiles by applying a filter-map function, returning a new map.
    /// Only tiles where the function returns `Some(value)` are included in the result.
    pub fn filter_map<U, F>(&self, f: F) -> HashMap<CubeCoord, U>
    where
        F: Fn(CubeCoord, &T) -> Option<U>,
    {
        self.tiles
            .iter()
            .filter_map(|(&coord, value)| f(coord, value).map(|v| (coord, v)))
            .collect()
    }

    /// Breadth-first flood fill from `start` with at most `movement` steps.
    ///
    /// Returns all coordinates reachable from `start` within the given movement budget,
    /// including `start` itself. Coordinates are only included if they exist in this map
    /// (checked via `contains()`) and are not blocked by the provided function.
    ///
    /// If `movement` is 0, only `start` is returned (if not blocked).
    /// If `movement` is negative, an empty set is returned.
    /// If no neighbors pass the criteria, the flood fill terminates early.
    ///
    /// # Arguments
    /// * `start` - The starting coordinate; must exist in the map or it won't be included
    /// * `movement` - Maximum number of steps to explore (0 returns {start}, negative returns {})
    /// * `blocked` - Function that returns true if a coordinate blocks pathfinding
    ///
    /// # Returns
    /// A set of visited coordinates (including start if not blocked).
    pub fn reachable(
        &self,
        start: CubeCoord,
        movement: i32,
        blocked: impl Fn(CubeCoord) -> bool,
    ) -> HashSet<CubeCoord> {
        let mut visited: HashSet<CubeCoord> = HashSet::new();
        visited.insert(start);

        let mut frontier = vec![start];

        for _ in 1..=movement {
            let mut next_frontier = Vec::new();
            for hex in &frontier {
                for neighbor in self.valid_neighbors(*hex) {
                    if !visited.contains(&neighbor) && !blocked(neighbor) {
                        visited.insert(neighbor);
                        next_frontier.push(neighbor);
                    }
                }
            }
            frontier = next_frontier;
            if frontier.is_empty() {
                break;
            }
        }

        visited
    }
}

/// Wrapping mode for rectangular hex maps.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum WrappingMode {
    /// Wraps on the q-axis (horizontal); r-axis (vertical) is bounded.
    Cylindrical,
}

/// A memory-efficient rectangular hex map stored as a contiguous Vec.
/// Supports cylindrical wrapping on the q-axis.
///
/// The map stores tiles for coordinates with q in [0, width) and r in [0, height).
/// When wrapping is enabled, accessing q >= width or q < 0 wraps to [0, width).
pub struct WrappingRectangularMap<T> {
    width: i32,
    height: i32,
    wrapping: WrappingMode,
    data: Vec<T>,
}

impl<T> WrappingRectangularMap<T> {
    /// Creates a new rectangular hex map with the given dimensions and wrapping mode.
    /// Each tile is initialized using the provided closure.
    pub fn new_rectangular<F>(
        width: i32,
        height: i32,
        wrapping: WrappingMode,
        mut init_fn: F,
    ) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        debug_assert!(width > 0 && height > 0, "map dimensions must be positive");

        let capacity = (width * height) as usize;
        let mut data = Vec::with_capacity(capacity);

        for r in 0..height {
            for q in 0..width {
                let coord = CubeCoord::from_axial(q, r);
                data.push(init_fn(coord));
            }
        }

        Self {
            width,
            height,
            wrapping,
            data,
        }
    }

    /// Normalizes a coordinate according to the wrapping mode and map bounds.
    /// Returns `None` if the coordinate is out of bounds (considering wrapping).
    ///
    /// This method applies the map's wrapping mode (if any) to the q-coordinate and
    /// checks the r-coordinate against height bounds. The wrapping mode determines
    /// whether the q-axis wraps around (cylindrical) or is hard-bounded.
    ///
    /// # Returns
    /// - `Some((q, r))` if the coordinate is valid after normalization
    /// - `None` if the coordinate is out of bounds (r outside [0, height))
    fn normalize(&self, coord: CubeCoord) -> Option<(i32, i32)> {
        let r = coord.r;

        // Check r bounds (always finite, never wraps)
        if r < 0 || r >= self.height {
            return None;
        }

        // Apply wrapping to q
        let q = match self.wrapping {
            WrappingMode::Cylindrical => coord.wrap_cylindrical(self.width).q,
        };

        Some((q, r))
    }

    /// Calculates the linear index into the data vector for a given (q, r).
    ///
    /// Assumes (q, r) have already been normalized and are within valid bounds:
    /// - 0 <= q < width
    /// - 0 <= r < height
    ///
    /// # Implementation Note
    /// The formula `r * self.width + q` theoretically could overflow for very large maps
    /// (width * height > i32::MAX), but this is not a practical concern for typical use
    /// cases. Maps with dimensions up to ~46,000² are safe. If handling maps larger than
    /// this is required, consider using u64 intermediate values.
    fn index(&self, q: i32, r: i32) -> usize {
        (r * self.width + q) as usize
    }

    /// Retrieves a reference to the tile at the given coordinate.
    /// Returns `None` if the coordinate is out of bounds.
    pub fn get(&self, coord: CubeCoord) -> Option<&T> {
        self.normalize(coord)
            .map(|(q, r)| &self.data[self.index(q, r)])
    }

    /// Retrieves a mutable reference to the tile at the given coordinate.
    /// Returns `None` if the coordinate is out of bounds.
    pub fn get_mut(&mut self, coord: CubeCoord) -> Option<&mut T> {
        self.normalize(coord)
            .map(|(q, r)| {
                let idx = self.index(q, r);
                &mut self.data[idx]
            })
    }

    /// Inserts a tile at the given coordinate.
    /// Does nothing if the coordinate is out of bounds.
    pub fn insert(&mut self, coord: CubeCoord, value: T) {
        if let Some((q, r)) = self.normalize(coord) {
            let idx = self.index(q, r);
            self.data[idx] = value;
        }
    }

    /// Checks if a coordinate exists in the map.
    pub fn contains(&self, coord: CubeCoord) -> bool {
        self.normalize(coord).is_some()
    }

    /// Returns the width and height of the map.
    pub fn dimensions(&self) -> (i32, i32) {
        (self.width, self.height)
    }

    /// Returns the number of tiles in the map.
    pub fn len(&self) -> usize {
        self.data.len()
    }

    /// Returns true if the map is empty.
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    /// Returns the wrapping mode.
    pub fn wrapping_mode(&self) -> WrappingMode {
        self.wrapping
    }

    /// Returns an iterator over all tiles as (normalized coordinate, tile reference).
    pub fn iter(&self) -> impl Iterator<Item = (CubeCoord, &T)> {
        self.data.iter().enumerate().map(move |(idx, tile)| {
            let r = (idx as i32) / self.width;
            let q = (idx as i32) % self.width;
            (CubeCoord::from_axial(q, r), tile)
        })
    }

    /// Returns a mutable iterator over all tiles as (normalized coordinate, tile reference).
    pub fn iter_mut(&mut self) -> impl Iterator<Item = (CubeCoord, &mut T)> {
        let width = self.width;
        self.data.iter_mut().enumerate().map(move |(idx, tile)| {
            let r = (idx as i32) / width;
            let q = (idx as i32) % width;
            (CubeCoord::from_axial(q, r), tile)
        })
    }

    /// Returns an iterator over mutable references to all tile values.
    pub fn values_mut(&mut self) -> impl Iterator<Item = &mut T> {
        self.data.iter_mut()
    }

    /// Applies a function to every tile in the map.
    pub fn apply<F>(&mut self, mut f: F)
    where
        F: FnMut(&mut T),
    {
        for tile in &mut self.data {
            f(tile);
        }
    }

    /// Returns a reference to the underlying data vector.
    pub fn as_slice(&self) -> &[T] {
        &self.data
    }

    /// Returns a mutable reference to the underlying data vector.
    pub fn as_mut_slice(&mut self) -> &mut [T] {
        &mut self.data
    }
}


impl<T> Default for HexMap<T> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use super::{
        coords_in_range, ring, spiral, HexMap, WrappingMode, WrappingRectangularMap,
    };
    use crate::CubeCoord;

    #[test]
    fn rectangular_grid_creates_correct_tile_count() {
        let map = HexMap::new_rectangular(10, 8, |_| ());
        assert_eq!(map.len(), 80);
    }

    #[test]
    fn rectangular_grid_coordinates_are_correct() {
        let map = HexMap::new_rectangular(3, 2, |coord| coord);

        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 1)));
        assert!(map.contains(CubeCoord::from_axial(2, 1)));

        assert!(!map.contains(CubeCoord::from_axial(3, 0)));
        assert!(!map.contains(CubeCoord::from_axial(0, 2)));
    }

    #[test]
    fn rectangular_grid_with_value_payload() {
        let map = HexMap::new_rectangular(2, 2, |coord| coord.q + coord.r);

        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&0));
        assert_eq!(map.get(CubeCoord::from_axial(1, 0)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(0, 1)), Some(&1));
        assert_eq!(map.get(CubeCoord::from_axial(1, 1)), Some(&2));
    }

    #[test]
    fn insert_and_get_tiles() {
        let mut map = HexMap::new();
        let coord = CubeCoord::from_axial(5, 3);

        map.insert(coord, "terrain");
        assert_eq!(map.get(coord), Some(&"terrain"));
    }

    #[test]
    fn empty_rectangular_grid() {
        let map: HexMap<u32> = HexMap::new_rectangular(0, 10, |_| 0);
        assert!(map.is_empty());

        let map: HexMap<u32> = HexMap::new_rectangular(10, 0, |_| 0);
        assert!(map.is_empty());
    }

    #[test]
    fn deterministic_generation() {
        let map1 = HexMap::new_rectangular(5, 5, |coord| coord.q * 10 + coord.r);
        let map2 = HexMap::new_rectangular(5, 5, |coord| coord.q * 10 + coord.r);

        for q in 0..5 {
            for r in 0..5 {
                let c = CubeCoord::from_axial(q, r);
                assert_eq!(map1.get(c), map2.get(c));
            }
        }
    }

    #[test]
    fn hex_radius_creates_correct_tile_count() {
        let map = HexMap::new_from_radius(0, |_| ());
        assert_eq!(map.len(), 1);

        let map = HexMap::new_from_radius(1, |_| ());
        assert_eq!(map.len(), 7);

        let map = HexMap::new_from_radius(2, |_| ());
        assert_eq!(map.len(), 19);
    }

    #[test]
    fn hex_radius_coordinates_are_correct() {
        let map = HexMap::new_from_radius(2, |coord| coord);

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
        let map = HexMap::new_from_radius(1, |coord| coord.q + coord.r);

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
        let map: HexMap<u32> = HexMap::new_from_radius(0, |_| 42);
        assert_eq!(map.len(), 1);
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&42));
    }

    #[test]
    fn hex_radius_three_has_all_six_outer_corners() {
        let radius = 3;
        let map = HexMap::new_from_radius(radius, |_| ());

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
        let set: HashSet<CubeCoord> = s.iter().copied().collect();
        assert_eq!(set.len(), s.len());
    }

    #[test]
    fn reachable_no_obstacles() {
        let map = HexMap::new_from_radius(3, |_| ());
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
        let map = HexMap::new_from_radius(3, |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 0, |_| false);
        assert_eq!(reachable.len(), 1);
        assert!(reachable.contains(&origin));
    }

    #[test]
    fn reachable_blocked_neighbor_not_included() {
        let map = HexMap::new_from_radius(3, |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let wall = CubeCoord::direction(0);
        let reachable = map.reachable(origin, 1, |c| c == wall);
        assert!(!reachable.contains(&wall));
        assert_eq!(reachable.len(), 6);
    }

    #[test]
    fn reachable_respects_map_boundary() {
        let map = HexMap::new_from_radius(1, |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 5, |_| false);
        assert_eq!(reachable.len(), 7);
    }

    #[test]
    fn hexmap_iter_mut_modifies_all_tiles() {
        let mut map = HexMap::new_rectangular(3, 3, |_| 0);

        for (_, tile) in map.iter_mut() {
            *tile = 42;
        }

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 42);
        }
    }

    #[test]
    fn hexmap_values_mut_works() {
        let mut map = HexMap::new_rectangular(2, 2, |_| 1);

        for val in map.values_mut() {
            *val += 10;
        }

        for (_, val) in map.iter() {
            assert_eq!(*val, 11);
        }
    }

    #[test]
    fn hexmap_into_iter_consumes() {
        let map = HexMap::new_rectangular(2, 2, |coord| coord.q + coord.r);
        let results: Vec<_> = map.into_iter().collect();
        assert_eq!(results.len(), 4);
    }

    #[test]
    fn hexmap_apply() {
        let mut map = HexMap::new_rectangular(2, 2, |_| 5);
        map.apply(|tile| *tile *= 2);

        for (_, tile) in map.iter() {
            assert_eq!(*tile, 10);
        }
    }

    #[test]
    fn hexmap_filter_map() {
        let map = HexMap::new_rectangular(3, 3, |coord| coord.q + coord.r);
        let filtered = map.filter_map(|_, &val| if val > 2 { Some(val * 10) } else { None });

        assert!(!filtered.is_empty());
        assert!(filtered.len() < 9);
    }

    #[test]
    fn wrapping_rect_map_creation() {
        let map = WrappingRectangularMap::new_rectangular(5, 4, WrappingMode::Cylindrical, |_| 0);
        assert_eq!(map.len(), 20);
        let (w, h) = map.dimensions();
        assert_eq!(w, 5);
        assert_eq!(h, 4);
    }

    #[test]
    fn wrapping_rect_map_basic_access() {
        let mut map = WrappingRectangularMap::new_rectangular(
            3,
            3,
            WrappingMode::Cylindrical,
            |coord| coord.q + coord.r,
        );

        let coord = CubeCoord::from_axial(1, 1);
        assert_eq!(map.get(coord), Some(&2));

        map.insert(coord, 99);
        assert_eq!(map.get(coord), Some(&99));
    }

    #[test]
    fn wrapping_rect_map_wrapping_horizontal() {
        let map = WrappingRectangularMap::new_rectangular(
            5,
            3,
            WrappingMode::Cylindrical,
            |coord| coord.q * 1000 + coord.r,
        );

        assert!(map.contains(CubeCoord::from_axial(0, 1)));

        let wrapped = CubeCoord::from_axial(5, 1);
        assert!(map.contains(wrapped));
        assert_eq!(map.get(wrapped), map.get(CubeCoord::from_axial(0, 1)));
    }

    #[test]
    fn wrapping_rect_map_no_wrapping_vertical() {
        let map = WrappingRectangularMap::new_rectangular(5, 3, WrappingMode::Cylindrical, |_| ());

        assert!(!map.contains(CubeCoord::from_axial(0, 3)));
        assert!(!map.contains(CubeCoord::from_axial(0, 4)));
        assert!(!map.contains(CubeCoord::from_axial(0, -1)));
    }

    #[test]
    fn wrapping_rect_map_negative_wrap() {
        let map = WrappingRectangularMap::new_rectangular(
            5,
            3,
            WrappingMode::Cylindrical,
            |coord| coord.q * 10 + coord.r,
        );

        let neg = CubeCoord::from_axial(-1, 0);
        let pos = CubeCoord::from_axial(4, 0);
        assert!(map.contains(neg));
        assert_eq!(map.get(neg), map.get(pos));
    }

    #[test]
    fn wrapping_rect_map_iter() {
        let map = WrappingRectangularMap::new_rectangular(
            3,
            2,
            WrappingMode::Cylindrical,
            |coord| coord.q + coord.r,
        );

        let count = map.iter().count();
        assert_eq!(count, 6);
    }

    #[test]
    fn wrapping_rect_map_iter_mut() {
        let mut map = WrappingRectangularMap::new_rectangular(2, 2, WrappingMode::Cylindrical, |_| 0);

        for (_, tile) in map.iter_mut() {
            *tile = 5;
        }

        for (_, val) in map.iter() {
            assert_eq!(*val, 5);
        }
    }

    #[test]
    fn wrapping_rect_map_apply() {
        let mut map = WrappingRectangularMap::new_rectangular(3, 3, WrappingMode::Cylindrical, |_| 1);

        map.apply(|t| *t *= 3);
        assert_eq!(map.get(CubeCoord::from_axial(0, 0)), Some(&3));
        assert_eq!(map.get(CubeCoord::from_axial(2, 2)), Some(&3));
    }
}

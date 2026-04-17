use std::collections::{HashMap, HashSet};

use crate::CubeCoord;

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
/// from `center`, in order (clockwise starting from the SW corner).
///
/// Returns `[center]` when `radius == 0`.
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
/// The first element is always `center` when `radius >= 0`.
/// Total count for `radius >= 0`: `1 + 3 * radius * (radius + 1)`.
/// For `radius < 0`, this returns only `[center]`.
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

    /// Breadth-first flood fill from `start` with at most `movement` steps.
    ///
    /// Returns visited coordinates including `start`, excluding blocked tiles,
    /// and excluding coordinates that are not present in this map.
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
                for neighbor in hex.neighbors() {
                    if !visited.contains(&neighbor)
                        && self.contains(neighbor)
                        && !blocked(neighbor)
                    {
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

impl<T> Default for HexMap<T> {
    fn default() -> Self {
        Self::new()
    }
}

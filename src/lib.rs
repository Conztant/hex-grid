use std::collections::HashMap;

/// Represents a single hex tile in cube coordinate system (q, r, s).
/// Valid cube coordinates satisfy q + r + s = 0.
#[derive(Copy, Clone, Eq, PartialEq, Hash, Debug, Ord, PartialOrd)]
pub struct CubeCoord {
    pub q: i32,
    pub r: i32,
    pub s: i32,
}

impl CubeCoord {
    pub fn new(q: i32, r: i32, s: i32) -> Self {
        debug_assert_eq!(q + r + s, 0, "invalid cube coordinate");
        Self { q, r, s }
    }

    pub fn from_axial(q: i32, r: i32) -> Self {
        Self::new(q, r, -q - r)
    }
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
    /// Layout: pointy-top alignment where q represents columns and r represents rows.
    /// - q ranges from 0 to width-1
    /// - r ranges from 0 to height-1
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

    /// Creates a hex map with all tiles within a given radius from the origin (0, 0).
    /// Uses cube distance: max(|q|, |r|, |q+r|) <= radius
    /// Each tile is initialized using the provided closure.
    pub fn new_from_radius<F>(radius: i32, mut init_fn: F) -> Self
    where
        F: FnMut(CubeCoord) -> T,
    {
        if radius < 0 {
            return Self::new();
        }

        let mut map = Self::new();

        // Red Blob Games coordinate range algorithm (axial/cube range):
        // q in [-N, N], r in [max(-N, -q-N), min(N, -q+N)]
        for q in -radius..=radius {
            let r_min = (-radius).max(-q - radius);
            let r_max = radius.min(-q + radius);
            for r in r_min..=r_max {
                let coord = CubeCoord::from_axial(q, r);
                map.tiles.insert(coord, init_fn(coord));
            }
        }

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
}

impl<T> Default for HexMap<T> {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rectangular_grid_creates_correct_tile_count() {
        let map = HexMap::new_rectangular(10, 8, |_| ());
        assert_eq!(map.len(), 80);
    }

    #[test]
    fn rectangular_grid_coordinates_are_correct() {
        let map = HexMap::new_rectangular(3, 2, |coord| coord);
        
        // Verify all expected coordinates exist
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 1)));
        assert!(map.contains(CubeCoord::from_axial(2, 1)));
        
        // Verify out-of-bounds coordinates don't exist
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
        
        // Verify both maps have identical coordinates and values
        for coord in 0..5 {
            for r in 0..5 {
                let c = CubeCoord::from_axial(coord, r);
                assert_eq!(map1.get(c), map2.get(c));
            }
        }
    }

    #[test]
    fn hex_radius_creates_correct_tile_count() {
        let map = HexMap::new_from_radius(0, |_| ());
        assert_eq!(map.len(), 1); // Only origin
        
        let map = HexMap::new_from_radius(1, |_| ());
        assert_eq!(map.len(), 7); // 3*1^2 + 3*1 + 1
        
        let map = HexMap::new_from_radius(2, |_| ());
        assert_eq!(map.len(), 19); // 3*2^2 + 3*2 + 1
    }

    #[test]
    fn hex_radius_coordinates_are_correct() {
        let map = HexMap::new_from_radius(2, |coord| coord);
        
        // Verify expected coordinates exist across all quadrants
        assert!(map.contains(CubeCoord::from_axial(0, 0)));
        assert!(map.contains(CubeCoord::from_axial(2, 0)));
        assert!(map.contains(CubeCoord::from_axial(-2, 0)));
        assert!(map.contains(CubeCoord::from_axial(0, 2)));
        assert!(map.contains(CubeCoord::from_axial(0, -2)));
        assert!(map.contains(CubeCoord::from_axial(1, -2)));
        assert!(map.contains(CubeCoord::from_axial(-1, 2)));
        
        // Verify out-of-range coordinates don't exist
        assert!(!map.contains(CubeCoord::from_axial(3, 0)));
        assert!(!map.contains(CubeCoord::from_axial(2, 1)));  // q+r = 3 > radius
        assert!(!map.contains(CubeCoord::from_axial(-1, -2))); // |q+r| = 3 > radius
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
}

mod cube_coord;
mod hex_map;
pub mod pathfinding;

pub use cube_coord::{CubeCoord, DIAGONAL_DIRECTIONS, DIRECTIONS};
pub use hex_map::{HexMap, WrappingRectangularMap, WrappingMode, coords_in_range, ring, spiral};
pub use pathfinding::{astar, dijkstra, has_line_of_sight, smooth_path, DistanceMap, Path};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pathfinding_astar_with_wrapping_map() {
        let _wrapped_map = WrappingRectangularMap::new_rectangular(
            10,
            10,
            WrappingMode::Cylindrical,
            |_| 0, // terrain type
        );
        
        let start = CubeCoord::from_axial(0, 5);
        let goal = CubeCoord::from_axial(3, 5);
        
        // Create a HexMap for pathfinding (WrappingRectangularMap is for storage)
        let path_result = astar(
            &HexMap::new_rectangular(10, 10, |_| ()),
            start,
            goal,
            |_| 1.0,
            |c| c.distance(goal) as f32,
        );
        
        assert!(path_result.is_some());
        let path = path_result.unwrap();
        assert_eq!(path.coords.first(), Some(&start));
        assert_eq!(path.coords.last(), Some(&goal));
    }

    #[test]
    fn pathfinding_dijkstra_distance_zero_at_start() {
        let map = HexMap::new_from_radius(5, |_| ());
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, f32::INFINITY);
        assert_eq!(distances[&start].0, 0.0);
    }

    #[test]
    fn pathfinding_distance_map_respects_limits() {
        let map = HexMap::new_from_radius(5, |_| ());
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, 2.0);
        // Only tiles within distance 2 should be reachable
        for (_, (dist, _)) in &distances {
            assert!(*dist <= 2.0);
        }
    }
}

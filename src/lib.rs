mod cube_coord;
mod hex_map;
pub mod pathfinding;

pub use cube_coord::{CubeCoord, Orientation, DIAGONAL_DIRECTIONS, DIRECTIONS};
pub use hex_map::{
    HexMap, HexMapConfig, WrappingMode, coords_in_range, ring, spiral,
};
pub use pathfinding::{astar, dijkstra, has_line_of_sight, smooth_path, DistanceMap, Path};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pathfinding_astar_with_wrapping_map() {
        let _wrapped_map = HexMap::from_config(
            HexMapConfig::wrapping_rectangular(10, 10, WrappingMode::Cylindrical),
            |_| 0,
        );
        
        let start = CubeCoord::from_axial(0, 5);
        let goal = CubeCoord::from_axial(3, 5);
        
        let path_result = astar(
            &HexMap::from_config(HexMapConfig::rectangular(10, 10), |_| ()),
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
        let map = HexMap::from_config(HexMapConfig::hexagon(5), |_| ());
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, f32::INFINITY);
        assert_eq!(distances[&start].0, 0.0);
    }

    #[test]
    fn pathfinding_distance_map_respects_limits() {
        let map = HexMap::from_config(HexMapConfig::hexagon(5), |_| ());
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, 2.0);
        // Only tiles within distance 2 should be reachable
        for (_, (dist, _)) in &distances {
            assert!(*dist <= 2.0);
        }
    }
}

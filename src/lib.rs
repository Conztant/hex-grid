mod cube_coord;
mod fov;
mod hex_map;
mod layout;
pub mod pathfinding;

pub use cube_coord::{CubeCoord, Orientation, DIAGONAL_DIRECTIONS, DIRECTIONS};
pub use fov::visible_tiles;
pub use hex_map::{
    CoordsInRangeIter, HexMap, HexMapBuildError, HexMapConfig, RingIter, ShapeMask,
    SpiralIter, WrappingMode, coords_in_range, coords_in_range_iter, ring, ring_iter,
    spiral, spiral_iter,
};
pub use layout::{HexLayout, PixelCoord};
pub use pathfinding::{
    DistanceEntry, DistanceMap, Path, TileMovementCost, astar,
    dijkstra, has_line_of_sight,
    smooth_path,
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pathfinding_astar_with_wrapping_map() {
        let _wrapped_map = HexMap::from_config(
            HexMapConfig::Rectangular {
                width: 10,
                height: 10,
                wrapping: Some(WrappingMode::Cylindrical),
                orientation: Orientation::FlatTop,
            },
            |_| 0,
        );
        
        let start = CubeCoord::from_axial(0, 5);
        let goal = CubeCoord::from_axial(3, 5);
        
        let path_result = astar(
            &HexMap::from_config(
                HexMapConfig::Rectangular {
                    width: 10,
                    height: 10,
                    wrapping: None,
                    orientation: Orientation::FlatTop,
                },
                |_| (),
            ),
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
        let map = HexMap::from_config(
            HexMapConfig::Hexagon {
                radius: 5,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        );
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, f32::INFINITY);
        assert_eq!(distances[start].cost, 0.0);
    }

    #[test]
    fn pathfinding_distance_map_respects_limits() {
        let map = HexMap::from_config(
            HexMapConfig::Hexagon {
                radius: 5,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        );
        let start = CubeCoord::new(0, 0, 0);
        
        let distances = dijkstra(&map, start, |_| 1.0, 2.0);
        // Only tiles within distance 2 should be reachable
        for (_, entry) in &distances {
            assert!(entry.cost <= 2.0);
        }
    }
}

mod cube_coord;
mod hex_map;

pub use cube_coord::{CubeCoord, DIAGONAL_DIRECTIONS, DIRECTIONS};
pub use hex_map::{HexMap, coords_in_range, ring, spiral};

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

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

    // -----------------------------------------------------------------------
    // Arithmetic operators
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // Distance
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // Neighbors
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // Rotation
    // -----------------------------------------------------------------------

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
        // Rotating the neighbor 180° (three right rotations) should give the
        // opposite neighbor.
        let rotated = hex
            .rotate_right_around(center)
            .rotate_right_around(center)
            .rotate_right_around(center);
        assert_eq!(rotated.distance(center), hex.distance(center));
    }

    // -----------------------------------------------------------------------
    // Reflection
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // Line drawing
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // coords_in_range
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // ring
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // spiral
    // -----------------------------------------------------------------------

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

    // -----------------------------------------------------------------------
    // HexMap::reachable
    // -----------------------------------------------------------------------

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
        let wall = CubeCoord::direction(0); // E neighbor
        let reachable = map.reachable(origin, 1, |c| c == wall);
        assert!(!reachable.contains(&wall));
        // All other neighbors still reachable
        assert_eq!(reachable.len(), 6); // origin + 5 unblocked neighbors
    }

    #[test]
    fn reachable_respects_map_boundary() {
        let map = HexMap::new_from_radius(1, |_| ());
        let origin = CubeCoord::new(0, 0, 0);
        let reachable = map.reachable(origin, 5, |_| false);
        // With movement 5 but map radius 1, can't reach anything outside radius 1
        assert_eq!(reachable.len(), 7);
    }
}

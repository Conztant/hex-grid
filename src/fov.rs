use crate::{CubeCoord, HexMap, coords_in_range, has_line_of_sight};

/// Returns all tiles visible from origin up to radius using raycast LOS checks.
///
/// A tile is visible if:
/// 1. It is within the specified radius from origin
/// 2. It exists in the map
/// 3. There is a clear line-of-sight from origin to the tile
pub fn visible_tiles<T, F>(
    map: &HexMap<T>,
    origin: CubeCoord,
    radius: i32,
    blocks_vision: F,
) -> Vec<CubeCoord>
where
    F: Fn(CubeCoord) -> bool,
{
    if radius < 0 || !map.contains(origin) {
        return Vec::new();
    }

    coords_in_range(origin, radius)
        .into_iter()
        .filter(|&coord| {
            map.contains(coord) && has_line_of_sight(map, origin, coord, &blocks_vision)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EdgePolicy, HexMapConfig, Orientation};

    #[test]
    fn visible_tiles_include_origin() {
        let map = HexMap::from_config(
            HexMapConfig::Rectangular {
                width: 7,
                height: 7,
                wrapping: None,
                edge_policy: EdgePolicy::Clamp,
                orientation: Orientation::FlatTop,
            },
            |_| false,
        );

        let origin = CubeCoord::from_axial(3, 3);
        let visible = visible_tiles(&map, origin, 2, |coord| map.get(coord).copied().unwrap_or(false));
        assert!(visible.contains(&origin));
    }
}

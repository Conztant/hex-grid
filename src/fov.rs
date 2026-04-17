use crate::{CubeCoord, HexMap, coords_in_range};

/// Returns all tiles visible from origin up to radius using raycast LOS checks.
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

    let mut visible = Vec::new();
    for target in coords_in_range(origin, radius)
        .into_iter()
        .filter(|coord| map.contains(*coord))
    {
        let mut blocked = false;
        let ray = origin.linedraw(target);
        for &coord in ray.iter().skip(1).take(ray.len().saturating_sub(2)) {
            if blocks_vision(coord) {
                blocked = true;
                break;
            }
        }

        if !blocked {
            visible.push(target);
        }
    }

    visible.sort_unstable();
    visible.dedup();
    visible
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

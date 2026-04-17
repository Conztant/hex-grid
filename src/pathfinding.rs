use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet};

use crate::{CubeCoord, HexMap};

/// A path through hex coordinates with associated cost information.
#[derive(Clone, Debug)]
pub struct Path {
    /// The ordered list of coordinates along the path.
    pub coords: Vec<CubeCoord>,
    /// The cumulative cost of the path.
    pub cost: f32,
}

impl Path {
    /// Creates a new path from a list of coordinates with the given cost.
    pub fn new(coords: Vec<CubeCoord>, cost: f32) -> Self {
        Self { coords, cost }
    }

    /// Returns the length of the path (number of steps, not including start).
    pub fn len(&self) -> usize {
        self.coords.len().saturating_sub(1)
    }

    /// Returns true if the path is empty (no coordinates).
    pub fn is_empty(&self) -> bool {
        self.coords.is_empty()
    }

    /// Returns the cost of the path.
    pub fn cost(&self) -> f32 {
        self.cost
    }

    /// Returns a reversed copy of the path.
    pub fn reversed(&self) -> Self {
        let mut coords = self.coords.clone();
        coords.reverse();
        Self {
            coords,
            cost: self.cost,
        }
    }

    /// Returns a subpath from `start_idx` to `end_idx` (inclusive).
    /// Returns an empty path if indices are out of bounds.
    ///
    /// Subpath cost is estimated by scaling this path's total cost by the
    /// fraction of steps represented in the returned slice.
    pub fn subpath(&self, start_idx: usize, end_idx: usize) -> Self {
        if start_idx > end_idx || start_idx >= self.coords.len() {
            return Self {
                coords: vec![],
                cost: 0.0,
            };
        }

        let end = (end_idx + 1).min(self.coords.len());
        let coords = self.coords[start_idx..end].to_vec();

        let total_steps = self.len();
        let sub_steps = coords.len().saturating_sub(1);
        let cost = if total_steps == 0 {
            0.0
        } else {
            self.cost * (sub_steps as f32 / total_steps as f32)
        };

        Self {
            coords,
            cost,
        }
    }
}

/// Internal state node used by the A* pathfinding algorithm.
///
/// Tracks a candidate coordinate being explored along with its cost metrics:
/// - `g_cost`: The actual cost from the start coordinate
/// - `f_cost`: The estimated total cost (g_cost + heuristic estimate to goal)
///
/// This struct is used in a priority queue where lower f_cost values indicate
/// more promising paths to explore first.
#[derive(Clone, Debug)]
struct AStarNode {
    /// The hex coordinate this node represents.
    coord: CubeCoord,
    /// The actual cost traveled from the start coordinate.
    g_cost: f32,
    /// The estimated total cost: g_cost + heuristic(coord, goal).
    /// Used for Ord comparisons to prioritize exploration.
    f_cost: f32,
}

impl Eq for AStarNode {}

impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.coord == other.coord && self.f_cost == other.f_cost
    }
}

impl Ord for AStarNode {
    /// Comparison based on f_cost for use in a min-heap priority queue.
    ///
    /// Returns reverse ordering (other vs self rather than self vs other) so that
    /// when used with Rust's max-heap BinaryHeap, the node with the LOWEST f_cost
    /// is popped first (min-heap behavior).
    ///
    /// # Safety Note: NaN Handling
    /// In valid A* usage, f_cost should never be NaN because:
    /// - Heuristic estimates should be finite non-negative numbers
    /// - Cost functions return either finite positive values or f32::INFINITY
    /// - The sum of finite and INFINITY produces INFINITY (never NaN)
    ///
    /// If NaN is encountered, this returns Ordering::Equal to avoid panics.
    /// Callers should ensure their cost and heuristic functions never produce NaN.
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering for min-heap behavior
        other.f_cost.partial_cmp(&self.f_cost).unwrap_or(Ordering::Equal)
    }
}

impl PartialOrd for AStarNode {
    /// Partial comparison for A* nodes, delegating to total order.
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Reconstructs a path from a came_from map by traversing backwards from goal to start,
/// then reversing the result to get forward order.
///
/// # Arguments
/// * `came_from` - A map of coordinate -> predecessor mappings built during A* or similar
/// * `start` - The starting coordinate
/// * `goal` - The goal coordinate that was reached
///
/// # Returns
/// A vector of coordinates from `start` to `goal` in order, reconstructed from the
/// came_from map by following predecessor links backward and then reversing.
///
/// # Panics
/// Does not panic, but if the map is incomplete (doesn't trace back to start),
/// the returned path will be shorter than expected.
fn reconstruct_path(
    came_from: &HashMap<CubeCoord, CubeCoord>,
    goal: CubeCoord,
) -> Vec<CubeCoord> {
    let mut path = vec![goal];
    let mut node = goal;
    while let Some(&prev) = came_from.get(&node) {
        path.push(prev);
        node = prev;
    }
    path.reverse();
    path
}

/// Finds the shortest path from `start` to `goal` using A* algorithm.
///
/// A* is a best-first search algorithm that uses a heuristic to guide exploration.
/// It is guaranteed to find the optimal (lowest-cost) path if the heuristic is
/// *admissible* (never overestimates the true cost to the goal).
///
/// # Arguments
/// * `map` - The hex map defining which tiles exist
/// * `start` - Starting coordinate
/// * `goal` - Goal coordinate
/// * `cost_fn` - Function that returns the cost to enter a tile (or f32::INFINITY for impassable)
/// * `heuristic_fn` - Heuristic function for A*. Should return an estimate of distance to goal.
///   For optimality, this must be admissible (never exceed the true distance). Common choices:
///   - `|coord.distance(goal)| as f32` for admissible heuristic on uniform-cost grids
///   - `0.0` for Dijkstra's algorithm (degenerate A*)
///
/// # Returns
/// Some(Path) if a path exists, None otherwise.
///
/// # Complexity
/// Time: O(n log n) where n is the number of tiles explored.
/// Space: O(n) for the open/closed sets and cost maps.
pub fn astar<T, F, H>(
    map: &HexMap<T>,
    start: CubeCoord,
    goal: CubeCoord,
    cost_fn: F,
    heuristic_fn: H,
) -> Option<Path>
where
    F: Fn(CubeCoord) -> f32,
    H: Fn(CubeCoord) -> f32,
{
    if !map.contains(start) || !map.contains(goal) {
        return None;
    }

    let mut open_set = BinaryHeap::new();
    let mut closed_set = HashSet::new();
    let mut came_from: HashMap<CubeCoord, CubeCoord> = HashMap::new();
    let mut g_costs: HashMap<CubeCoord, f32> = HashMap::new();

    open_set.push(AStarNode {
        coord: start,
        g_cost: 0.0,
        f_cost: heuristic_fn(start),
    });
    g_costs.insert(start, 0.0);

    while let Some(AStarNode {
        coord: current,
        g_cost,
        ..
    }) = open_set.pop()
    {
        if current == goal {
            return Some(Path::new(reconstruct_path(&came_from, goal), g_cost));
        }

        if closed_set.contains(&current) {
            continue;
        }

        closed_set.insert(current);

        for neighbor in map.valid_neighbors(current) {
            if closed_set.contains(&neighbor) {
                continue;
            }

            let neighbor_cost = cost_fn(neighbor);
            if neighbor_cost.is_infinite() {
                continue; // Impassable
            }

            let tentative_g = g_cost + neighbor_cost;

            if g_costs
                .get(&neighbor)
                .map_or(false, |&neighbor_g| tentative_g >= neighbor_g)
            {
                continue;
            }

            came_from.insert(neighbor, current);
            g_costs.insert(neighbor, tentative_g);

            open_set.push(AStarNode {
                coord: neighbor,
                g_cost: tentative_g,
                f_cost: tentative_g + heuristic_fn(neighbor),
            });
        }
    }

    None
}

/// Computes shortest distances from a source tile to all reachable tiles using Dijkstra's algorithm.
///
/// # Arguments
/// * `map` - The hex map defining which tiles exist
/// * `start` - Starting coordinate
/// * `cost_fn` - Function that returns the cost to enter a tile (or f32::INFINITY for impassable)
/// * `max_cost` - Maximum cumulative cost to explore (stops if exceeded)
///
/// # Returns
/// A HashMap where keys are reachable coordinates and values are (distance, previous_coord) tuples.
/// The previous coordinate can be used to reconstruct the shortest path.
pub fn dijkstra<T, F>(
    map: &HexMap<T>,
    start: CubeCoord,
    cost_fn: F,
    max_cost: f32,
) -> HashMap<CubeCoord, (f32, Option<CubeCoord>)>
where
    F: Fn(CubeCoord) -> f32,
{
    if !map.contains(start) {
        return HashMap::new();
    }

    let mut distances: HashMap<CubeCoord, f32> = HashMap::new();
    let mut predecessors: HashMap<CubeCoord, Option<CubeCoord>> = HashMap::new();
    let mut unvisited = BinaryHeap::new();

    distances.insert(start, 0.0);
    predecessors.insert(start, None);
    unvisited.push(std::cmp::Reverse(AStarNode {
        coord: start,
        g_cost: 0.0,
        f_cost: 0.0,
    }));

    while let Some(std::cmp::Reverse(AStarNode {
        coord: current,
        g_cost,
        ..
    })) = unvisited.pop()
    {
        if g_cost > max_cost {
            break;
        }

        if let Some(&current_dist) = distances.get(&current) {
            if g_cost > current_dist {
                continue; // Already processed with better cost
            }
        }

        for neighbor in map.valid_neighbors(current) {
            let neighbor_cost = cost_fn(neighbor);
            if neighbor_cost.is_infinite() {
                continue; // Impassable
            }

            let new_dist = g_cost + neighbor_cost;

            if new_dist > max_cost {
                continue;
            }

            if distances
                .get(&neighbor)
                .map_or(true, |&known_dist| new_dist < known_dist)
            {
                distances.insert(neighbor, new_dist);
                predecessors.insert(neighbor, Some(current));
                unvisited.push(std::cmp::Reverse(AStarNode {
                    coord: neighbor,
                    g_cost: new_dist,
                    f_cost: new_dist,
                }));
            }
        }
    }

    // Convert to result format
    distances
        .into_iter()
        .map(|(coord, dist)| {
            let pred = predecessors.get(&coord).cloned().flatten();
            (coord, (dist, pred))
        })
        .collect()
}

/// Checks if there is a clear line-of-sight between two coordinates.
///
/// Uses the `linedraw` algorithm to find all tiles on the line from `from` to `to`,
/// then checks each intermediate tile (excluding start and end) with the blocked function.
///
/// This can be used for pathfinding path smoothing or for game mechanics like
/// vision checks or projectile line-of-sight.
///
/// # Algorithm
/// 1. Compute the line of tiles from `from` to `to` using linedraw
/// 2. Check all intermediate tiles (skip start and end)
/// 3. Return false if any intermediate tile is blocked, true otherwise
///
/// # Arguments
/// * `map` - The hex map defining which tiles exist
/// * `from` - Starting coordinate
/// * `to` - Target coordinate
/// * `blocked_fn` - Function that returns true if a tile blocks line-of-sight
///
/// # Returns
/// true if all intermediate tiles (excluding endpoints) are passable (not blocked)
///
/// # Complexity
/// O(distance(from, to)) due to the linedraw algorithm and blocked checks.
pub fn has_line_of_sight<T, F>(
    map: &HexMap<T>,
    from: CubeCoord,
    to: CubeCoord,
    blocked_fn: F,
) -> bool
where
    F: Fn(CubeCoord) -> bool,
{
    if !map.contains(from) || !map.contains(to) {
        return false;
    }

    let line = from.linedraw(to);
    for &coord in line
        .iter()
        .skip(1)
        .take(line.len().saturating_sub(2))
    {
        if blocked_fn(coord) {
            return false;
        }
    }

    true
}

/// Smooths a path by removing unnecessary waypoints while maintaining connectivity.
///
/// This function uses a greedy line-of-sight algorithm to simplify paths. It iteratively
/// removes waypoints by finding the farthest point reachable via a direct line from the
/// current position (determined via `has_line_of_sight`).
///
/// # Algorithm
/// 1. Start at the beginning of the path
/// 2. For each position, find the farthest point ahead with line-of-sight
/// 3. Jump to that farthest point and repeat until reaching the end
/// 4. Return the simplified path (always including start and end)
///
/// # Arguments
/// * `path` - The path to smooth (must exist and be valid)
/// * `map` - The hex map for checking tile existence
/// * `blocked_fn` - Function that returns true if a tile blocks line-of-sight
///
/// # Returns
/// A new Path with the same cost and start/end, but with fewer intermediate waypoints
/// where line-of-sight allows skipping directly to farther points.
///
/// # Special Cases
/// - Paths with 0-2 coordinates are returned unchanged
/// - If a waypoint can't be skipped, the algorithm moves to the immediate next waypoint
/// - The result always maintains start and goal positions
///
/// # Complexity
/// O(n² * d) where n is the path length and d is average distance for linedraw checks.
pub fn smooth_path<T, F>(path: &Path, map: &HexMap<T>, blocked_fn: F) -> Path
where
    F: Fn(CubeCoord) -> bool,
{
    if path.coords.len() <= 2 {
        return path.clone();
    }

    let mut smoothed = vec![path.coords[0]];
    let mut current_idx = 0;

    while current_idx < path.coords.len() - 1 {
        // Find the farthest point we can directly reach via line-of-sight
        let mut furthest = current_idx + 1;

        for test_idx in (current_idx + 2..path.coords.len()).rev() {
            if has_line_of_sight(
                map,
                path.coords[current_idx],
                path.coords[test_idx],
                &blocked_fn,
            ) {
                furthest = test_idx;
                break;
            }
        }

        smoothed.push(path.coords[furthest]);
        current_idx = furthest;
    }

    Path::new(smoothed, path.cost)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::HexMap;

    #[test]
    fn test_path_creation() {
        let coords = vec![
            CubeCoord::from_axial(0, 0),
            CubeCoord::from_axial(1, 0),
        ];
        let path = Path::new(coords.clone(), 2.0);
        assert_eq!(path.len(), 1);
        assert_eq!(path.cost(), 2.0);
    }

    #[test]
    fn test_path_reversed() {
        let coords = vec![
            CubeCoord::from_axial(0, 0),
            CubeCoord::from_axial(1, 0),
            CubeCoord::from_axial(2, 0),
        ];
        let path = Path::new(coords, 3.0);
        let reversed = path.reversed();
        assert_eq!(reversed.coords[0], CubeCoord::from_axial(2, 0));
        assert_eq!(reversed.coords[2], CubeCoord::from_axial(0, 0));
    }

    #[test]
    fn test_path_subpath_scales_cost_by_steps() {
        let path = Path::new(
            vec![
                CubeCoord::from_axial(0, 0),
                CubeCoord::from_axial(1, 0),
                CubeCoord::from_axial(2, 0),
                CubeCoord::from_axial(3, 0),
            ],
            12.0,
        );

        // 3 total steps; subpath from 1..=2 has 1 step, so cost should be 4.0
        let sub = path.subpath(1, 2);
        assert_eq!(sub.coords.len(), 2);
        assert_eq!(sub.cost(), 4.0);
    }

    #[test]
    fn test_path_subpath_out_of_bounds_is_empty() {
        let path = Path::new(vec![CubeCoord::from_axial(0, 0)], 3.0);
        let sub = path.subpath(2, 3);
        assert!(sub.is_empty());
        assert_eq!(sub.cost(), 0.0);
    }

    #[test]
    fn test_astar_simple() {
        let map = HexMap::new_rectangular(5, 5, |_| ());
        let start = CubeCoord::from_axial(0, 0);
        let goal = CubeCoord::from_axial(2, 0);

        let path = astar(
            &map,
            start,
            goal,
            |_| 1.0,                    // All tiles cost 1
            |coord| coord.distance(goal) as f32, // Manhattan distance heuristic
        );

        assert!(path.is_some());
        let p = path.unwrap();
        assert_eq!(p.coords.first(), Some(&start));
        assert_eq!(p.coords.last(), Some(&goal));
    }

    #[test]
    fn test_dijkstra_simple() {
        let map = HexMap::new_rectangular(5, 5, |_| ());
        let start = CubeCoord::from_axial(0, 0);

        let distances = dijkstra(&map, start, |_| 1.0, f32::INFINITY);

        assert!(distances.contains_key(&start));
        assert_eq!(distances[&start].0, 0.0); // Distance to self is 0
        assert!(distances.contains_key(&CubeCoord::from_axial(1, 0)));
        assert_eq!(distances[&CubeCoord::from_axial(1, 0)].0, 1.0); // 1 step away
    }

    #[test]
    fn test_line_of_sight() {
        let map = HexMap::new_rectangular(5, 5, |_| ());
        let from = CubeCoord::from_axial(0, 0);
        let to = CubeCoord::from_axial(3, 0);

        let los = has_line_of_sight(&map, from, to, |_| false);
        assert!(los); // No blocked tiles
    }

    #[test]
    fn test_line_of_sight_blocked() {
        let mut map = HexMap::new_rectangular(5, 5, |_| false);
        let from = CubeCoord::from_axial(0, 0);
        let blocked = CubeCoord::from_axial(1, 0);
        let to = CubeCoord::from_axial(3, 0);

        map.insert(blocked, true);

        let los = has_line_of_sight(&map, from, to, |coord| {
            map.get(coord).copied().unwrap_or(false)
        });
        assert!(!los); // Blocked by middle tile
    }

    #[test]
    fn test_smooth_path() {
        let map = HexMap::new_rectangular(10, 10, |_| ());
        let coords = vec![
            CubeCoord::from_axial(0, 0),
            CubeCoord::from_axial(1, 0),
            CubeCoord::from_axial(2, 0),
            CubeCoord::from_axial(3, 0),
        ];
        let path = Path::new(coords, 4.0);

        let smoothed = smooth_path(&path, &map, |_| false);
        // Path through open space should reduce to start and end
        assert_eq!(smoothed.coords.len(), 2);
    }
}

use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::ops::Index;

use crate::cube_coord::linedraw_visit;
use crate::{CubeCoord, HexGrid, ring_iter};

struct CallbackValidation;

impl CallbackValidation {
    fn non_negative_finite(value: f32) -> Option<f32> {
        if value.is_finite() && value >= 0.0 {
            Some(value)
        } else {
            None
        }
    }

    fn step_cost(value: f32) -> Option<f32> {
        Self::non_negative_finite(value)
    }

    fn heuristic(value: f32) -> f32 {
        Self::non_negative_finite(value).unwrap_or(0.0)
    }
}

/// Trait for tile payloads that carry movement cost information.
pub trait TileMovementCost {
    fn movement_cost(&self) -> f32;
}

/// A path through hex coordinates with associated cost information.
#[derive(Clone, Debug)]
pub struct Path {
    /// The ordered list of coordinates along the path.
    pub coords: Vec<CubeCoord>,
    /// The cumulative cost of the path.
    pub cost: f32,
}

/// Cost and predecessor for a tile in a [`DistanceMap`].
#[derive(Copy, Clone, Debug)]
pub struct DistanceEntry {
    /// The shortest known cost to reach this tile from the search origin.
    pub cost: f32,
    /// The preceding tile on the shortest path, or `None` for the origin tile.
    pub predecessor: Option<CubeCoord>,
}

/// Dense distance results keyed by coordinate through binary search.
#[derive(Clone, Debug)]
pub struct DistanceMap {
    origin_q: i32,
    origin_r: i32,
    width: i32,
    height: i32,
    reachable_count: usize,
    entries: Vec<Option<DistanceEntry>>,
}

impl DistanceMap {
    fn empty() -> Self {
        Self {
            origin_q: 0,
            origin_r: 0,
            width: 0,
            height: 0,
            reachable_count: 0,
            entries: Vec::new(),
        }
    }

    fn from_dense(
        origin_q: i32,
        origin_r: i32,
        width: i32,
        height: i32,
        entries: Vec<Option<DistanceEntry>>,
        reachable_count: usize,
    ) -> Self {
        Self {
            origin_q,
            origin_r,
            width,
            height,
            reachable_count,
            entries,
        }
    }

    fn idx_for_coord(&self, coord: CubeCoord) -> Option<usize> {
        if self.width <= 0 || self.height <= 0 {
            return None;
        }

        let local_q = coord.q - self.origin_q;
        let local_r = coord.r - self.origin_r;
        if local_q < 0 || local_q >= self.width || local_r < 0 || local_r >= self.height {
            return None;
        }

        Some((local_r * self.width + local_q) as usize)
    }

    fn coord_for_idx(&self, idx: usize) -> CubeCoord {
        let q = (idx as i32) % self.width;
        let r = (idx as i32) / self.width;
        CubeCoord::from_axial(self.origin_q + q, self.origin_r + r)
    }

    pub fn len(&self) -> usize {
        self.reachable_count
    }

    pub fn is_empty(&self) -> bool {
        self.reachable_count == 0
    }

    pub fn get(&self, coord: CubeCoord) -> Option<&DistanceEntry> {
        let idx = self.idx_for_coord(coord)?;
        self.entries.get(idx)?.as_ref()
    }

    pub fn iter(&self) -> impl Iterator<Item = (CubeCoord, DistanceEntry)> + '_ {
        self.entries.iter().enumerate().filter_map(|(idx, entry)| {
            entry.map(|distance| (self.coord_for_idx(idx), distance))
        })
    }

    /// Reconstructs a start->goal path from predecessor data.
    pub fn path_to(&self, start: CubeCoord, goal: CubeCoord) -> Option<Path> {
        let goal_entry = self.get(goal)?;
        let mut coords = Vec::new();
        let mut current = goal;
        coords.push(current);

        while current != start {
            let pred = self.get(current)?.predecessor?;
            current = pred;
            coords.push(current);
        }

        coords.reverse();
        Some(Path::new(coords, goal_entry.cost))
    }
}

impl Default for DistanceMap {
    fn default() -> Self {
        Self::empty()
    }
}

impl Index<CubeCoord> for DistanceMap {
    type Output = DistanceEntry;

    fn index(&self, index: CubeCoord) -> &Self::Output {
        self.get(index)
            .unwrap_or_else(|| panic!("coordinate {:?} not found in DistanceMap", index))
    }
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

/// Internal priority-queue node used by the shared search engine.
#[derive(Clone, Debug)]
struct SearchNode {
    /// The hex coordinate this node represents.
    coord: CubeCoord,
    /// The actual accumulated movement cost from start.
    cost: f32,
    /// Priority value used by the heap: cost + heuristic.
    priority: f32,
}

impl Eq for SearchNode {}

impl PartialEq for SearchNode {
    fn eq(&self, other: &Self) -> bool {
        self.coord == other.coord && self.priority == other.priority
    }
}

impl Ord for SearchNode {
    /// Comparison based on priority for use in a min-heap priority queue.
    ///
    /// Returns reverse ordering (other vs self rather than self vs other) so that
    /// when used with Rust's max-heap BinaryHeap, the node with the LOWEST f_cost
    /// is popped first (min-heap behavior).
    ///
    /// # Safety Note: NaN Handling
    /// In valid search usage, priority should never be NaN because:
    /// - Heuristic estimates should be finite non-negative numbers
    /// - Cost functions return either finite positive values or f32::INFINITY
    /// - The sum of finite and INFINITY produces INFINITY (never NaN)
    ///
    /// If NaN is encountered, this returns Ordering::Equal to avoid panics.
    /// Callers should ensure their cost and heuristic functions never produce NaN.
    fn cmp(&self, other: &Self) -> Ordering {
        // Reverse ordering for min-heap behavior
        other
            .priority
            .partial_cmp(&self.priority)
            .unwrap_or(Ordering::Equal)
    }
}

impl PartialOrd for SearchNode {
    /// Partial comparison for search nodes, delegating to total order.
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Copy, Clone, Debug)]
struct SearchConfig {
    max_cost: f32,
    goal_idx: Option<usize>,
    use_closed_set: bool,
}

impl SearchConfig {
    fn astar(goal_idx: usize) -> Self {
        Self {
            max_cost: f32::INFINITY,
            goal_idx: Some(goal_idx),
            use_closed_set: true,
        }
    }

    fn dijkstra(max_cost: f32) -> Self {
        Self {
            max_cost,
            goal_idx: None,
            use_closed_set: false,
        }
    }
}

struct SearchOutcome {
    best_costs: Vec<f32>,
    predecessors: Vec<Option<usize>>,
    reached_goal_cost: Option<f32>,
}

fn run_search_engine<T, F, H>(
    map: &HexGrid<T>,
    start: CubeCoord,
    start_idx: usize,
    config: SearchConfig,
    cost_fn: F,
    heuristic_fn: H,
) -> SearchOutcome
where
    F: Fn(CubeCoord) -> f32,
    H: Fn(CubeCoord) -> f32,
{
    let storage_len = map.storage_len();
    let mut open_set = BinaryHeap::new();
    let mut closed_set = config.use_closed_set.then(|| vec![false; storage_len]);
    let mut best_costs = vec![f32::INFINITY; storage_len];
    let mut predecessors = vec![None; storage_len];

    best_costs[start_idx] = 0.0;
    open_set.push(SearchNode {
        coord: start,
        cost: 0.0,
        priority: CallbackValidation::heuristic(heuristic_fn(start)),
    });

    while let Some(SearchNode {
        coord: current,
        cost: current_cost,
        ..
    }) = open_set.pop()
    {
        let Some(current_idx) = map.storage_index(current) else {
            continue;
        };

        if current_cost > config.max_cost {
            break;
        }

        if current_cost > best_costs[current_idx] {
            continue;
        }

        if let Some(goal) = config.goal_idx {
            if current_idx == goal {
                return SearchOutcome {
                    best_costs,
                    predecessors,
                    reached_goal_cost: Some(current_cost),
                };
            }
        }

        if let Some(closed) = closed_set.as_mut() {
            if closed[current_idx] {
                continue;
            }
            closed[current_idx] = true;
        }

        for neighbor in map.valid_neighbors(current) {
            let Some(neighbor_idx) = map.storage_index(neighbor) else {
                continue;
            };

            if closed_set
                .as_ref()
                .is_some_and(|closed| closed[neighbor_idx])
            {
                continue;
            }

            let Some(step_cost) = CallbackValidation::step_cost(cost_fn(neighbor)) else {
                continue;
            };

            let new_cost = current_cost + step_cost;
            if !new_cost.is_finite() || new_cost > config.max_cost || new_cost >= best_costs[neighbor_idx] {
                continue;
            }

            best_costs[neighbor_idx] = new_cost;
            predecessors[neighbor_idx] = Some(current_idx);
            open_set.push(SearchNode {
                coord: neighbor,
                cost: new_cost,
                priority: new_cost + CallbackValidation::heuristic(heuristic_fn(neighbor)),
            });
        }
    }

    SearchOutcome {
        best_costs,
        predecessors,
        reached_goal_cost: None,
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
    map: &HexGrid<impl Sized>,
    came_from: &[Option<usize>],
    goal_idx: usize,
) -> Vec<CubeCoord> {
    let mut path = Vec::new();
    let mut node_idx = goal_idx;
    loop {
        let coord = map
            .coord_for_storage_index(node_idx)
            .expect("active coordinate expected during path reconstruction");
        path.push(coord);

        if let Some(prev_idx) = came_from[node_idx] {
            node_idx = prev_idx;
        } else {
            break;
        }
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
/// Invalid callback outputs are handled defensively:
/// - `cost_fn`: negative, `NaN`, and non-finite values are treated as impassable.
/// - `heuristic_fn`: negative, `NaN`, and non-finite values are clamped to `0.0`.
///
/// # Returns
/// Some(Path) if a path exists, None otherwise.
///
/// # Complexity
/// Time: O(n log n) where n is the number of tiles explored.
/// Space: O(n) for the open/closed sets and cost maps.
pub fn astar<T, F, H>(
    map: &HexGrid<T>,
    start: CubeCoord,
    goal: CubeCoord,
    cost_fn: F,
    heuristic_fn: H,
) -> Option<Path>
where
    F: Fn(CubeCoord) -> f32,
    H: Fn(CubeCoord) -> f32,
{
    let start_idx = map.storage_index(start)?;
    let goal_idx = map.storage_index(goal)?;

    let outcome = run_search_engine(
        map,
        start,
        start_idx,
        SearchConfig::astar(goal_idx),
        cost_fn,
        heuristic_fn,
    );

    let goal_cost = outcome.reached_goal_cost?;
    Some(Path::new(
        reconstruct_path(map, &outcome.predecessors, goal_idx),
        goal_cost,
    ))
}

/// Computes shortest distances from a source tile to all reachable tiles using Dijkstra's algorithm.
///
/// # Arguments
/// * `map` - The hex map defining which tiles exist
/// * `start` - Starting coordinate
/// * `cost_fn` - Function that returns the cost to enter a tile (or f32::INFINITY for impassable)
/// * `max_cost` - Maximum cumulative cost to explore (stops if exceeded)
///
/// Invalid callback inputs are handled defensively:
/// - `cost_fn`: negative, `NaN`, and non-finite values are treated as impassable.
/// - `max_cost`: `NaN` or negative values return an empty map.
///
/// # Returns
/// A dense distance map where keys are coordinates and values are
/// `(distance, previous_coord)` tuples.
/// The previous coordinate can be used to reconstruct the shortest path.
pub fn dijkstra<T, F>(
    map: &HexGrid<T>,
    start: CubeCoord,
    cost_fn: F,
    max_cost: f32,
) -> DistanceMap
where
    F: Fn(CubeCoord) -> f32,
{
    if max_cost.is_nan() || max_cost < 0.0 {
        return DistanceMap::default();
    }

    let Some(start_idx) = map.storage_index(start) else {
        return DistanceMap::default();
    };

    let outcome = run_search_engine(
        map,
        start,
        start_idx,
        SearchConfig::dijkstra(max_cost),
        cost_fn,
        |_| 0.0,
    );

    let (origin_q, origin_r) = map.storage_origin();
    let (width, height) = map.dimensions();

    let mut entries = vec![None; map.storage_len()];
    let mut reachable_count = 0usize;
    for idx in 0..map.storage_len() {
        let dist = outcome.best_costs[idx];
        if dist.is_finite() {
            let pred = outcome.predecessors[idx]
                .and_then(|pred_idx| map.coord_for_storage_index(pred_idx));
            entries[idx] = Some(DistanceEntry {
                cost: dist,
                predecessor: pred,
            });
            reachable_count += 1;
        }
    }

    DistanceMap::from_dense(origin_q, origin_r, width, height, entries, reachable_count)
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
    map: &HexGrid<T>,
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

    if from.distance(to) <= 1 {
        return true;
    }

    let mut index = 0;
    linedraw_visit(from, to, |coord| {
        let on_endpoint = index == 0 || coord == to;
        index += 1;
        on_endpoint || !blocked_fn(coord)
    })
}

/// Returns all tiles visible from origin up to radius using perimeter raycasting.
///
/// Rays are cast from the origin to each hex on the perimeter ring at `radius`.
/// A ray stops when it reaches a blocking tile or exits map bounds.
///
/// This is significantly faster than running line-of-sight to every tile in the
/// area because each traversed segment is visited once per ray rather than once
/// per target tile.
pub fn visible_tiles<T, F>(
    map: &HexGrid<T>,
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
    let mut visited = vec![false; map.storage_len()];

    if let Some(origin_idx) = map.storage_index(origin) {
        visited[origin_idx] = true;
        visible.push(origin);
    }

    for target in ring_iter(origin, radius) {
        linedraw_visit(origin, target, |coord| {
            let Some(idx) = map.storage_index(coord) else {
                // Stop this ray once it exits map bounds.
                return false;
            };

            if !visited[idx] {
                visited[idx] = true;
                visible.push(coord);
            }

            if coord == origin {
                return true;
            }

            !blocks_vision(coord)
        });
    }

    visible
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
pub fn smooth_path<T, F>(path: &Path, map: &HexGrid<T>, blocked_fn: F) -> Path
where
    F: Fn(CubeCoord) -> bool,
{
    if path.coords.len() <= 2 {
        return path.clone();
    }

    let mut smoothed = vec![path.coords[0]];
    let mut current_idx = 0;
    let last_idx = path.coords.len() - 1;
    const SAMPLE_STRIDE: usize = 4;

    while current_idx < last_idx {
        if has_line_of_sight(
            map,
            path.coords[current_idx],
            path.coords[last_idx],
            &blocked_fn,
        ) {
            smoothed.push(path.coords[last_idx]);
            break;
        }

        // Sample far targets first, then refine locally near the best hit.
        let mut furthest = current_idx + 1;
        let mut sampled_idx = last_idx.saturating_sub(SAMPLE_STRIDE);
        while sampled_idx > current_idx + 1 {
            if has_line_of_sight(
                map,
                path.coords[current_idx],
                path.coords[sampled_idx],
                &blocked_fn,
            ) {
                furthest = sampled_idx;
                break;
            }

            sampled_idx = sampled_idx.saturating_sub(SAMPLE_STRIDE);
        }

        if furthest > current_idx + 1 {
            let refine_hi = (furthest + SAMPLE_STRIDE - 1).min(last_idx);
            for test_idx in (furthest + 1..=refine_hi).rev() {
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
        } else {
            let refine_hi = (current_idx + SAMPLE_STRIDE).min(last_idx);
            for test_idx in (current_idx + 2..=refine_hi).rev() {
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
        }

        smoothed.push(path.coords[furthest]);
        current_idx = furthest;
    }

    Path::new(smoothed, path.cost)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{HexGrid, HexGridConfig, Orientation};

    fn rect_map(width: i32, height: i32) -> HexGrid<()> {
        HexGrid::from_config(
            HexGridConfig::Rectangular {
                width,
                height,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| (),
        )
    }

    fn rect_bool_map(width: i32, height: i32, fill: bool) -> HexGrid<bool> {
        HexGrid::from_config(
            HexGridConfig::Rectangular {
                width,
                height,
                wrapping: None,
                orientation: Orientation::FlatTop,
            },
            |_| fill,
        )
    }

    fn axial(q: i32, r: i32) -> CubeCoord {
        CubeCoord::from_axial(q, r)
    }

    fn assert_path_endpoints(path: &Path, start: CubeCoord, goal: CubeCoord) {
        assert_eq!(path.coords.first(), Some(&start));
        assert_eq!(path.coords.last(), Some(&goal));
    }

    fn assert_distance_present(distances: &DistanceMap, coord: CubeCoord, expected_cost: f32) {
        assert!(distances.get(coord).is_some());
        assert_eq!(distances[coord].cost, expected_cost);
    }

    #[test]
    fn test_path_creation() {
        let coords = vec![
            axial(0, 0),
            axial(1, 0),
        ];
        let path = Path::new(coords.clone(), 2.0);
        assert_eq!(path.len(), 1);
        assert_eq!(path.cost(), 2.0);
    }

    #[test]
    fn test_path_reversed() {
        let coords = vec![
            axial(0, 0),
            axial(1, 0),
            axial(2, 0),
        ];
        let path = Path::new(coords, 3.0);
        let reversed = path.reversed();
        assert_eq!(reversed.coords[0], axial(2, 0));
        assert_eq!(reversed.coords[2], axial(0, 0));
    }

    #[test]
    fn test_path_subpath_scales_cost_by_steps() {
        let path = Path::new(
            vec![
                axial(0, 0),
                axial(1, 0),
                axial(2, 0),
                axial(3, 0),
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
        let path = Path::new(vec![axial(0, 0)], 3.0);
        let sub = path.subpath(2, 3);
        assert!(sub.is_empty());
        assert_eq!(sub.cost(), 0.0);
    }

    #[test]
    fn test_astar_simple() {
        let map = rect_map(5, 5);
        let start = axial(0, 0);
        let goal = axial(2, 0);

        let path = astar(
            &map,
            start,
            goal,
            |_| 1.0,                    // All tiles cost 1
            |coord| coord.distance(goal) as f32, // Manhattan distance heuristic
        );

        assert!(path.is_some());
        let p = path.unwrap();
        assert_path_endpoints(&p, start, goal);
    }

    #[test]
    fn test_dijkstra_simple() {
        let map = rect_map(5, 5);
        let start = axial(0, 0);

        let distances = dijkstra(&map, start, |_| 1.0, f32::INFINITY);

        assert_distance_present(&distances, start, 0.0); // Distance to self is 0
        assert_distance_present(&distances, axial(1, 0), 1.0); // 1 step away
    }

    #[test]
    fn test_astar_ignores_invalid_costs_and_heuristics() {
        let map = rect_map(5, 5);
        let start = axial(0, 0);
        let goal = axial(2, 0);

        let path = astar(
            &map,
            start,
            goal,
            |coord| {
                if coord == axial(1, 0) {
                    f32::NAN
                } else {
                    1.0
                }
            },
            |_| f32::INFINITY,
        );

        assert!(path.is_some());
        let p = path.unwrap();
        assert_path_endpoints(&p, start, goal);
    }

    #[test]
    fn test_dijkstra_ignores_invalid_step_costs() {
        let map = rect_map(5, 5);
        let start = axial(0, 0);

        let distances = dijkstra(
            &map,
            start,
            |coord| {
                if coord == axial(1, 0) {
                    -1.0
                } else {
                    1.0
                }
            },
            2.0,
        );

    assert_distance_present(&distances, start, 0.0);
    assert!(distances.get(axial(1, 0)).is_none());
    }

    #[test]
    fn test_dijkstra_nan_max_cost_returns_empty() {
        let map = rect_map(5, 5);
        let start = axial(0, 0);

        let distances = dijkstra(&map, start, |_| 1.0, f32::NAN);
        assert!(distances.is_empty());
    }



    #[test]
    fn test_line_of_sight() {
        let map = rect_map(5, 5);
        let from = axial(0, 0);
        let to = axial(3, 0);

        let los = has_line_of_sight(&map, from, to, |_| false);
        assert!(los); // No blocked tiles
    }

    #[test]
    fn test_line_of_sight_blocked() {
        let mut map = rect_bool_map(5, 5, false);
        let from = axial(0, 0);
        let blocked = axial(1, 0);
        let to = axial(3, 0);

        map.insert(blocked, true);

        let los = has_line_of_sight(&map, from, to, |coord| {
            map.get(coord).copied().unwrap_or(false)
        });
        assert!(!los); // Blocked by middle tile
    }

    #[test]
    fn test_smooth_path() {
        let map = rect_map(10, 10);
        let coords = vec![
            axial(0, 0),
            axial(1, 0),
            axial(2, 0),
            axial(3, 0),
        ];
        let path = Path::new(coords, 4.0);

        let smoothed = smooth_path(&path, &map, |_| false);
        // Path through open space should reduce to start and end
        assert_eq!(smoothed.coords.len(), 2);
    }

    #[test]
    fn visible_tiles_include_origin() {
        let map = rect_bool_map(7, 7, false);

        let origin = axial(3, 3);
        let visible = visible_tiles(&map, origin, 2, |coord| {
            map.get(coord).copied().unwrap_or(false)
        });
        assert!(visible.contains(&origin));
    }
}

//! Coverage-gap revisit planner.
//!
//! This crate is a Rust port of the Python planner in `sim/revisit.py` and the
//! geometry it needs from `sim/geometry.py`. The header-only C++ port in
//! `cpp/gap_revisit.hpp` is the same algorithm. Grids are row-major
//! `[y * width + x]`. Headings: 0 = E, 1 = S, 2 = W, 3 = N (y grows down).
//!
//! The planning routines are filled in by the port. This file defines the
//! public types and the function signatures the CLI calls.

/// Grid and robot parameters. Defaults match Matic's published size on a 3 cm grid.
#[derive(Clone, Debug)]
pub struct Params {
    pub cell_m: f64,
    pub body_len: i32,
    pub width: i32,
    pub head_len: i32,
    pub v_mps: f64,
    pub turn_dps: f64,
    pub stop_start_s: f64,
    pub careful_speed_factor: f64,
    /// Cells driven slowly on a careful approach.
    pub creep: i32,
    pub min_gap_cells: i32,
    pub tau: f64,
    pub max_strokes_per_gap: i32,
    pub edge_weight: f64,
    /// Edge zone: floor within this many cells of an obstacle.
    pub edge_cells: i32,
    /// Cells of context around a gap when planning it.
    pub window_margin: i32,
    pub battery_aware: bool,
    pub runtime_s: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            cell_m: 0.03,
            body_len: 9,
            width: 8,
            head_len: 3,
            v_mps: 0.30,
            turn_dps: 90.0,
            stop_start_s: 1.0,
            careful_speed_factor: 0.5,
            creep: 10,
            min_gap_cells: 6,
            tau: 0.10,
            max_strokes_per_gap: 8,
            edge_weight: 2.0,
            edge_cells: 3,
            window_margin: 14,
            battery_aware: true,
            runtime_s: 150.0 * 60.0 / 2.66,
        }
    }
}

/// One straight cleaning stroke: heading, start cell, cells forward.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Stroke {
    pub h: i32,
    pub y: i32,
    pub x: i32,
    pub n: i32,
}

/// What the planner decided to do about one gap.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Clean,
    Skip,
    NoBattery,
    Unreachable,
}

impl Action {
    pub fn name(self) -> &'static str {
        match self {
            Action::Clean => "clean",
            Action::Skip => "skip",
            Action::NoBattery => "no_battery",
            Action::Unreachable => "unreachable",
        }
    }
}

/// One gap in visiting order.
#[derive(Clone, Debug)]
pub struct Gap {
    pub action: Action,
    pub strokes: Vec<Stroke>,
    pub est_s: f64,
    pub area_cells: i32,
    pub edge_cells: i32,
}

/// Configuration space of one occupancy map.
#[derive(Clone, Debug)]
pub struct Space {
    pub height: i32,
    pub width: i32,
    pub valid: [Vec<u8>; 4],
    pub reach: [Vec<u8>; 4],
    pub turnable: Vec<u8>,
    pub nav: Vec<u8>,
    pub cleanable: Vec<u8>,
    /// False when the dock has no room to turn.
    pub ok: bool,
}

impl Space {
    /// Build the configuration space. The real geometry lands with the planner port.
    pub fn build(
        occ: &[u8],
        height: i32,
        width: i32,
        _dock_y: i32,
        _dock_x: i32,
        _params: &Params,
    ) -> Self {
        let n = occ.len();
        let empty = || vec![0u8; n];
        Self {
            height,
            width,
            valid: std::array::from_fn(|_| empty()),
            reach: std::array::from_fn(|_| empty()),
            turnable: empty(),
            nav: empty(),
            cleanable: empty(),
            // Placeholder so the CLI can run before the planner is ported.
            ok: height > 0 && width > 0 && occ.len() == (height * width) as usize,
        }
    }
}

/// Plan a revisit pass.
///
/// `main_rate < 0` means derive the rate from covered cells divided by `elapsed_s`.
/// Returns gaps in visiting order. The algorithm is not in the skeleton yet, so
/// this returns an empty plan.
pub fn plan_revisit(
    _occ: &[u8],
    _covered: &[u8],
    _height: i32,
    _width: i32,
    _pos_y: i32,
    _pos_x: i32,
    _dock_y: i32,
    _dock_x: i32,
    _params: &Params,
    _elapsed_s: f64,
    _main_rate: f64,
    _space: Option<&Space>,
) -> Vec<Gap> {
    Vec::new()
}

//! MagCraft core: geometry and meshing of permanent-magnet machines, a 2-D nonlinear
//! magnetostatic finite-element solver, parametric current sweeps and drive analysis.
//!
//! Everything here is written from public textbook theory; no vendor data or formats.

pub mod drive_sim;
pub mod fem;
pub mod geometry;
pub mod materials;
pub mod mesher;
pub mod model;
pub mod pchip;
pub mod project;
pub mod results;
pub mod sweep;
pub mod util;
pub mod winding;

pub use drive_sim::{simulate, simulate_design, FluxModel, SimResult, SimSettings, Spectrum, Supply};
pub use geometry::{build_mesh, check_geometry, MeshedMachine, Part, Region, RegionKind};
pub use materials::{find_material, library, Material, MaterialKind, Reluctivity};
pub use model::{abc_to_dq0, dq_to_abc, MachineModel, PointResult, Workspace};
pub use project::{
    example_ipm, example_spm, find_param, params, params_in, template_machine, CurrentMode, DriveSettings, Machine,
    MeshSettings, Param, Priority, Project, Rotor, RotorType, Stator, SweepSettings, Winding,
};
pub use results::{analyze_drive, best_point, DriveAnalysis, OperatingPoint, PointSeries, SweepResult, VariantResult};
pub use sweep::{run_sweep, SweepRunner, SweepStatus};

pub const PI: f64 = std::f64::consts::PI;
pub const MU0: f64 = 4e-7 * PI;
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Error type of the core: a readable message.
#[derive(Debug, Clone, PartialEq)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error(e.to_string())
    }
}

impl From<serde_json::Error> for Error {
    fn from(e: serde_json::Error) -> Self {
        Error(format!("JSON: {e}"))
    }
}

pub type Result<T> = std::result::Result<T, Error>;

/// `Err(Error(format!(...)))`
#[macro_export]
macro_rules! bail {
    ($($t:tt)*) => { return Err($crate::Error(format!($($t)*))) };
}

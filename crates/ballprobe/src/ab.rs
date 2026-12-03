//! Original seven-parameter AB fit from already reduced stationary centres.
//!
//! Physical active Rx(A)Rz(B), exact orthogonal +X / carried +Z axes and one
//! common machine-mm frame are caller assumptions. This is not an AB contact
//! planner, angle-sign discovery, uncertainty enclosure or machine release.

use super::{
    CenterResidual, ErrorCode, FitError, LinearDiagnostics, MachineAxisPointMm,
    MachineBallCenterMm, MeasurementContext, NumericalPolicy, PhysicalConvention, ResidualSummary,
};
use std::collections::BTreeSet;

pub const PARAMETER_ORDER: &[&str] = &[
    "point_x", "point_y", "point_z", "outer_y", "outer_z", "inner_x", "inner_y",
];
pub const SCOPE: &str = "Conditional nominal seven-parameter stationary-centre fit at supplied physical active Rx(A)Rz(B) angles. Joint-angle separation is geometric, not proof of independent acquisition or combined-axis physical effects. Gauges, actual machine signs/zeros, axis alignment, registration and mechanical behavior are not measured or qualified here. No AB acquisition/path planning, uncertainty enclosure or machine release.";

/// Separate from the A-only observation type: both physical angles are explicit
/// here. Centres are already corrected/reduced in the stated machine-mm frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ABCenterObservation {
    pub id: String,
    pub center_evidence_id: String,
    pub run_id: String,
    pub context: MeasurementContext,
    pub a_deg: f64,
    pub b_deg: f64,
    pub center_mm: MachineBallCenterMm,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ABFitConfig {
    pub numerical: NumericalPolicy,
    pub max_stations: usize,
    pub max_abs_angle_deg: f64,
    /// Toroidal L-infinity joint-angle exclusion around EVERY training pose:
    /// max(abs(wrap180(deltaA)), abs(wrap180(deltaB))) >= this value.
    pub min_holdout_joint_separation_deg: f64,
    pub max_training_residual_mm: f64,
    pub max_held_out_residual_mm: f64,
    /// Global line representatives supplied by the caller, never estimates.
    pub outer_x_gauge_mm: f64,
    pub inner_z_gauge_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ABFitRequest {
    pub context: MeasurementContext,
    pub convention: PhysicalConvention,
    pub training: Vec<ABCenterObservation>,
    pub held_out: Vec<ABCenterObservation>,
    pub config: ABFitConfig,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ABAxisLineGauges {
    pub outer_x_mm: f64,
    pub inner_z_mm: f64,
    /// Always false, applying to both representatives.
    pub estimated: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ABFitReport {
    pub context: MeasurementContext,
    pub convention: PhysicalConvention,
    pub config: ABFitConfig,
    pub material_point_zero_pose_mm: MachineBallCenterMm,
    pub outer_pivot_representative_mm: MachineAxisPointMm,
    pub inner_pivot_representative_mm: MachineAxisPointMm,
    pub outer_axis_direction: [f64; 3],
    pub inner_axis_direction_at_zero: [f64; 3],
    pub gauges: ABAxisLineGauges,
    pub unobservable: &'static [&'static str],
    pub parameter_order: &'static [&'static str],
    /// Numerical translation origin only, not a measured installation datum.
    pub translation_origin_mm: MachineBallCenterMm,
    pub diagnostics: LinearDiagnostics,
    pub training: ResidualSummary,
    pub held_out: ResidualSummary,
    pub distinct_training_a_orientations: usize,
    pub distinct_training_b_orientations: usize,
    pub distinct_training_joint_poses: usize,
    pub method: &'static str,
    pub scope: &'static str,
    pub machine_released: bool,
}

fn design_rows(a: f64, b: f64) -> [[f64; 7]; 3] {
    let (sa, ca) = super::sin_cos(a);
    let (sb, cb) = super::sin_cos(b);
    [
        [cb, -sb, 0.0, 0.0, 0.0, 1.0 - cb, sb],
        [
            ca * sb,
            ca * cb,
            -sa,
            1.0 - ca,
            sa,
            -ca * sb,
            ca * (1.0 - cb),
        ],
        [
            sa * sb,
            sa * cb,
            ca,
            -sa,
            1.0 - ca,
            -sa * sb,
            sa * (1.0 - cb),
        ],
    ]
}

fn joint_separation(a: &ABCenterObservation, b: &ABCenterObservation) -> f64 {
    let da = super::angle_key(super::angle_key(a.a_deg) - super::angle_key(b.a_deg)).abs();
    let db = super::angle_key(super::angle_key(a.b_deg) - super::angle_key(b.b_deg)).abs();
    da.max(db)
}

/// Evaluate the final returned global parameters using the nested transform,
/// relative differences and compensated sums. Neither gauge affects a point.
fn predicted_center(coefficients: &[f64], a: f64, b: f64) -> Result<[f64; 3], FitError> {
    let (sa, ca) = super::sin_cos(a);
    let (sb, cb) = super::sin_cos(b);
    let dx = coefficients[0] - coefficients[5];
    let dy = coefficients[1] - coefficients[6];
    let relative_y = super::sum([coefficients[6] - coefficients[3], sb * dx, cb * dy])?;
    let relative_z = coefficients[2] - coefficients[4];
    Ok([
        super::sum([coefficients[5], cb * dx, -sb * dy])?,
        super::sum([coefficients[3], ca * relative_y, -sa * relative_z])?,
        super::sum([coefficients[4], sa * relative_y, ca * relative_z])?,
    ])
}

fn residuals(
    observations: &[ABCenterObservation],
    coefficients: &[f64],
    budget: f64,
) -> Result<ResidualSummary, FitError> {
    let mut rows = Vec::with_capacity(observations.len());
    let mut maximum = 0.0_f64;
    for observation in observations {
        let predicted = predicted_center(coefficients, observation.a_deg, observation.b_deg)?;
        super::point(predicted, budget, "predicted AB center")?;
        let residual = super::difference(predicted, observation.center_mm.0);
        let distance = super::norm(residual)?;
        maximum = maximum.max(distance);
        rows.push(CenterResidual {
            id: observation.id.clone(),
            center_evidence_id: observation.center_evidence_id.clone(),
            run_id: observation.run_id.clone(),
            a_deg: observation.a_deg,
            b_deg: observation.b_deg,
            observed_mm: observation.center_mm,
            predicted_mm: MachineBallCenterMm(predicted),
            predicted_minus_observed_mm: residual,
            norm_mm: distance,
        });
    }
    let squared = super::sum(rows.iter().map(|row| row.norm_mm * row.norm_mm))?;
    let rms = super::finite(
        (squared / rows.len() as f64).sqrt(),
        "AB RMS position residual",
    )?;
    Ok(ResidualSummary {
        rows,
        sum_squared_mm2: squared,
        rms_position_mm: rms,
        max_position_mm: maximum,
    })
}

/// Fit p.xyz, outer-pivot.yz and inner-pivot.xy. Held-out rows never enter the
/// solve/rank/condition calculation and must pass a separate residual gate.
pub fn fit_ab_axes(request: &ABFitRequest) -> Result<ABFitReport, FitError> {
    let config = request.config;
    super::policy(config.numerical)?;
    super::context(&request.context)?;
    let count = request
        .training
        .len()
        .checked_add(request.held_out.len())
        .ok_or_else(|| super::error(ErrorCode::CountBudget, "AB stations", "Count overflow"))?;
    if !(4..=super::MAX_STATIONS).contains(&config.max_stations)
        || count > config.max_stations
        || request.training.len() < 3
        || request.held_out.is_empty()
    {
        return Err(super::error(
            ErrorCode::CountBudget,
            "AB stations",
            "Require >=3 training, >=1 held-out and total within max_stations <=1024",
        ));
    }
    super::bounded(config.max_abs_angle_deg, 1e-9, 1e9, "max_abs_angle_deg")?;
    super::bounded(
        config.min_holdout_joint_separation_deg,
        1e-9,
        180.0,
        "min_holdout_joint_separation_deg",
    )?;
    super::bounded(
        config.max_training_residual_mm,
        1e-12,
        1e6,
        "max_training_residual_mm",
    )?;
    super::bounded(
        config.max_held_out_residual_mm,
        1e-12,
        1e6,
        "max_held_out_residual_mm",
    )?;
    let budget = config.numerical.max_abs_coordinate_mm;
    super::bounded(config.outer_x_gauge_mm, -budget, budget, "outer_x_gauge_mm")?;
    super::bounded(config.inner_z_gauge_mm, -budget, budget, "inner_z_gauge_mm")?;
    let (mut ids, mut evidence) = (BTreeSet::new(), BTreeSet::new());
    for observation in request.training.iter().chain(&request.held_out) {
        super::identifier(&observation.id, "observation.id")?;
        super::identifier(&observation.center_evidence_id, "center_evidence_id")?;
        super::identifier(&observation.run_id, "observation.run_id")?;
        super::context(&observation.context)?;
        if observation.context != request.context {
            return Err(super::error(
                ErrorCode::ContextMismatch,
                "observation.context",
                "Every AB centre must use the stated frame/probe/calibration/conversion identity",
            ));
        }
        if !ids.insert(&observation.id) || !evidence.insert(&observation.center_evidence_id) {
            return Err(super::error(ErrorCode::DuplicateIdentity, "AB stations", "Observation and centre-evidence IDs must each be unique across training and held-out"));
        }
        super::bounded(
            observation.a_deg,
            -config.max_abs_angle_deg,
            config.max_abs_angle_deg,
            "a_deg",
        )?;
        super::bounded(
            observation.b_deg,
            -config.max_abs_angle_deg,
            config.max_abs_angle_deg,
            "b_deg",
        )?;
        super::point(observation.center_mm.0, budget, "observed AB center")?;
    }
    for check in &request.held_out {
        for train in &request.training {
            if joint_separation(check, train) < config.min_holdout_joint_separation_deg {
                return Err(super::error(ErrorCode::HoldoutNotIndependent, "held_out AB joint poses", "A withheld joint pose overlaps a training exclusion neighborhood; this gate is geometric, not physical-effect or acquisition proof"));
            }
        }
    }
    // All three transformation coefficient blocks sum to I. Translating p,
    // outer and inner pivots by the same origin therefore translates q by it.
    let origin = request.training[0].center_mm.0;
    let mut design = Vec::with_capacity(3 * request.training.len());
    let mut response = Vec::with_capacity(3 * request.training.len());
    let (mut a_keys, mut b_keys, mut joint_keys) =
        (BTreeSet::new(), BTreeSet::new(), BTreeSet::new());
    for observation in &request.training {
        design.extend(
            design_rows(observation.a_deg, observation.b_deg)
                .into_iter()
                .map(Vec::from),
        );
        response.extend(super::difference(observation.center_mm.0, origin));
        // Inputs are finite and angle_key normalizes signed zero; bit keys are
        // used only for equality/counts, not numerical ordering or arithmetic.
        let a_key = super::angle_key(observation.a_deg).to_bits();
        let b_key = super::angle_key(observation.b_deg).to_bits();
        a_keys.insert(a_key);
        b_keys.insert(b_key);
        joint_keys.insert((a_key, b_key));
    }
    let (mut coefficients, diagnostics) = super::solve(design, response, config.numerical)?;
    for (index, translation) in [
        origin[0], origin[1], origin[2], origin[1], origin[2], origin[0], origin[1],
    ]
    .into_iter()
    .enumerate()
    {
        coefficients[index] = super::finite(
            coefficients[index] + translation,
            "translated AB coefficient",
        )?;
        super::bounded(coefficients[index], -budget, budget, "fitted AB parameter")?;
    }
    let training = residuals(&request.training, &coefficients, budget)?;
    let held_out = residuals(&request.held_out, &coefficients, budget)?;
    if training.max_position_mm > config.max_training_residual_mm {
        let mut error = super::error(
            ErrorCode::TrainingResidualExceeded,
            "AB training residual",
            format!(
                "Maximum {}mm exceeds {}mm",
                training.max_position_mm, config.max_training_residual_mm
            ),
        );
        error.diagnostics = Some(diagnostics);
        return Err(error);
    }
    if held_out.max_position_mm > config.max_held_out_residual_mm {
        let mut error = super::error(
            ErrorCode::HeldOutResidualExceeded,
            "AB held_out residual",
            format!(
                "Maximum {}mm exceeds {}mm",
                held_out.max_position_mm, config.max_held_out_residual_mm
            ),
        );
        error.diagnostics = Some(diagnostics);
        return Err(error);
    }
    Ok(ABFitReport {
        context: request.context.clone(), convention: request.convention, config,
        material_point_zero_pose_mm: MachineBallCenterMm([coefficients[0], coefficients[1], coefficients[2]]),
        outer_pivot_representative_mm: MachineAxisPointMm([config.outer_x_gauge_mm, coefficients[3], coefficients[4]]),
        inner_pivot_representative_mm: MachineAxisPointMm([coefficients[5], coefficients[6], config.inner_z_gauge_mm]),
        outer_axis_direction: [1.0, 0.0, 0.0], inner_axis_direction_at_zero: [0.0, 0.0, 1.0],
        gauges: ABAxisLineGauges { outer_x_mm: config.outer_x_gauge_mm, inner_z_mm: config.inner_z_gauge_mm, estimated: false },
        unobservable: &["outer_x", "inner_z"], parameter_order: PARAMETER_ORDER,
        translation_origin_mm: MachineBallCenterMm(origin), diagnostics, training, held_out,
        distinct_training_a_orientations: a_keys.len(), distinct_training_b_orientations: b_keys.len(),
        distinct_training_joint_poses: joint_keys.len(),
        method: "Translated column-scaled column-pivoted Householder QR; nominal seven-parameter linear model",
        scope: SCOPE, machine_released: false,
    })
}

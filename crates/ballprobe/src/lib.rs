//! Original, dependency-free numerical ball-probe reference.
//!
//! Conditional numerical acceptance is not hardware, acquisition, calibration,
//! collision, controller or machine qualification. Inputs are already corrected
//! stylus centres / measured ball centres in an explicitly identified machine
//! frame. There is no raw-skip conversion, acquisition, movement, NC or I/O here.
//! The sphere estimator uses translated power equations, not nonlinear fitting.
#![forbid(unsafe_code)]
// A failure carries its QR diagnostics by value (the API contract above), so the
// error type is large by design.
#![allow(clippy::result_large_err)]

use std::collections::BTreeSet;
use std::fmt;

pub mod planner;
pub mod fresh;
pub mod ab;

pub const CONVENTION: &str = "physical-active-Rx(A)Rz(B)";
pub const SCOPE: &str = "Conditional numerical reference only. No hardware, acquisition, calibration, collision, controller or machine qualification.";
pub const MAX_CONTACTS: usize = 128;
pub const MAX_STATIONS: usize = 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvidenceBasis {
    SyntheticReference,
    MeasuredInputReference,
}

/// The frame is machine Cartesian millimetres. An ID alone does not establish
/// that the caller's coordinates really have that physical meaning.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MachineFrameMm {
    pub id: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MeasurementContext {
    pub basis: EvidenceBasis,
    pub frame: MachineFrameMm,
    pub modal_context_id: String,
    pub probe_id: String,
    pub calibration_id: String,
    pub conversion_evidence_id: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhysicalConvention {
    ActiveRxAThenLocalRzB,
}

impl PhysicalConvention {
    pub fn parse(value: &str) -> Result<Self, FitError> {
        if value == CONVENTION {
            Ok(Self::ActiveRxAThenLocalRzB)
        } else {
            Err(error(
                ErrorCode::UnsupportedConvention,
                "convention",
                "Require the physical active Rx(A)Rz(B) convention",
            ))
        }
    }

    pub fn as_str(self) -> &'static str {
        CONVENTION
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CorrectedStylusCenterMm(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MachineBallCenterMm(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MachineAxisPointMm(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NumericalPolicy {
    pub rank_relative_tolerance: f64,
    pub max_r_condition_inf: f64,
    pub max_abs_coordinate_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SphereFitConfig {
    pub numerical: NumericalPolicy,
    pub max_contacts: usize,
    pub max_abs_radial_residual_mm: f64,
    pub max_center_error_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SphereContact {
    pub id: String,
    pub evidence_id: String,
    pub run_id: String,
    pub context: MeasurementContext,
    pub corrected_stylus_center_mm: CorrectedStylusCenterMm,
    /// Known ball radius plus the effective calibrated stylus radius for this
    /// contact. This is not a radius inferred from the four contact points.
    pub separation_radius_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SphereFitRequest {
    pub station_id: String,
    pub run_id: String,
    pub context: MeasurementContext,
    pub approximate_center_mm: MachineBallCenterMm,
    pub contacts: Vec<SphereContact>,
    pub config: SphereFitConfig,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ContactResidual {
    pub id: String,
    pub evidence_id: String,
    pub corrected_stylus_center_mm: CorrectedStylusCenterMm,
    pub separation_radius_mm: f64,
    /// Euclidean distance to the returned centre minus known separation radius.
    pub radial_residual_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct LinearDiagnostics {
    pub parameter_count: usize,
    pub row_count: usize,
    pub rank: usize,
    pub rank_threshold_scaled: f64,
    pub qr_diagonal_scaled: Vec<f64>,
    /// Position j in R refers to original parameter index permutation[j].
    pub permutation: Vec<usize>,
    pub column_scales: Vec<f64>,
    /// Infinity-norm conditions of triangular R, not rectangular design A.
    pub scaled_r_condition_inf: Option<f64>,
    pub unscaled_r_condition_inf: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SphereFitReport {
    pub station_id: String,
    pub run_id: String,
    pub context: MeasurementContext,
    pub config: SphereFitConfig,
    pub center_mm: MachineBallCenterMm,
    pub residuals: Vec<ContactResidual>,
    pub max_abs_radial_residual_mm: f64,
    pub rms_radial_residual_mm: f64,
    pub approximate_center_error_mm: f64,
    pub diagnostics: LinearDiagnostics,
    pub method: &'static str,
    pub scope: &'static str,
    pub machine_released: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AAxisFitConfig {
    pub numerical: NumericalPolicy,
    pub max_stations: usize,
    pub max_abs_angle_deg: f64,
    /// Each withheld orientation must be at least this far, modulo 360, from
    /// every training orientation. Distinct IDs alone are insufficient.
    pub min_holdout_separation_deg: f64,
    pub max_training_residual_mm: f64,
    pub max_held_out_residual_mm: f64,
    /// A representative coordinate along the axis line, never an estimate.
    pub outer_x_gauge_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CenterObservation {
    pub id: String,
    pub center_evidence_id: String,
    pub run_id: String,
    pub context: MeasurementContext,
    pub a_deg: f64,
    /// Explicitly zero for this A-only model. A nonzero value is refused.
    pub b_deg: f64,
    pub center_mm: MachineBallCenterMm,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AAxisFitRequest {
    pub context: MeasurementContext,
    pub convention: PhysicalConvention,
    pub training: Vec<CenterObservation>,
    pub held_out: Vec<CenterObservation>,
    pub config: AAxisFitConfig,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CenterResidual {
    pub id: String,
    pub center_evidence_id: String,
    pub run_id: String,
    /// Original unwrapped physical active angles are preserved.
    pub a_deg: f64,
    pub b_deg: f64,
    pub observed_mm: MachineBallCenterMm,
    pub predicted_mm: MachineBallCenterMm,
    pub predicted_minus_observed_mm: [f64; 3],
    pub norm_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ResidualSummary {
    pub rows: Vec<CenterResidual>,
    pub sum_squared_mm2: f64,
    pub rms_position_mm: f64,
    pub max_position_mm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisLineGauge {
    pub outer_x_mm: f64,
    pub estimated: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AAxisFitReport {
    pub context: MeasurementContext,
    pub convention: PhysicalConvention,
    pub config: AAxisFitConfig,
    pub material_point_zero_pose_mm: MachineBallCenterMm,
    pub axis_direction: [f64; 3],
    pub outer_pivot_representative_mm: MachineAxisPointMm,
    pub gauge: AxisLineGauge,
    pub unobservable: &'static [&'static str],
    pub translation_origin_mm: MachineBallCenterMm,
    pub diagnostics: LinearDiagnostics,
    pub training: ResidualSummary,
    pub held_out: ResidualSummary,
    pub scope: &'static str,
    pub machine_released: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorCode {
    InvalidInput,
    CountBudget,
    ContextMismatch,
    DuplicateIdentity,
    UnsupportedConvention,
    UnsupportedInnerRotation,
    RangeRefusal,
    RankDeficient,
    ConditioningRefusal,
    NumericRefusal,
    KnownRadiusMismatch,
    ApproximateCenterMismatch,
    HoldoutNotIndependent,
    TrainingResidualExceeded,
    HeldOutResidualExceeded,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FitError {
    pub code: ErrorCode,
    pub field: &'static str,
    pub message: String,
    pub diagnostics: Option<LinearDiagnostics>,
}

impl fmt::Display for FitError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            formatter,
            "{:?} at {}: {}",
            self.code, self.field, self.message
        )
    }
}
impl std::error::Error for FitError {}

fn error(code: ErrorCode, field: &'static str, message: impl Into<String>) -> FitError {
    FitError {
        code,
        field,
        message: message.into(),
        diagnostics: None,
    }
}

fn identifier(value: &str, field: &'static str) -> Result<(), FitError> {
    if value.is_empty()
        || value.len() > 128
        || value.trim().is_empty()
        || !value.bytes().all(|b| (32..=126).contains(&b))
    {
        return Err(error(
            ErrorCode::InvalidInput,
            field,
            "Require 1..128 printable ASCII bytes and nonblank content",
        ));
    }
    Ok(())
}

fn finite(value: f64, field: &'static str) -> Result<f64, FitError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(error(
            ErrorCode::NumericRefusal,
            field,
            "Nonfinite numerical value",
        ))
    }
}

fn bounded(value: f64, minimum: f64, maximum: f64, field: &'static str) -> Result<(), FitError> {
    if !value.is_finite() || value < minimum || value > maximum {
        Err(error(
            ErrorCode::RangeRefusal,
            field,
            format!("Require a finite value in [{minimum}, {maximum}]"),
        ))
    } else {
        Ok(())
    }
}

fn context(value: &MeasurementContext) -> Result<(), FitError> {
    for (field, text) in [
        ("frame.id", &value.frame.id),
        ("modal_context_id", &value.modal_context_id),
        ("probe_id", &value.probe_id),
        ("calibration_id", &value.calibration_id),
        ("conversion_evidence_id", &value.conversion_evidence_id),
    ] {
        identifier(text, field)?;
    }
    Ok(())
}

fn policy(value: NumericalPolicy) -> Result<(), FitError> {
    bounded(
        value.rank_relative_tolerance,
        1e-14,
        1.0,
        "rank_relative_tolerance",
    )?;
    if value.rank_relative_tolerance == 1.0 {
        return Err(error(
            ErrorCode::RangeRefusal,
            "rank_relative_tolerance",
            "Require a value strictly below one",
        ));
    }
    bounded(value.max_r_condition_inf, 1.0, 1e12, "max_r_condition_inf")?;
    bounded(
        value.max_abs_coordinate_mm,
        1e-9,
        1e9,
        "max_abs_coordinate_mm",
    )
}

fn point(value: [f64; 3], bound: f64, field: &'static str) -> Result<(), FitError> {
    for coordinate in value {
        bounded(coordinate, -bound, bound, field)?;
    }
    Ok(())
}

// Neumaier compensated summation. This is not bit-identical to Python fsum.
fn sum(values: impl IntoIterator<Item = f64>) -> Result<f64, FitError> {
    let (mut total, mut correction) = (0.0_f64, 0.0_f64);
    for value in values {
        finite(value, "summand")?;
        let next = finite(total + value, "sum")?;
        correction += if total.abs() >= value.abs() {
            (total - next) + value
        } else {
            (value - next) + total
        };
        finite(correction, "sum correction")?;
        total = next;
    }
    finite(total + correction, "compensated sum")
}

fn norm(values: impl IntoIterator<Item = f64>) -> Result<f64, FitError> {
    let mut result = 0.0_f64;
    for value in values {
        result = result.hypot(finite(value, "norm component")?);
    }
    finite(result, "norm")
}

fn difference(left: [f64; 3], right: [f64; 3]) -> [f64; 3] {
    [left[0] - right[0], left[1] - right[1], left[2] - right[2]]
}

fn triangular_solve(matrix: &[Vec<f64>], rhs: &[f64]) -> Result<Vec<f64>, FitError> {
    let n = rhs.len();
    let mut solution = vec![0.0; n];
    for i in (0..n).rev() {
        if matrix[i][i] == 0.0 {
            return Err(error(
                ErrorCode::RankDeficient,
                "triangular diagonal",
                "Zero diagonal",
            ));
        }
        let product = sum((i + 1..n).map(|j| matrix[i][j] * solution[j]))?;
        solution[i] = finite((rhs[i] - product) / matrix[i][i], "triangular solution")?;
    }
    Ok(solution)
}

fn condition_inf(matrix: &[Vec<f64>]) -> Result<f64, FitError> {
    let n = matrix.len();
    let mut inverse = vec![vec![0.0; n]; n];
    for column in 0..n {
        let mut unit = vec![0.0; n];
        unit[column] = 1.0;
        let solution = triangular_solve(matrix, &unit)?;
        for row in 0..n {
            inverse[row][column] = solution[row];
        }
    }
    let mut matrix_norm = 0.0_f64;
    let mut inverse_norm = 0.0_f64;
    for row in matrix {
        matrix_norm = matrix_norm.max(sum(row.iter().map(|x| x.abs()))?);
    }
    for row in &inverse {
        inverse_norm = inverse_norm.max(sum(row.iter().map(|x| x.abs()))?);
    }
    Ok(finite(matrix_norm * inverse_norm, "R condition")?.max(1.0))
}

/// Small bounded column-scaled, column-pivoted Householder QR. Normal equations
/// are deliberately absent. Every public caller validates dimensions/budgets.
#[allow(clippy::needless_range_loop)] // index loops mirror the QR algebra
fn solve(
    design: Vec<Vec<f64>>,
    response: Vec<f64>,
    policy: NumericalPolicy,
) -> Result<(Vec<f64>, LinearDiagnostics), FitError> {
    let m = design.len();
    let n = design.first().map_or(0, Vec::len);
    if n == 0
        || n > 7
        || m < n
        || m > 3 * MAX_STATIONS
        || response.len() != m
        || design.iter().any(|row| row.len() != n)
    {
        return Err(error(
            ErrorCode::InvalidInput,
            "linear system",
            "Invalid bounded matrix dimensions",
        ));
    }
    let mut scales = vec![0.0; n];
    for (column, scale) in scales.iter_mut().enumerate() {
        *scale = norm(design.iter().map(|row| row[column]))?;
    }
    let mut matrix = design;
    for row in &mut matrix {
        for j in 0..n {
            row[j] = finite(
                row[j] / if scales[j] == 0.0 { 1.0 } else { scales[j] },
                "scaled design",
            )?;
        }
    }
    let mut rhs = response;
    for value in &rhs {
        finite(*value, "response")?;
    }
    let mut permutation: Vec<usize> = (0..n).collect();
    for k in 0..n {
        let (mut pivot, mut largest) = (k, -1.0_f64);
        for j in k..n {
            let length = norm((k..m).map(|i| matrix[i][j]))?;
            if length > largest {
                pivot = j;
                largest = length;
            }
        }
        if pivot != k {
            for row in &mut matrix {
                row.swap(k, pivot);
            }
            permutation.swap(k, pivot);
        }
        let mut vector: Vec<f64> = (k..m).map(|i| matrix[i][k]).collect();
        let length = norm(vector.iter().copied())?;
        if length == 0.0 {
            continue;
        }
        let alpha = -length.copysign(vector[0]);
        vector[0] -= alpha;
        let vector_norm = norm(vector.iter().copied())?;
        if vector_norm == 0.0 {
            return Err(error(
                ErrorCode::NumericRefusal,
                "Householder vector",
                "Zero reflector",
            ));
        }
        for value in &mut vector {
            *value /= vector_norm;
        }
        for j in k..n {
            let factor = finite(
                2.0 * sum(vector.iter().enumerate().map(|(i, v)| v * matrix[k + i][j]))?,
                "reflector factor",
            )?;
            for (i, v) in vector.iter().enumerate() {
                matrix[k + i][j] = finite(matrix[k + i][j] - factor * v, "reflected design")?;
            }
        }
        let factor = finite(
            2.0 * sum(vector.iter().enumerate().map(|(i, v)| v * rhs[k + i]))?,
            "response reflector",
        )?;
        for (i, v) in vector.iter().enumerate() {
            rhs[k + i] = finite(rhs[k + i] - factor * v, "reflected response")?;
        }
        matrix[k][k] = alpha;
        for row in matrix.iter_mut().skip(k + 1) {
            row[k] = 0.0;
        }
    }
    let r: Vec<Vec<f64>> = matrix.into_iter().take(n).collect();
    let diagonal: Vec<f64> = (0..n).map(|i| r[i][i].abs()).collect();
    let threshold =
        policy.rank_relative_tolerance * diagonal.iter().copied().fold(0.0_f64, f64::max);
    let rank = diagonal.iter().filter(|x| **x > threshold).count();
    let mut diagnostics = LinearDiagnostics {
        parameter_count: n,
        row_count: m,
        rank,
        rank_threshold_scaled: threshold,
        qr_diagonal_scaled: diagonal,
        permutation: permutation.clone(),
        column_scales: scales.clone(),
        scaled_r_condition_inf: None,
        unscaled_r_condition_inf: None,
    };
    if rank != n {
        let mut e = error(
            ErrorCode::RankDeficient,
            "training design",
            "The observations do not identify every stated parameter",
        );
        e.diagnostics = Some(diagnostics);
        return Err(e);
    }
    let unscaled: Vec<Vec<f64>> = r
        .iter()
        .map(|row| {
            row.iter()
                .enumerate()
                .map(|(j, value)| value * scales[permutation[j]])
                .collect()
        })
        .collect();
    let scaled_condition = condition_inf(&r)?;
    let unscaled_condition = condition_inf(&unscaled)?;
    diagnostics.scaled_r_condition_inf = Some(scaled_condition);
    diagnostics.unscaled_r_condition_inf = Some(unscaled_condition);
    if scaled_condition > policy.max_r_condition_inf
        || unscaled_condition > policy.max_r_condition_inf
    {
        let mut e = error(
            ErrorCode::ConditioningRefusal,
            "training design",
            "Scaled or unscaled R condition exceeds the declared limit",
        );
        e.diagnostics = Some(diagnostics);
        return Err(e);
    }
    let ordered = triangular_solve(&r, &rhs[..n])?;
    let mut coefficients = vec![0.0; n];
    for j in 0..n {
        coefficients[permutation[j]] =
            finite(ordered[j] / scales[permutation[j]], "fitted coefficient")?;
    }
    Ok((coefficients, diagnostics))
}

/// Checked numerical sphere centre from corrected full-XYZ stylus centres.
/// Radial and approximate-centre gates are mandatory and cannot be omitted by
/// calling an exposed lower-level solver. No contact normal is guessed.
pub fn fit_sphere(request: &SphereFitRequest) -> Result<SphereFitReport, FitError> {
    let config = request.config;
    policy(config.numerical)?;
    context(&request.context)?;
    identifier(&request.station_id, "station_id")?;
    identifier(&request.run_id, "run_id")?;
    if !(4..=MAX_CONTACTS).contains(&config.max_contacts)
        || !(4..=config.max_contacts).contains(&request.contacts.len())
    {
        return Err(error(
            ErrorCode::CountBudget,
            "contacts",
            "Require 4..max_contacts contacts with max_contacts <= 128",
        ));
    }
    bounded(
        config.max_abs_radial_residual_mm,
        1e-12,
        1e6,
        "max_abs_radial_residual_mm",
    )?;
    bounded(
        config.max_center_error_mm,
        1e-12,
        1e6,
        "max_center_error_mm",
    )?;
    let budget = config.numerical.max_abs_coordinate_mm;
    point(
        request.approximate_center_mm.0,
        budget,
        "approximate_center_mm",
    )?;
    let (mut ids, mut evidence) = (BTreeSet::new(), BTreeSet::new());
    for contact in &request.contacts {
        identifier(&contact.id, "contact.id")?;
        identifier(&contact.evidence_id, "contact.evidence_id")?;
        identifier(&contact.run_id, "contact.run_id")?;
        context(&contact.context)?;
        if contact.context != request.context || contact.run_id != request.run_id {
            return Err(error(ErrorCode::ContextMismatch, "contact.context", "Every contact must use the stated run, frame, probe, calibration and conversion context"));
        }
        if !ids.insert(&contact.id) || !evidence.insert(&contact.evidence_id) {
            return Err(error(
                ErrorCode::DuplicateIdentity,
                "contacts",
                "Contact IDs and evidence IDs must each be unique",
            ));
        }
        point(
            contact.corrected_stylus_center_mm.0,
            budget,
            "corrected_stylus_center_mm",
        )?;
        bounded(
            contact.separation_radius_mm,
            1e-9,
            1e6,
            "separation_radius_mm",
        )?;
    }
    let origin = request.contacts[0].corrected_stylus_center_mm.0;
    let radius0 = request.contacts[0].separation_radius_mm;
    let (mut design, mut response) = (Vec::new(), Vec::new());
    for contact in request.contacts.iter().skip(1) {
        let delta = difference(contact.corrected_stylus_center_mm.0, origin);
        let radius = contact.separation_radius_mm;
        design.push(delta.iter().map(|x| 2.0 * x).collect());
        // r0^2-r^2 is evaluated as (r0-r)(r0+r), avoiding subtraction
        // of two nearly equal large squared radii.
        response
            .push(sum(delta.iter().map(|x| x * x).chain(std::iter::once(
                (radius0 - radius) * (radius0 + radius),
            )))?);
    }
    let (solution, diagnostics) = solve(design, response, config.numerical)?;
    let center = [
        origin[0] + solution[0],
        origin[1] + solution[1],
        origin[2] + solution[2],
    ];
    point(center, budget, "fitted center")?;
    let mut residuals = Vec::with_capacity(request.contacts.len());
    let mut maximum = 0.0_f64;
    for contact in &request.contacts {
        let residual = finite(
            norm(difference(contact.corrected_stylus_center_mm.0, center))?
                - contact.separation_radius_mm,
            "radial residual",
        )?;
        maximum = maximum.max(residual.abs());
        residuals.push(ContactResidual {
            id: contact.id.clone(),
            evidence_id: contact.evidence_id.clone(),
            corrected_stylus_center_mm: contact.corrected_stylus_center_mm,
            separation_radius_mm: contact.separation_radius_mm,
            radial_residual_mm: residual,
        });
    }
    if maximum > config.max_abs_radial_residual_mm {
        return Err(error(
            ErrorCode::KnownRadiusMismatch,
            "radial residual",
            format!(
                "Maximum {maximum} mm exceeds {} mm",
                config.max_abs_radial_residual_mm
            ),
        ));
    }
    let center_error = norm(difference(center, request.approximate_center_mm.0))?;
    if center_error > config.max_center_error_mm {
        return Err(error(
            ErrorCode::ApproximateCenterMismatch,
            "center residual",
            format!(
                "Centre distance {center_error} mm exceeds {} mm",
                config.max_center_error_mm
            ),
        ));
    }
    let rms = (sum(residuals
        .iter()
        .map(|r| r.radial_residual_mm * r.radial_residual_mm))?
        / residuals.len() as f64)
        .sqrt();
    Ok(SphereFitReport { station_id: request.station_id.clone(), run_id: request.run_id.clone(),
        context: request.context.clone(), config, center_mm: MachineBallCenterMm(center), residuals,
        max_abs_radial_residual_mm: maximum, rms_radial_residual_mm: finite(rms, "RMS radial residual")?,
        approximate_center_error_mm: center_error, diagnostics,
        method: "Translated power-equation estimate with mandatory known-radius and approximate-centre residual gates; not nonlinear least squares",
        scope: SCOPE, machine_released: false })
}

fn angle_key(value: f64) -> f64 {
    // A positive Euclidean remainder can round tiny negative angles up to 360,
    // losing their physical displacement. Preserve the signed remainder first.
    let mut key = value % 360.0;
    if key > 180.0 {
        key -= 360.0;
    } else if key <= -180.0 {
        key += 360.0;
    }
    if key == 0.0 {
        0.0
    } else {
        key
    }
}

fn sin_cos(value: f64) -> (f64, f64) {
    let key = angle_key(value);
    if key == 0.0 {
        (0.0, 1.0)
    } else if key == 90.0 {
        (1.0, 0.0)
    } else if key == -90.0 {
        (-1.0, 0.0)
    } else if key == 180.0 {
        (0.0, -1.0)
    } else {
        key.to_radians().sin_cos()
    }
}

fn a_rows(angle: f64) -> [[f64; 5]; 3] {
    let (s, c) = sin_cos(angle);
    [
        [1.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, c, -s, 1.0 - c, s],
        [0.0, s, c, -s, 1.0 - c],
    ]
}

fn axis_residuals(
    observations: &[CenterObservation],
    coefficients: &[f64],
    budget: f64,
) -> Result<ResidualSummary, FitError> {
    let mut rows = Vec::with_capacity(observations.len());
    let mut maximum = 0.0_f64;
    for observation in observations {
        let (s, c) = sin_cos(observation.a_deg);
        let relative_y = coefficients[1] - coefficients[3];
        let relative_z = coefficients[2] - coefficients[4];
        let predicted = [
            coefficients[0],
            sum([coefficients[3], c * relative_y, -s * relative_z])?,
            sum([coefficients[4], s * relative_y, c * relative_z])?,
        ];
        point(predicted, budget, "predicted center")?;
        let residual = difference(predicted, observation.center_mm.0);
        let distance = norm(residual)?;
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
    let squared = sum(rows.iter().map(|row| row.norm_mm * row.norm_mm))?;
    let rms = finite(
        (squared / rows.len() as f64).sqrt(),
        "RMS position residual",
    )?;
    Ok(ResidualSummary {
        rows,
        sum_squared_mm2: squared,
        rms_position_mm: rms,
        max_position_mm: maximum,
    })
}

/// Fit five identifiable parameters: pointXYZ and axis-lineY/Z. Withheld data
/// never enter the solve and must independently pass the stated residual gate.
pub fn fit_a_axis(request: &AAxisFitRequest) -> Result<AAxisFitReport, FitError> {
    let config = request.config;
    policy(config.numerical)?;
    context(&request.context)?;
    let count = request
        .training
        .len()
        .checked_add(request.held_out.len())
        .ok_or_else(|| error(ErrorCode::CountBudget, "stations", "Count overflow"))?;
    if !(3..=MAX_STATIONS).contains(&config.max_stations)
        || count > config.max_stations
        || request.training.len() < 2
        || request.held_out.is_empty()
    {
        return Err(error(
            ErrorCode::CountBudget,
            "stations",
            "Require >=2 training, >=1 held-out and a total within max_stations <=1024",
        ));
    }
    bounded(config.max_abs_angle_deg, 1e-9, 1e9, "max_abs_angle_deg")?;
    bounded(
        config.min_holdout_separation_deg,
        1e-9,
        180.0,
        "min_holdout_separation_deg",
    )?;
    bounded(
        config.max_training_residual_mm,
        1e-12,
        1e6,
        "max_training_residual_mm",
    )?;
    bounded(
        config.max_held_out_residual_mm,
        1e-12,
        1e6,
        "max_held_out_residual_mm",
    )?;
    let budget = config.numerical.max_abs_coordinate_mm;
    bounded(config.outer_x_gauge_mm, -budget, budget, "outer_x_gauge_mm")?;
    let (mut ids, mut evidence) = (BTreeSet::new(), BTreeSet::new());
    for observation in request.training.iter().chain(&request.held_out) {
        identifier(&observation.id, "observation.id")?;
        identifier(&observation.center_evidence_id, "center_evidence_id")?;
        identifier(&observation.run_id, "observation.run_id")?;
        context(&observation.context)?;
        if observation.context != request.context {
            return Err(error(
                ErrorCode::ContextMismatch,
                "observation.context",
                "Frame, probe, calibration and conversion context must match",
            ));
        }
        if !ids.insert(&observation.id) || !evidence.insert(&observation.center_evidence_id) {
            return Err(error(ErrorCode::DuplicateIdentity, "stations", "Observation IDs and centre evidence IDs must each be unique across training and held-out"));
        }
        bounded(
            observation.a_deg,
            -config.max_abs_angle_deg,
            config.max_abs_angle_deg,
            "a_deg",
        )?;
        bounded(
            observation.b_deg,
            -config.max_abs_angle_deg,
            config.max_abs_angle_deg,
            "b_deg",
        )?;
        if observation.b_deg != 0.0 {
            return Err(error(
                ErrorCode::UnsupportedInnerRotation,
                "b_deg",
                "A-only input requires explicit B=0",
            ));
        }
        point(observation.center_mm.0, budget, "observed center")?;
    }
    let first_angle = angle_key(request.training[0].a_deg);
    if request
        .training
        .iter()
        .all(|row| angle_key(row.a_deg) == first_angle)
    {
        return Err(error(
            ErrorCode::RankDeficient,
            "training angles",
            "At least two physically distinct training orientations are required",
        ));
    }
    for check in &request.held_out {
        for train in &request.training {
            if angle_key(angle_key(check.a_deg) - angle_key(train.a_deg)).abs()
                < config.min_holdout_separation_deg
            {
                return Err(error(ErrorCode::HoldoutNotIndependent, "held_out angles", "A withheld orientation overlaps the declared exclusion neighborhood of training"));
            }
        }
    }
    // Translating all observations before the solve keeps a large machine datum
    // out of the RHS. The five coefficients are translated back afterward.
    let origin = request.training[0].center_mm.0;
    let (mut design, mut response) = (Vec::new(), Vec::new());
    for observation in &request.training {
        design.extend(
            a_rows(observation.a_deg)
                .into_iter()
                .map(|row| row.to_vec()),
        );
        response.extend(difference(observation.center_mm.0, origin));
    }
    let (mut coefficients, diagnostics) = solve(design, response, config.numerical)?;
    for (i, translation) in [origin[0], origin[1], origin[2], origin[1], origin[2]]
        .iter()
        .enumerate()
    {
        coefficients[i] = finite(coefficients[i] + translation, "translated coefficient")?;
        bounded(coefficients[i], -budget, budget, "fitted parameter")?;
    }
    let training = axis_residuals(&request.training, &coefficients, budget)?;
    let held_out = axis_residuals(&request.held_out, &coefficients, budget)?;
    if training.max_position_mm > config.max_training_residual_mm {
        return Err(error(
            ErrorCode::TrainingResidualExceeded,
            "training residual",
            format!(
                "Maximum {} mm exceeds {} mm",
                training.max_position_mm, config.max_training_residual_mm
            ),
        ));
    }
    if held_out.max_position_mm > config.max_held_out_residual_mm {
        return Err(error(
            ErrorCode::HeldOutResidualExceeded,
            "held_out residual",
            format!(
                "Maximum {} mm exceeds {} mm",
                held_out.max_position_mm, config.max_held_out_residual_mm
            ),
        ));
    }
    Ok(AAxisFitReport {
        context: request.context.clone(),
        convention: request.convention,
        config,
        material_point_zero_pose_mm: MachineBallCenterMm([
            coefficients[0],
            coefficients[1],
            coefficients[2],
        ]),
        axis_direction: [1.0, 0.0, 0.0],
        outer_pivot_representative_mm: MachineAxisPointMm([
            config.outer_x_gauge_mm,
            coefficients[3],
            coefficients[4],
        ]),
        gauge: AxisLineGauge {
            outer_x_mm: config.outer_x_gauge_mm,
            estimated: false,
        },
        unobservable: &[
            "A-axis line X",
            "mechanical A-zero separate from ball phase",
            "all inner-axis components",
            "continuous servo following error",
        ],
        translation_origin_mm: MachineBallCenterMm(origin),
        diagnostics,
        training,
        held_out,
        scope: SCOPE,
        machine_released: false,
    })
}

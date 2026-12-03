//! Immutable A-only nominal prediction and fresh-observation checking.
//!
//! Numerical context and provenance are explicit caller assertions, qualified
//! upstream. This module does not authenticate acquisition, infer uncertainty,
//! fit validation data, emit motion, or release a machine.

use super::planner::{Pole, POLE_ORDER};
use super::{
    AAxisFitReport, AAxisFitRequest, AxisLineGauge, CenterObservation, CenterResidual,
    EvidenceBasis, FitError, MachineBallCenterMm, MeasurementContext, ResidualSummary,
};
use std::collections::BTreeSet;
use std::fmt;

pub const MAX_FRESH_OBSERVATIONS: usize = 32;
pub const MAX_CANONICAL_BYTES: usize = 4 * 1024 * 1024;
pub const SCOPE: &str = "Nominal numerical prediction/residual check only. Context, physical angle conversion and acquisition provenance are caller assertions qualified upstream. No uncertainty enclosure, refit, hardware qualification or machine release.";
const CANONICAL_DOMAIN: &[u8] = b"original-rust-a-frozen-model-v1\0";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxisSign {
    Positive,
    Negative,
}

#[derive(Clone, Debug, PartialEq)]
/// Input word and zero_word_deg are absolute rotary program/readback values in
/// the same stated fixed WCS. The upstream qualified map already accounts for
/// that WCS's angular offsets. It is not interchangeable with a machine-frame
/// readback map and no WCS/angular correction is added again by this module.
pub struct DeclaredAxisWordMap {
    pub sign: AxisSign,
    pub zero_word_deg: f64,
    pub evidence_id: String,
}

/// Binding only: physical angle = sign * (word - zero_word_deg). Input
/// observations already use physical angles; this conversion is not re-applied.
#[derive(Clone, Debug, PartialEq)]
pub struct DeclaredPhysicalAngleConversion {
    pub a_word_to_physical: DeclaredAxisWordMap,
    pub b_word_to_physical: DeclaredAxisWordMap,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WcsSelection {
    G54,
    G55,
    G56,
    G57,
    G58,
    G59,
    G154 { p: u8 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct WcsContext {
    pub selection: WcsSelection,
    pub translation_mm: [f64; 3],
    pub angular_offsets_deg: [f64; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StationaryProbeModes {
    /// Explicit declared G21/G90/G94/G40/G43, not an observed controller state.
    MillimetresAbsoluteFeedPerMinuteCutterOffG43,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StationaryProbeContext {
    pub tool_number: u16,
    pub h_number: u16,
    pub geometry_mm: f64,
    pub wear_mm: f64,
    pub applied_tlo_mm: f64,
    pub wcs: WcsContext,
    pub g52_mm: [f64; 3],
    pub g92_mm: [f64; 3],
    pub modes: StationaryProbeModes,
    pub rotation_active: bool,
    pub scaling_active: bool,
    pub mirror_active: bool,
    pub spindle_rpm: f64,
    pub spindle_orientation_deg: f64,
    pub probe_on: bool,
    pub feed_override_percent: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DirectionalCalibration {
    pub pole: Pole,
    pub effective_tip_radius_mm: f64,
    pub contact_correction_mm: [f64; 3],
}

/// Actual finite numerical values are bound, not only calibration/context IDs.
/// The host must establish that the corrected centres really used these values.
#[derive(Clone, Debug, PartialEq)]
pub struct ProbeNumericContext {
    pub identity: MeasurementContext,
    pub machine_id: String,
    pub fixture_id: String,
    pub sphere_id: String,
    pub sphere_radius_mm: f64,
    pub physical_tip_radius_mm: f64,
    pub pretravel_bound_mm: f64,
    pub probing_feed_mm_min: f64,
    pub command_to_center_mm: [f64; 3],
    pub skip_to_center_mm: [f64; 3],
    pub current_to_center_mm: [f64; 3],
    pub current_conversion_id: String,
    pub directional_calibration: [DirectionalCalibration; 4],
    pub controller_context: StationaryProbeContext,
    pub angle_conversion: DeclaredPhysicalAngleConversion,
}

/// Opaque references, not collector authentication or digest validation.
/// Program provenance can differ between runs without changing numeric context.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RunProvenance {
    pub run_id: String,
    pub collector_id: String,
    pub collector_epoch: String,
    pub acquisition_evidence_id: String,
    pub program_digest_label: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreezeAAxisRequest {
    pub model_id: String,
    pub fit: AAxisFitRequest,
    pub numeric_context: ProbeNumericContext,
    pub bootstrap_runs: Vec<RunProvenance>,
}

/// Constructible only through freeze_a_axis; no mutator or deserializer exists.
#[derive(Clone, Debug, PartialEq)]
pub struct FrozenAAxisModel {
    model_id: String,
    fit_request: AAxisFitRequest,
    fit_report: AAxisFitReport,
    numeric_context: ProbeNumericContext,
    bootstrap_runs: Vec<RunProvenance>,
    canonical_bytes: Vec<u8>,
}

impl FrozenAAxisModel {
    pub fn model_id(&self) -> &str {
        &self.model_id
    }
    pub fn fit_request(&self) -> &AAxisFitRequest {
        &self.fit_request
    }
    pub fn fit_report(&self) -> &AAxisFitReport {
        &self.fit_report
    }
    pub fn numeric_context(&self) -> &ProbeNumericContext {
        &self.numeric_context
    }
    pub fn bootstrap_runs(&self) -> &[RunProvenance] {
        &self.bootstrap_runs
    }
    /// Deterministic versioned bytes for the host's existing vetted digest
    /// function. These bytes identify assertions/data; they do not authorize.
    pub fn canonical_bytes(&self) -> &[u8] {
        &self.canonical_bytes
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct PredictionRequest {
    pub expected_model_id: String,
    pub expected_model_canonical_bytes: Vec<u8>,
    pub numeric_context: ProbeNumericContext,
    pub a_deg: f64,
    pub b_deg: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BallCenterPrediction {
    pub model_id: String,
    pub model_canonical_bytes: Vec<u8>,
    pub numeric_context: ProbeNumericContext,
    pub a_deg: f64,
    pub b_deg: f64,
    pub center_mm: MachineBallCenterMm,
    pub axis_line_gauge: AxisLineGauge,
    pub unobservable: &'static [&'static str],
    pub scope: &'static str,
    pub machine_released: bool,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreshCenterObservation {
    pub observation: CenterObservation,
    pub planned_a_deg: f64,
    pub planned_b_deg: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreshValidationRequest {
    pub expected_model_id: String,
    pub expected_model_canonical_bytes: Vec<u8>,
    pub numeric_context: ProbeNumericContext,
    pub run: RunProvenance,
    pub observations: Vec<FreshCenterObservation>,
    pub max_residual_mm: f64,
    pub max_reported_angle_deviation_deg: f64,
}

/// Nominal geometric categories; none authenticate independent acquisition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OrientationClass {
    ExactTrainingRepeat,
    ExactBootstrapHeldOutRepeat,
    WithinBootstrapExclusion,
    SeparatedFromBootstrap,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreshCenterCheck {
    pub source: FreshCenterObservation,
    pub planned_orientation_class: OrientationClass,
    pub observed_orientation_class: OrientationClass,
    /// Observed - planned, WITHOUT modulo reduction. Winding is preserved.
    pub reported_minus_planned_deg: [f64; 2],
    pub residual: CenterResidual,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreshValidationReport {
    pub schema: &'static str,
    pub status: &'static str,
    pub model_id: String,
    pub model_canonical_bytes: Vec<u8>,
    pub numeric_context: ProbeNumericContext,
    pub run: RunProvenance,
    pub observations: Vec<FreshCenterCheck>,
    pub residuals: ResidualSummary,
    pub max_residual_mm: f64,
    pub max_reported_angle_deviation_deg: f64,
    pub maximum_observed_angle_deviation_deg: f64,
    pub axis_line_gauge: AxisLineGauge,
    pub unobservable: &'static [&'static str],
    pub refitted: bool,
    pub scope: &'static str,
    pub machine_released: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FreshErrorCode {
    InvalidInput,
    CountBudget,
    ModelBindingMismatch,
    NumericContextMismatch,
    BootstrapRunCoverage,
    ReusedRun,
    ReusedEvidence,
    DuplicateIdentity,
    UnsupportedInnerRotation,
    AngleDeviationExceeded,
    ResidualGateTooLoose,
    FreshResidualExceeded,
    CanonicalBudget,
    NumericRefusal,
    FitRefused,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FreshError {
    pub code: FreshErrorCode,
    pub field: &'static str,
    pub row_id: Option<String>,
    pub message: String,
    pub fit_error: Option<FitError>,
}

impl fmt::Display for FreshError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} at {}: {}", self.code, self.field, self.message)
    }
}
impl std::error::Error for FreshError {}

impl From<FitError> for FreshError {
    fn from(value: FitError) -> Self {
        let code = if value.code == super::ErrorCode::NumericRefusal {
            FreshErrorCode::NumericRefusal
        } else {
            FreshErrorCode::InvalidInput
        };
        Self {
            code,
            field: value.field,
            row_id: None,
            message: value.message.clone(),
            fit_error: Some(value),
        }
    }
}

fn failure(code: FreshErrorCode, field: &'static str, message: impl Into<String>) -> FreshError {
    FreshError {
        code,
        field,
        row_id: None,
        message: message.into(),
        fit_error: None,
    }
}

fn bounded(value: f64, low: f64, high: f64, field: &'static str) -> Result<(), FreshError> {
    super::bounded(value, low, high, field).map_err(Into::into)
}

fn validate_run(run: &RunProvenance) -> Result<(), FreshError> {
    for (field, value) in [
        ("run_id", &run.run_id),
        ("collector_id", &run.collector_id),
        ("collector_epoch", &run.collector_epoch),
        ("acquisition_evidence_id", &run.acquisition_evidence_id),
        ("program_digest_label", &run.program_digest_label),
    ] {
        super::identifier(value, field)?;
    }
    Ok(())
}

fn validate_numeric_context(
    context: &ProbeNumericContext,
    angle_budget: f64,
) -> Result<(), FreshError> {
    super::context(&context.identity)?;
    for (field, value) in [
        ("machine_id", &context.machine_id),
        ("fixture_id", &context.fixture_id),
        ("sphere_id", &context.sphere_id),
        ("current_conversion_id", &context.current_conversion_id),
    ] {
        super::identifier(value, field)?;
    }
    bounded(context.sphere_radius_mm, 0.001, 1000.0, "sphere_radius_mm")?;
    bounded(
        context.physical_tip_radius_mm,
        0.001,
        100.0,
        "physical_tip_radius_mm",
    )?;
    bounded(
        context.pretravel_bound_mm,
        0.0,
        context.physical_tip_radius_mm,
        "pretravel_bound_mm",
    )?;
    bounded(
        context.probing_feed_mm_min,
        0.0,
        10000.0,
        "probing_feed_mm_min",
    )?;
    if context.probing_feed_mm_min == 0.0 {
        return Err(failure(
            FreshErrorCode::InvalidInput,
            "probing_feed_mm_min",
            "Require positive declared probing feed",
        ));
    }
    for (field, values) in [
        ("command_to_center_mm", context.command_to_center_mm),
        ("skip_to_center_mm", context.skip_to_center_mm),
        ("current_to_center_mm", context.current_to_center_mm),
    ] {
        super::point(values, 1e6, field)?;
    }
    for (index, direction) in context.directional_calibration.iter().enumerate() {
        if direction.pole != POLE_ORDER[index] {
            return Err(failure(
                FreshErrorCode::InvalidInput,
                "directional_calibration",
                "Require exact +Z,-X,+Y,-Y calibration order",
            ));
        }
        bounded(
            direction.effective_tip_radius_mm,
            0.001,
            100.0,
            "effective_tip_radius_mm",
        )?;
        super::point(
            direction.contact_correction_mm,
            1e6,
            "contact_correction_mm",
        )?;
        let discrepancy = (direction.effective_tip_radius_mm - context.physical_tip_radius_mm)
            .abs()
            + super::norm(direction.contact_correction_mm)?;
        if discrepancy > context.pretravel_bound_mm {
            return Err(failure(
                FreshErrorCode::InvalidInput,
                "directional_calibration",
                "Radius discrepancy plus correction norm exceeds declared pretravel",
            ));
        }
    }
    let state = &context.controller_context;
    if !(1..=200).contains(&state.tool_number) || !(1..=200).contains(&state.h_number) {
        return Err(failure(
            FreshErrorCode::InvalidInput,
            "tool/H",
            "Tool and H numbers must be within1..200",
        ));
    }
    for (field, value) in [
        ("geometry_mm", state.geometry_mm),
        ("wear_mm", state.wear_mm),
        ("applied_tlo_mm", state.applied_tlo_mm),
        ("spindle_rpm", state.spindle_rpm),
        ("spindle_orientation_deg", state.spindle_orientation_deg),
        ("feed_override_percent", state.feed_override_percent),
    ] {
        bounded(value, -1e6, 1e6, field)?;
    }
    if (state.geometry_mm + state.wear_mm - state.applied_tlo_mm).abs() > 1e-6 {
        return Err(failure(
            FreshErrorCode::InvalidInput,
            "applied_tlo_mm",
            "Declared geometry+wear and applied TLO disagree by more than1e-6mm",
        ));
    }
    if let WcsSelection::G154 { p } = state.wcs.selection
        && !(1..=99).contains(&p)
    {
        return Err(failure(
            FreshErrorCode::InvalidInput,
            "wcs",
            "G154 requires explicit P within1..99",
        ));
    }
    for (field, values) in [
        ("wcs.translation_mm", state.wcs.translation_mm),
        ("g52_mm", state.g52_mm),
        ("g92_mm", state.g92_mm),
    ] {
        super::point(values, 1e6, field)?;
    }
    for value in state.wcs.angular_offsets_deg {
        bounded(
            value,
            -angle_budget,
            angle_budget,
            "wcs.angular_offsets_deg",
        )?;
    }
    if state.g52_mm != [0.0; 3]
        || state.g92_mm != [0.0; 3]
        || state.rotation_active
        || state.scaling_active
        || state.mirror_active
        || state.spindle_rpm != 0.0
        || !state.probe_on
        || state.feed_override_percent != 100.0
    {
        return Err(failure(FreshErrorCode::InvalidInput, "stationary controller context", "Require zero local offsets/inactive transforms, stopped spindle, probe on and100% override declarations"));
    }
    for mapping in [
        &context.angle_conversion.a_word_to_physical,
        &context.angle_conversion.b_word_to_physical,
    ] {
        bounded(
            mapping.zero_word_deg,
            -angle_budget,
            angle_budget,
            "angle_conversion.zero_word_deg",
        )?;
        super::identifier(&mapping.evidence_id, "angle_conversion.evidence_id")?;
    }
    Ok(())
}

/// Calls the unchanged checked A-only fitter once. Only an accepted original
/// bootstrap can create a model; a caller-supplied fitted report cannot.
pub fn freeze_a_axis(request: &FreezeAAxisRequest) -> Result<FrozenAAxisModel, FreshError> {
    super::identifier(&request.model_id, "model_id")?;
    bounded(
        request.fit.config.max_abs_angle_deg,
        1e-9,
        1e9,
        "max_abs_angle_deg",
    )?;
    validate_numeric_context(
        &request.numeric_context,
        request.fit.config.max_abs_angle_deg,
    )?;
    if request.numeric_context.identity != request.fit.context {
        return Err(failure(
            FreshErrorCode::NumericContextMismatch,
            "numeric_context.identity",
            "Numerical context identity must equal the original fit context",
        ));
    }
    if request.bootstrap_runs.is_empty() || request.bootstrap_runs.len() > super::MAX_STATIONS {
        return Err(failure(
            FreshErrorCode::CountBudget,
            "bootstrap_runs",
            "Require1..1024 explicitly covered source runs",
        ));
    }
    let mut run_ids = BTreeSet::new();
    let mut evidence_ids = BTreeSet::new();
    for run in &request.bootstrap_runs {
        validate_run(run)?;
        if !run_ids.insert(run.run_id.as_str())
            || !evidence_ids.insert(run.acquisition_evidence_id.as_str())
        {
            return Err(failure(
                FreshErrorCode::DuplicateIdentity,
                "bootstrap_runs",
                "Bootstrap run and acquisition-evidence IDs must each be unique",
            ));
        }
    }
    let fit_report = super::fit_a_axis(&request.fit).map_err(|error| FreshError {
        code: FreshErrorCode::FitRefused,
        field: "fit",
        row_id: None,
        message: error.to_string(),
        fit_error: Some(error),
    })?;
    // The original fitter has now bounded/validated all source rows before
    // this additional provenance set is allocated.
    let required_runs: BTreeSet<&str> = request
        .fit
        .training
        .iter()
        .chain(&request.fit.held_out)
        .map(|row| row.run_id.as_str())
        .collect();
    if run_ids != required_runs {
        return Err(failure(
            FreshErrorCode::BootstrapRunCoverage,
            "bootstrap_runs",
            "Provenance must cover every source run exactly once, with no unused runs",
        ));
    }
    let mut model = FrozenAAxisModel {
        model_id: request.model_id.clone(),
        fit_request: request.fit.clone(),
        fit_report,
        numeric_context: request.numeric_context.clone(),
        bootstrap_runs: request.bootstrap_runs.clone(),
        canonical_bytes: Vec::new(),
    };
    model.canonical_bytes = canonical_model(&model)?;
    Ok(model)
}

fn validate_binding(
    model: &FrozenAAxisModel,
    expected_id: &str,
    expected_bytes: &[u8],
    context: &ProbeNumericContext,
) -> Result<(), FreshError> {
    super::identifier(expected_id, "expected_model_id")?;
    if expected_bytes.len() > MAX_CANONICAL_BYTES {
        return Err(failure(
            FreshErrorCode::CanonicalBudget,
            "expected_model_canonical_bytes",
            "Expected model binding exceeds four MiB",
        ));
    }
    if expected_id != model.model_id || expected_bytes != model.canonical_bytes.as_slice() {
        return Err(failure(
            FreshErrorCode::ModelBindingMismatch,
            "expected model",
            "Model ID and full canonical bytes must both match the immutable model",
        ));
    }
    validate_numeric_context(context, model.fit_report.config.max_abs_angle_deg)?;
    if context != &model.numeric_context {
        return Err(failure(FreshErrorCode::NumericContextMismatch, "numeric_context", "Exact numeric calibration, conversion, modal and identity context must match; hashes/IDs alone are insufficient"));
    }
    Ok(())
}

fn validate_angles(model: &FrozenAAxisModel, a: f64, b: f64) -> Result<(), FreshError> {
    let budget = model.fit_report.config.max_abs_angle_deg;
    bounded(a, -budget, budget, "a_deg")?;
    bounded(b, -budget, budget, "b_deg")?;
    if b != 0.0 {
        return Err(failure(
            FreshErrorCode::UnsupportedInnerRotation,
            "b_deg",
            "This A-only nominal model requires explicit B=0",
        ));
    }
    Ok(())
}

fn nominal_center(model: &FrozenAAxisModel, a: f64) -> Result<MachineBallCenterMm, FreshError> {
    let point = model.fit_report.material_point_zero_pose_mm.0;
    let pivot = model.fit_report.outer_pivot_representative_mm.0;
    let (s, c) = super::sin_cos(a);
    let y = point[1] - pivot[1];
    let z = point[2] - pivot[2];
    let result = [
        point[0],
        super::sum([pivot[1], c * y, -s * z])?,
        super::sum([pivot[2], s * y, c * z])?,
    ];
    super::point(
        result,
        model.fit_report.config.numerical.max_abs_coordinate_mm,
        "predicted center",
    )?;
    Ok(MachineBallCenterMm(result))
}

pub fn predict_a_axis(
    model: &FrozenAAxisModel,
    request: &PredictionRequest,
) -> Result<BallCenterPrediction, FreshError> {
    validate_binding(
        model,
        &request.expected_model_id,
        &request.expected_model_canonical_bytes,
        &request.numeric_context,
    )?;
    validate_angles(model, request.a_deg, request.b_deg)?;
    let center_mm = nominal_center(model, request.a_deg)?;
    Ok(BallCenterPrediction {
        model_id: model.model_id.clone(),
        model_canonical_bytes: model.canonical_bytes.clone(),
        numeric_context: model.numeric_context.clone(),
        a_deg: request.a_deg,
        b_deg: request.b_deg,
        center_mm,
        axis_line_gauge: model.fit_report.gauge,
        unobservable: model.fit_report.unobservable,
        scope: SCOPE,
        machine_released: false,
    })
}

fn classify_orientation(model: &FrozenAAxisModel, a: f64) -> OrientationClass {
    let key = super::angle_key(a);
    let request = &model.fit_request;
    if request
        .training
        .iter()
        .any(|row| super::angle_key(row.a_deg) == key)
    {
        return OrientationClass::ExactTrainingRepeat;
    }
    if request
        .held_out
        .iter()
        .any(|row| super::angle_key(row.a_deg) == key)
    {
        return OrientationClass::ExactBootstrapHeldOutRepeat;
    }
    if request.training.iter().chain(&request.held_out).any(|row| {
        super::angle_key(key - super::angle_key(row.a_deg)).abs()
            < request.config.min_holdout_separation_deg
    }) {
        OrientationClass::WithinBootstrapExclusion
    } else {
        OrientationClass::SeparatedFromBootstrap
    }
}

/// Check a disjoint new batch against the same immutable nominal model. This
/// neither calls the fitter nor records state across validation calls.
pub fn validate_a_axis_fresh(
    model: &FrozenAAxisModel,
    request: &FreshValidationRequest,
) -> Result<FreshValidationReport, FreshError> {
    validate_binding(
        model,
        &request.expected_model_id,
        &request.expected_model_canonical_bytes,
        &request.numeric_context,
    )?;
    if request.observations.is_empty() || request.observations.len() > MAX_FRESH_OBSERVATIONS {
        return Err(failure(
            FreshErrorCode::CountBudget,
            "observations",
            "Require1..32 fresh observations",
        ));
    }
    bounded(request.max_residual_mm, 1e-12, 1e6, "max_residual_mm")?;
    if request.max_residual_mm > model.fit_report.config.max_held_out_residual_mm {
        return Err(failure(
            FreshErrorCode::ResidualGateTooLoose,
            "max_residual_mm",
            "Fresh nominal gate cannot exceed the frozen bootstrap held-out gate",
        ));
    }
    bounded(
        request.max_reported_angle_deviation_deg,
        0.0,
        1.0,
        "max_reported_angle_deviation_deg",
    )?;
    validate_run(&request.run)?;
    if model
        .bootstrap_runs
        .iter()
        .any(|run| run.run_id == request.run.run_id)
    {
        return Err(failure(
            FreshErrorCode::ReusedRun,
            "run_id",
            "Fresh run ID must be disjoint from all bootstrap runs",
        ));
    }
    if model
        .bootstrap_runs
        .iter()
        .any(|run| run.acquisition_evidence_id == request.run.acquisition_evidence_id)
    {
        return Err(failure(
            FreshErrorCode::ReusedEvidence,
            "acquisition_evidence_id",
            "Fresh acquisition evidence must differ from every bootstrap run receipt",
        ));
    }
    let bootstrap = model
        .fit_request
        .training
        .iter()
        .chain(&model.fit_request.held_out);
    let old_ids: BTreeSet<&str> = bootstrap.clone().map(|row| row.id.as_str()).collect();
    let old_evidence: BTreeSet<&str> = bootstrap
        .map(|row| row.center_evidence_id.as_str())
        .collect();
    let (mut ids, mut evidence) = (BTreeSet::new(), BTreeSet::new());
    let mut checks = Vec::with_capacity(request.observations.len());
    let mut residual_rows = Vec::with_capacity(request.observations.len());
    let mut maximum = 0.0_f64;
    let mut maximum_angle = 0.0_f64;
    for source in &request.observations {
        let observation = &source.observation;
        // Validate before cloning this ID into an error receipt.
        super::identifier(&observation.id, "observation.id")?;
        let check = (|| -> Result<FreshCenterCheck, FreshError> {
            super::identifier(&observation.center_evidence_id, "center_evidence_id")?;
            super::identifier(&observation.run_id, "observation.run_id")?;
            super::context(&observation.context)?;
            if observation.context != model.numeric_context.identity || observation.run_id != request.run.run_id {
                return Err(failure(FreshErrorCode::NumericContextMismatch, "observation context/run", "Every centre must name the frozen identity context and this fresh run"));
            }
            if old_ids.contains(observation.id.as_str()) || old_evidence.contains(observation.center_evidence_id.as_str()) {
                return Err(failure(FreshErrorCode::ReusedEvidence, "fresh observations", "Observation and centre-evidence IDs must be disjoint from all bootstrap rows"));
            }
            if !ids.insert(observation.id.as_str()) || !evidence.insert(observation.center_evidence_id.as_str()) {
                return Err(failure(FreshErrorCode::DuplicateIdentity, "fresh observations", "Fresh observation and centre-evidence IDs must each be unique within the batch"));
            }
            validate_angles(model, observation.a_deg, observation.b_deg)?;
            validate_angles(model, source.planned_a_deg, source.planned_b_deg)?;
            super::point(observation.center_mm.0, model.fit_report.config.numerical.max_abs_coordinate_mm, "observed center")?;
            let angular_delta = [observation.a_deg - source.planned_a_deg, observation.b_deg - source.planned_b_deg];
            if angular_delta.iter().any(|value| value.abs() > request.max_reported_angle_deviation_deg) {
                return Err(failure(FreshErrorCode::AngleDeviationExceeded, "reported angles", "Absolute unwrapped reported-minus-planned angle exceeds the declared gate"));
            }
            let predicted = nominal_center(model, observation.a_deg)?;
            let residual = super::difference(predicted.0, observation.center_mm.0);
            let distance = super::norm(residual)?;
            if distance > request.max_residual_mm {
                return Err(failure(FreshErrorCode::FreshResidualExceeded, "nominal residual", format!("Nominal position residual {}mm exceeds {}mm", distance, request.max_residual_mm)));
            }
            let residual = CenterResidual {
                id: observation.id.clone(), center_evidence_id: observation.center_evidence_id.clone(),
                run_id: observation.run_id.clone(), a_deg: observation.a_deg, b_deg: observation.b_deg,
                observed_mm: observation.center_mm, predicted_mm: predicted,
                predicted_minus_observed_mm: residual, norm_mm: distance,
            };
            Ok(FreshCenterCheck {
                source: source.clone(), planned_orientation_class: classify_orientation(model, source.planned_a_deg),
                observed_orientation_class: classify_orientation(model, observation.a_deg),
                reported_minus_planned_deg: angular_delta, residual,
            })
        })().map_err(|mut error| { error.row_id = Some(observation.id.clone()); error })?;
        maximum = maximum.max(check.residual.norm_mm);
        maximum_angle = maximum_angle
            .max(check.reported_minus_planned_deg[0].abs())
            .max(check.reported_minus_planned_deg[1].abs());
        residual_rows.push(check.residual.clone());
        checks.push(check);
    }
    let squared = super::sum(residual_rows.iter().map(|row| row.norm_mm * row.norm_mm))?;
    let rms = super::finite(
        (squared / residual_rows.len() as f64).sqrt(),
        "fresh RMS residual",
    )?;
    Ok(FreshValidationReport {
        schema: "rust-ball-probe-fresh-validation-v1",
        status: "fresh_nominal_prediction_check_accepted",
        model_id: model.model_id.clone(),
        model_canonical_bytes: model.canonical_bytes.clone(),
        numeric_context: model.numeric_context.clone(),
        run: request.run.clone(),
        observations: checks,
        residuals: ResidualSummary {
            rows: residual_rows,
            sum_squared_mm2: squared,
            rms_position_mm: rms,
            max_position_mm: maximum,
        },
        max_residual_mm: request.max_residual_mm,
        max_reported_angle_deviation_deg: request.max_reported_angle_deviation_deg,
        maximum_observed_angle_deviation_deg: maximum_angle,
        axis_line_gauge: model.fit_report.gauge,
        unobservable: model.fit_report.unobservable,
        refitted: false,
        scope: SCOPE,
        machine_released: false,
    })
}

// Deterministic bounded encoding only; no hashing or deserialization. Fixed
// order/tags and little-endian widths are independent of Rust struct layout.
struct Encoder {
    bytes: Vec<u8>,
}
impl Encoder {
    fn append(&mut self, bytes: &[u8]) -> Result<(), FreshError> {
        let size = self.bytes.len().checked_add(bytes.len()).ok_or_else(|| {
            failure(
                FreshErrorCode::CanonicalBudget,
                "canonical bytes",
                "Length overflow",
            )
        })?;
        if size > MAX_CANONICAL_BYTES {
            return Err(failure(
                FreshErrorCode::CanonicalBudget,
                "canonical bytes",
                "Model encoding exceeds four MiB",
            ));
        }
        self.bytes.try_reserve(bytes.len()).map_err(|_| {
            failure(
                FreshErrorCode::CanonicalBudget,
                "canonical bytes",
                "Cannot reserve bounded encoding storage",
            )
        })?;
        self.bytes.extend_from_slice(bytes);
        Ok(())
    }
    fn tag(&mut self, tag: u8) -> Result<(), FreshError> {
        self.append(&[tag])
    }
    fn count(&mut self, count: usize) -> Result<(), FreshError> {
        let count = u64::try_from(count).map_err(|_| {
            failure(
                FreshErrorCode::CanonicalBudget,
                "canonical count",
                "Count does not fit u64",
            )
        })?;
        self.append(&count.to_le_bytes())
    }
    fn text(&mut self, value: &str) -> Result<(), FreshError> {
        self.count(value.len())?;
        self.append(value.as_bytes())
    }
    fn number(&mut self, value: f64) -> Result<(), FreshError> {
        super::finite(value, "canonical number")?;
        let bits = (if value == 0.0 { 0.0 } else { value }).to_bits();
        self.append(&bits.to_le_bytes())
    }
    fn numbers(&mut self, values: &[f64]) -> Result<(), FreshError> {
        for value in values {
            self.number(*value)?;
        }
        Ok(())
    }
    fn boolean(&mut self, value: bool) -> Result<(), FreshError> {
        self.tag(u8::from(value))
    }
    fn identity(&mut self, value: &MeasurementContext) -> Result<(), FreshError> {
        self.tag(match value.basis {
            EvidenceBasis::SyntheticReference => 0,
            EvidenceBasis::MeasuredInputReference => 1,
        })?;
        for text in [
            &value.frame.id,
            &value.modal_context_id,
            &value.probe_id,
            &value.calibration_id,
            &value.conversion_evidence_id,
        ] {
            self.text(text)?;
        }
        Ok(())
    }
    fn observation(&mut self, value: &CenterObservation) -> Result<(), FreshError> {
        for text in [&value.id, &value.center_evidence_id, &value.run_id] {
            self.text(text)?;
        }
        self.identity(&value.context)?;
        self.numbers(&[value.a_deg, value.b_deg])?;
        self.numbers(&value.center_mm.0)
    }
    fn run(&mut self, value: &RunProvenance) -> Result<(), FreshError> {
        for text in [
            &value.run_id,
            &value.collector_id,
            &value.collector_epoch,
            &value.acquisition_evidence_id,
            &value.program_digest_label,
        ] {
            self.text(text)?;
        }
        Ok(())
    }
    fn numeric_context(&mut self, value: &ProbeNumericContext) -> Result<(), FreshError> {
        self.identity(&value.identity)?;
        for text in [&value.machine_id, &value.fixture_id, &value.sphere_id] {
            self.text(text)?;
        }
        self.numbers(&[
            value.sphere_radius_mm,
            value.physical_tip_radius_mm,
            value.pretravel_bound_mm,
            value.probing_feed_mm_min,
        ])?;
        self.numbers(&value.command_to_center_mm)?;
        self.numbers(&value.skip_to_center_mm)?;
        self.numbers(&value.current_to_center_mm)?;
        self.text(&value.current_conversion_id)?;
        for calibration in &value.directional_calibration {
            self.tag(match calibration.pole {
                Pole::TopZ => 0,
                Pole::NegativeX => 1,
                Pole::PositiveY => 2,
                Pole::NegativeY => 3,
            })?;
            self.number(calibration.effective_tip_radius_mm)?;
            self.numbers(&calibration.contact_correction_mm)?;
        }
        let state = &value.controller_context;
        self.count(usize::from(state.tool_number))?;
        self.count(usize::from(state.h_number))?;
        self.numbers(&[state.geometry_mm, state.wear_mm, state.applied_tlo_mm])?;
        match state.wcs.selection {
            WcsSelection::G54 => self.tag(0)?,
            WcsSelection::G55 => self.tag(1)?,
            WcsSelection::G56 => self.tag(2)?,
            WcsSelection::G57 => self.tag(3)?,
            WcsSelection::G58 => self.tag(4)?,
            WcsSelection::G59 => self.tag(5)?,
            WcsSelection::G154 { p } => {
                self.tag(6)?;
                self.tag(p)?;
            }
        }
        self.numbers(&state.wcs.translation_mm)?;
        self.numbers(&state.wcs.angular_offsets_deg)?;
        self.numbers(&state.g52_mm)?;
        self.numbers(&state.g92_mm)?;
        self.tag(match state.modes {
            StationaryProbeModes::MillimetresAbsoluteFeedPerMinuteCutterOffG43 => 0,
        })?;
        self.boolean(state.rotation_active)?;
        self.boolean(state.scaling_active)?;
        self.boolean(state.mirror_active)?;
        self.numbers(&[state.spindle_rpm, state.spindle_orientation_deg])?;
        self.boolean(state.probe_on)?;
        self.number(state.feed_override_percent)?;
        for mapping in [
            &value.angle_conversion.a_word_to_physical,
            &value.angle_conversion.b_word_to_physical,
        ] {
            self.tag(match mapping.sign {
                AxisSign::Positive => 0,
                AxisSign::Negative => 1,
            })?;
            self.number(mapping.zero_word_deg)?;
            self.text(&mapping.evidence_id)?;
        }
        Ok(())
    }
}

fn canonical_model(model: &FrozenAAxisModel) -> Result<Vec<u8>, FreshError> {
    let mut out = Encoder { bytes: Vec::new() };
    out.append(CANONICAL_DOMAIN)?;
    out.text(&model.model_id)?;
    let request = &model.fit_request;
    out.identity(&request.context)?;
    out.tag(match request.convention {
        super::PhysicalConvention::ActiveRxAThenLocalRzB => 0,
    })?;
    let config = request.config;
    out.numbers(&[
        config.numerical.rank_relative_tolerance,
        config.numerical.max_r_condition_inf,
        config.numerical.max_abs_coordinate_mm,
    ])?;
    out.count(config.max_stations)?;
    out.numbers(&[
        config.max_abs_angle_deg,
        config.min_holdout_separation_deg,
        config.max_training_residual_mm,
        config.max_held_out_residual_mm,
        config.outer_x_gauge_mm,
    ])?;
    for rows in [&request.training, &request.held_out] {
        out.count(rows.len())?;
        for row in rows {
            out.observation(row)?;
        }
    }
    out.numeric_context(&model.numeric_context)?;
    out.count(model.bootstrap_runs.len())?;
    for run in &model.bootstrap_runs {
        out.run(run)?;
    }
    out.numbers(&model.fit_report.material_point_zero_pose_mm.0)?;
    out.numbers(&model.fit_report.outer_pivot_representative_mm.0)?;
    out.numbers(&model.fit_report.axis_direction)?;
    out.number(model.fit_report.gauge.outer_x_mm)?;
    out.boolean(model.fit_report.gauge.estimated)?;
    Ok(out.bytes)
}

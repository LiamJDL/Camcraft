//! Original, bounded four-contact station planner. No controller code or motion
//! is executed. Bounds cover only an ideal sphere, spherical stylus and an
//! infinite +machine-Z cylindrical shaft under the declared centre uncertainty.

use super::{EvidenceBasis, MachineBallCenterMm, MachineFrameMm, PhysicalConvention};
use std::collections::BTreeSet;
use std::fmt;

pub const MAX_BOOTSTRAP_STATIONS: usize = 32;
pub const PLANNER_SCOPE: &str = "Conditional planned-centre sphere/tip/vertical-shaft geometry only. Command-reference reconstruction residuals are reported, but these bounds do not certify command-reference or decimal-NC clearance. No holder, podium, fixture, machine travel, controller, acquisition or hardware qualification. External entry, rotary links and exit require separate validation.";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShaftAxis {
    PositiveMachineZ,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CartesianAxis {
    X,
    Y,
    Z,
}

impl CartesianAxis {
    pub fn index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pole {
    TopZ,
    NegativeX,
    PositiveY,
    NegativeY,
}

pub const POLE_ORDER: [Pole; 4] = [
    Pole::TopZ,
    Pole::NegativeX,
    Pole::PositiveY,
    Pole::NegativeY,
];

impl Pole {
    pub fn axis(self) -> CartesianAxis {
        match self {
            Self::TopZ => CartesianAxis::Z,
            Self::NegativeX => CartesianAxis::X,
            Self::PositiveY | Self::NegativeY => CartesianAxis::Y,
        }
    }
    pub fn outward_sign(self) -> f64 {
        match self {
            Self::TopZ | Self::PositiveY => 1.0,
            Self::NegativeX | Self::NegativeY => -1.0,
        }
    }
    pub fn outward_normal(self) -> [f64; 3] {
        let mut value = [0.0; 3];
        value[self.axis().index()] = self.outward_sign();
        value
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BootstrapRole {
    Training,
    HeldOut,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnloadedStylusCenterMm(pub [f64; 3]);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CommandReferencePointMm(pub [f64; 3]);

/// A floating-point readback of the declared additive conversion, not an
/// interval bound on its exact-real error and not a decimal-NC simulation.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandMappingReceipt {
    pub planned_center_mm: UnloadedStylusCenterMm,
    pub command_point_mm: CommandReferencePointMm,
    pub reconstructed_center_mm: UnloadedStylusCenterMm,
    pub reconstructed_minus_planned_mm: [f64; 3],
    pub reconstruction_residual_norm_mm: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ProbeEnvelope {
    pub id: String,
    pub physical_tip_radius_mm: f64,
    pub shaft_radius_mm: f64,
    pub mechanical_overtravel_mm: f64,
    pub stopping_allowance_mm: f64,
    pub pretravel_bound_mm: f64,
    pub command_to_center_mm: [f64; 3],
    pub shaft_axis: ShaftAxis,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SearchLimits {
    pub center_uncertainty_mm: f64,
    pub standoff_mm: f64,
    pub search_inside_mm: f64,
    pub minimum_clearance_mm: f64,
    pub minimum_trigger_travel_mm: f64,
    pub endpoint_margin_mm: f64,
    pub protected_feed_mm_min: f64,
    pub probe_feed_mm_min: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanNumericPolicy {
    pub max_abs_coordinate_mm: f64,
    pub max_abs_angle_deg: f64,
    pub min_holdout_separation_deg: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BootstrapStationSpec {
    pub id: String,
    pub role: BootstrapRole,
    pub a_deg: f64,
    pub b_deg: f64,
    pub approximate_center_mm: MachineBallCenterMm,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BootstrapPlanRequest {
    pub basis: EvidenceBasis,
    pub frame: MachineFrameMm,
    pub convention: PhysicalConvention,
    pub sphere_radius_mm: f64,
    pub probe: ProbeEnvelope,
    pub limits: SearchLimits,
    pub numeric: PlanNumericPolicy,
    pub stations: Vec<BootstrapStationSpec>,
}

/// These are required external facts/actions, not asserted completed checks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Requirement {
    QualifiedDatumConversionAndCalibration,
    QualifiedWholeAssemblyAndRotaryClearance,
    PhysicalAxesStationaryAndRotaryClamped,
    ProbeOnAndClear,
    AbsoluteFeedPerMinuteWithoutCutterCompensation,
    QualifiedUnexpectedHitProtection,
    QualifiedFiniteSearchAndNoHitStop,
    NoRotaryMotionDuringSearch,
    SynchronizedRawCaptureBeforeAnyFurtherMotion,
    FreshTriggerContextAndSearchWindowEvidence,
    WithdrawFromActualStopOnSearchAxisOnly,
    QualifiedTriggeredReleaseAndClearAfter,
    SeparateVerifiedRetractedIndexOrTrackingLink,
}

const ENTRY_REQUIREMENTS: &[Requirement] = &[
    Requirement::QualifiedDatumConversionAndCalibration,
    Requirement::QualifiedWholeAssemblyAndRotaryClearance,
    Requirement::PhysicalAxesStationaryAndRotaryClamped,
    Requirement::ProbeOnAndClear,
    Requirement::AbsoluteFeedPerMinuteWithoutCutterCompensation,
];
const LINK_REQUIREMENTS: &[Requirement] = &[Requirement::QualifiedUnexpectedHitProtection];
const SEARCH_REQUIREMENTS: &[Requirement] = &[
    Requirement::QualifiedFiniteSearchAndNoHitStop,
    Requirement::NoRotaryMotionDuringSearch,
];
const CAPTURE_REQUIREMENTS: &[Requirement] = &[
    Requirement::SynchronizedRawCaptureBeforeAnyFurtherMotion,
    Requirement::FreshTriggerContextAndSearchWindowEvidence,
];
const RELEASE_REQUIREMENTS: &[Requirement] = &[
    Requirement::WithdrawFromActualStopOnSearchAxisOnly,
    Requirement::QualifiedTriggeredReleaseAndClearAfter,
];
const EXIT_REQUIREMENTS: &[Requirement] =
    &[Requirement::SeparateVerifiedRetractedIndexOrTrackingLink];

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CaptureRef {
    pub station_id: String,
    pub pole: Pole,
    /// Globally one-based in the preserved station and pole order.
    pub sequence: u16,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ExternalStationEntry {
    pub a_deg: f64,
    pub b_deg: f64,
    pub hover_center_mm: UnloadedStylusCenterMm,
    pub hover_command_mm: CommandReferencePointMm,
    pub required: &'static [Requirement],
}

#[derive(Clone, Debug, PartialEq)]
pub struct ProtectedAxisLink {
    pub axis: CartesianAxis,
    pub from_center_mm: UnloadedStylusCenterMm,
    pub to_center_mm: UnloadedStylusCenterMm,
    pub from_command_mm: CommandReferencePointMm,
    pub to_command_mm: CommandReferencePointMm,
    pub feed_mm_min: f64,
    pub ideal_tip_clearance_lower_mm: f64,
    pub ideal_shaft_clearance_lower_mm: f64,
    pub required: &'static [Requirement],
}

#[derive(Clone, Debug, PartialEq)]
pub struct TouchPlan {
    pub capture: CaptureRef,
    pub axis: CartesianAxis,
    pub outward_sign: f64,
    pub outward_normal: [f64; 3],
    pub inward_direction: [f64; 3],
    pub prepoint_center_mm: UnloadedStylusCenterMm,
    pub endpoint_center_mm: UnloadedStylusCenterMm,
    /// Rounded endpoint - outward_sign * stopping_allowance, before any
    /// one-ULP outward enlargement of this auxiliary envelope.
    pub stop_candidate_center_mm: UnloadedStylusCenterMm,
    /// Exact target axis = candidate axis + this TwoSum residual (real sum).
    pub stop_candidate_roundoff_mm: f64,
    pub stop_envelope_outward_adjustment_mm: f64,
    pub stop_envelope_rounding_steps: u8,
    /// Auxiliary possible-stop extent, never an additional search command.
    pub stop_extension_center_mm: UnloadedStylusCenterMm,
    pub prepoint_command_mm: CommandReferencePointMm,
    pub endpoint_command_mm: CommandReferencePointMm,
    pub stop_extension_command_mm: CommandReferencePointMm,
    pub feed_mm_min: f64,
    pub nominal_search_distance_mm: f64,
    pub represented_search_distance_mm: f64,
    pub represented_stopping_extension_mm: f64,
    pub represented_prepoint_clearance_lower_mm: f64,
    pub represented_minimum_trigger_travel_mm: f64,
    pub represented_endpoint_margin_mm: f64,
    pub represented_max_failed_skip_penetration_with_stop_mm: f64,
    pub ideal_shaft_clearance_lower_mm: f64,
    pub required: &'static [Requirement],
}

#[derive(Clone, Debug, PartialEq)]
pub struct CaptureAndValidate {
    pub capture: CaptureRef,
    pub required: &'static [Requirement],
}

/// The actual captured stop is the start. No guessed nominal contact coordinate
/// or fixed nominal retract delta is supplied. Only this one command axis moves.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleaseSearchAxis {
    pub from_actual_captured_stop: CaptureRef,
    pub axis: CartesianAxis,
    pub outward_sign: f64,
    pub target_command_axis_mm: f64,
    pub target_center_mm: UnloadedStylusCenterMm,
    pub target_command_mm: CommandReferencePointMm,
    pub feed_mm_min: f64,
    pub required: &'static [Requirement],
}

#[derive(Clone, Debug, PartialEq)]
pub struct ExternalStationExit {
    pub hover_center_mm: UnloadedStylusCenterMm,
    pub hover_command_mm: CommandReferencePointMm,
    pub required: &'static [Requirement],
}

#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::large_enum_variant)] // a short list per station, built once
pub enum StationAction {
    ExternalEntry(ExternalStationEntry),
    ProtectedAxisLink(ProtectedAxisLink),
    StationaryProbeSearch(TouchPlan),
    CaptureAndValidate(CaptureAndValidate),
    ReleaseSearchAxis(ReleaseSearchAxis),
    ExternalExit(ExternalStationExit),
}

#[derive(Clone, Debug, PartialEq)]
pub struct PlannedBootstrapStation {
    pub id: String,
    pub role: BootstrapRole,
    pub a_deg: f64,
    pub b_deg: f64,
    pub approximate_center_mm: MachineBallCenterMm,
    pub hover_center_mm: UnloadedStylusCenterMm,
    pub hover_command_mm: CommandReferencePointMm,
    pub touches: Vec<TouchPlan>,
    pub actions: Vec<StationAction>,
    /// Every distinct centre used by the station, in first-occurrence order.
    pub command_mappings: Vec<CommandMappingReceipt>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct BootstrapStationPlan {
    pub schema: &'static str,
    pub basis: EvidenceBasis,
    pub frame: MachineFrameMm,
    pub convention: PhysicalConvention,
    pub sphere_radius_mm: f64,
    pub probe: ProbeEnvelope,
    pub limits: SearchLimits,
    pub numeric: PlanNumericPolicy,
    pub stations: Vec<PlannedBootstrapStation>,
    pub pole_order: [Pole; 4],
    pub touch_count: usize,
    pub interstation_motion_supplied: bool,
    pub command_reference_clearance_certified: bool,
    pub scope: &'static str,
    pub machine_released: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanErrorCode {
    InvalidInput,
    CountBudget,
    DuplicateIdentity,
    RangeRefusal,
    UnsupportedInnerRotation,
    InsufficientOrientations,
    HoldoutNotIndependent,
    SearchRefusal,
    OvertravelRefusal,
    ClearanceRefusal,
    GeometryResolution,
    NumericRefusal,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PlanError {
    pub code: PlanErrorCode,
    pub field: &'static str,
    pub station_id: Option<String>,
    pub pole: Option<Pole>,
    pub message: String,
}

impl fmt::Display for PlanError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} at {}: {}", self.code, self.field, self.message)
    }
}
impl std::error::Error for PlanError {}

impl From<super::FitError> for PlanError {
    fn from(source: super::FitError) -> Self {
        let code = match source.code {
            super::ErrorCode::InvalidInput => PlanErrorCode::InvalidInput,
            super::ErrorCode::RangeRefusal => PlanErrorCode::RangeRefusal,
            _ => PlanErrorCode::NumericRefusal,
        };
        failure(code, source.field, source.message)
    }
}

fn failure(code: PlanErrorCode, field: &'static str, message: impl Into<String>) -> PlanError {
    PlanError {
        code,
        field,
        station_id: None,
        pole: None,
        message: message.into(),
    }
}

fn bounded(value: f64, low: f64, high: f64, field: &'static str) -> Result<(), PlanError> {
    super::bounded(value, low, high, field).map_err(Into::into)
}

fn positive(value: f64, high: f64, field: &'static str) -> Result<(), PlanError> {
    bounded(value, 0.0, high, field)?;
    if value == 0.0 {
        return Err(failure(
            PlanErrorCode::RangeRefusal,
            field,
            "Require a strictly positive value",
        ));
    }
    Ok(())
}

fn checked_point(value: [f64; 3], budget: f64, field: &'static str) -> Result<(), PlanError> {
    super::point(value, budget, field).map_err(Into::into)
}

fn delta(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn point_at(start: [f64; 3], direction: [f64; 3], t: f64) -> [f64; 3] {
    [
        start[0] + t * direction[0],
        start[1] + t * direction[1],
        start[2] + t * direction[2],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> Result<f64, PlanError> {
    super::sum(a.into_iter().zip(b).map(|(x, y)| x * y)).map_err(Into::into)
}

/// General TwoSum: for these bounded finite inputs, high + low equals the
/// exact sum of the two input f64 values. Keep the operations unreassociated.
fn two_sum(a: f64, b: f64) -> Result<(f64, f64), PlanError> {
    let high = super::finite(a + b, "auxiliary stop candidate")?;
    let b_virtual = high - a;
    let low = (a - (high - b_virtual)) + (b - b_virtual);
    Ok((high, super::finite(low, "auxiliary stop roundoff")?))
}

fn command_point(
    value: [f64; 3],
    request: &BootstrapPlanRequest,
) -> Result<CommandReferencePointMm, PlanError> {
    let result = delta(value, request.probe.command_to_center_mm);
    checked_point(
        result,
        request.numeric.max_abs_coordinate_mm,
        "derived command reference",
    )?;
    Ok(CommandReferencePointMm(result))
}

fn command_receipt(
    value: [f64; 3],
    request: &BootstrapPlanRequest,
) -> Result<CommandMappingReceipt, PlanError> {
    let command = command_point(value, request)?;
    let offset = request.probe.command_to_center_mm;
    let reconstructed = [
        command.0[0] + offset[0],
        command.0[1] + offset[1],
        command.0[2] + offset[2],
    ];
    checked_point(
        reconstructed,
        request.numeric.max_abs_coordinate_mm,
        "reconstructed command centre",
    )?;
    let residual = delta(reconstructed, value);
    Ok(CommandMappingReceipt {
        planned_center_mm: UnloadedStylusCenterMm(value),
        command_point_mm: command,
        reconstructed_center_mm: UnloadedStylusCenterMm(reconstructed),
        reconstructed_minus_planned_mm: residual,
        reconstruction_residual_norm_mm: super::norm(residual)?,
    })
}

fn segment_distance(start: [f64; 3], end: [f64; 3], center: [f64; 3]) -> Result<f64, PlanError> {
    let d = delta(end, start);
    let ac = delta(start, center);
    let denominator = dot(d, d)?;
    let t = if denominator == 0.0 {
        0.0
    } else {
        super::finite(-dot(ac, d)? / denominator, "segment minimizer")?.clamp(0.0, 1.0)
    };
    super::norm(point_at(ac, d, t)).map_err(Into::into)
}

fn shaft_distance(start: [f64; 3], end: [f64; 3], center: [f64; 3]) -> Result<f64, PlanError> {
    let v = delta(start, center);
    let d = delta(end, start);
    let mut cuts = vec![0.0, 1.0];
    if d[2] != 0.0 {
        let t = super::finite(-v[2] / d[2], "shaft plane crossing")?;
        if t > 0.0 && t < 1.0 {
            cuts.insert(1, t);
        }
    }
    let mut best = f64::INFINITY;
    for interval in cuts.windows(2) {
        let (lo, hi) = (interval[0], interval[1]);
        let count = if v[2] + (lo + hi) * 0.5 * d[2] > 0.0 {
            3
        } else {
            2
        };
        let denominator = super::sum((0..count).map(|j| d[j] * d[j]))?;
        let mut candidates = vec![lo, hi];
        if denominator != 0.0 {
            let numerator = super::sum((0..count).map(|j| v[j] * d[j]))?;
            candidates
                .push(super::finite(-numerator / denominator, "shaft minimizer")?.clamp(lo, hi));
        }
        for t in candidates {
            let p = point_at(v, d, t);
            best = best.min(super::norm([p[0], p[1], p[2].max(0.0)])?);
        }
    }
    super::finite(best, "shaft distance").map_err(Into::into)
}

fn validate_geometry(request: &BootstrapPlanRequest) -> Result<(), PlanError> {
    let p = &request.probe;
    let l = request.limits;
    super::identifier(&request.frame.id, "frame.id")?;
    super::identifier(&p.id, "probe.id")?;
    bounded(
        request.numeric.max_abs_coordinate_mm,
        1e-9,
        1e6,
        "max_abs_coordinate_mm",
    )?;
    bounded(
        request.numeric.max_abs_angle_deg,
        1e-9,
        1e6,
        "max_abs_angle_deg",
    )?;
    bounded(
        request.numeric.min_holdout_separation_deg,
        1e-9,
        180.0,
        "min_holdout_separation_deg",
    )?;
    bounded(request.sphere_radius_mm, 0.001, 1000.0, "sphere_radius_mm")?;
    bounded(
        p.physical_tip_radius_mm,
        0.001,
        100.0,
        "physical_tip_radius_mm",
    )?;
    positive(
        p.shaft_radius_mm,
        p.physical_tip_radius_mm,
        "shaft_radius_mm",
    )?;
    positive(p.mechanical_overtravel_mm, 20.0, "mechanical_overtravel_mm")?;
    positive(
        p.stopping_allowance_mm,
        p.mechanical_overtravel_mm,
        "stopping_allowance_mm",
    )?;
    bounded(
        p.pretravel_bound_mm,
        0.0,
        p.physical_tip_radius_mm,
        "pretravel_bound_mm",
    )?;
    checked_point(
        p.command_to_center_mm,
        request.numeric.max_abs_coordinate_mm,
        "command_to_center_mm",
    )?;
    for (name, value) in [
        ("center_uncertainty_mm", l.center_uncertainty_mm),
        ("standoff_mm", l.standoff_mm),
        ("search_inside_mm", l.search_inside_mm),
        ("minimum_clearance_mm", l.minimum_clearance_mm),
        ("minimum_trigger_travel_mm", l.minimum_trigger_travel_mm),
        ("endpoint_margin_mm", l.endpoint_margin_mm),
        ("protected_feed_mm_min", l.protected_feed_mm_min),
        ("probe_feed_mm_min", l.probe_feed_mm_min),
    ] {
        positive(value, 10000.0, name)?;
    }
    let rho = request.sphere_radius_mm + p.physical_tip_radius_mm;
    let (e, inside, gap) = (l.center_uncertainty_mm, l.search_inside_mm, l.standoff_mm);
    if e >= rho || inside >= rho - e || inside <= e + p.pretravel_bound_mm {
        return Err(failure(
            PlanErrorCode::SearchRefusal,
            "finite search",
            "Centre uncertainty/pretravel does not fit the near-side search",
        ));
    }
    if rho - inside - p.stopping_allowance_mm <= e {
        return Err(failure(
            PlanErrorCode::SearchRefusal,
            "stopping envelope",
            "Stop extension can cross the true closest-approach plane",
        ));
    }
    if gap - e < l.minimum_clearance_mm
        || gap - e - p.pretravel_bound_mm < l.minimum_trigger_travel_mm
    {
        return Err(failure(
            PlanErrorCode::SearchRefusal,
            "prepoint",
            "Prepoint lacks required clearance or earliest-trigger travel",
        ));
    }
    if inside - e - p.pretravel_bound_mm < l.endpoint_margin_mm {
        return Err(failure(
            PlanErrorCode::SearchRefusal,
            "endpoint",
            "Latest possible trigger is too close to the endpoint",
        ));
    }
    if inside + e + p.stopping_allowance_mm > p.mechanical_overtravel_mm {
        return Err(failure(
            PlanErrorCode::OvertravelRefusal,
            "mechanical overtravel",
            "Full missed-skip penetration plus stopping exceeds the declared budget",
        ));
    }
    Ok(())
}

fn push_link(
    actions: &mut Vec<StationAction>,
    start: [f64; 3],
    end: [f64; 3],
    center: [f64; 3],
    request: &BootstrapPlanRequest,
) -> Result<(), PlanError> {
    if start == end {
        return Ok(());
    }
    checked_point(start, request.numeric.max_abs_coordinate_mm, "link start")?;
    checked_point(end, request.numeric.max_abs_coordinate_mm, "link end")?;
    let changed: Vec<usize> = (0..3).filter(|i| start[*i] != end[*i]).collect();
    if changed.len() != 1 {
        return Err(failure(
            PlanErrorCode::GeometryResolution,
            "protected link",
            "Link must change exactly one Cartesian axis",
        ));
    }
    let axis = [CartesianAxis::X, CartesianAxis::Y, CartesianAxis::Z][changed[0]];
    let tip_gap = segment_distance(start, end, center)?
        - request.sphere_radius_mm
        - request.probe.physical_tip_radius_mm
        - request.limits.center_uncertainty_mm;
    let shaft_gap = shaft_distance(start, end, center)?
        - request.sphere_radius_mm
        - request.probe.shaft_radius_mm
        - request.limits.center_uncertainty_mm;
    super::finite(tip_gap, "tip gap")?;
    super::finite(shaft_gap, "shaft gap")?;
    if tip_gap < request.limits.minimum_clearance_mm
        || shaft_gap < request.limits.minimum_clearance_mm
    {
        return Err(failure(
            PlanErrorCode::ClearanceRefusal,
            "protected link",
            "Whole represented tip/shaft segment violates declared clearance",
        ));
    }
    let from_command = command_point(start, request)?;
    let to_command = command_point(end, request)?;
    let k = axis.index();
    let source_delta = end[k] - start[k];
    let command_delta = to_command.0[k] - from_command.0[k];
    if command_delta == 0.0
        || source_delta.is_sign_positive() != command_delta.is_sign_positive()
        || (0..3).any(|j| j != k && from_command.0[j] != to_command.0[j])
    {
        return Err(failure(
            PlanErrorCode::GeometryResolution,
            "command protected link",
            "Command conversion lost the represented one-axis link direction",
        ));
    }
    actions.push(StationAction::ProtectedAxisLink(ProtectedAxisLink {
        axis,
        from_center_mm: UnloadedStylusCenterMm(start),
        to_center_mm: UnloadedStylusCenterMm(end),
        from_command_mm: from_command,
        to_command_mm: to_command,
        feed_mm_min: request.limits.protected_feed_mm_min,
        ideal_tip_clearance_lower_mm: tip_gap,
        ideal_shaft_clearance_lower_mm: shaft_gap,
        required: LINK_REQUIREMENTS,
    }));
    Ok(())
}

fn touch_plan(
    request: &BootstrapPlanRequest,
    station: &BootstrapStationSpec,
    pole: Pole,
    sequence: u16,
) -> Result<TouchPlan, PlanError> {
    let center = station.approximate_center_mm.0;
    let axis = pole.axis();
    let k = axis.index();
    let sign = pole.outward_sign();
    let rho = request.sphere_radius_mm + request.probe.physical_tip_radius_mm;
    let l = request.limits;
    let p = &request.probe;
    let (mut pre, mut end) = (center, center);
    pre[k] += sign * (rho + l.standoff_mm);
    end[k] += sign * (rho - l.search_inside_mm);
    // Construct the AUXILIARY possible-stop envelope from the actual returned
    // search endpoint. This does not extend the commanded search. The error-
    // free residual identifies whether its rounded candidate lies inside the
    // exact endpoint - sign*allowance target; one adjacent f64 then encloses it.
    let (candidate_axis, stop_roundoff) = two_sum(end[k], -sign * p.stopping_allowance_mm)?;
    let mut stop_candidate = end;
    stop_candidate[k] = candidate_axis;
    for (label, point) in [
        ("prepoint", pre),
        ("endpoint", end),
        ("auxiliary stop candidate", stop_candidate),
    ] {
        checked_point(point, request.numeric.max_abs_coordinate_mm, label)?;
    }
    let (lp, le, initial_ls) = (
        sign * (pre[k] - center[k]),
        sign * (end[k] - center[k]),
        sign * (stop_candidate[k] - center[k]),
    );
    if !(lp > le && le > initial_ls) {
        return Err(failure(
            PlanErrorCode::GeometryResolution,
            "finite search",
            "Required search or stop extension collapsed or reversed in represented coordinates",
        ));
    }
    let mut stop = stop_candidate;
    let stop_rounding_steps = u8::from(sign * stop_roundoff < 0.0);
    if stop_rounding_steps != 0 {
        stop[k] = if sign > 0.0 {
            stop[k].next_down()
        } else {
            stop[k].next_up()
        };
    }
    checked_point(stop, request.numeric.max_abs_coordinate_mm, "outward auxiliary stop extent")?;
    let stop_adjustment = sign * (stop_candidate[k] - stop[k]);
    let ls = sign * (stop[k] - center[k]);
    // Direct subtraction remains the displayed distance; TwoSum above decides
    // the exact side of the target, since subtraction can itself round upward.
    let represented_stop = sign * (end[k] - stop[k]);
    if represented_stop < p.stopping_allowance_mm || le.partial_cmp(&ls) != Some(std::cmp::Ordering::Greater) || stop_adjustment < 0.0 {
        return Err(failure(
            PlanErrorCode::GeometryResolution,
            "represented stopping allowance",
            "Auxiliary outward rounding failed to preserve stopping coverage and direction",
        ));
    }
    let e = l.center_uncertainty_mm;
    let pre_clearance = lp - rho - e;
    let earliest = lp - rho - e - p.pretravel_bound_mm;
    let endpoint_margin = rho - p.pretravel_bound_mm - e - le;
    let penetration = rho + e - ls;
    if ls <= e
        || pre_clearance < l.minimum_clearance_mm
        || earliest < l.minimum_trigger_travel_mm
        || endpoint_margin < l.endpoint_margin_mm
    {
        return Err(failure(
            PlanErrorCode::SearchRefusal,
            "represented search",
            "Returned endpoints fail the near-side, prepoint or trigger-window bound",
        ));
    }
    if penetration > p.mechanical_overtravel_mm {
        return Err(failure(
            PlanErrorCode::OvertravelRefusal,
            "represented overtravel",
            "Returned stop extension exceeds the mechanical-overtravel budget",
        ));
    }
    let shaft_gap =
        shaft_distance(pre, stop, center)? - request.sphere_radius_mm - p.shaft_radius_mm - e;
    if shaft_gap < l.minimum_clearance_mm {
        return Err(failure(PlanErrorCode::ClearanceRefusal, "full search and stop", "Infinite upward shaft can meet the sphere within the complete represented search/stop segment"));
    }
    let normal = pole.outward_normal();
    let pre_command = command_point(pre, request)?;
    let end_command = command_point(end, request)?;
    let stop_command = command_point(stop, request)?;
    // A translated command reference may itself lose resolution. Its intended
    // single-axis order and nonmoving coordinates must remain represented.
    if !(sign * (pre_command.0[k] - end_command.0[k]) > 0.0
        && sign * (end_command.0[k] - stop_command.0[k]) > 0.0)
        || (0..3).any(|j| {
            j != k
                && (pre_command.0[j] != end_command.0[j] || end_command.0[j] != stop_command.0[j])
        })
    {
        return Err(failure(
            PlanErrorCode::GeometryResolution,
            "command search",
            "Command-reference conversion lost required one-axis search/stop order",
        ));
    }
    Ok(TouchPlan {
        capture: CaptureRef {
            station_id: station.id.clone(),
            pole,
            sequence,
        },
        axis,
        outward_sign: sign,
        outward_normal: normal,
        inward_direction: normal.map(|x| -x),
        prepoint_center_mm: UnloadedStylusCenterMm(pre),
        endpoint_center_mm: UnloadedStylusCenterMm(end),
        stop_candidate_center_mm: UnloadedStylusCenterMm(stop_candidate),
        stop_candidate_roundoff_mm: stop_roundoff,
        stop_envelope_outward_adjustment_mm: stop_adjustment,
        stop_envelope_rounding_steps: stop_rounding_steps,
        stop_extension_center_mm: UnloadedStylusCenterMm(stop),
        prepoint_command_mm: pre_command,
        endpoint_command_mm: end_command,
        stop_extension_command_mm: stop_command,
        feed_mm_min: l.probe_feed_mm_min,
        nominal_search_distance_mm: l.standoff_mm + l.search_inside_mm,
        represented_search_distance_mm: lp - le,
        represented_stopping_extension_mm: represented_stop,
        represented_prepoint_clearance_lower_mm: pre_clearance,
        represented_minimum_trigger_travel_mm: earliest,
        represented_endpoint_margin_mm: endpoint_margin,
        represented_max_failed_skip_penetration_with_stop_mm: penetration,
        ideal_shaft_clearance_lower_mm: shaft_gap,
        required: SEARCH_REQUIREMENTS,
    })
}

fn station_plan(
    request: &BootstrapPlanRequest,
    station: &BootstrapStationSpec,
    station_index: usize,
) -> Result<PlannedBootstrapStation, PlanError> {
    let center = station.approximate_center_mm.0;
    let rho = request.sphere_radius_mm + request.probe.physical_tip_radius_mm;
    let hover = [
        center[0],
        center[1],
        center[2] + (rho + request.limits.standoff_mm),
    ];
    checked_point(hover, request.numeric.max_abs_coordinate_mm, "hover")?;
    let hover_command = command_point(hover, request)?;
    let mut actions = vec![StationAction::ExternalEntry(ExternalStationEntry {
        a_deg: station.a_deg,
        b_deg: station.b_deg,
        hover_center_mm: UnloadedStylusCenterMm(hover),
        hover_command_mm: hover_command,
        required: ENTRY_REQUIREMENTS,
    })];
    let mut touches = Vec::with_capacity(4);
    for (j, pole) in POLE_ORDER.iter().copied().enumerate() {
        let mut build = || -> Result<TouchPlan, PlanError> {
            let touch = touch_plan(request, station, pole, (station_index * 4 + j + 1) as u16)?;
            let pre = touch.prepoint_center_mm.0;
            let above = [pre[0], pre[1], hover[2]];
            push_link(&mut actions, hover, above, center, request)?;
            push_link(&mut actions, above, pre, center, request)?;
            actions.push(StationAction::StationaryProbeSearch(touch.clone()));
            actions.push(StationAction::CaptureAndValidate(CaptureAndValidate {
                capture: touch.capture.clone(),
                required: CAPTURE_REQUIREMENTS,
            }));
            actions.push(StationAction::ReleaseSearchAxis(ReleaseSearchAxis {
                from_actual_captured_stop: touch.capture.clone(),
                axis: touch.axis,
                outward_sign: touch.outward_sign,
                target_command_axis_mm: touch.prepoint_command_mm.0[touch.axis.index()],
                target_center_mm: touch.prepoint_center_mm,
                target_command_mm: touch.prepoint_command_mm,
                feed_mm_min: request.limits.protected_feed_mm_min,
                required: RELEASE_REQUIREMENTS,
            }));
            push_link(&mut actions, pre, above, center, request)?;
            push_link(&mut actions, above, hover, center, request)?;
            Ok(touch)
        };
        touches.push(build().map_err(|mut error| {
            error.pole = Some(pole);
            error
        })?);
    }
    actions.push(StationAction::ExternalExit(ExternalStationExit {
        hover_center_mm: UnloadedStylusCenterMm(hover),
        hover_command_mm: hover_command,
        required: EXIT_REQUIREMENTS,
    }));
    let mut used = Vec::new();
    for action in &actions {
        let positions = match action {
            StationAction::ExternalEntry(row) => vec![row.hover_center_mm.0],
            StationAction::ProtectedAxisLink(row) => vec![row.from_center_mm.0, row.to_center_mm.0],
            StationAction::StationaryProbeSearch(row) => vec![
                row.prepoint_center_mm.0,
                row.endpoint_center_mm.0,
                row.stop_extension_center_mm.0,
            ],
            StationAction::CaptureAndValidate(_) => Vec::new(),
            StationAction::ReleaseSearchAxis(row) => vec![row.target_center_mm.0],
            StationAction::ExternalExit(row) => vec![row.hover_center_mm.0],
        };
        for position in positions {
            if !used.contains(&position) {
                used.push(position);
            }
        }
    }
    let command_mappings = used
        .into_iter()
        .map(|value| command_receipt(value, request))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(PlannedBootstrapStation {
        id: station.id.clone(),
        role: station.role,
        a_deg: station.a_deg,
        b_deg: station.b_deg,
        approximate_center_mm: station.approximate_center_mm,
        hover_center_mm: UnloadedStylusCenterMm(hover),
        hover_command_mm: hover_command,
        touches,
        actions,
        command_mappings,
    })
}

/// Build the bootstrap station geometry only. No moves are supplied between
/// stations; no prerequisites are marked satisfied. Returns no partial plan.
pub fn plan_bootstrap_stations(
    request: &BootstrapPlanRequest,
) -> Result<BootstrapStationPlan, PlanError> {
    if !(3..=MAX_BOOTSTRAP_STATIONS).contains(&request.stations.len()) {
        return Err(failure(
            PlanErrorCode::CountBudget,
            "stations",
            "Require 3..32 bootstrap stations",
        ));
    }
    validate_geometry(request)?;
    let mut ids = BTreeSet::new();
    let (mut training, mut held_out) = (Vec::new(), Vec::new());
    for station in &request.stations {
        super::identifier(&station.id, "station.id")?;
        if !ids.insert(&station.id) {
            return Err(failure(
                PlanErrorCode::DuplicateIdentity,
                "station.id",
                "Station IDs must be unique",
            ));
        }
        bounded(
            station.a_deg,
            -request.numeric.max_abs_angle_deg,
            request.numeric.max_abs_angle_deg,
            "station.a_deg",
        )?;
        bounded(
            station.b_deg,
            -request.numeric.max_abs_angle_deg,
            request.numeric.max_abs_angle_deg,
            "station.b_deg",
        )?;
        if station.b_deg != 0.0 {
            return Err(failure(
                PlanErrorCode::UnsupportedInnerRotation,
                "station.b_deg",
                "A-only stations require explicit B=0",
            ));
        }
        checked_point(
            station.approximate_center_mm.0,
            request.numeric.max_abs_coordinate_mm,
            "approximate center",
        )?;
        match station.role {
            BootstrapRole::Training => training.push(super::angle_key(station.a_deg)),
            BootstrapRole::HeldOut => held_out.push(super::angle_key(station.a_deg)),
        }
    }
    if training.len() < 2 || held_out.is_empty() || training.iter().all(|a| *a == training[0]) {
        return Err(failure(PlanErrorCode::InsufficientOrientations, "station roles", "Require >=2 training observations at distinct orientations and >=1 withheld observation"));
    }
    for check in &held_out {
        if training.iter().any(|train| {
            super::angle_key(check - train).abs() < request.numeric.min_holdout_separation_deg
        }) {
            return Err(failure(
                PlanErrorCode::HoldoutNotIndependent,
                "held-out angle",
                "Withheld orientation overlaps the declared training-angle exclusion neighborhood",
            ));
        }
    }
    let mut stations = Vec::with_capacity(request.stations.len());
    for (index, station) in request.stations.iter().enumerate() {
        stations.push(station_plan(request, station, index).map_err(|mut error| {
            error.station_id = Some(station.id.clone());
            error
        })?);
    }
    Ok(BootstrapStationPlan {
        schema: "rust-ball-probe-bootstrap-plan-v1",
        basis: request.basis,
        frame: request.frame.clone(),
        convention: request.convention,
        sphere_radius_mm: request.sphere_radius_mm,
        probe: request.probe.clone(),
        limits: request.limits,
        numeric: request.numeric,
        touch_count: 4 * stations.len(),
        stations,
        pole_order: POLE_ORDER,
        interstation_motion_supplied: false,
        command_reference_clearance_certified: false,
        scope: PLANNER_SCOPE,
        machine_released: false,
    })
}

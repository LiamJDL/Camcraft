//! Independent tests of immutable A-only nominal prediction/context binding.
//! Original exact-cardinal and direct physical rotation fixtures; no production
//! NC, vendor data, acquisition authenticity or machine qualification claim.
use camcraft_ballprobe::*;
use camcraft_ballprobe::fresh::*;
use camcraft_ballprobe::planner::Pole;

fn identity() -> MeasurementContext {
    MeasurementContext { basis: EvidenceBasis::SyntheticReference,
        frame: MachineFrameMm { id: "independent-machine-mm".into() },
        modal_context_id: "frozen-context".into(), probe_id: "original-probe".into(),
        calibration_id: "original-calibration".into(), conversion_evidence_id: "original-conversion".into() }
}
fn numeric() -> ProbeNumericContext {
    ProbeNumericContext { identity: identity(), machine_id: "synthetic-machine".into(),
        fixture_id: "synthetic-fixture".into(), sphere_id: "original-sphere".into(),
        sphere_radius_mm: 6.35, physical_tip_radius_mm: 3., pretravel_bound_mm: 0.125,
        probing_feed_mm_min: 30., command_to_center_mm: [0.,0.,3.],
        skip_to_center_mm: [4.,-5.,6.], current_to_center_mm: [1.,-2.,-119.875],
        current_conversion_id: "separate-current-conversion".into(),
        directional_calibration: [Pole::TopZ,Pole::NegativeX,Pole::PositiveY,Pole::NegativeY].map(|pole|
            DirectionalCalibration { pole, effective_tip_radius_mm: 3.03125,
                contact_correction_mm: [0.015625,-0.0078125,0.00390625] }),
        controller_context: StationaryProbeContext {
            tool_number: 17, h_number: 17, geometry_mm: -120., wear_mm: 0.125,
            applied_tlo_mm: -119.875,
            wcs: WcsContext { selection: WcsSelection::G154 { p: 19 },
                translation_mm: [-200.,-250.,-300.], angular_offsets_deg: [17.,-2.] },
            g52_mm: [0.;3], g92_mm: [0.;3],
            modes: StationaryProbeModes::MillimetresAbsoluteFeedPerMinuteCutterOffG43,
            rotation_active: false, scaling_active: false, mirror_active: false,
            spindle_rpm: 0., spindle_orientation_deg: 90., probe_on: true,
            feed_override_percent: 100. },
        angle_conversion: DeclaredPhysicalAngleConversion {
            a_word_to_physical: DeclaredAxisWordMap { sign: AxisSign::Negative, zero_word_deg: 40., evidence_id: "A-fixed-WCS-map".into() },
            b_word_to_physical: DeclaredAxisWordMap { sign: AxisSign::Positive, zero_word_deg: -2., evidence_id: "B-fixed-WCS-map".into() } } }
}
fn run(id: &str, evidence: &str) -> RunProvenance {
    RunProvenance { run_id: id.into(), collector_id: "asserted-collector".into(),
        collector_epoch: "asserted-epoch".into(), acquisition_evidence_id: evidence.into(),
        program_digest_label: "opaque-program-reference-not-authority".into() }
}
fn physical(point: [f64;3], yz: [f64;2], angle: f64) -> [f64;3] {
    // Independent active +X construction; cardinal values are exact fixtures.
    let cs = match angle {
        0. => Some((1.,0.)), 90. => Some((0.,1.)), 180. => Some((-1.,0.)),
        -90. => Some((0.,-1.)), _ => None,
    };
    let (c,s) = cs.unwrap_or_else(|| (angle.to_radians().cos(),angle.to_radians().sin()));
    [point[0], yz[0]+c*(point[1]-yz[0])-s*(point[2]-yz[1]),
        yz[1]+s*(point[1]-yz[0])+c*(point[2]-yz[1])]
}
fn center(id: &str, run_id: &str, angle: f64, p: [f64;3]) -> CenterObservation {
    CenterObservation { id: id.into(), center_evidence_id: format!("centre-evidence-{id}"),
        run_id: run_id.into(), context: identity(), a_deg: angle, b_deg: 0., center_mm: MachineBallCenterMm(p) }
}
fn request() -> FreezeAAxisRequest {
    let p=[12.,2.,3.]; let yz=[10.,20.];
    FreezeAAxisRequest { model_id: "immutable-original-model".into(), numeric_context: numeric(),
        bootstrap_runs: vec![run("bootstrap-training","training-acquisition"),run("bootstrap-heldout","heldout-acquisition")],
        fit: AAxisFitRequest { context: identity(), convention: PhysicalConvention::ActiveRxAThenLocalRzB,
            config: AAxisFitConfig { numerical: NumericalPolicy { rank_relative_tolerance: 1e-12,
                    max_r_condition_inf: 1e8, max_abs_coordinate_mm: 1e6 },
                max_stations: 128, max_abs_angle_deg: 1e6, min_holdout_separation_deg: 1.,
                max_training_residual_mm: 1e-10, max_held_out_residual_mm: 0.25, outer_x_gauge_mm: 7. },
            training: [0.,90.,180.].into_iter().enumerate().map(|(i,a)| center(&format!("train-{i}"),"bootstrap-training",a,physical(p,yz,a))).collect(),
            held_out: vec![center("heldout-0","bootstrap-heldout",-90.,physical(p,yz,-90.))] } }
}
fn prediction(model: &FrozenAAxisModel, a: f64) -> PredictionRequest {
    PredictionRequest { expected_model_id: model.model_id().into(),
        expected_model_canonical_bytes: model.canonical_bytes().to_vec(),
        numeric_context: model.numeric_context().clone(), a_deg: a, b_deg: 0. }
}
fn validation(model: &FrozenAAxisModel, angles: &[f64]) -> FreshValidationRequest {
    FreshValidationRequest { expected_model_id: model.model_id().into(),
        expected_model_canonical_bytes: model.canonical_bytes().to_vec(), numeric_context: model.numeric_context().clone(),
        run: run("fresh-run","fresh-acquisition"), max_residual_mm: 0.01, max_reported_angle_deviation_deg: 0.25,
        observations: angles.iter().enumerate().map(|(i,a)| FreshCenterObservation {
            observation: center(&format!("fresh-{i}"),"fresh-run",*a,physical([12.,2.,3.],[10.,20.],*a)),
            planned_a_deg: *a, planned_b_deg: 0. }).collect() }
}
fn near(a: f64, b: f64, epsilon: f64) { assert!((a-b).abs()<=epsilon,"{a:.17e} != {b:.17e} within {epsilon}"); }
fn point_near(a: [f64;3], b: [f64;3], epsilon: f64) { for j in 0..3 { near(a[j],b[j],epsilon); } }
fn code<T: std::fmt::Debug>(result: Result<T,FreshError>, expected: FreshErrorCode) -> FreshError {
    let error=result.unwrap_err(); assert_eq!(error.code,expected,"{error:?}");error
}

#[test]
fn freeze_preserves_original_inputs_and_correct_cardinal_physical_model() {
    let req=request(); let snapshot=req.clone(); let model=freeze_a_axis(&req).unwrap();
    assert_eq!(req,snapshot); assert_eq!(model.fit_request(),&req.fit);
    assert_eq!(model.numeric_context(),&req.numeric_context); assert_eq!(model.bootstrap_runs(),req.bootstrap_runs);
    point_near(model.fit_report().material_point_zero_pose_mm.0,[12.,2.,3.],1e-12);
    point_near(model.fit_report().outer_pivot_representative_mm.0,[7.,10.,20.],1e-12);
    assert!(!model.fit_report().machine_released); assert!(!model.fit_report().gauge.estimated);
    for (a,p) in [(0.,[12.,2.,3.]),(90.,[12.,27.,12.]),(180.,[12.,18.,37.]),(-90.,[12.,-7.,28.])] {
        let out=predict_a_axis(&model,&prediction(&model,a)).unwrap();point_near(out.center_mm.0,p,1e-12);
        assert_eq!(out.a_deg,a); assert_eq!(out.b_deg,0.); assert!(!out.machine_released);
        assert_eq!(out.axis_line_gauge.outer_x_mm,7.); assert!(out.scope.contains("Nominal"));
    }
}
#[test]
fn original_request_and_returned_reports_cannot_mutate_frozen_model() {
    let mut req=request();let model=freeze_a_axis(&req).unwrap();let snapshot=model.clone();
    req.fit.training[0].center_mm.0[0]+=100.;req.numeric_context.probing_feed_mm_min=99.;
    let mut returned=predict_a_axis(&model,&prediction(&model,90.)).unwrap();
    returned.center_mm.0[0]=999.;returned.numeric_context.skip_to_center_mm[0]=999.;returned.model_canonical_bytes[0]^=1;
    let mut report=model.fit_report().clone();report.material_point_zero_pose_mm.0[1]=999.;
    assert_ne!(report.material_point_zero_pose_mm,model.fit_report().material_point_zero_pose_mm);
    assert_eq!(model,snapshot);point_near(predict_a_axis(&model,&prediction(&model,90.)).unwrap().center_mm.0,[12.,27.,12.],1e-12);
}
#[test]
fn physical_angle_and_corrected_centers_are_not_converted_a_second_time() {
    let req=request();assert_eq!(req.numeric_context.angle_conversion.a_word_to_physical.sign,AxisSign::Negative);
    let model=freeze_a_axis(&req).unwrap();
    // Nonzero WCS/map/skip/current offsets must be bound without reapplying them.
    let out=predict_a_axis(&model,&prediction(&model,90.)).unwrap();point_near(out.center_mm.0,[12.,27.,12.],1e-12);
    assert!(validate_a_axis_fresh(&model,&validation(&model,&[45.])).is_ok());
}
#[test]
fn signed_negative_and_positive_h_geometry_are_valid_declarations() {
    for (geometry,wear) in [(-120.,0.125),(120.,-0.125),(0.,-0.125)] {
        let mut req=request();let c=&mut req.numeric_context.controller_context;
        c.geometry_mm=geometry;c.wear_mm=wear;c.applied_tlo_mm=geometry+wear;
        let model=freeze_a_axis(&req).unwrap();assert_eq!(model.numeric_context().controller_context.applied_tlo_mm,geometry+wear);
    }
}
#[test]
fn tlo_sum_tolerance_does_not_allow_later_context_drift() {
    let mut req=request();req.numeric_context.controller_context.applied_tlo_mm+=5e-7;
    let model=freeze_a_axis(&req).unwrap();let mut query=prediction(&model,90.);
    query.numeric_context.controller_context.applied_tlo_mm-=1e-7;
    code(predict_a_axis(&model,&query),FreshErrorCode::NumericContextMismatch);
    req.numeric_context.controller_context.applied_tlo_mm+=2e-6;
    code(freeze_a_axis(&req),FreshErrorCode::InvalidInput);
}
#[test]
fn freeze_reuses_unchanged_bootstrap_heldout_contract() {
    let mut req=request();req.fit.held_out.clear();code(freeze_a_axis(&req),FreshErrorCode::FitRefused);
    let mut req=request();req.fit.held_out[0].a_deg=360.;
    let e=code(freeze_a_axis(&req),FreshErrorCode::FitRefused);assert_eq!(e.fit_error.unwrap().code,ErrorCode::HoldoutNotIndependent);
    let mut req=request();req.fit.held_out[0].center_mm.0[1]+=0.5;
    let e=code(freeze_a_axis(&req),FreshErrorCode::FitRefused);assert_eq!(e.fit_error.unwrap().code,ErrorCode::HeldOutResidualExceeded);
}
#[test]
fn freeze_refuses_training_rank_context_and_reused_evidence() {
    let mut req=request();req.fit.training[2].center_mm.0[0]+=0.1;
    let e=code(freeze_a_axis(&req),FreshErrorCode::FitRefused);assert_eq!(e.fit_error.unwrap().code,ErrorCode::TrainingResidualExceeded);
    let mut req=request();req.fit.training[1].context.calibration_id.push('x');code(freeze_a_axis(&req),FreshErrorCode::FitRefused);
    let mut req=request();req.fit.held_out[0].center_evidence_id=req.fit.training[0].center_evidence_id.clone();code(freeze_a_axis(&req),FreshErrorCode::FitRefused);
    let mut req=request();for row in &mut req.fit.training {row.a_deg=0.;}
    let e=code(freeze_a_axis(&req),FreshErrorCode::FitRefused);assert_eq!(e.fit_error.unwrap().code,ErrorCode::RankDeficient);
}
#[test]
fn bootstrap_provenance_requires_exact_coverage_and_unique_run_receipts() {
    let mut req=request();req.bootstrap_runs.pop();code(freeze_a_axis(&req),FreshErrorCode::BootstrapRunCoverage);
    let mut req=request();req.bootstrap_runs.push(run("unused-run","unused-receipt"));code(freeze_a_axis(&req),FreshErrorCode::BootstrapRunCoverage);
    for evidence in [false,true] {let mut req=request();
        if evidence {req.bootstrap_runs[1].acquisition_evidence_id=req.bootstrap_runs[0].acquisition_evidence_id.clone();}
        else {req.bootstrap_runs[1].run_id=req.bootstrap_runs[0].run_id.clone();}
        code(freeze_a_axis(&req),FreshErrorCode::DuplicateIdentity);
    }
    let mut req=request();req.bootstrap_runs.clear();code(freeze_a_axis(&req),FreshErrorCode::CountBudget);
}
#[test]
fn prediction_preserves_unwrapped_a_and_original_gauge() {
    let model=freeze_a_axis(&request()).unwrap();
    for (a,expected) in [(810.,[12.,27.,12.]),(-450.,[12.,-7.,28.]),(720.,[12.,2.,3.])] {
        let out=predict_a_axis(&model,&prediction(&model,a)).unwrap();assert_eq!(out.a_deg,a);point_near(out.center_mm.0,expected,1e-12);
    }
    let mut req=request();req.fit.config.outer_x_gauge_mm = -500.;let shifted=freeze_a_axis(&req).unwrap();
    point_near(predict_a_axis(&shifted,&prediction(&shifted,90.)).unwrap().center_mm.0,[12.,27.,12.],1e-12);
    assert_ne!(model.canonical_bytes(),shifted.canonical_bytes());assert_eq!(shifted.fit_report().gauge.outer_x_mm,-500.);
}
#[test]
fn tiny_negative_prediction_retains_observable_signed_displacement() {
    let mut req=request();let r=1e8;req.fit.config.numerical.max_abs_coordinate_mm=1e9;
    req.fit.config.max_training_residual_mm=1e-5;req.fit.config.max_held_out_residual_mm=1e-5;
    req.fit.training=vec![center("train-0","bootstrap-training",90.,[0.,-r,0.]),center("train-1","bootstrap-training",180.,[0.,0.,-r])];
    req.fit.held_out=vec![center("heldout-0","bootstrap-heldout",0.,[0.,0.,r])];
    let model=freeze_a_axis(&req).unwrap();let zero=predict_a_axis(&model,&prediction(&model,0.)).unwrap().center_mm.0[1];
    let neg=predict_a_axis(&model,&prediction(&model,-1e-14)).unwrap().center_mm.0[1]-zero;
    let pos=predict_a_axis(&model,&prediction(&model,1e-14)).unwrap().center_mm.0[1]-zero;
    let expected=r*1e-14_f64.to_radians();near(neg,expected,1e-10);near(pos,-expected,1e-10);
}
#[test]
fn prediction_enforces_actual_coordinate_budget_beyond_bootstrap_range() {
    let mut req=request();req.fit.config.numerical.max_abs_coordinate_mm=100.;
    req.fit.training=vec![center("train-0","bootstrap-training",0.,[0.,90.,90.]),center("train-1","bootstrap-training",180.,[0.,-90.,-90.])];
    req.fit.held_out=vec![center("heldout-0","bootstrap-heldout",90.,[0.,-90.,90.])];
    let model=freeze_a_axis(&req).unwrap();code(predict_a_axis(&model,&prediction(&model,45.)),FreshErrorCode::InvalidInput);
}
#[test]
fn canonical_prefix_uses_versioned_bytes_and_fixed_little_endian_lengths() {
    let req=request();let a=freeze_a_axis(&req).unwrap();let b=freeze_a_axis(&req).unwrap();
    assert_eq!(a.canonical_bytes(),b.canonical_bytes());
    let domain=b"original-rust-a-frozen-model-v1\0";let bytes=a.canonical_bytes();assert_eq!(&bytes[..domain.len()],domain);
    let n=u64::from_le_bytes(bytes[domain.len()..domain.len()+8].try_into().unwrap());assert_eq!(n,req.model_id.len() as u64);
    assert_eq!(&bytes[domain.len()+8..domain.len()+8+n as usize],req.model_id.as_bytes());
    assert!(bytes.len()<MAX_CANONICAL_BYTES);
}
#[test]
fn signed_zero_is_canonicalized_without_weakening_nonzero_context_checks() {
    let original=request();let mut changed=original.clone();
    changed.numeric_context.command_to_center_mm[0] = -0.;changed.numeric_context.controller_context.spindle_rpm = -0.;
    changed.numeric_context.controller_context.g52_mm=[-0.;3];changed.fit.training[0].a_deg = -0.;
    for row in changed.fit.training.iter_mut().chain(&mut changed.fit.held_out) {row.b_deg = -0.;}
    let a=freeze_a_axis(&original).unwrap();let b=freeze_a_axis(&changed).unwrap();assert_eq!(a.canonical_bytes(),b.canonical_bytes());
    let mut query=prediction(&a,90.);query.numeric_context=changed.numeric_context;
    assert!(predict_a_axis(&a,&query).is_ok());
}
#[test]
fn canonical_bytes_bind_full_accepted_fit_input_and_provenance() {
    let original=request();let model=freeze_a_axis(&original).unwrap();
    for variant in 0..10 {let mut req=original.clone();
        match variant {0=>req.model_id.push('2'),1=>req.fit.config.max_held_out_residual_mm=0.2,
            2=>req.fit.config.outer_x_gauge_mm=8.,3=>req.fit.held_out[0].center_mm.0[0]+=0.001,
            4=>req.fit.held_out[0].center_evidence_id.push('2'),5=>req.bootstrap_runs[0].program_digest_label.push('2'),
            6=>req.bootstrap_runs.reverse(),7=>req.fit.training.reverse(),
            8=>req.fit.config.numerical.max_r_condition_inf=1e7,_=>req.fit.config.max_stations=64}
        let other=freeze_a_axis(&req).unwrap();assert_ne!(model.canonical_bytes(),other.canonical_bytes(),"variant{variant}");
    }
}

fn valid_context_variant(c: &mut ProbeNumericContext, i: usize) {
    match i {
        0=>c.machine_id.push('2'),1=>c.fixture_id.push('2'),2=>c.sphere_id.push('2'),
        3=>c.sphere_radius_mm=c.sphere_radius_mm.next_up(),4=>c.physical_tip_radius_mm=c.physical_tip_radius_mm.next_up(),
        5=>c.pretravel_bound_mm=c.pretravel_bound_mm.next_up(),6=>c.probing_feed_mm_min=c.probing_feed_mm_min.next_up(),
        7=>c.command_to_center_mm[2]=c.command_to_center_mm[2].next_up(),8=>c.skip_to_center_mm[0]=c.skip_to_center_mm[0].next_up(),
        9=>c.current_to_center_mm[1]=c.current_to_center_mm[1].next_up(),10=>c.current_conversion_id.push('2'),
        11=>c.directional_calibration[2].effective_tip_radius_mm=c.directional_calibration[2].effective_tip_radius_mm.next_up(),
        12=>c.directional_calibration[1].contact_correction_mm[0]=c.directional_calibration[1].contact_correction_mm[0].next_up(),
        13=>c.controller_context.tool_number=18,14=>c.controller_context.h_number=18,
        15=>c.controller_context.geometry_mm=c.controller_context.geometry_mm.next_up(),
        16=>c.controller_context.wear_mm=c.controller_context.wear_mm.next_up(),
        17=>c.controller_context.applied_tlo_mm=c.controller_context.applied_tlo_mm.next_up(),
        18=>c.controller_context.wcs.selection=WcsSelection::G54,
        19=>c.controller_context.wcs.translation_mm[2]=c.controller_context.wcs.translation_mm[2].next_up(),
        20=>c.controller_context.wcs.angular_offsets_deg[0]=c.controller_context.wcs.angular_offsets_deg[0].next_up(),
        21=>c.controller_context.spindle_orientation_deg=c.controller_context.spindle_orientation_deg.next_up(),
        22=>c.angle_conversion.a_word_to_physical.sign=AxisSign::Positive,
        23=>c.angle_conversion.a_word_to_physical.zero_word_deg=c.angle_conversion.a_word_to_physical.zero_word_deg.next_up(),
        24=>c.angle_conversion.b_word_to_physical.sign=AxisSign::Negative,
        25=>c.angle_conversion.b_word_to_physical.zero_word_deg=c.angle_conversion.b_word_to_physical.zero_word_deg.next_up(),
        26=>c.angle_conversion.a_word_to_physical.evidence_id.push('2'),
        _=>c.angle_conversion.b_word_to_physical.evidence_id.push('2'),
    }
}
#[test]
fn every_valid_numeric_context_change_is_bound_exactly_and_encoded() {
    let original=request();let model=freeze_a_axis(&original).unwrap();
    for i in 0..28 {let mut query=prediction(&model,90.);valid_context_variant(&mut query.numeric_context,i);
        code(predict_a_axis(&model,&query),FreshErrorCode::NumericContextMismatch);
        let mut req=original.clone();req.numeric_context=query.numeric_context;
        let other=freeze_a_axis(&req).unwrap();assert_ne!(model.canonical_bytes(),other.canonical_bytes(),"context variant{i}");
    }
}
#[test]
fn identity_context_must_match_at_freeze_and_at_prediction() {
    for i in 0..6 {let mut req=request();let c=&mut req.numeric_context.identity;
        match i {0=>c.frame.id.push('2'),1=>c.modal_context_id.push('2'),2=>c.probe_id.push('2'),
            3=>c.calibration_id.push('2'),4=>c.conversion_evidence_id.push('2'),_=>c.basis=EvidenceBasis::MeasuredInputReference}
        code(freeze_a_axis(&req),FreshErrorCode::NumericContextMismatch);
        let model=freeze_a_axis(&request()).unwrap();let mut query=prediction(&model,90.);query.numeric_context=req.numeric_context;
        code(predict_a_axis(&model,&query),FreshErrorCode::NumericContextMismatch);
    }
}
#[test]
fn tampered_stale_and_truncated_model_bindings_refuse() {
    let model=freeze_a_axis(&request()).unwrap();
    for variant in 0..4 {let mut query=prediction(&model,90.);
        match variant {0=>query.expected_model_id.push('x'),1=>query.expected_model_canonical_bytes[0]^=1,
            2=>{query.expected_model_canonical_bytes.pop();},_=>query.expected_model_canonical_bytes.clear()}
        code(predict_a_axis(&model,&query),FreshErrorCode::ModelBindingMismatch);
    }
    let mut other=request();other.fit.config.outer_x_gauge_mm=8.;let stale=freeze_a_axis(&other).unwrap();
    let mut query=prediction(&model,90.);query.expected_model_canonical_bytes=stale.canonical_bytes().to_vec();
    code(predict_a_axis(&model,&query),FreshErrorCode::ModelBindingMismatch);
    query.expected_model_canonical_bytes=vec![0;MAX_CANONICAL_BYTES+1];
    code(predict_a_axis(&model,&query),FreshErrorCode::CanonicalBudget);
}
#[test]
fn fresh_nominal_batch_reports_residuals_without_mutating_or_refitting() {
    let model=freeze_a_axis(&request()).unwrap();let before=model.clone();let req=validation(&model,&[45.,135.,-135.]);
    let out=validate_a_axis_fresh(&model,&req).unwrap();assert_eq!(model,before);assert!(!out.refitted);assert!(!out.machine_released);
    assert_eq!(out.status,"fresh_nominal_prediction_check_accepted");assert_eq!(out.observations.len(),3);
    assert_eq!(out.model_canonical_bytes,model.canonical_bytes());assert!(out.residuals.max_position_mm<1e-11);
    for (source,row) in req.observations.iter().zip(&out.observations) {assert_eq!(&row.source,source);
        assert_eq!(row.planned_orientation_class,OrientationClass::SeparatedFromBootstrap);
        assert_eq!(row.observed_orientation_class,OrientationClass::SeparatedFromBootstrap);
    }
}
#[test]
fn fresh_systematic_shift_refuses_instead_of_refitting_new_center() {
    let model=freeze_a_axis(&request()).unwrap();let before=model.clone();let mut req=validation(&model,&[20.,40.,60.]);
    for row in &mut req.observations {row.observation.center_mm.0[0]+=0.1;}
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::FreshResidualExceeded);assert_eq!(model,before);
}
#[test]
fn fresh_all_bootstrap_runs_and_receipts_are_excluded() {
    let model=freeze_a_axis(&request()).unwrap();
    for old in model.bootstrap_runs() {
        let mut req=validation(&model,&[45.]);req.run.run_id=old.run_id.clone();req.run.collector_epoch.push('2');
        code(validate_a_axis_fresh(&model,&req),FreshErrorCode::ReusedRun);
        let mut req=validation(&model,&[45.]);req.run.acquisition_evidence_id=old.acquisition_evidence_id.clone();
        code(validate_a_axis_fresh(&model,&req),FreshErrorCode::ReusedEvidence);
    }
}
#[test]
fn fresh_ids_and_center_evidence_are_disjoint_including_bootstrap_holdout() {
    let model=freeze_a_axis(&request()).unwrap();
    for old in model.fit_request().training.iter().chain(&model.fit_request().held_out) {
        for evidence in [false,true] {let mut req=validation(&model,&[45.]);
            if evidence {req.observations[0].observation.center_evidence_id=old.center_evidence_id.clone();}
            else {req.observations[0].observation.id=old.id.clone();}
            let e=code(validate_a_axis_fresh(&model,&req),FreshErrorCode::ReusedEvidence);assert!(e.row_id.is_some());
        }
    }
}
#[test]
fn fresh_batch_duplicate_ids_or_center_receipts_refuse() {
    let model=freeze_a_axis(&request()).unwrap();
    for evidence in [false,true] {let mut req=validation(&model,&[45.,135.]);
        if evidence {req.observations[1].observation.center_evidence_id=req.observations[0].observation.center_evidence_id.clone();}
        else {req.observations[1].observation.id=req.observations[0].observation.id.clone();}
        code(validate_a_axis_fresh(&model,&req),FreshErrorCode::DuplicateIdentity);
    }
}
#[test]
fn fresh_row_identity_and_run_must_match_frozen_context_and_batch() {
    let model=freeze_a_axis(&request()).unwrap();
    for field in 0..3 {let mut req=validation(&model,&[45.]);
        match field {0=>req.observations[0].observation.run_id.push('2'),
            1=>req.observations[0].observation.context.probe_id.push('2'),_=>req.observations[0].observation.context.frame.id.push('2')}
        let e=code(validate_a_axis_fresh(&model,&req),FreshErrorCode::NumericContextMismatch);assert_eq!(e.row_id.as_deref(),Some("fresh-0"));
    }
}
#[test]
fn new_program_same_qualified_context_is_allowed_and_no_hidden_replay_registry() {
    let model=freeze_a_axis(&request()).unwrap();let before=model.clone();let mut req=validation(&model,&[45.]);
    req.run.program_digest_label="different-program-for-fresh-run".into();
    let first=validate_a_axis_fresh(&model,&req).unwrap();let second=validate_a_axis_fresh(&model,&req).unwrap();
    assert_eq!(first,second);assert_eq!(model,before);
    assert!(first.scope.contains("caller assertions"));
}
#[test]
fn planned_and_observed_orientation_classes_are_independent() {
    let model=freeze_a_axis(&request()).unwrap();let mut req=validation(&model,&[0.25,90.,-90.,45.]);
    req.observations[0].planned_a_deg=0.;req.observations[1].planned_a_deg=89.75;
    req.observations[2].planned_a_deg = -89.75;
    let out=validate_a_axis_fresh(&model,&req).unwrap();
    assert_eq!(out.observations[0].planned_orientation_class,OrientationClass::ExactTrainingRepeat);
    assert_eq!(out.observations[0].observed_orientation_class,OrientationClass::WithinBootstrapExclusion);
    assert_eq!(out.observations[1].planned_orientation_class,OrientationClass::WithinBootstrapExclusion);
    assert_eq!(out.observations[1].observed_orientation_class,OrientationClass::ExactTrainingRepeat);
    assert_eq!(out.observations[2].observed_orientation_class,OrientationClass::ExactBootstrapHeldOutRepeat);
    assert_eq!(out.observations[3].observed_orientation_class,OrientationClass::SeparatedFromBootstrap);
    assert_eq!(out.maximum_observed_angle_deviation_deg,0.25);
}
#[test]
fn nominal_orientation_exclusion_boundary_and_unwrapped_repeats() {
    let model=freeze_a_axis(&request()).unwrap();let req=validation(&model,&[-1.,1.,89.,-89.,360.,270.,-1e-14]);
    let out=validate_a_axis_fresh(&model,&req).unwrap();
    for row in &out.observations[..4] {assert_eq!(row.observed_orientation_class,OrientationClass::SeparatedFromBootstrap);}
    assert_eq!(out.observations[4].observed_orientation_class,OrientationClass::ExactTrainingRepeat);
    assert_eq!(out.observations[5].observed_orientation_class,OrientationClass::ExactBootstrapHeldOutRepeat);
    assert_eq!(out.observations[6].observed_orientation_class,OrientationClass::WithinBootstrapExclusion);
    assert_eq!(out.observations[4].source.observation.a_deg,360.);
}
#[test]
fn actual_planned_angle_deviation_is_unwrapped_and_boundary_is_exact() {
    let model=freeze_a_axis(&request()).unwrap();let mut req=validation(&model,&[360.]);req.observations[0].planned_a_deg=0.;
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::AngleDeviationExceeded);
    let mut req=validation(&model,&[45.25]);req.observations[0].planned_a_deg=45.;
    validate_a_axis_fresh(&model,&req).unwrap();req.max_reported_angle_deviation_deg=0.25_f64.next_down();
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::AngleDeviationExceeded);
}
#[test]
fn residual_exact_boundary_and_reported_norm_statistics() {
    let model=freeze_a_axis(&request()).unwrap();let mut req=validation(&model,&[45.,135.]);
    for (i,row) in req.observations.iter_mut().enumerate() {
        let mut p=predict_a_axis(&model,&prediction(&model,row.observation.a_deg)).unwrap().center_mm.0;
        p[0]+=if i==0 {0.125} else {0.0625};row.observation.center_mm=MachineBallCenterMm(p);
    }
    req.max_residual_mm=0.125;let out=validate_a_axis_fresh(&model,&req).unwrap();
    assert_eq!(out.residuals.max_position_mm,0.125);assert_eq!(out.residuals.sum_squared_mm2,0.01953125);
    near(out.residuals.rms_position_mm,(0.01953125_f64/2.).sqrt(),1e-15);
    assert_eq!(out.residuals.rows[0].predicted_minus_observed_mm,[-0.125,0.,0.]);
    req.observations[0].observation.center_mm.0[0]=req.observations[0].observation.center_mm.0[0].next_up();
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::FreshResidualExceeded);
}
#[test]
fn late_fresh_failure_has_row_identity_and_never_changes_model() {
    let model=freeze_a_axis(&request()).unwrap();let before=model.clone();let mut req=validation(&model,&[45.,135.,-135.]);
    req.observations[2].observation.center_mm.0[2]+=1.;
    let e=code(validate_a_axis_fresh(&model,&req),FreshErrorCode::FreshResidualExceeded);
    assert_eq!(e.row_id.as_deref(),Some("fresh-2"));assert_eq!(model,before);
    assert!(validate_a_axis_fresh(&model,&validation(&model,&[45.])).is_ok());
}
#[test]
fn fresh_gate_cannot_be_looser_than_frozen_holdout_gate() {
    let model=freeze_a_axis(&request()).unwrap();let mut req=validation(&model,&[45.]);
    req.max_residual_mm=0.25;validate_a_axis_fresh(&model,&req).unwrap();
    req.max_residual_mm=0.25_f64.next_up();code(validate_a_axis_fresh(&model,&req),FreshErrorCode::ResidualGateTooLoose);
}
#[test]
fn validation_model_binding_and_numeric_context_are_checked_too() {
    let model=freeze_a_axis(&request()).unwrap();let mut req=validation(&model,&[45.]);req.expected_model_canonical_bytes[0]^=1;
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::ModelBindingMismatch);
    let mut req=validation(&model,&[45.]);req.numeric_context.skip_to_center_mm[0]=4.000000000000001;
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::NumericContextMismatch);
}
#[test]
fn nonzero_inner_rotation_refuses_in_prediction_observed_and_planned_poses() {
    let model=freeze_a_axis(&request()).unwrap();let mut query=prediction(&model,45.);query.b_deg=f64::from_bits(1);
    code(predict_a_axis(&model,&query),FreshErrorCode::UnsupportedInnerRotation);
    for planned in [false,true] {let mut req=validation(&model,&[45.]);
        if planned {req.observations[0].planned_b_deg=1e-100;} else {req.observations[0].observation.b_deg=1e-100;}
        code(validate_a_axis_fresh(&model,&req),FreshErrorCode::UnsupportedInnerRotation);
    }
}
#[test]
fn finite_coordinate_angle_and_count_budgets_are_enforced() {
    let model=freeze_a_axis(&request()).unwrap();
    for bad in [f64::NAN,f64::INFINITY,f64::NEG_INFINITY,1000001.] {
        code(predict_a_axis(&model,&prediction(&model,bad)),FreshErrorCode::InvalidInput);
        let mut req=validation(&model,&[45.]);req.observations[0].planned_a_deg=bad;assert!(validate_a_axis_fresh(&model,&req).is_err());
        let mut req=validation(&model,&[45.]);req.observations[0].observation.center_mm.0[1]=bad;assert!(validate_a_axis_fresh(&model,&req).is_err());
    }
    code(validate_a_axis_fresh(&model,&validation(&model,&[])),FreshErrorCode::CountBudget);
    code(validate_a_axis_fresh(&model,&validation(&model,&[45.;33])),FreshErrorCode::CountBudget);
    assert!(validate_a_axis_fresh(&model,&validation(&model,&[45.;32])).is_ok());
}
#[test]
fn invalid_controller_states_wcs_registers_and_pole_order_refuse() {
    for i in 0..12 {let mut req=request();let c=&mut req.numeric_context.controller_context;
        match i {0=>c.tool_number=0,1=>c.h_number=201,2=>c.wcs.selection=WcsSelection::G154 {p:0},
            3=>c.wcs.selection=WcsSelection::G154 {p:100},4=>c.g52_mm[0]=1e-100,5=>c.g92_mm[2]=1.,
            6=>c.rotation_active=true,7=>c.scaling_active=true,8=>c.mirror_active=true,9=>c.spindle_rpm=1.,
            10=>c.probe_on=false,_=>c.feed_override_percent=99.99999999999999}
        code(freeze_a_axis(&req),FreshErrorCode::InvalidInput);
    }
    let mut req=request();req.numeric_context.directional_calibration.swap(0,1);code(freeze_a_axis(&req),FreshErrorCode::InvalidInput);
}
#[test]
fn numeric_context_scalar_vector_and_calibration_limits_refuse() {
    for i in 0..13 {let mut req=request();let c=&mut req.numeric_context;
        match i {0=>c.sphere_radius_mm=0.,1=>c.physical_tip_radius_mm=101.,2=>c.pretravel_bound_mm = -1.,
            3=>c.probing_feed_mm_min=0.,4=>c.command_to_center_mm[0]=f64::NAN,5=>c.skip_to_center_mm[0]=f64::INFINITY,
            6=>c.current_to_center_mm[0]=1000001.,7=>c.directional_calibration[0].effective_tip_radius_mm=3.5,
            8=>c.directional_calibration[0].contact_correction_mm=[0.1,0.1,0.1],
            9=>c.controller_context.geometry_mm=f64::NAN,10=>c.controller_context.wcs.angular_offsets_deg[0]=1000001.,
            11=>c.angle_conversion.a_word_to_physical.zero_word_deg=f64::NAN,_=>c.controller_context.spindle_orientation_deg=f64::INFINITY}
        assert!(freeze_a_axis(&req).is_err(),"case{i}");
    }
}
#[test]
fn all_standard_wcs_selections_and_valid_g154_endpoints_are_explicit() {
    for wcs in [WcsSelection::G54,WcsSelection::G55,WcsSelection::G56,WcsSelection::G57,WcsSelection::G58,WcsSelection::G59,WcsSelection::G154 {p:1},WcsSelection::G154 {p:99}] {
        let mut req=request();req.numeric_context.controller_context.wcs.selection=wcs;
        let model=freeze_a_axis(&req).unwrap();assert_eq!(model.numeric_context().controller_context.wcs.selection,wcs);
    }
}
#[test]
fn malformed_identifiers_and_invalid_gates_refuse_without_panics() {
    for bad in ["", "  ", "line\nbreak", "non-ascii-µ"] {
        let mut req=request();req.model_id=bad.into();code(freeze_a_axis(&req),FreshErrorCode::InvalidInput);
        let mut req=request();req.bootstrap_runs[0].collector_id=bad.into();code(freeze_a_axis(&req),FreshErrorCode::InvalidInput);
    }
    let model=freeze_a_axis(&request()).unwrap();
    for bad in [f64::NAN,f64::INFINITY,-1.,0.] {let mut req=validation(&model,&[45.]);req.max_residual_mm=bad;assert!(validate_a_axis_fresh(&model,&req).is_err());}
    for bad in [f64::NAN,f64::INFINITY,-1.,1.0001] {let mut req=validation(&model,&[45.]);req.max_reported_angle_deviation_deg=bad;assert!(validate_a_axis_fresh(&model,&req).is_err());}
    let mut req=validation(&model,&[45.]);req.observations[0].observation.id="x".repeat(129);
    code(validate_a_axis_fresh(&model,&req),FreshErrorCode::InvalidInput);
}

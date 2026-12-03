//! Independent original behavioral tests. No implementation-private helpers,
//! vendor inputs, machine observations, or hardware-qualification claims.
use camcraft_ballprobe::*;

fn context() -> MeasurementContext {
    MeasurementContext { basis: EvidenceBasis::SyntheticReference,
        frame: MachineFrameMm { id: "synthetic-machine-mm".into() },
        modal_context_id: "context-1".into(), probe_id: "synthetic-probe".into(),
        calibration_id: "calibration-1".into(), conversion_evidence_id: "conversion-1".into() }
}
fn policy() -> NumericalPolicy {
    NumericalPolicy { rank_relative_tolerance: 1e-12,
        max_r_condition_inf: 1e8, max_abs_coordinate_mm: 1e9 }
}
fn close(a: f64, b: f64, e: f64) { assert!((a-b).abs() <= e, "{a:.17e} != {b:.17e}; tolerance {e}"); }
fn point_close(a: [f64; 3], b: [f64; 3], e: f64) { for j in 0..3 { close(a[j], b[j], e); } }
fn length(p: [f64; 3]) -> f64 { (p[0]*p[0]+p[1]*p[1]+p[2]*p[2]).sqrt() }
fn sphere_from(center: [f64; 3], directions: &[[f64; 3]], radii: &[f64]) -> SphereFitRequest {
    let ctx = context();
    SphereFitRequest { station_id: "station-1".into(), run_id: "run-1".into(), context: ctx.clone(),
        approximate_center_mm: MachineBallCenterMm([center[0]+0.03,center[1]-0.04,center[2]+0.02]),
        config: SphereFitConfig { numerical: policy(), max_contacts: 128,
            max_abs_radial_residual_mm: 1e-8, max_center_error_mm: 0.1 },
        contacts: directions.iter().enumerate().map(|(i,d)| SphereContact {
            id: format!("contact-{i}"), evidence_id: format!("trigger-{i}"), run_id: "run-1".into(),
            context: ctx.clone(), separation_radius_mm: radii[i],
            corrected_stylus_center_mm: CorrectedStylusCenterMm([
                center[0]+radii[i]*d[0],center[1]+radii[i]*d[1],center[2]+radii[i]*d[2]]) }).collect() }
}
fn sphere() -> SphereFitRequest {
    // Rational unit vectors in three different planes; not the fixture poles.
    sphere_from([12.25,-37.5,81.125], &[
        [0.6,0.8,0.0],[-0.8,0.0,0.6],[0.0,-0.6,-0.8],[0.0,0.0,1.0]], &[7.25;4])
}
fn axis_observation(id: usize, a: f64, p: [f64; 3], pivot: [f64; 3]) -> CenterObservation {
    // Direct physical active +X rotation; no library angle/matrix helper.
    let (s,c) = a.to_radians().sin_cos();
    let y = p[1]-pivot[1]; let z = p[2]-pivot[2];
    CenterObservation { id: format!("station-{id}"), center_evidence_id: format!("fit-{id}"),
        run_id: format!("independent-run-{id}"), context: context(), a_deg: a, b_deg: 0.0,
        center_mm: MachineBallCenterMm([p[0],pivot[1]+c*y-s*z,pivot[2]+s*y+c*z]) }
}
fn axis_with(angles: &[f64], checks: &[f64], p: [f64;3], pivot: [f64;3]) -> AAxisFitRequest {
    AAxisFitRequest { context: context(), convention: PhysicalConvention::ActiveRxAThenLocalRzB,
        training: angles.iter().enumerate().map(|(i,a)|axis_observation(i,*a,p,pivot)).collect(),
        held_out: checks.iter().enumerate().map(|(i,a)|axis_observation(i+angles.len(),*a,p,pivot)).collect(),
        config: AAxisFitConfig { numerical: policy(), max_stations: 1024, max_abs_angle_deg: 1e9,
            min_holdout_separation_deg: 1.0, max_training_residual_mm: 1e-8,
            max_held_out_residual_mm: 1e-8, outer_x_gauge_mm: 7.0 } }
}
fn axis() -> AAxisFitRequest { axis_with(&[-40.0,55.0,150.0], &[17.0,95.0], [12.0,-4.0,21.0], [7.0,35.0,-9.0]) }

#[test]
fn sphere_off_axis_rational_directions_recover_known_center() {
    let req=sphere(); let untouched=req.clone(); let out=fit_sphere(&req).unwrap();
    point_close(out.center_mm.0,[12.25,-37.5,81.125],1e-12);
    close(out.approximate_center_error_mm,0.0029_f64.sqrt(),1e-12);
    assert_eq!(out.diagnostics.rank,3); assert_eq!(out.diagnostics.row_count,3);
    assert!(!out.machine_released); assert_eq!(out.scope,SCOPE); assert_eq!(req,untouched);
    for (contact,residual) in req.contacts.iter().zip(&out.residuals) {
        let q=contact.corrected_stylus_center_mm.0; let c=out.center_mm.0;
        close(residual.radial_residual_mm,length([q[0]-c[0],q[1]-c[1],q[2]-c[2]])-contact.separation_radius_mm,1e-14);
        assert_eq!(residual.evidence_id,contact.evidence_id);
    }
}
#[test]
fn unequal_directional_calibration_radii_are_not_common_radius_fit() {
    let req=sphere_from([-51.25,88.75,-123.5], &[[1.,0.,0.],[0.,-1.,0.],[0.,0.,1.],[-0.6,0.,-0.8]], &[7.1,7.3,7.2,7.4]);
    point_close(fit_sphere(&req).unwrap().center_mm.0,[-51.25,88.75,-123.5],2e-12);
    let mut wrong=req.clone(); for c in &mut wrong.contacts { c.separation_radius_mm=7.2; }
    assert_eq!(fit_sphere(&wrong).unwrap_err().code,ErrorCode::KnownRadiusMismatch);
}
#[test]
fn sphere_known_radius_gate_catches_four_point_false_fit() {
    let mut req=sphere(); for row in &mut req.contacts { row.separation_radius_mm+=0.05; }
    assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::KnownRadiusMismatch);
}
#[test]
fn sphere_approximation_gate_is_independent_of_radial_fit() {
    let mut req=sphere(); req.approximate_center_mm.0[0]+=1.;
    assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::ApproximateCenterMismatch);
}
#[test]
fn coplanar_contacts_refuse_with_rank_diagnostics() {
    let req=sphere_from([1.,2.,3.],&[[1.,0.,0.],[0.,1.,0.],[-1.,0.,0.],[0.,-1.,0.]],&[2.;4]);
    let e=fit_sphere(&req).unwrap_err(); assert_eq!(e.code,ErrorCode::RankDeficient);
    assert!(e.diagnostics.unwrap().rank<3);
}
#[test]
fn nearly_planar_contacts_fail_unscaled_condition_gate() {
    let h=1e-7_f64; let req=sphere_from([0.;3],&[[1.,0.,0.],[0.,1.,0.],[-1.,0.,0.],[0.,-(1.-h*h).sqrt(),h]],&[7.;4]);
    let mut req=req; req.config.numerical.max_r_condition_inf=1e5;
    let e=fit_sphere(&req).unwrap_err(); assert_eq!(e.code,ErrorCode::ConditioningRefusal);
    let d=e.diagnostics.unwrap(); assert_eq!(d.rank,3); assert!(d.unscaled_r_condition_inf.unwrap()>1e5);
}
#[test]
fn translated_sphere_retains_small_geometry_at_large_datum() {
    let mut req=sphere_from([1e8,-2e8,3e8],&[[1.,0.,0.],[0.,-1.,0.],[0.,0.,1.],[-0.6,0.,-0.8]],&[7.25;4]);
    req.config.max_abs_radial_residual_mm=1e-6;
    point_close(fit_sphere(&req).unwrap().center_mm.0,[1e8,-2e8,3e8],1e-6);
}
#[test]
fn sphere_many_observations_noisy_residuals_are_reported() {
    let center=[2.,-3.,4.];
    let mut dirs=Vec::new(); for j in 0..24 { let t=(j as f64+0.5)*std::f64::consts::PI/24.; let p=j as f64*2.399963229728653;
        dirs.push([t.sin()*p.cos(),t.sin()*p.sin(),t.cos()]); }
    let mut req=sphere_from(center,&dirs,&[6.;24]);
    for (i,c) in req.contacts.iter_mut().enumerate() { c.corrected_stylus_center_mm.0[i%3]+=if i%2==0 {0.0002} else {-0.0002}; }
    req.config.max_abs_radial_residual_mm=0.001;
    let out=fit_sphere(&req).unwrap(); point_close(out.center_mm.0,center,0.001);
    assert_eq!(out.residuals.len(),24); assert!(out.rms_radial_residual_mm>1e-6);
    let ss=out.residuals.iter().map(|r|r.radial_residual_mm.powi(2)).sum::<f64>();
    close(out.rms_radial_residual_mm,(ss/24.).sqrt(),1e-15);
}
#[test]
fn sphere_duplicate_id_or_evidence_refuses() {
    for evidence in [false,true] { let mut req=sphere();
        if evidence { req.contacts[3].evidence_id=req.contacts[0].evidence_id.clone(); }
        else { req.contacts[3].id=req.contacts[0].id.clone(); }
        assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::DuplicateIdentity);
    }
}
#[test]
fn sphere_context_and_run_are_checked_for_each_contact() {
    for j in 0..8 { let mut req=sphere(); let c=&mut req.contacts[2];
        match j { 0=>c.run_id.push('x'),1=>c.context.frame.id.push('x'),2=>c.context.modal_context_id.push('x'),
            3=>c.context.probe_id.push('x'),4=>c.context.calibration_id.push('x'),5=>c.context.conversion_evidence_id.push('x'),
            6=>c.context.basis=EvidenceBasis::MeasuredInputReference,_=>c.run_id="another-run".into() }
        assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::ContextMismatch,"case {j}");
    }
}
#[test]
fn sphere_nonfinite_coordinates_radii_and_policy_refuse() {
    for bad in [f64::NAN,f64::INFINITY,f64::NEG_INFINITY] { for j in 0..5 { let mut req=sphere();
        match j {0=>req.contacts[0].corrected_stylus_center_mm.0[1]=bad,1=>req.contacts[1].separation_radius_mm=bad,
            2=>req.approximate_center_mm.0[2]=bad,3=>req.config.numerical.max_r_condition_inf=bad,_=>req.config.max_abs_radial_residual_mm=bad}
        assert!(fit_sphere(&req).is_err(),"case {j}");
    } }
}
#[test]
fn sphere_count_and_coordinate_budgets_refuse_before_estimate() {
    let mut req=sphere(); req.contacts.pop(); assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::CountBudget);
    let mut req=sphere(); req.config.max_contacts=129; assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::CountBudget);
    let mut req=sphere(); req.config.numerical.max_abs_coordinate_mm=50.; assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::RangeRefusal);
}
#[test]
fn sphere_identifier_controls_and_non_ascii_refuse() {
    for bad in ["", "   ", "with\nnewline", "non-ascii-µ"] { let mut req=sphere(); req.contacts[0].evidence_id=bad.into();
        assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::InvalidInput); }
    let mut req=sphere(); req.station_id="x".repeat(129); assert_eq!(fit_sphere(&req).unwrap_err().code,ErrorCode::InvalidInput);
}
#[test]
fn exact_a_axis_recovers_independent_physical_model() {
    let req=axis(); let snapshot=req.clone(); let out=fit_a_axis(&req).unwrap();
    point_close(out.material_point_zero_pose_mm.0,[12.,-4.,21.],1e-12);
    point_close(out.outer_pivot_representative_mm.0,[7.,35.,-9.],1e-12);
    assert_eq!(out.axis_direction,[1.,0.,0.]); assert_eq!(out.diagnostics.rank,5);
    assert!(!out.gauge.estimated); assert!(!out.machine_released); assert_eq!(out.scope,SCOPE);
    assert_eq!(req,snapshot); assert_eq!(out.translation_origin_mm,req.training[0].center_mm);
    assert!(out.unobservable.iter().any(|s|s.contains("A-zero")));
}
#[test]
fn exact_quadrant_pose_golden_values_fix_active_rotation_sign() {
    let mut req=axis_with(&[0.,90.,180.],&[-90.],[12.,2.,3.],[7.,10.,20.]);
    let expected=[[12.,2.,3.],[12.,27.,12.],[12.,18.,37.],[12.,-7.,28.]];
    for (row,pose) in req.training.iter_mut().chain(&mut req.held_out).zip(expected) { row.center_mm=MachineBallCenterMm(pose); }
    let out=fit_a_axis(&req).unwrap(); point_close(out.material_point_zero_pose_mm.0,[12.,2.,3.],1e-12);
    point_close(out.outer_pivot_representative_mm.0,[7.,10.,20.],1e-12);
    point_close(out.held_out.rows[0].predicted_mm.0,[12.,-7.,28.],1e-12);
}
#[test]
fn a_axis_unwrapped_angles_and_negative_turns_are_preserved() {
    let req=axis_with(&[680.,775.,-570.],&[737.,-625.],[12.,-4.,21.],[7.,35.,-9.]);
    let out=fit_a_axis(&req).unwrap(); point_close(out.material_point_zero_pose_mm.0,[12.,-4.,21.],1e-10);
    assert_eq!(out.training.rows.iter().map(|r|r.a_deg).collect::<Vec<_>>(),vec![680.,775.,-570.]);
    assert_eq!(out.held_out.rows[1].a_deg,-625.);
}
#[test]
fn a_axis_x_gauge_changes_only_representative_not_geometry() {
    let req=axis(); let one=fit_a_axis(&req).unwrap(); let mut other=req; other.config.outer_x_gauge_mm = -500.;
    let two=fit_a_axis(&other).unwrap(); assert_eq!(one.material_point_zero_pose_mm,two.material_point_zero_pose_mm);
    assert_eq!(one.training,two.training); assert_eq!(one.held_out,two.held_out);
    assert_eq!(two.outer_pivot_representative_mm.0[0],-500.);
    assert_eq!(&one.outer_pivot_representative_mm.0[1..],&two.outer_pivot_representative_mm.0[1..]);
}
#[test]
fn withheld_data_never_refit_training_parameters() {
    let req=axis(); let original=fit_a_axis(&req).unwrap(); let mut changed=req;
    changed.held_out[0].center_mm.0[1]+=0.004; changed.config.max_held_out_residual_mm=0.005;
    let out=fit_a_axis(&changed).unwrap(); assert_eq!(out.material_point_zero_pose_mm,original.material_point_zero_pose_mm);
    assert_eq!(out.outer_pivot_representative_mm,original.outer_pivot_representative_mm); assert_eq!(out.training,original.training);
    close(out.held_out.rows[0].predicted_minus_observed_mm[1],-0.004,1e-12);
    close(out.held_out.max_position_mm,0.004,1e-12);
    changed.config.max_held_out_residual_mm=0.003;
    assert_eq!(fit_a_axis(&changed).unwrap_err().code,ErrorCode::HeldOutResidualExceeded);
}
#[test]
fn training_corruption_has_separate_required_gate() {
    let mut req=axis(); req.training[0].center_mm.0[0]+=0.03; req.config.max_held_out_residual_mm=1.;
    assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::TrainingResidualExceeded);
}
#[test]
fn repeated_physical_training_angles_do_not_identify_axis() {
    let req=axis_with(&[0.,360.,-720.],&[90.],[12.,-4.,21.],[7.,35.,-9.]);
    assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::RankDeficient);
}
#[test]
fn weak_excitation_refuses_unscaled_condition_gate() {
    let mut req=axis_with(&[0.,0.00001],&[90.],[12.,-4.,21.],[7.,35.,-9.]);
    req.config.numerical.max_r_condition_inf=1e5;
    let e=fit_a_axis(&req).unwrap_err(); assert_eq!(e.code,ErrorCode::ConditioningRefusal);
    let d=e.diagnostics.unwrap(); assert_eq!(d.rank,5); assert!(d.unscaled_r_condition_inf.unwrap()>1e5);
}
#[test]
fn holdout_modulo_alias_and_exclusion_neighborhood_refuse() {
    for a in [-400.,320.,-39.5] { let mut req=axis(); req.held_out[0].a_deg=a;
        assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::HoldoutNotIndependent); }
}
#[test]
fn holdout_exact_exclusion_boundary_is_admitted() {
    let mut req=axis_with(&[0.,90.],&[-1.,91.],[12.,-4.,21.],[7.,35.,-9.]);
    req.config.min_holdout_separation_deg=1.; assert!(fit_a_axis(&req).is_ok());
}
#[test]
fn independent_repeated_captures_at_same_withheld_angle_are_admitted() {
    let req=axis_with(&[0.,90.,0.],&[45.,45.],[12.,-4.,21.],[7.,35.,-9.]);
    assert_eq!(fit_a_axis(&req).unwrap().held_out.rows.len(),2);
}
#[test]
fn a_axis_context_leaks_and_cross_group_identity_reuse_refuse() {
    let mut req=axis(); req.held_out[0].center_evidence_id=req.training[0].center_evidence_id.clone();
    assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::DuplicateIdentity);
    let mut req=axis(); req.held_out[0].id=req.training[0].id.clone(); assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::DuplicateIdentity);
    for j in 0..7 { let mut req=axis(); let c=&mut req.held_out[0].context;
        match j {0=>c.frame.id.push('x'),1=>c.modal_context_id.push('x'),2=>c.probe_id.push('x'),3=>c.calibration_id.push('x'),
            4=>c.conversion_evidence_id.push('x'),5=>c.basis=EvidenceBasis::MeasuredInputReference,_=>c.frame.id="different-machine-frame".into()}
        assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::ContextMismatch,"case {j}"); }
}
#[test]
fn a_axis_b_nonzero_refuses_including_tiny_value() {
    for b in [1e-300,1.,360.] { let mut req=axis(); req.held_out[0].b_deg=b;
        assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::UnsupportedInnerRotation); }
}
#[test]
fn a_axis_requires_training_holdout_and_combined_count_cap() {
    let mut req=axis(); req.held_out.clear(); assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::CountBudget);
    let mut req=axis(); req.training.truncate(1); assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::CountBudget);
    let mut req=axis(); req.config.max_stations=4; assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::CountBudget);
    let mut req=axis(); req.config.max_stations=1025; assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::CountBudget);
}
#[test]
fn a_axis_nonfinite_values_and_out_of_budget_refuse() {
    for bad in [f64::NAN,f64::INFINITY,f64::NEG_INFINITY] { for j in 0..6 { let mut req=axis();
        match j {0=>req.training[0].a_deg=bad,1=>req.held_out[0].b_deg=bad,2=>req.training[2].center_mm.0[0]=bad,
            3=>req.config.outer_x_gauge_mm=bad,4=>req.config.min_holdout_separation_deg=bad,_=>req.config.max_training_residual_mm=bad}
        assert!(fit_a_axis(&req).is_err(),"case {j}"); } }
    let mut req=axis(); req.config.max_abs_angle_deg=20.; assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::RangeRefusal);
}
#[test]
fn numerical_policy_limits_do_not_silently_widen() {
    for j in 0..7 { let mut req=axis();
        match j {0=>req.config.numerical.rank_relative_tolerance=0.,1=>req.config.numerical.rank_relative_tolerance=1.,
            2=>req.config.numerical.max_r_condition_inf=1e13,3=>req.config.numerical.max_abs_coordinate_mm=1e10,
            4=>req.config.max_training_residual_mm=0.,5=>req.config.min_holdout_separation_deg=0.,_=>req.config.min_holdout_separation_deg=181.}
        assert_eq!(fit_a_axis(&req).unwrap_err().code,ErrorCode::RangeRefusal,"case {j}"); }
}
#[test]
fn declared_physical_convention_is_not_controller_word_convention() {
    assert_eq!(PhysicalConvention::parse(CONVENTION).unwrap().as_str(),CONVENTION);
    for bad in ["A-only","controller-A","physical-active-Rz(B)Rx(A)",""] {
        assert_eq!(PhysicalConvention::parse(bad).unwrap_err().code,ErrorCode::UnsupportedConvention); }
}
#[test]
fn a_axis_large_common_translation_retains_small_eccentricity() {
    let p=[1e8+12.,-2e8-4.,3e8+21.]; let pivot=[7.,-2e8+35.,3e8-9.];
    let mut req=axis_with(&[-40.,55.,150.],&[17.],p,pivot);
    req.config.max_training_residual_mm=2e-6; req.config.max_held_out_residual_mm=2e-6;
    let out=fit_a_axis(&req).unwrap(); point_close(out.material_point_zero_pose_mm.0,p,2e-6);
    point_close(out.outer_pivot_representative_mm.0,pivot,2e-6);
}
#[test]
fn signed_tiny_angle_retains_observable_displacement() {
    // Exact 90/180 observations avoid angle-reduction artifacts in training.
    // At a 100-million-mm numerical stress radius, -1e-14 deg has a 17nm Y
    // displacement. This is a numeric stress test, not a machine dimension.
    let r=1e8;
    let mut req=axis_with(&[90.,180.],&[0.,-1e-14,1e-14],[0.,0.,r],[0.;3]);
    req.config.outer_x_gauge_mm=0.;
    req.config.max_training_residual_mm=1e-5; req.config.max_held_out_residual_mm=1e-5;
    req.training[0].center_mm=MachineBallCenterMm([0.,-r,0.]);
    req.training[1].center_mm=MachineBallCenterMm([0.,0.,-r]);
    let out=fit_a_axis(&req).unwrap(); let baseline=out.held_out.rows[0].predicted_mm.0[1];
    let negative=out.held_out.rows[1].predicted_mm.0[1]-baseline;
    let positive=out.held_out.rows[2].predicted_mm.0[1]-baseline;
    let expected=r*1e-14_f64.to_radians();
    close(positive,-expected,1e-10); close(negative,expected,1e-10);
}
#[test]
fn a_axis_deterministic_diverse_physical_models_roundtrip() {
    // Structured independent physical cases, not library output used as truth.
    for i in 0..20 { let k=i as f64; let p=[2.*k-17.,-10.+0.7*k,20.-0.3*k]; let pivot=[7.,25.+k,-14.+0.4*k];
        let req=axis_with(&[-73.+k,11.+k,124.+k],&[-21.+k,66.+k],p,pivot);
        let out=fit_a_axis(&req).unwrap(); point_close(out.material_point_zero_pose_mm.0,p,2e-11);
        point_close(out.outer_pivot_representative_mm.0,pivot,2e-11);
        assert!(out.held_out.max_position_mm<2e-11); }
}

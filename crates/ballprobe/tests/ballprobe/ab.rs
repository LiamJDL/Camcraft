//! Independent original AB fit tests. Physical geometry is nested rotations
//! about explicit pivots, never the implementation's seven-column helper.
//! Cardinal poses are algebraic witnesses, not proposed machine stations.
use camcraft_ballprobe::*;
use camcraft_ballprobe::ab::*;

fn context() -> MeasurementContext {
    MeasurementContext { basis: EvidenceBasis::SyntheticReference,
        frame: MachineFrameMm { id: "original-AB-machine-mm".into() },
        modal_context_id: "original-AB-context".into(), probe_id: "original-probe".into(),
        calibration_id: "original-calibration".into(), conversion_evidence_id: "original-conversion".into() }
}
fn cosine_sine(a: f64) -> (f64,f64) {
    let mut angle=a%360.; if angle<0. {angle+=360.;}
    match angle {0.=>(1.,0.),90.=>(0.,1.),180.=>(-1.,0.),270.=>(0.,-1.),
        _=>(a.to_radians().cos(),a.to_radians().sin())}
}
fn physical(p: [f64;3], outer: [f64;3], inner: [f64;3], a: f64, b: f64) -> [f64;3] {
    let (ca,sa)=cosine_sine(a); let (cb,sb)=cosine_sine(b);
    let dx=p[0]-inner[0];let dy=p[1]-inner[1];
    let intermediate=[inner[0]+cb*dx-sb*dy,inner[1]+sb*dx+cb*dy,p[2]];
    let y=intermediate[1]-outer[1];let z=intermediate[2]-outer[2];
    [intermediate[0],outer[1]+ca*y-sa*z,outer[2]+sa*y+ca*z]
}
fn observed(id: usize, a: f64, b: f64, p: [f64;3], outer: [f64;3], inner: [f64;3]) -> ABCenterObservation {
    ABCenterObservation { id: format!("station-{id}"), center_evidence_id: format!("center-fit-{id}"),
        run_id: format!("original-run-{id}"), context: context(), a_deg: a, b_deg: b,
        center_mm: MachineBallCenterMm(physical(p,outer,inner,a,b)) }
}
fn from_poses(training: &[(f64,f64)], held: &[(f64,f64)], p: [f64;3], outer: [f64;3], inner: [f64;3]) -> ABFitRequest {
    ABFitRequest { context: context(), convention: PhysicalConvention::ActiveRxAThenLocalRzB,
        training: training.iter().enumerate().map(|(i,(a,b))|observed(i,*a,*b,p,outer,inner)).collect(),
        held_out: held.iter().enumerate().map(|(i,(a,b))|observed(i+training.len(),*a,*b,p,outer,inner)).collect(),
        config: ABFitConfig { numerical: NumericalPolicy {rank_relative_tolerance:1e-12,max_r_condition_inf:1e8,max_abs_coordinate_mm:1e9},
            max_stations: 1024,max_abs_angle_deg:1e9,min_holdout_joint_separation_deg:1.,
            max_training_residual_mm:1e-8,max_held_out_residual_mm:1e-8,
            outer_x_gauge_mm:outer[0],inner_z_gauge_mm:inner[2] } }
}
fn request() -> ABFitRequest {
    from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&[(90.,90.)],
        [12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.])
}
fn near(a: f64,b: f64,e: f64) {assert!((a-b).abs()<=e,"{a:.17e} != {b:.17e} within {e}");}
fn point_near(a: [f64;3],b: [f64;3],e: f64) {for j in 0..3 {near(a[j],b[j],e);}}
fn refusal(req: &ABFitRequest,code: ErrorCode) -> FitError {let e=fit_ab_axes(req).unwrap_err();assert_eq!(e.code,code,"{e:?}");e}

#[test]
fn exact_separate_excitation_identifies_seven_parameters() {
    let req=request();let untouched=req.clone();let out=fit_ab_axes(&req).unwrap();
    point_near(out.material_point_zero_pose_mm.0,[12.,-4.,21.],1e-12);
    point_near(out.outer_pivot_representative_mm.0,[7.,35.,-9.],1e-12);
    point_near(out.inner_pivot_representative_mm.0,[-6.,8.,13.],1e-12);
    assert_eq!(out.diagnostics.rank,7);assert_eq!(out.diagnostics.parameter_count,7);assert_eq!(out.diagnostics.row_count,9);
    assert_eq!(out.outer_axis_direction,[1.,0.,0.]);assert_eq!(out.inner_axis_direction_at_zero,[0.,0.,1.]);
    assert_eq!(out.parameter_order,["point_x","point_y","point_z","outer_y","outer_z","inner_x","inner_y"]);
    assert_eq!(out.distinct_training_a_orientations,2);assert_eq!(out.distinct_training_b_orientations,2);assert_eq!(out.distinct_training_joint_poses,3);
    assert_eq!(out.translation_origin_mm,req.training[0].center_mm);assert_eq!(req,untouched);
    assert!(!out.gauges.estimated);assert!(!out.machine_released);
    point_near(out.held_out.rows[0].predicted_mm.0,[6.,5.,-18.],1e-12);
}
#[test]
fn independent_nested_cardinal_goldens_fix_b_nesting_and_sign() {
    let mut req=request();
    let goldens=[((-90.,90.),[6.,65.,0.]),((90.,180.),[-24.,5.,-24.]),((180.,90.),[6.,44.,-39.])];
    for (i,((a,b),p)) in goldens.iter().enumerate() {
        let mut row=observed(i+20,*a,*b,[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);row.center_mm=MachineBallCenterMm(*p);req.held_out.push(row);
    }
    let out=fit_ab_axes(&req).unwrap();
    for (row,(_,p)) in out.held_out.rows[1..].iter().zip(goldens) {point_near(row.predicted_mm.0,p,1e-12);}
}
#[test]
fn two_joint_poses_repeated_have_rank_six_not_seven() {
    let req=from_poses(&[(0.,0.),(90.,90.),(0.,0.)],&[(45.,45.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    let error=refusal(&req,ErrorCode::RankDeficient);assert_eq!(error.diagnostics.unwrap().rank,6);
}
#[test]
fn varying_only_b_at_fixed_a_has_rank_five() {
    for a in [0.,90.] {
        let req=from_poses(&[(a,0.),(a,90.),(a,180.)],&[(45.,45.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
        let error=refusal(&req,ErrorCode::RankDeficient);assert_eq!(error.diagnostics.unwrap().rank,5);
    }
}
#[test]
fn varying_only_a_at_fixed_b_has_rank_five() {
    for b in [0.,90.] {
        let req=from_poses(&[(0.,b),(90.,b),(180.,b)],&[(45.,45.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
        let error=refusal(&req,ErrorCode::RankDeficient);assert_eq!(error.diagnostics.unwrap().rank,5);
    }
}
#[test]
fn full_turn_labels_do_not_create_rank_or_new_stationary_excitation() {
    let req=from_poses(&[(0.,0.),(360.,360.),(720.,-720.)],&[(90.,90.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    let error=refusal(&req,ErrorCode::RankDeficient);assert_eq!(error.diagnostics.unwrap().rank,3);
}
#[test]
fn both_gauges_change_only_representatives_not_geometry() {
    let req=request();let one=fit_ab_axes(&req).unwrap();let mut changed=req;
    changed.config.outer_x_gauge_mm = -900.;changed.config.inner_z_gauge_mm=700.;let two=fit_ab_axes(&changed).unwrap();
    assert_eq!(one.material_point_zero_pose_mm,two.material_point_zero_pose_mm);
    assert_eq!(&one.outer_pivot_representative_mm.0[1..],&two.outer_pivot_representative_mm.0[1..]);
    assert_eq!(&one.inner_pivot_representative_mm.0[..2],&two.inner_pivot_representative_mm.0[..2]);
    assert_eq!(one.training,two.training);assert_eq!(one.held_out,two.held_out);
    assert_eq!(two.outer_pivot_representative_mm.0[0],-900.);assert_eq!(two.inner_pivot_representative_mm.0[2],700.);
    assert!(!two.gauges.estimated);
}
#[test]
fn noncardinal_negative_and_nonzero_pivot_geometry_recovers_truth() {
    let req=from_poses(&[(-43.,18.),(27.,-81.),(116.,72.),(-108.,-125.)],&[(8.,31.),(-61.,145.)],
        [-27.5,41.25,63.125],[91.,-18.,72.],[-11.,30.,-7.]);
    let out=fit_ab_axes(&req).unwrap();point_near(out.material_point_zero_pose_mm.0,[-27.5,41.25,63.125],2e-12);
    point_near(out.outer_pivot_representative_mm.0,[91.,-18.,72.],2e-12);point_near(out.inner_pivot_representative_mm.0,[-11.,30.,-7.],2e-12);
}
#[test]
fn common_large_translation_is_restored_in_all_identifiable_components() {
    let shift=[1e8,-2e8,3e8];let p=[12.125+shift[0],-4.25+shift[1],21.5+shift[2]];
    let outer=[7.+shift[0],35.25+shift[1],-9.5+shift[2]];let inner=[-6.125+shift[0],8.5+shift[1],13.+shift[2]];
    let mut req=from_poses(&[(0.,0.),(90.,0.),(0.,90.),(-90.,180.)],&[(90.,90.),(180.,-90.)],p,outer,inner);
    req.config.max_training_residual_mm=1e-6;req.config.max_held_out_residual_mm=1e-6;
    let out=fit_ab_axes(&req).unwrap();point_near(out.material_point_zero_pose_mm.0,p,1e-6);
    point_near(out.outer_pivot_representative_mm.0,outer,1e-6);point_near(out.inner_pivot_representative_mm.0,inner,1e-6);
    assert_eq!(out.translation_origin_mm,req.training[0].center_mm);
    assert_eq!(out.gauges.outer_x_mm,outer[0]);assert_eq!(out.gauges.inner_z_mm,inner[2]);
}
#[test]
fn reported_residuals_use_final_global_returned_model() {
    let mut req=from_poses(&[(0.,0.),(90.,0.),(0.,90.),(-90.,180.),(180.,-90.)],&[(90.,90.)],
        [1e8+12.125,-2e8-4.25,3e8+21.5],[7.,-2e8+35.25,3e8-9.5],[1e8-6.125,-2e8+8.5,13.]);
    req.training[0].center_mm.0[1]+=0.0001;req.config.max_training_residual_mm=0.001;req.config.max_held_out_residual_mm=0.001;
    let out=fit_ab_axes(&req).unwrap();
    let p=out.material_point_zero_pose_mm.0;let outer=out.outer_pivot_representative_mm.0;let inner=out.inner_pivot_representative_mm.0;
    for group in [&out.training,&out.held_out] {
        let mut max=0_f64;let mut sum=0_f64;
        for row in &group.rows {
            let independent=physical(p,outer,inner,row.a_deg,row.b_deg);point_near(row.predicted_mm.0,independent,1e-7);
            let residual=[row.predicted_mm.0[0]-row.observed_mm.0[0],row.predicted_mm.0[1]-row.observed_mm.0[1],row.predicted_mm.0[2]-row.observed_mm.0[2]];
            assert_eq!(row.predicted_minus_observed_mm,residual);let norm=residual[0].hypot(residual[1]).hypot(residual[2]);
            near(row.norm_mm,norm,1e-15);max=max.max(norm);sum+=norm*norm;
        }
        near(group.max_position_mm,max,1e-15);near(group.sum_squared_mm2,sum,1e-14);near(group.rms_position_mm,(sum/group.rows.len() as f64).sqrt(),1e-14);
    }
    point_near(out.training.rows[0].predicted_mm.0,p,0.);
}
#[test]
fn heldout_noise_never_enters_fit_rank_condition_or_coefficients() {
    let req=request();let one=fit_ab_axes(&req).unwrap();let mut changed=req;
    changed.held_out[0].center_mm.0[2]+=0.004;changed.config.max_held_out_residual_mm=0.005;
    let two=fit_ab_axes(&changed).unwrap();assert_eq!(one.material_point_zero_pose_mm,two.material_point_zero_pose_mm);
    assert_eq!(one.outer_pivot_representative_mm,two.outer_pivot_representative_mm);assert_eq!(one.inner_pivot_representative_mm,two.inner_pivot_representative_mm);
    assert_eq!(one.diagnostics,two.diagnostics);assert_eq!(one.training,two.training);
    near(two.held_out.rows[0].predicted_minus_observed_mm[2],-0.004,1e-12);
    changed.config.max_held_out_residual_mm=0.003;refusal(&changed,ErrorCode::HeldOutResidualExceeded);
}
#[test]
fn corrupted_training_refuses_separate_training_gate() {
    let mut req=request();req.training.push(observed(20,180.,180.,[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]));
    req.training[0].center_mm.0[0]+=0.05;req.config.max_held_out_residual_mm=1.;refusal(&req,ErrorCode::TrainingResidualExceeded);
}
#[test]
fn noisy_overdetermined_geometry_reports_nonzero_residuals() {
    let poses=[(-60.,-130.),(-30.,-55.),(0.,0.),(25.,50.),(75.,135.),(110.,-105.),(-95.,45.),(170.,170.)];
    let mut req=from_poses(&poses,&[(13.,31.),(-47.,81.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    for (i,row) in req.training.iter_mut().enumerate() {row.center_mm.0[i%3]+=if i%2==0 {0.0002} else {-0.0002};}
    req.config.max_training_residual_mm=0.001;req.config.max_held_out_residual_mm=0.001;
    let out=fit_ab_axes(&req).unwrap();assert!(out.training.rms_position_mm>1e-6);assert_eq!(out.diagnostics.rank,7);
    point_near(out.material_point_zero_pose_mm.0,[12.,-4.,21.],0.001);point_near(out.inner_pivot_representative_mm.0,[-6.,8.,13.],0.001);
}
#[test]
fn joint_pose_holdout_can_reuse_each_individual_angle_from_different_rows() {
    let req=request();assert!(req.training.iter().any(|x|x.a_deg==90.));assert!(req.training.iter().any(|x|x.b_deg==90.));
    assert!(fit_ab_axes(&req).is_ok());
}
#[test]
fn toroidal_l_infinity_exclusion_refuses_aliases_and_diagonal_nearby_pose() {
    for held in [(360.,-720.),(90.,360.),(-720.,450.),(0.75,0.75)] {
        let req=from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&[held],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
        refusal(&req,ErrorCode::HoldoutNotIndependent);
    }
}
#[test]
fn torus_exact_boundary_and_branch_crossing_are_explicit() {
    let req=from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&[(1.,0.5)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    assert!(fit_ab_axes(&req).is_ok());
    let mut branch=from_poses(&[(179.,0.),(-91.,0.),(179.,90.)],&[(-179.,0.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    branch.config.min_holdout_joint_separation_deg=2.;assert!(fit_ab_axes(&branch).is_ok());
    branch.config.min_holdout_joint_separation_deg=2_f64.next_up();refusal(&branch,ErrorCode::HoldoutNotIndependent);
    let mut far=from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&[(180.,180.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    far.config.min_holdout_joint_separation_deg=180.;assert!(fit_ab_axes(&far).is_ok());
}
#[test]
fn unwrapped_rotary_values_and_distinct_physical_counts_are_preserved() {
    let mut req=from_poses(&[(720.,-360.),(810.,360.),(-720.,450.)],&[(810.,-270.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    req.training.push(observed(20,360.,720.,[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]));
    let out=fit_ab_axes(&req).unwrap();assert_eq!(out.distinct_training_joint_poses,3);assert_eq!(out.distinct_training_a_orientations,2);assert_eq!(out.distinct_training_b_orientations,2);
    assert_eq!(out.training.rows[1].a_deg,810.);assert_eq!(out.held_out.rows[0].b_deg,-270.);
    point_near(out.material_point_zero_pose_mm.0,[12.,-4.,21.],1e-12);
}
#[test]
fn tiny_negative_a_and_b_remain_signed_in_returned_predictions() {
    let r=1e8;
    for test_a in [true,false] {
        let p=if test_a {[0.,0.,r]} else {[r,0.,0.]};
        let held=if test_a {vec![(0.,45.),(-1e-14,45.),(1e-14,45.)]} else {vec![(45.,0.),(45.,-1e-14),(45.,1e-14)]};
        let mut req=from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&held,p,[0.;3],[0.;3]);
        req.config.max_training_residual_mm=1e-5;req.config.max_held_out_residual_mm=1e-5;
        let out=fit_ab_axes(&req).unwrap();let rows=&out.held_out.rows;let base=rows[0].predicted_mm.0;
        let expected=r*1e-14_f64.to_radians();
        if test_a {near(rows[1].predicted_mm.0[1]-base[1],expected,1e-10);near(rows[2].predicted_mm.0[1]-base[1],-expected,1e-10);}
        else {let e=expected/2_f64.sqrt();for j in [1,2] {near(rows[1].predicted_mm.0[j]-base[j],-e,1e-10);near(rows[2].predicted_mm.0[j]-base[j],e,1e-10);}}
    }
}
#[test]
fn weak_but_full_rank_excitation_requires_unscaled_condition_gate() {
    let mut req=from_poses(&[(0.,0.),(1e-5,0.),(0.,1e-5)],&[(90.,90.)],[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    req.config.numerical.max_r_condition_inf=1e5;
    let error=refusal(&req,ErrorCode::ConditioningRefusal);let d=error.diagnostics.unwrap();assert_eq!(d.rank,7);assert!(d.unscaled_r_condition_inf.unwrap()>1e5);
}
#[test]
fn point_on_inner_axis_does_not_turn_known_angle_rank_into_sign_qualification() {
    let req=from_poses(&[(0.,0.),(90.,0.),(0.,90.)],&[(90.,90.),(90.,-90.)],[-6.,8.,21.],[7.,35.,-9.],[-6.,8.,13.]);
    let out=fit_ab_axes(&req).unwrap();assert_eq!(out.diagnostics.rank,7);assert!(!out.machine_released);
    point_near(out.held_out.rows[0].predicted_mm.0,out.held_out.rows[1].predicted_mm.0,1e-12);
}
#[test]
fn all_observations_require_exact_identity_context() {
    for i in 0..6 {let mut req=request();let row=&mut req.held_out[0];
        match i {0=>row.context.frame.id.push('x'),1=>row.context.modal_context_id.push('x'),2=>row.context.probe_id.push('x'),
            3=>row.context.calibration_id.push('x'),4=>row.context.conversion_evidence_id.push('x'),_=>row.context.basis=EvidenceBasis::MeasuredInputReference}
        refusal(&req,ErrorCode::ContextMismatch);
    }
}
#[test]
fn duplicate_observation_or_evidence_ids_across_both_groups_refuse() {
    for evidence in [true,false] {let mut req=request();
        if evidence {req.held_out[0].center_evidence_id=req.training[1].center_evidence_id.clone();}
        else {req.held_out[0].id=req.training[1].id.clone();}
        refusal(&req,ErrorCode::DuplicateIdentity);
    }
    let mut req=request();req.training[1].center_evidence_id=req.training[0].center_evidence_id.clone();refusal(&req,ErrorCode::DuplicateIdentity);
}
#[test]
fn repeated_independent_heldout_captures_and_shared_run_remain_structural_only() {
    let mut req=request();let mut row=req.held_out[0].clone();row.id="repeat-new-id".into();row.center_evidence_id="repeat-new-evidence".into();req.held_out.push(row);
    for row in req.training.iter_mut().chain(&mut req.held_out) {row.run_id="one-collection-run".into();}
    let out=fit_ab_axes(&req).unwrap();assert_eq!(out.held_out.rows.len(),2);assert!(!out.machine_released);
}
#[test]
fn required_counts_combined_budget_and_declared_limits_refuse() {
    let mut req=request();req.training.pop();refusal(&req,ErrorCode::CountBudget);
    let mut req=request();req.held_out.clear();refusal(&req,ErrorCode::CountBudget);
    let mut req=request();req.config.max_stations=3;refusal(&req,ErrorCode::CountBudget);
    let mut req=request();req.config.max_stations=1025;refusal(&req,ErrorCode::CountBudget);
    let mut req=request();req.config.max_stations=4;req.held_out.push(observed(20,45.,45.,[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]));refusal(&req,ErrorCode::CountBudget);
}
#[test]
fn finite_coordinate_angle_gauge_and_residual_budgets_refuse() {
    for bad in [f64::NAN,f64::INFINITY,f64::NEG_INFINITY] {for i in 0..7 {let mut req=request();
        match i {0=>req.training[0].a_deg=bad,1=>req.held_out[0].b_deg=bad,2=>req.training[0].center_mm.0[0]=bad,
            3=>req.config.outer_x_gauge_mm=bad,4=>req.config.inner_z_gauge_mm=bad,5=>req.config.max_training_residual_mm=bad,_=>req.config.max_held_out_residual_mm=bad}
        assert!(fit_ab_axes(&req).is_err(),"case{i}");
    }}
    let mut req=request();req.config.max_abs_angle_deg=45.;refusal(&req,ErrorCode::RangeRefusal);
    let mut req=request();req.config.numerical.max_abs_coordinate_mm=20.;refusal(&req,ErrorCode::RangeRefusal);
    let mut req=request();req.config.inner_z_gauge_mm=1e9+1.;refusal(&req,ErrorCode::RangeRefusal);
    let mut req=request();req.config.min_holdout_joint_separation_deg=0.;refusal(&req,ErrorCode::RangeRefusal);
    let mut req=request();req.config.max_training_residual_mm=0.;refusal(&req,ErrorCode::RangeRefusal);
}
#[test]
fn inferred_parameter_budget_is_checked_even_when_all_centers_fit() {
    let mut req=from_poses(&[(0.,0.),(1.,0.),(0.,1.)],&[(1.,1.)],
        [1.,2.,3.],[7.,500.,-500.],[-400.,400.,13.]);
    req.config.numerical.max_abs_coordinate_mm=100.;
    for row in req.training.iter().chain(&req.held_out) {
        assert!(row.center_mm.0.iter().all(|x|x.abs()<100.));
    }
    let error=refusal(&req,ErrorCode::RangeRefusal);
    assert_eq!(error.field,"fitted AB parameter");
}
#[test]
fn invalid_labels_and_late_bad_holdout_do_not_get_accepted_model() {
    for bad in [""," ","has\nnewline","µ"] {let mut req=request();req.held_out[0].center_evidence_id=bad.into();refusal(&req,ErrorCode::InvalidInput);}
    let mut req=request();req.held_out.push(observed(20,45.,45.,[12.,-4.,21.],[7.,35.,-9.],[-6.,8.,13.]));
    req.held_out[1].center_mm.0[0]+=0.1;let before=req.clone();refusal(&req,ErrorCode::HeldOutResidualExceeded);assert_eq!(req,before);
}
#[test]
fn diverse_independent_nested_models_roundtrip() {
    for i in 0..16 {let k=i as f64;let p=[12.+0.75*k,-4.-1.25*k,21.+0.5*k];let outer=[7.,35.-0.5*k,-9.+0.25*k];let inner=[-6.+k,8.-0.3*k,13.];
        let req=from_poses(&[(-43.+k,18.),(27.,-81.+k),(116.-k,72.),(-108.,-125.+k)],&[(8.,31.),(-61.,145.)],p,outer,inner);
        let out=fit_ab_axes(&req).unwrap();point_near(out.material_point_zero_pose_mm.0,p,1e-11);
        point_near(out.outer_pivot_representative_mm.0,outer,1e-11);point_near(out.inner_pivot_representative_mm.0,inner,1e-11);
    }
}

//! Independent original station-planner tests; no controller or vendor data.
use camcraft_ballprobe::{EvidenceBasis, MachineBallCenterMm, MachineFrameMm, PhysicalConvention};
use camcraft_ballprobe::planner::*;

fn request() -> BootstrapPlanRequest {
    BootstrapPlanRequest { basis: EvidenceBasis::SyntheticReference,
        frame: MachineFrameMm { id:"independent-machine-mm".into() },
        convention: PhysicalConvention::ActiveRxAThenLocalRzB, sphere_radius_mm:5.25,
        probe: ProbeEnvelope { id:"original-probe".into(),physical_tip_radius_mm:1.75,shaft_radius_mm:0.375,
            mechanical_overtravel_mm:1.,stopping_allowance_mm:0.125,pretravel_bound_mm:0.0625,
            command_to_center_mm:[1.25,-2.5,8.],shaft_axis:ShaftAxis::PositiveMachineZ },
        limits:SearchLimits { center_uncertainty_mm:0.125,standoff_mm:2.,search_inside_mm:0.5,
            minimum_clearance_mm:0.25,minimum_trigger_travel_mm:0.25,endpoint_margin_mm:0.125,
            protected_feed_mm_min:85.,probe_feed_mm_min:23. },
        numeric:PlanNumericPolicy {max_abs_coordinate_mm:1e6,max_abs_angle_deg:1e6,min_holdout_separation_deg:1.},
        stations:[-20.,55.,17.].iter().enumerate().map(|(i,a)|BootstrapStationSpec {
            id:format!("station-{i}"),role:if i<2 {BootstrapRole::Training}else{BootstrapRole::HeldOut},
            a_deg:*a,b_deg:0.,approximate_center_mm:MachineBallCenterMm([12.,-4.,9.]) }).collect() }
}
fn close(a:f64,b:f64,e:f64){assert!((a-b).abs()<=e,"{a:.17e} != {b:.17e} (tol{e})");}
fn point(a:[f64;3],b:[f64;3]){for j in 0..3{close(a[j],b[j],1e-12);}}
fn normal(i:usize)->[f64;3]{[[0.,0.,1.],[-1.,0.,0.],[0.,1.,0.],[0.,-1.,0.]][i]}
fn norm(p:[f64;3])->f64{(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]).sqrt()}
// Independent exact dyadic comparison for these bounded test values. Decode
// f64 sign/exponent/mantissa and align as checked i128 integers; no rounded
// subtraction decides whether the returned interval covers the allowance.
fn dyadic(x:f64)->(i128,i32){assert!(x.is_finite());let bits=x.to_bits();let ex=((bits>>52)&2047)as i32;
    let m=if ex==0{bits&((1_u64<<52)-1)}else{(1_u64<<52)|(bits&((1_u64<<52)-1))};
    ((m as i128)*if bits>>63==0{1}else{-1},if ex==0{-1074}else{ex-1023-52})}
fn aligned_dyadics(inputs:&[f64])->Vec<i128>{let values:Vec<_>=inputs.iter().map(|v|dyadic(*v)).collect();
    let emin=values.iter().filter(|(m,_)|*m!=0).map(|(_,e)|*e).min().unwrap();
    values.iter().map(|(m,e)|if *m==0{0}else{
        m.checked_mul(1_i128.checked_shl((e-emin)as u32).unwrap()).unwrap()}).collect()
}
fn exact_span_covers(end:f64,stop:f64,sign:f64,allowance:f64)->bool{
    let aligned=aligned_dyadics(&[end,stop,allowance]);
    (sign as i128)*(aligned[0]-aligned[1])>=aligned[2]
}
fn exact_stop_covers(t:&TouchPlan,allowance:f64){let k=t.axis.index();
    assert!(exact_span_covers(t.endpoint_center_mm.0[k],t.stop_extension_center_mm.0[k],t.outward_sign,allowance));}
fn failure(req:&BootstrapPlanRequest,code:PlanErrorCode)->PlanError{
    let e=plan_bootstrap_stations(req).unwrap_err();assert_eq!(e.code,code,"{e}");e
}

#[test]
fn golden_dyadic_searches_match_independent_physical_geometry(){
    let req=request();let out=plan_bootstrap_stations(&req).unwrap();assert_eq!(out.touch_count,12);
    for (si,st) in out.stations.iter().enumerate(){
        point(st.hover_center_mm.0,[12.,-4.,18.]);point(st.hover_command_mm.0,[10.75,-1.5,10.]);
        for (i,t) in st.touches.iter().enumerate(){let n=normal(i);
            let c=[12.,-4.,9.];let mut pre=c;let mut end=c;let mut stop=c;
            for k in 0..3{pre[k]+=9.*n[k];end[k]+=6.5*n[k];stop[k]+=6.375*n[k];}
            point(t.prepoint_center_mm.0,pre);point(t.endpoint_center_mm.0,end);point(t.stop_extension_center_mm.0,stop);
            point(t.outward_normal,n);point(t.inward_direction,n.map(|v|-v));
            assert_eq!(t.capture.sequence,(si*4+i+1)as u16);assert_eq!(t.capture.station_id,st.id);
            close(t.nominal_search_distance_mm,2.5,0.);close(t.represented_search_distance_mm,2.5,0.);
            close(t.represented_stopping_extension_mm,0.125,0.);
            close(t.represented_prepoint_clearance_lower_mm,1.875,0.);
            close(t.represented_minimum_trigger_travel_mm,1.8125,0.);
            close(t.represented_endpoint_margin_mm,0.3125,0.);
            close(t.represented_max_failed_skip_penetration_with_stop_mm,0.75,0.);
            close(t.ideal_shaft_clearance_lower_mm,0.625,0.);close(t.feed_mm_min,23.,0.);
        }
    }
}
#[test]
fn typed_action_order_captures_then_releases_actual_stop_before_lift(){
    let out=plan_bootstrap_stations(&request()).unwrap();
    for st in &out.stations{
        assert_eq!(st.actions.len(),26);assert!(matches!(st.actions[0],StationAction::ExternalEntry(_)));
        assert!(matches!(st.actions[25],StationAction::ExternalExit(_)));
        for (i,act) in st.actions.iter().enumerate(){if let StationAction::StationaryProbeSearch(t)=act{
            match &st.actions[i+1]{StationAction::CaptureAndValidate(c)=>assert_eq!(c.capture,t.capture),_=>panic!("capture order")}
            match &st.actions[i+2]{StationAction::ReleaseSearchAxis(r)=>{
                assert_eq!(r.from_actual_captured_stop,t.capture);assert_eq!(r.axis,t.axis);
                assert_eq!(r.outward_sign,t.outward_sign);assert_eq!(r.target_center_mm,t.prepoint_center_mm);
                assert_eq!(r.target_command_axis_mm,t.prepoint_command_mm.0[t.axis.index()]);assert_eq!(r.feed_mm_min,85.);
                assert!(r.required.contains(&Requirement::WithdrawFromActualStopOnSearchAxisOnly));
            },_=>panic!("release order")}
        }}
    }
}
#[test]
fn protected_links_change_one_axis_and_use_full_segment_bounds(){
    let req=request();let out=plan_bootstrap_stations(&req).unwrap();
    for st in &out.stations{let c=st.approximate_center_mm.0;
        let mut count=0;
        for action in &st.actions{if let StationAction::ProtectedAxisLink(l)=action{
            count+=1;let a=l.from_center_mm.0;let b=l.to_center_mm.0;
            assert_eq!((0..3).filter(|j|a[*j]!=b[*j]).collect::<Vec<_>>(),vec![l.axis.index()]);
            close(l.ideal_tip_clearance_lower_mm,1.875,0.);close(l.ideal_shaft_clearance_lower_mm,3.25,0.);
            let(mut tip,mut shaft)=(f64::INFINITY,f64::INFINITY);
            for k in 0..=500{let t=k as f64/500.;let p=[a[0]+(b[0]-a[0])*t-c[0],a[1]+(b[1]-a[1])*t-c[1],a[2]+(b[2]-a[2])*t-c[2]];
                tip=tip.min(norm(p)-7.-0.125);shaft=shaft.min(norm([p[0],p[1],p[2].max(0.)])-5.25-0.375-0.125);}
            assert!(l.ideal_tip_clearance_lower_mm<=tip+1e-12);assert!(l.ideal_shaft_clearance_lower_mm<=shaft+1e-12);
            assert_eq!(l.feed_mm_min,85.);assert!(l.required.contains(&Requirement::QualifiedUnexpectedHitProtection));
        }}assert_eq!(count,12);
    }
}
#[test]
fn search_shaft_bound_includes_all_points_through_stop_extension(){
    let out=plan_bootstrap_stations(&request()).unwrap();
    for st in &out.stations{for touch in &st.touches{
        let a=touch.prepoint_center_mm.0;let b=touch.stop_extension_center_mm.0;let c=st.approximate_center_mm.0;
        let mut sampled=f64::INFINITY;
        for i in 0..=1000{let t=i as f64/1000.;let p=[a[0]+t*(b[0]-a[0])-c[0],a[1]+t*(b[1]-a[1])-c[1],a[2]+t*(b[2]-a[2])-c[2]];
            sampled=sampled.min(norm([p[0],p[1],p[2].max(0.)])-5.25-0.375-0.125);}
        close(sampled,touch.ideal_shaft_clearance_lower_mm,1e-12);
    }}
}
#[test]
fn every_distinct_planned_center_has_explicit_command_mapping(){
    let req=request();let out=plan_bootstrap_stations(&req).unwrap();
    for st in &out.stations{assert_eq!(st.command_mappings.len(),15);
        for (i,m) in st.command_mappings.iter().enumerate(){
            assert!(!st.command_mappings[..i].iter().any(|x|x.planned_center_mm==m.planned_center_mm));
            let mut rec=[0.;3];for k in 0..3{assert_eq!(m.command_point_mm.0[k],m.planned_center_mm.0[k]-req.probe.command_to_center_mm[k]);
                rec[k]=m.command_point_mm.0[k]+req.probe.command_to_center_mm[k];}
            assert_eq!(m.reconstructed_center_mm.0,rec);point(m.reconstructed_minus_planned_mm,[0.;3]);
            assert_eq!(m.reconstruction_residual_norm_mm,0.);
        }
    }
}
#[test]
fn required_conditions_are_not_asserted_satisfied_or_machine_release(){
    let req=request();let before=req.clone();let out=plan_bootstrap_stations(&req).unwrap();
    assert_eq!(req,before);assert!(!out.machine_released);assert!(!out.interstation_motion_supplied);
    assert!(!out.command_reference_clearance_certified);assert_eq!(out.scope,PLANNER_SCOPE);
    match &out.stations[0].actions[0]{StationAction::ExternalEntry(e)=>{
        assert!(e.required.contains(&Requirement::QualifiedWholeAssemblyAndRotaryClearance));
        assert!(e.required.contains(&Requirement::QualifiedDatumConversionAndCalibration));
    },_=>panic!()}
    match out.stations[0].actions.last().unwrap(){StationAction::ExternalExit(e)=>
        assert!(e.required.contains(&Requirement::SeparateVerifiedRetractedIndexOrTrackingLink)),_=>panic!()}
}
#[test]
fn only_stated_four_poles_are_generated(){
    let out=plan_bootstrap_stations(&request()).unwrap();
    assert_eq!(out.pole_order,[Pole::TopZ,Pole::NegativeX,Pole::PositiveY,Pole::NegativeY]);
    for st in &out.stations{assert_eq!(st.touches.iter().map(|t|t.capture.pole).collect::<Vec<_>>(),out.pole_order);}
}
#[test]
fn physical_unwrapped_angles_roles_and_input_order_are_preserved(){
    let mut req=request();for(st,a)in req.stations.iter_mut().zip([700.,775.,737.]){st.a_deg=a;}
    let out=plan_bootstrap_stations(&req).unwrap();
    assert_eq!(out.stations.iter().map(|s|s.a_deg).collect::<Vec<_>>(),vec![700.,775.,737.]);
    assert_eq!(out.stations[2].role,BootstrapRole::HeldOut);
}
#[test]
fn station_count_cap_and_capture_sequence_are_bounded(){
    let mut req=request();for i in 3..32{let mut s=req.stations[2].clone();s.id=format!("station-{i}");req.stations.push(s);}
    let out=plan_bootstrap_stations(&req).unwrap();assert_eq!(out.touch_count,128);
    assert_eq!(out.stations[31].touches[3].capture.sequence,128);
    req.stations.push(req.stations[2].clone());failure(&req,PlanErrorCode::CountBudget);
    req.stations.truncate(2);failure(&req,PlanErrorCode::CountBudget);
}
#[test]
fn identity_and_identifier_requirements_are_strict(){
    let mut req=request();req.stations[2].id=req.stations[0].id.clone();failure(&req,PlanErrorCode::DuplicateIdentity);
    for bad in ["","   ","line\n","µ"]{let mut req=request();req.probe.id=bad.into();failure(&req,PlanErrorCode::InvalidInput);}
    let mut req=request();req.frame.id="x".repeat(129);failure(&req,PlanErrorCode::InvalidInput);
}
#[test]
fn inner_rotation_nonzero_is_never_inferred_as_a_only(){
    for b in [f64::MIN_POSITIVE,1.,360.]{let mut req=request();req.stations[2].b_deg=b;failure(&req,PlanErrorCode::UnsupportedInnerRotation);}
}
#[test]
fn training_and_withheld_roles_cannot_be_missing_or_modulo_aliases(){
    let mut req=request();for s in &mut req.stations{s.role=BootstrapRole::Training;}failure(&req,PlanErrorCode::InsufficientOrientations);
    let mut req=request();req.stations[1].a_deg=340.;failure(&req,PlanErrorCode::InsufficientOrientations);
    let mut req=request();req.stations[2].a_deg=340.;failure(&req,PlanErrorCode::HoldoutNotIndependent);
}
#[test]
fn holdout_exclusion_includes_exact_boundary_but_not_inside(){
    let mut req=request();req.stations[2].a_deg = -19.;plan_bootstrap_stations(&req).unwrap();
    req.stations[2].a_deg = -19.0001;failure(&req,PlanErrorCode::HoldoutNotIndependent);
}
#[test]
fn signed_tiny_distinct_training_angle_is_not_collapsed(){
    let mut req=request();req.stations[0].a_deg=0.;req.stations[1].a_deg = -1e-14;
    plan_bootstrap_stations(&req).unwrap();
}
#[test]
fn pretravel_is_subtracted_from_earliest_trigger_margin(){
    let mut req=request();req.limits.standoff_mm=0.8;req.limits.center_uncertainty_mm=0.25;
    req.probe.pretravel_bound_mm=0.08;req.limits.minimum_trigger_travel_mm=0.5;
    failure(&req,PlanErrorCode::SearchRefusal);
}
#[test]
fn endpoint_window_bound_is_checked_without_hidden_slack(){
    let mut req=request();req.limits.endpoint_margin_mm=0.3125;plan_bootstrap_stations(&req).unwrap();
    req.limits.endpoint_margin_mm=f64::from_bits(0.3125_f64.to_bits()+1);failure(&req,PlanErrorCode::SearchRefusal);
}
#[test]
fn mechanical_overtravel_includes_uncertainty_and_stopping(){
    let mut req=request();req.probe.mechanical_overtravel_mm=0.75;plan_bootstrap_stations(&req).unwrap();
    req.probe.mechanical_overtravel_mm=f64::from_bits(0.75_f64.to_bits()-1);failure(&req,PlanErrorCode::OvertravelRefusal);
}
#[test]
fn stop_envelope_cannot_reach_closest_approach_plane(){
    let mut req=request();req.limits.search_inside_mm=6.75;req.probe.mechanical_overtravel_mm=20.;
    failure(&req,PlanErrorCode::SearchRefusal);
}
#[test]
fn shaft_collision_after_endpoint_but_within_stop_envelope_refuses(){
    let mut req=request();req.probe.shaft_radius_mm=0.875;
    close(6.5-5.25-0.875-0.125,0.25,0.);close(6.375-5.25-0.875-0.125,0.125,0.);
    let e=failure(&req,PlanErrorCode::ClearanceRefusal);assert_eq!(e.pole,Some(Pole::TopZ));assert_eq!(e.station_id.as_deref(),Some("station-0"));
}
#[test]
fn nonfinite_input_budgets_and_rates_refuse(){
    for bad in [f64::NAN,f64::INFINITY,f64::NEG_INFINITY]{for index in 0..8{let mut req=request();match index{
        0=>req.sphere_radius_mm=bad,1=>req.probe.stopping_allowance_mm=bad,2=>req.probe.command_to_center_mm[0]=bad,
        3=>req.limits.probe_feed_mm_min=bad,4=>req.limits.protected_feed_mm_min=bad,5=>req.stations[1].a_deg=bad,
        6=>req.stations[1].approximate_center_mm.0[0]=bad,_=>req.numeric.max_abs_coordinate_mm=bad}
        assert!(plan_bootstrap_stations(&req).is_err());}}
}
#[test]
fn explicit_positive_geometry_limits_refuse_out_of_domain(){
    for index in 0..10{let mut req=request();match index{
        0=>req.sphere_radius_mm=0.0001,1=>req.probe.physical_tip_radius_mm=0.,2=>req.probe.shaft_radius_mm=2.,
        3=>req.probe.stopping_allowance_mm=0.,4=>req.probe.pretravel_bound_mm = -0.1,5=>req.limits.probe_feed_mm_min=0.,
        6=>req.limits.center_uncertainty_mm=0.,7=>req.numeric.min_holdout_separation_deg=0.,
        8=>req.numeric.max_abs_coordinate_mm=1e7,_=>req.numeric.max_abs_angle_deg=1e7}
        assert!(plan_bootstrap_stations(&req).is_err());}
}
#[test]
fn derived_centers_and_commands_obey_explicit_coordinate_budget(){
    let mut req=request();req.stations[0].approximate_center_mm.0[2]=1e6;
    let e=failure(&req,PlanErrorCode::RangeRefusal);assert_eq!(e.station_id.as_deref(),Some("station-0"));
    let mut req=request();req.probe.command_to_center_mm[0] = -1e6;failure(&req,PlanErrorCode::RangeRefusal);
}
#[test]
fn vanished_stop_extension_in_planned_center_refuses(){
    let mut req=request();req.probe.stopping_allowance_mm=1e-320;
    let e=failure(&req,PlanErrorCode::GeometryResolution);assert_eq!(e.pole,Some(Pole::TopZ));
}
#[test]
fn represented_center_stop_but_collapsed_command_stop_refuses(){
    let mut req=request();for s in &mut req.stations{s.approximate_center_mm.0=[0.;3];}
    req.probe.command_to_center_mm=[0.,0.,999999.];req.probe.stopping_allowance_mm=1e-11;
    let e=failure(&req,PlanErrorCode::GeometryResolution);assert_eq!(e.field,"command search");
}
#[test]
fn command_reconstruction_residual_is_reported_without_clearance_claim(){
    let mut req=request();for s in &mut req.stations{s.approximate_center_mm.0=[0.1,0.1,0.1];}
    req.probe.command_to_center_mm=[900000.,900000.,900000.];
    let out=plan_bootstrap_stations(&req).unwrap();assert!(!out.command_reference_clearance_certified);
    assert!(out.stations[0].command_mappings.iter().any(|m|m.reconstruction_residual_norm_mm>0.));
    for m in &out.stations[0].command_mappings{let mut e=[0.;3];for k in 0..3{
        e[k]=(m.command_point_mm.0[k]+req.probe.command_to_center_mm[k])-m.planned_center_mm.0[k];}
        assert_eq!(m.reconstructed_minus_planned_mm,e);close(m.reconstruction_residual_norm_mm,norm(e),1e-20);}
}
#[test]
fn complete_stop_envelope_must_cover_allowance_from_returned_endpoint(){
    let mut req=request();for s in &mut req.stations{s.approximate_center_mm.0[2]=900000.;}
    req.probe.stopping_allowance_mm=0.1;
    match plan_bootstrap_stations(&req){Ok(out)=>{for st in &out.stations{for t in &st.touches{
        let k=t.axis.index();let covered=t.outward_sign*(t.endpoint_center_mm.0[k]-t.stop_extension_center_mm.0[k]);
        assert!(covered>=req.probe.stopping_allowance_mm,"stop extension {covered:.17e} is shorter than allowance{:.17e}",req.probe.stopping_allowance_mm);
        exact_stop_covers(t,req.probe.stopping_allowance_mm);
    }}},Err(e)=>assert!(matches!(e.code,PlanErrorCode::GeometryResolution|PlanErrorCode::OvertravelRefusal|PlanErrorCode::ClearanceRefusal))}
}

#[test]
fn ordinary_decimal_bootstrap_geometry_remains_usable_without_changing_search(){
    let mut req=request();req.sphere_radius_mm=6.35;
    req.probe.physical_tip_radius_mm=3.;req.probe.shaft_radius_mm=1.;
    req.probe.mechanical_overtravel_mm=1.6;req.probe.stopping_allowance_mm=0.1;
    req.probe.pretravel_bound_mm=0.08;req.probe.command_to_center_mm=[0.,0.,3.];
    req.limits=SearchLimits {center_uncertainty_mm:0.25,standoff_mm:3.,search_inside_mm:0.6,
        minimum_clearance_mm:0.5,minimum_trigger_travel_mm:0.5,endpoint_margin_mm:0.1,
        protected_feed_mm_min:100.,probe_feed_mm_min:30.};
    let centers=[[-199.92,-219.7941400193111,-329.00063647810094],
        [-199.92,-248.078411266773,-321.92956866623547],[-199.92,-232.98893218813453,-321.6757287525381]];
    for (i,s) in req.stations.iter_mut().enumerate(){s.a_deg=[15.,75.,45.][i];s.approximate_center_mm=MachineBallCenterMm(centers[i]);}
    let out=plan_bootstrap_stations(&req).expect("ordinary decimal reference dimensions should admit a conservative auxiliary stop envelope");
    for (i,st) in out.stations.iter().enumerate(){for t in &st.touches{
        let k=t.axis.index();let sign=t.outward_sign;
        assert_eq!(t.prepoint_center_mm.0[k],centers[i][k]+sign*(6.35+3.+3.));
        assert_eq!(t.endpoint_center_mm.0[k],centers[i][k]+sign*(6.35+3.-0.6));
        assert!(sign*(t.endpoint_center_mm.0[k]-t.stop_extension_center_mm.0[k])>=0.1);
        exact_stop_covers(t,0.1);
    }}
}

#[test]
fn auxiliary_stop_near_global_zero_does_not_require_many_ulp_steps(){
    for z in [-6.4,-6.45,-6.5,-6.55]{let mut req=request();req.probe.stopping_allowance_mm=0.1;
        for s in &mut req.stations{s.approximate_center_mm.0[2]=z;}
        let out=plan_bootstrap_stations(&req).expect("conservative auxiliary bound near zero");
        for st in &out.stations{for t in &st.touches{exact_stop_covers(t,0.1);}}
    }
}
#[test]
fn rounded_float_span_can_hide_exact_shortfall_reference_control(){
    let end=f64::from_bits(0.05_f64.to_bits()-1);let stop = -0.05;
    assert_eq!(end-stop,0.1);
    assert!(!exact_span_covers(end,stop,1.,0.1));
}
#[test]
fn outward_auxiliary_extension_rechecks_mechanical_overtravel(){
    let mut req=request();req.probe.stopping_allowance_mm=0.1;
    req.probe.mechanical_overtravel_mm=req.limits.search_inside_mm+req.limits.center_uncertainty_mm+req.probe.stopping_allowance_mm;
    for s in &mut req.stations{s.approximate_center_mm.0[2]=900000.;}
    failure(&req,PlanErrorCode::OvertravelRefusal);
}
#[test]
fn outward_auxiliary_extension_rechecks_shaft_clearance(){
    let mut req=request();req.probe.stopping_allowance_mm=0.1;req.limits.minimum_clearance_mm=0.65;
    for s in &mut req.stations{s.approximate_center_mm.0[2]=900000.;}
    failure(&req,PlanErrorCode::ClearanceRefusal);
}
#[test]
fn auxiliary_roundoff_receipt_matches_exact_binary_target(){
    let mut adjusted=0;
    for z in [0.,0.1,-6.4,-6.45,900000.]{let mut req=request();req.probe.stopping_allowance_mm=0.1;
        for s in &mut req.stations{s.approximate_center_mm.0[2]=z;}
        let out=plan_bootstrap_stations(&req).unwrap();
        for st in &out.stations{for t in &st.touches{let k=t.axis.index();let sign=t.outward_sign;
            let candidate=t.stop_candidate_center_mm.0[k];
            let exact=aligned_dyadics(&[t.endpoint_center_mm.0[k],0.1,candidate,t.stop_candidate_roundoff_mm]);
            assert_eq!(exact[0]-(sign as i128)*exact[1],exact[2]+exact[3]);
            assert!(t.stop_envelope_rounding_steps<=1);
            if t.stop_envelope_rounding_steps==1{adjusted+=1;
                assert_eq!(t.stop_extension_center_mm.0[k],if sign>0.{candidate.next_down()}else{candidate.next_up()});
            }else{assert_eq!(t.stop_extension_center_mm.0[k],candidate);}
            assert_eq!(t.stop_envelope_outward_adjustment_mm,sign*(candidate-t.stop_extension_center_mm.0[k]));
            exact_stop_covers(t,0.1);
        }}
    }
    assert!(adjusted>0);
}
#[test]
fn outward_auxiliary_extension_rechecks_closest_approach_plane(){
    let mut req=request();req.limits.search_inside_mm=6.77499999999;req.probe.stopping_allowance_mm=0.1;
    req.probe.mechanical_overtravel_mm=20.;for s in &mut req.stations{s.approximate_center_mm.0[2]=900000.;}
    assert!(7.-req.limits.search_inside_mm-0.1>req.limits.center_uncertainty_mm);
    failure(&req,PlanErrorCode::SearchRefusal);
}

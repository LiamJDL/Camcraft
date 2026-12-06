//! #5730 through the app: a 2D Pocket whose selected entry does not fit dives axially into solid in its place,
//! and the operation's warnings - what Verify returns - name that stand-in plunge once, advisory. The same pocket
//! with an entry that fits warns nothing.
//!
//! Provenance: our own fixture (a 40 x 40 block with a 20 x 20 blind pocket, as `contour_finish` draws it); no
//! vendor material consulted.
//!
//! Gate map: covers app::operation (generate), motion::machining2d (entry_warn), sim::verify.

use camcraft_app::cl::Toolpath;
use camcraft_app::commands::{AddTool, History, ImportModel, SetStock};
use camcraft_app::geometry::{Mesh, Point3, Triangle, cube, feature};
use camcraft_app::machining3d::Entry3D;
use camcraft_app::model;
use camcraft_app::operation::{self, FeatureSel, GeoSel, Height, KindInfo, OpParams, SrcRef, seed_params};
use camcraft_app::schema::{Location, Operation};
use camcraft_app::stock::StockShape;
use camcraft_app::tools::catalog;
use camcraft_app::verify::Warning;
use camcraft_app::world::new_world;
use flecs_ecs::prelude::World;

/// Half the pocket's side, its floor, and the 10 mm end mill.
const H: f64 = 10.0;
const FLOOR: f64 = 10.0;
const TOOL: &str = "EM-1000-4FL";

/// 40 x 40 x [0, 20] with a 20 x 20 blind pocket down to `FLOOR`.
fn block_with_pocket() -> Mesh {
    let flip = |t: &Triangle| Triangle::new(t.a, t.c, t.b);
    let quad = |a: Point3, b: Point3, c: Point3, d: Point3, f: &mut Vec<Triangle>| {
        f.push(Triangle::new(a, b, c));
        f.push(Triangle::new(a, c, d));
    };
    let mut f = Vec::new();
    let outer = cube(Point3::new(-20.0, -20.0, 0.0), Point3::new(20.0, 20.0, 20.0));
    f.extend(outer.facets[4..12].iter().cloned());
    let o = [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)];
    let i = [(-H, -H), (H, -H), (H, H), (-H, H)];
    for k in 0..4 {
        let n = (k + 1) % 4;
        let p = |(x, y): (f64, f64)| Point3::new(x, y, 20.0);
        quad(p(o[k]), p(o[n]), p(i[n]), p(i[k]), &mut f);
    }
    let inner = cube(Point3::new(-H, -H, FLOOR), Point3::new(H, H, 20.0));
    f.extend(inner.facets[4..12].iter().map(flip));
    f.extend(outer.facets[0..2].iter().cloned());
    f.extend(inner.facets[0..2].iter().map(flip));
    Mesh::from_facets(f)
}

fn world() -> (World, History) {
    let world = new_world();
    let mut h = History::default();
    h.execute(&world, ImportModel::from_mesh("part", block_with_pocket()));
    let loc = Location { pos: Point3::new(0.0, 0.0, 0.0), ..Default::default() };
    h.execute(&world, SetStock::new(&world, StockShape::Box { dx: 60.0, dy: 60.0, dz: 20.0 }, loc).expect("stock"));
    let tool = catalog().into_iter().find(|(n, _)| *n == TOOL).map(|(_, t)| t).expect("catalog");
    h.execute(&world, AddTool::new(&world, TOOL, tool).expect("tool"));
    (world, h)
}

/// The pocket's floor face.
fn floor(world: &World) -> SrcRef {
    let e = model::find_by_name(world, "part").expect("model");
    let f = model::features_of(world, &e).expect("features");
    let face = f
        .faces
        .iter()
        .filter(|face| face.normal[2] > 0.99)
        .find(|face| {
            face.loops.iter().filter(|l| l.kind == feature::LoopKind::Outer).any(|l| {
                l.verts.iter().filter_map(|&v| f.verts.get(v as usize)).all(|p| (p[2] - FLOOR).abs() < 1e-4)
            })
        })
        .expect("the floor face");
    SrcRef::Selection(vec![GeoSel { entity: "part".into(), feature: FeatureSel::Face(face.id) }])
}

fn kind_of(variant: &str) -> usize {
    (0..KindInfo::ALL.len())
        .find(|&i| format!("{:?}", seed_params(i).kind()) == variant)
        .unwrap_or_else(|| panic!("no kind {variant}"))
}

/// The 2D Pocket from Z20 to the floor in two 5 mm levels, entered by a helix of radius `helix`; `legs` is the
/// ramp's leg limit (0: none).
fn pocket(helix: f64, legs: f64) -> (Toolpath, Vec<Warning>) {
    let (world, _h) = world();
    let mut p = seed_params(kind_of("Pocket"));
    let OpParams::Pocket { stepover, stock_to_leave, clearance_z, retract_z, top_z, bottom_z, stepdown, entry, helix_radius, links, .. } =
        &mut p
    else {
        unreachable!("a Pocket");
    };
    (*stepover, *stock_to_leave) = (5.0, 0.0);
    (*clearance_z, *retract_z) = (Height::fixed(40.0), Some(Height::fixed(25.0)));
    (*top_z, *bottom_z, *stepdown) = (Height::fixed(20.0), Height::fixed(FLOOR), 5.0);
    (*entry, *helix_radius) = (Entry3D::Helix, helix);
    links.approach.ramp_max_len = legs;
    let o = Operation {
        tool: TOOL.into(),
        src: floor(&world),
        params: p,
        stamp: None,
        setup: None,
        area: Default::default(),
        coolant: Default::default(),
        after: Default::default(),
        suppressed: false,
    };
    operation::generate(&world, &o, "").expect("the pocket generates")
}

fn dives(t: &Toolpath) -> usize {
    t.notes.iter().filter(|n| n.contains("axial dive on the floor instead") || n.contains("dived at the pass start")).count()
}

#[test]
fn a_pocket_whose_helix_and_ramp_do_not_fit_warns_of_the_stand_in_plunge() {
    // The 10 mm tool leaves a 10 mm square of centre room: a helix of radius 6 does not fit, and 0.25 mm ramp legs
    // need more than 64 legs for a 5 mm level, so the centre-cutting tool dives into solid.
    let (t, warns) = pocket(6.0, 0.25);
    assert!(dives(&t) > 0, "a stand-in dive: {:?}", t.notes);
    let named: Vec<&Warning> = warns.iter().filter(|w| matches!(w, Warning::StandInDive { .. })).collect();
    assert_eq!(named.len(), 1, "one StandInDive: {warns:?}\n{:?}", t.notes);
    assert!(named[0].to_string().contains("plunges into solid at the plunge feed"), "{}", named[0]);
    assert!(warns.iter().all(|w| !w.blocks_post()), "advisory, nothing holds the post: {warns:?}");
    // Control: a helix of radius 2 fits, so nothing dives and nothing is warned.
    let (t, warns) = pocket(2.0, 0.0);
    assert_eq!(dives(&t), 0, "{:?}", t.notes);
    assert!(!warns.iter().any(|w| matches!(w, Warning::StandInDive { .. })), "{warns:?}");
}

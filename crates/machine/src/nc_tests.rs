//! Tests of `nc.rs`.

use super::*;

fn close(a: Ax, b: Ax) -> bool {
    (0..5).all(|k| (a[k] - b[k]).abs() < 1e-6)
}

#[test]
fn a_short_program_lands_where_the_control_would() {
    let mut off = Offsets::new();
    off.insert("G57".into(), [-300.0, -300.0, -600.0, -2.0, -0.5]);
    off.insert("G154P5".into(), [-310.0, -290.0, -580.0, -2.0, -0.5]);
    let mut len = HashMap::new();
    len.insert(1, 100.0);
    let prog = "%\nO1 (T)\nG21 G17 G90 G94 G57\nT1 M6\nG43 H1\nG0 A-90. B0.\nG0 X10. Y-20.\nG0 Z50.\nG1 Z40. F600.\nG2 X20. Y-10. I10. J0.\nG3 X10. Y-20. R10.\nG154 P5 G0 X0 Y0\nG81 G98 X5. Y5. Z-3. R2. F100.\nX6.\nG80\nG28 G91 Z0.\nM30\n";
    let r = read(prog, &off, &len, [0.0; 5]);
    assert!(r.notes.iter().all(|n| !n.contains("not read")), "{:?}", r.notes);
    let at = |line: usize| r.segs.iter().rev().find(|s| s.line == line).map(|s| s.b).unwrap();
    // M6 takes Z home; A B turn with their offsets.
    assert!(close(at(6), [0.0, 0.0, 0.0, -92.0, -0.5]));
    // the dog-leg: X moves 290, Y 320 at one rate, so X finishes first.
    let leg: Vec<_> = r.segs.iter().filter(|s| s.line == 7).collect();
    assert_eq!(leg.len(), 2);
    assert!(close(leg[0].b, [-290.0, -290.0, 0.0, -92.0, -0.5]));
    assert!(close(at(7), [-290.0, -320.0, 0.0, -92.0, -0.5]));
    // H1 goes on with the first Z: -600 + 50 + 100.
    assert!(close(at(8), [-290.0, -320.0, -450.0, -92.0, -0.5]));
    // a clockwise quarter round X20 Y-20 from X10 Y-20 to its top, X20 Y-10.
    let arc: Vec<_> = r.segs.iter().filter(|s| s.line == 10).collect();
    assert!(arc.len() > 10);
    assert!(close(at(10), [-280.0, -310.0, -460.0, -92.0, -0.5]));
    let top = arc.iter().map(|s| s.b[1]).fold(f64::MIN, f64::max);
    assert!((top - (-310.0)).abs() < 1e-9, "top {top}");
    assert!(close(at(11), [-290.0, -320.0, -460.0, -92.0, -0.5]));
    // the cycle on G154 P5: two holes, back to the start level each time.
    assert!(close(at(12), [-310.0, -290.0, -460.0, -92.0, -0.5]));
    let deep = r.segs.iter().filter(|s| s.line == 13).map(|s| s.b[2]).fold(f64::MAX, f64::min);
    assert!((deep - (-580.0 - 3.0 + 100.0)).abs() < 1e-9, "deep {deep}");
    assert!(close(at(14), [-304.0, -285.0, -460.0, -92.0, -0.5]));
    // G28 G91 Z0: Z home.
    assert!(close(at(16), [-304.0, -285.0, 0.0, -92.0, -0.5]));
    let secs: f64 = r.segs.iter().filter(|s| s.line == 9).map(|s| s.secs).sum();
    assert!((secs - 1.0).abs() < 1e-9, "10 mm at F600 is a second: {secs}");
}

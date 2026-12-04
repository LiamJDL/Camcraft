//! A made-up machine for tests here and in the crates that play programs on a machine: a table on X and Y under a
//! head on Z, in a URDF and a machine file that names it. Nothing of a real machine.
//! Provenance: our own invention.

use std::path::PathBuf;

/// The toy's bodies and joints.
pub const URDF: &str = r#"<?xml version="1.0"?>
<robot name="toy_mill">
  <link name="base"><collision><origin xyz="0 0.4 0.3"/><geometry><box size="0.3 0.1 0.6"/></geometry></collision></link>
  <link name="saddle"><collision><origin xyz="0 0 -0.08"/><geometry><box size="0.4 0.3 0.05"/></geometry></collision></link>
  <link name="table"><collision><origin xyz="0 0 -0.025"/><geometry><box size="0.6 0.3 0.05"/></geometry></collision></link>
  <link name="head"><collision><origin xyz="0 0 0.1"/><geometry><box size="0.1 0.1 0.2"/></geometry></collision></link>
  <joint name="y" type="prismatic"><parent link="base"/><child link="saddle"/><axis xyz="0 1 0"/>
    <limit lower="-0.3" upper="0.3" effort="1" velocity="1"/></joint>
  <joint name="x" type="prismatic"><parent link="saddle"/><child link="table"/><axis xyz="1 0 0"/>
    <limit lower="-0.4" upper="0.4" effort="1" velocity="1"/></joint>
  <joint name="z" type="prismatic"><parent link="base"/><child link="head"/><axis xyz="0 0 1"/>
    <limit lower="-0.6" upper="0.2" effort="1" velocity="1"/></joint>
</robot>
"#;

/// The toy's machine file; its `urdf` block names `toy.urdf` beside it.
pub const MCH: &str = r#"{
  "general": { "model": "Toy mill", "vendor": "Camcraft", "kind": "mill" },
  "kinematics": { "default": {
    "units": { "length": "mm", "angle": "degrees" },
    "parts": [ { "id": "base", "name": "table", "type": "table", "parts": [
      { "id": "x", "name": "X", "type": "linear", "travel": { "min": -400.0, "max": 400.0 }, "parts": [
        { "id": "y", "name": "Y", "type": "linear", "travel": { "min": -300.0, "max": 300.0 }, "parts": [
          { "id": "z", "name": "Z", "type": "linear", "travel": { "min": -600.0, "max": 200.0 }, "parts": [
            { "id": "head", "name": "head", "type": "head",
              "spindle": { "min_speed": 100.0, "max_speed": 12000.0, "body_diameter": 80.0, "body_length": 50.0 } } ] } ] } ] } ] } ],
    "urdf": { "file": "toy.urdf",
      "joints": { "X": { "joint": "x", "sign": -1 }, "Y": { "joint": "y", "sign": -1 }, "Z": "z" },
      "tool_link": "head", "table_link": "table" } } },
  "controller": { "post": "Fanuc", "synced_configuration": { "parts": {
    "X": { "coordinate": 0, "max_normal_speed": 5000.0, "max_rapid_speed": 10000.0 },
    "Y": { "coordinate": 1, "max_normal_speed": 5000.0, "max_rapid_speed": 10000.0 },
    "Z": { "coordinate": 2, "max_normal_speed": 3000.0, "max_rapid_speed": 8000.0 } } } }
}
"#;

/// A folder holding the toy, removed when dropped.
pub struct Toy(pub PathBuf);

impl Toy {
    /// Write the toy into a new folder under the system's temp folder, named for `tag` and this process.
    ///
    /// # Errors
    /// The folder or a file could not be written.
    pub fn new(tag: &str) -> std::io::Result<Toy> {
        let toy = Toy(std::env::temp_dir().join(format!("cc-machine-{tag}-{}", std::process::id())));
        std::fs::create_dir_all(&toy.0)?;
        std::fs::write(toy.0.join("toy.mch"), MCH)?;
        std::fs::write(toy.0.join("toy.urdf"), URDF)?;
        Ok(toy)
    }

    /// The machine file.
    #[must_use]
    pub fn mch(&self) -> PathBuf {
        self.0.join("toy.mch")
    }
}

impl Drop for Toy {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

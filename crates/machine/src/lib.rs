//! `camcraft-machine`: a posted program played on a machine file's URDF model, with the tool, the holder, the part and
//! its fixtures, and every hit and near miss named by its NC line and clearance.
//! Provenance: our own.

pub mod clash;
#[cfg(feature = "view")]
pub mod gpu;
pub mod mesh;
pub mod nc;
pub mod nets;
pub mod plan;
pub mod report;
pub mod scene;
pub mod solid;
pub mod stock;
pub mod timeline;
#[doc(hidden)]
pub mod toy;
#[cfg(feature = "view")]
pub mod view;

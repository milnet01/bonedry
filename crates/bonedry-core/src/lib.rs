/// A name read from a file, made safe for every exporter to write: characters that could end a
/// quoted string, a tag or a line become `_`.
#[must_use]
pub fn clean_name(name: &str) -> String {
    name.chars().map(|c| if c.is_control() || matches!(c, '"' | '\\' | '<' | '>') { '_' } else { c }).collect()
}

pub mod addon;
pub mod clip;
pub mod cloth;
pub mod d2;
pub mod dsl;
pub mod dsl_spec;
pub mod face;
pub mod gamedev;
pub mod unskew;
pub mod math;
pub mod mesh;
pub mod number;
pub mod rig;
pub mod sort;
pub mod tx;

pub use addon::{
    xml_escape,
    AddonManifest, BoneDryAddon, ExportArtifact, ExportContext, ExportContext2D, ExporterAddon,
    LintIssue, LintReport, LintRuleAddon, LintSeverity, RigProfileAddon, SweptCollision,
};
pub use clip::{frame_at, Clip, JointTrack, LinkTrack};
pub use cloth::{
    ClothGarment3D, ClothMaterial, ClothPin3D, ClothSim3DConfig, ClothTrack3D, GroomCurves3D, GroomTrack3D,
};
pub use face::FaceMarks;
pub use gamedev::{
    AnimEvent, ClipTag, EquippedProp2D, EquippedProp3D, FacialTrack, HitboxKind, HitboxWindow2D,
    HitboxWindow3D, RootMotionMode, SceneFigure, SlotSwap2D, SmearArc2D, SmearArc3D, Socket2D, Socket3D,
    StateMachineSpec, StateNodeSpec, StateTransitionSpec,
};
pub use d2::{
    Aabb2, Clip2D, ClothGarment2D, ClothPin2D, ClothSim2DConfig, ClothTrack2D, DeformMode2D, DrawItem2D, DrawOrderEvent2D,
    EqualityConstraint2D, IkConstraint2D, IkSolver2DKind, Joint2D, JointKind2D, JointTrack2D,
    Link2D, LinkTrack2D, MassProps2D, Mat2, Mesh2D, PathConstraint2D, PathSpacing2D, Rig2D, Rot2,
    Shape2D, SkinnedMesh2D, Style2D, SvgImportOptions, SvgPart, Transform2D,
    TransformConstraint2D, Vec2,
};
pub use unskew::{bone_ways, unskewed_locals};
pub use math::{Aabb, DMat, Mat3, Quat, ThinSvd, Transform, Vec3};
pub use mesh::{Axis, MaterialPbr, MorphTarget, TriMesh};
pub use rig::{
    ActuatorSpec, DeformMode, EqualityConstraint, Joint, JointId, JointKind, Link, LinkId,
    MassProperties, PistonSpec, RigGraph, SkinBinding, SkinnedMesh, TendonSpec,
};
pub use tx::{SceneDomain, SceneState, TxStore};

//! Rapier 3D physics plugin for viewport-lib.
//!
//! A thin adapter that runs [`rapier3d`] inside a `ViewportRuntime` as two
//! [`RuntimePlugin`](viewport_lib::RuntimePlugin)s and maps scene `NodeId`s to
//! rapier body and collider handles. It re-exports [`rapier3d`] and
//! [`parry3d`], and you build bodies and colliders with rapier's own types.
//!
//! # Quick start
//!
//! ```rust
//! use rapier_viewport_plugin::{
//!     parry3d::shape::SharedShape,
//!     rapier3d::prelude::{ActiveEvents, ColliderBuilder, RigidBodyBuilder},
//!     RapierPlugin,
//! };
//! use viewport_lib::{FixedTimestep, MaterialId, Scene, ViewportRuntime};
//!
//! let mut scene = Scene::new();
//! let floor_id = scene.add(None, glam::Mat4::IDENTITY, MaterialId::DEFAULT);
//! let box_id = scene.add(
//!     None,
//!     glam::Mat4::from_translation(glam::Vec3::new(0.0, 0.0, 5.0)),
//!     MaterialId::DEFAULT,
//! );
//!
//! let mut rapier = RapierPlugin::new();
//!
//! // Build bodies and colliders with rapier's own builders.
//! let floor_body = RigidBodyBuilder::fixed().build();
//! let floor_collider = ColliderBuilder::new(SharedShape::halfspace(glam::Vec3::Z)).build();
//! rapier.add_body(floor_id, floor_body, floor_collider);
//!
//! let box_body = RigidBodyBuilder::dynamic()
//!     .translation(glam::Vec3::new(0.0, 0.0, 5.0))
//!     .build();
//! let box_collider = ColliderBuilder::cuboid(0.5, 0.5, 0.5)
//!     .restitution(0.4)
//!     .active_events(ActiveEvents::COLLISION_EVENTS)
//!     .build();
//! rapier.add_body(box_id, box_body, box_collider);
//!
//! let (prepare, simulate) = rapier.clone().into_plugins();
//! let runtime = ViewportRuntime::new()
//!     .with_fixed_timestep(FixedTimestep::new(120.0))
//!     .with_plugin(prepare)
//!     .with_plugin(simulate);
//!
//! // Each frame:
//! //   let output = runtime.step(&mut scene, &mut selection, &frame_ctx);
//! //   for ev in output.events.drain::<RapierContactEvent>() { ... }
//! # let _ = runtime;
//! ```
//!
//! For impulses, velocities, joints, collision groups, sensor flags, locked
//! axes, spatial queries and the rest of rapier, use
//! [`RapierPlugin::with_body_mut`], [`RapierPlugin::with_collider_mut`] or
//! [`RapierPlugin::with_state_mut`], which give direct access to rapier's own
//! types.
//!
//! # Architecture
//!
//! Two `RuntimePlugin` implementors share a single `Arc<Mutex<RapierState>>`:
//!
//! | Phase    | Plugin                  | What it does                                                  |
//! |----------|-------------------------|---------------------------------------------------------------|
//! | Prepare  | `RapierPreparePlugin`   | Syncs fixed and kinematic body transforms from scene -> rapier |
//! | Simulate | `RapierSimulatePlugin`  | Calls `PhysicsPipeline::step`, writes dynamic bodies back     |
//!
//! The user-facing [`RapierPlugin`] keeps a third reference to the same state,
//! so bodies can be added or removed at runtime while the simulation runs.

pub mod events;
pub mod plugin;
pub mod state;

pub use events::RapierContactEvent;
pub use plugin::{RapierPlugin, RapierPreparePlugin, RapierSimulatePlugin};
pub use state::RapierState;

/// Re-export of the [`rapier3d`] crate so plugin consumers don't need a
/// separate dependency (and can't accidentally pull in a different version
/// than the plugin was built against).
pub use rapier3d;

/// Re-export of the [`parry3d`] crate (rapier's collision-detection backend).
/// Useful for building shapes and rays to use inside
/// [`RapierPlugin::with_state`] and the other `with_*` methods.
pub use parry3d;

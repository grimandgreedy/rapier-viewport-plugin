# Changelog

## [0.3.1]

- New `wgpu27`, `wgpu29` and `wgpu30` features forward the wgpu version choice to viewport-lib, plus a `serde` feature forwarded the same way. The defaults are `wgpu27` and `serde`, which match the previous behaviour. To build against wgpu 29 or 30, turn off default features and enable that one.
- The examples need the `wgpu27` feature, since eframe 0.33 embeds wgpu 27.

## [0.3.0]

- Update to viewport-lib 0.24. The examples submit `MeshItem`, viewport-lib's new name for `SceneRenderItem`.

## [0.2.0]

- Update to viewport-lib 0.23. Node world transforms are now `f64`; the plugin
  converts them to `f32` when it syncs kinematic and fixed bodies from the
  scene.
- The examples build against the 0.23 input API.

## [0.1.1]

- Update to viewport-lib 0.20. The plugin is source-compatible with 0.20 and
  needs no code changes.

## [0.1.0]

First release. Rapier 3D physics as a viewport-lib runtime plugin:

- `RapierPreparePlugin` / `RapierSimulatePlugin` run rapier on the runtime's
  fixed-timestep loop.
- `NodeId <-> Handle` map so bodies are addressed by scene `NodeId`.
- Transform writeback for dynamic bodies and NodeId-keyed contact events.
- `with_body_mut` / `with_collider_mut` / `with_state` / `with_state_mut` for
  direct access to the full rapier API (joints, queries, character controller).
- Eight examples and integration tests covering the lifecycle, sync, writeback,
  events, and a broad-phase raycast.

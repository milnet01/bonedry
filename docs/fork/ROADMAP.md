<!-- ants-roadmap-format: 1 -->
<!-- Generated from the Ants Terminal roadmap store. Edit it with roadmap_log; hand edits are discarded by the next write. -->
<!-- ants-roadmap-id-high-water: BONEDRY=12 -->
# BoneDry (fork) — Roadmap

Work on the milnet01/bonedry fork only (branch ants-integration). Upstream keeps no roadmap.

> **Format:** v1 — see roadmap-format.md.
> Every actionable bullet carries a stable ID; ID is identity,
> position is priority.

**Legend** — 📋 planned · 🚧 in progress · ✅ shipped · 💭 considered · 🚫 dropped

## BD01 — Adoption and first fixes

- ✅ [BONEDRY-0001] **Add a local gate script that pushes run first.**
  The pre-push hook has no local gate (git config ants.gate.command unset). Add scripts/local-ci.sh running the ci.yml checks, .ants/gate.conf and the git config key, per local-gate.md. Cargo runs with -j 4 under quiet-machine.
  **Layman:** Runs the same checks GitHub runs, on this machine, before anything is pushed.
  Kind: implement.
  Source: user.

- ✅ [BONEDRY-0002] **Limit `bonedry mcp` file reads and writes to the --root folders.**
  Native bonedry mcp only; the npm wrapper is BONEDRY-0010. eval's out,
  export's out, paths and path, a script's own export(), and every file
  a script loads (load, load_svg, load_anim, load_bvh, policy_rollout,
  policy_blend) must resolve inside a --root folder, symlinks followed.
  All of a call's files are checked before the first write. A bad --root
  or an unknown option exits 2. Modelled on Sculta's FORMA-0007 checker.
  **Layman:** Stops an AI agent using BoneDry from reading or writing files outside the project it works in.
  Kind: fix.
  Source: user.

- 📋 [BONEDRY-0003] **Fix the random bonedry-puffer build clash.**
  The release profile sets panic = "abort", so cargo test --release
  builds every dependency twice (tests need unwind). bonedry-puffer is
  rlib + cdylib, so both builds share one file name and the wrong one can
  be linked: "PufferAddon: BoneDryAddon is not satisfied" or "can't find
  crate for bonedry_cli" (4 of 8 builds on 2026-12-08). The local gate
  works around it with CARGO_PROFILE_RELEASE_PANIC=unwind for tests.
  Small upstream PR candidate: CI's cargo test --workspace --release
  hits the same race.
  **Layman:** Some test builds fail at random for a reason unrelated to the code being tested.
  Kind: fix.
  Source: planned.

- 📋 [BONEDRY-0004] **Write pass marks for game-engine export and cloth.**
  adopt-project (2026-12-08): the README names game engines and cloth as purposes, but no document says what counts as working for either (exports load and play in the engine; a limit on cloth stretch or penetration).
  **Layman:** Decide how we would know BoneDry's game exports and cloth actually work.
  Kind: doc.
  Source: planned.

- 📋 [BONEDRY-0010] **Make the npm bonedry-mcp wrapper honour --root, or refuse it.**
  sculta review of 9d0fddc (2026-12-08): npm/bin/bonedry-mcp.mjs never
  reads argv, so --root is silently ignored. npm/lib/runtime.mjs
  mounts any file a script names, writes with path.resolve (".."
  collapsed on paper) and writes even on a failed call. Port Sculta's
  FORMA-0008 fix, or at least exit 2 when --root is given.
  **Layman:** The JavaScript version of the BoneDry server ignores the folder limit; our installs do not use it.
  Kind: security.
  Source: review.

## BD02 — What Vestige needs

- ✅ [BONEDRY-0005] **Skin a Vestige .glb model and load the result in Vestige.**
  Must-have (Vestige reply 2026-12-08). BoneDry already has bind_skin
  and glTF skins export (JOINTS_0, WEIGHTS_0, inverseBindMatrices).
  The work is end to end: load a Vestige .glb, bind, export, and
  confirm Vestige's importer plays it. Which model is the user's choice
  (Vestige question 1, still open).
  User chose RiggedFigure (2026-12-08): skeleton removed, rebuilt with
  bone() at the original joint spots, bind_skin(mode="cor"), walk_cycle
  clip. Bind pose matches the original mesh exactly. Sent to Vestige to
  load.
  Vestige confirmed 2026-12-08 (headless, its own loader and
  SkeletonAnimator): 19 joints, 1.45 m upright, feet on the ground,
  clean loop, no warnings. Script: docs/fork/vestige/figure_walk.bd.
  **Layman:** Give one of Vestige's models a skeleton that moves its mesh, and check Vestige shows it right.
  Kind: feature.
  Source: user.

- 📋 [BONEDRY-0006] **Export idle, walk and run clips on one skeleton in a single .glb.**
  Must-have. Baked clips only: Vestige does its own IK, state machine
  and root motion. Vestige reads several clips per model, LINEAR and
  CUBICSPLINE keys.
  **Layman:** The basic movement animations a person or animal needs, in one file Vestige can switch between.
  Kind: feature.
  Source: user.

- 📋 [BONEDRY-0007] **Blink and lip-sync as glTF morph targets Vestige plays.**
  Must-have. BoneDry has blink_cycle and lip_sync (facial.rs); check
  they export as morph targets with WEIGHTS channels. Vestige reads up
  to 8 targets per mesh.
  **Layman:** Faces that blink and mouths that move with speech.
  Kind: feature.
  Source: user.

- 📋 [BONEDRY-0008] **Hair and cloth bakes Vestige can play.**
  Nice-to-have. BoneDry exports XPBD cloth as morph-target vertex
  animation in .glb, capped at 8 targets (glb_export.rs).
  **Layman:** Curtains, robes and hair that sway, baked into the model file.
  Kind: feature.
  Source: user.

- 🚫 [BONEDRY-0009] **Decide whether the shared asset library is a second --root.**
  Vestige keeps models in "/mnt/Games/3D Engine Assets/". bonedry mcp
  takes several --root folders; adding this one to the user-scope
  server lets every project write there too. User decision.
  User decided 2026-12-08: no. BoneDry keeps --root . only; copy a model
  into the project before rigging.
  **Layman:** Choose whether BoneDry may read and write the shared 3D asset folder as well as the project folder.
  Kind: chore.
  Source: user.

- 📋 [BONEDRY-0011] **Make actuate() on a ball joint move it, or refuse it.**
  bone() joins bones with ball joints (j_<bone>). actuate() accepts one, but the XPBD solver (crates/bonedry-solve/src/xpbd.rs) drives only hinge and slider joints, so the clip comes out frozen with no warning (found 2026-12-08 on BONEDRY-0005). Upstream PR candidate.
  **Layman:** Asking BoneDry to bend a character bone silently does nothing.
  Kind: fix.
  Source: planned.

- 📋 [BONEDRY-0012] **Find why retarget() of RiggedFigure's own walk gives a still clip.**
  rig | retarget(load_anim("RiggedFigure.glb")) onto a bone() skeleton exports 39 frames with no motion and no warning (2026-12-08). Likely unmatched bone names; it should say so. Matters for 0006 if clips come from mocap.
  **Layman:** Copying an existing animation onto a BoneDry skeleton silently gives a figure that stands still.
  Kind: fix.
  Source: planned.

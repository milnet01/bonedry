<!-- ants-roadmap-format: 1 -->
<!-- Generated from the Ants Terminal roadmap store. Edit it with roadmap_log; hand edits are discarded by the next write. -->
<!-- ants-roadmap-id-high-water: BONEDRY=151 -->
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
  2026-12-30: it also hits cargo test -p bonedry-cli, and so
  bench/verify_iso9283.py. The same workaround helps there.
  **Layman:** Some test builds fail at random for a reason unrelated to the code being tested.
  Kind: fix.
  Source: planned.

- 📋 [BONEDRY-0004] **Write pass marks for game-engine export and cloth.**
  adopt-project (2026-12-08): the README names game engines and cloth as purposes, but no document says what counts as working for either (exports load and play in the engine; a limit on cloth stretch or penetration).
  **Layman:** Decide how we would know BoneDry's game exports and cloth actually work.
  Kind: doc.
  Source: planned.

- ✅ [BONEDRY-0010] **Make the npm bonedry-mcp wrapper honour --root, or refuse it.**
  sculta review of 9d0fddc (2026-12-08): npm/bin/bonedry-mcp.mjs never
  reads argv, so --root is silently ignored. npm/lib/runtime.mjs
  mounts any file a script names, writes with path.resolve (".."
  collapsed on paper) and writes even on a failed call. Port Sculta's
  FORMA-0008 fix, or at least exit 2 when --root is given.
  Shipped 2026-12-23 in 5438ff1: npm/lib/roots.mjs applies the native
  server's rules; tested by npm/test/mcp_root.mjs. Windows is untested.
  **Layman:** The JavaScript version of the BoneDry server ignores the folder limit; our installs do not use it.
  Kind: security.
  Source: review.

- ✅ [BONEDRY-0035] **Queue the local gate once, not twice.**
  scripts/local-ci.sh re-runs itself under quiet-machine even when it is already
  inside a quiet-machine run, so the gate held one slot while it queued for a second
  (over an hour on 2026-12-23). Skip the re-run when QUIET_MACHINE_RUN is set.
  Shipped 2026-12-23: local-ci.sh runs in the slot it already has.
  **Layman:** BoneDry's checks waited in the machine queue twice and blocked a slot for other projects.
  Kind: fix.
  Source: planned.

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

- ✅ [BONEDRY-0006] **Export idle, walk and run clips on one skeleton in a single .glb.**
  Must-have. Baked clips only: Vestige does its own IK, state machine
  and root motion. Vestige reads several clips per model, LINEAR and
  CUBICSPLINE keys.
  Shipped 2026-12-08: idle_breathe, walk_cycle and run_cycle on the 0005
  skeleton, joined with pack_clips (docs/fork/vestige/figure_clips.bd).
  Vestige confirmed headless: 3 clips by name (idle 2.0 s, walk 0.83 s,
  run 0.40 s), clean loops, no drift, no warnings; crossfadeTo blends
  smoothly. Idle foot dips 1 cm below the ground (Vestige tolerance
  edge).
  **Layman:** The basic movement animations a person or animal needs, in one file Vestige can switch between.
  Kind: feature.
  Source: user.

- ✅ [BONEDRY-0007] **Blink and lip-sync as glTF morph targets Vestige plays.**
  Must-have. BoneDry has blink_cycle and lip_sync (facial.rs); check
  they export as morph targets with WEIGHTS channels. Vestige reads up
  to 8 targets per mesh.
  Found 2026-12-22: targets blink, jaw_open and smile and their weights
  channel are exported, but each target moves every vertex of the mesh by the
  same offset (glb_export.rs), so the whole head or body shifts and no eyelid
  or mouth moves. The work is real face shapes, not only a playback check.
  User decided 2026-12-22: BoneDry generates the face shapes from eye and
  mouth areas the script marks. Reusing shapes already in a model may come
  later. Build after BONEDRY-0023.
  Shipped 2026-12-22 (c57f4cd): face(eyes=, mouth=) in scripts makes
  eyeBlinkLeft/Right, jawOpen and mouthSmileLeft/Right, with normals.
  Sample: docs/fork/vestige/biped_face.bd. Vestige has not loaded it yet.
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

- ✅ [BONEDRY-0011] **Make actuate() on a ball joint move it, or refuse it.**
  bone() joins bones with ball joints (j_<bone>). actuate() accepts one, but the XPBD solver (crates/bonedry-solve/src/xpbd.rs) drives only hinge and slider joints, so the clip comes out frozen with no warning (found 2026-12-08 on BONEDRY-0005). Upstream PR candidate.
  Done 2026-12-24 in 28d8497 (with BONEDRY-0108): actuate() refuses a
  ball joint by name.
  **Layman:** Asking BoneDry to bend a character bone silently does nothing.
  Kind: fix.
  Source: planned.

- 📋 [BONEDRY-0012] **Find why retarget() of RiggedFigure's own walk gives a still clip.**
  rig | retarget(load_anim("RiggedFigure.glb")) onto a bone() skeleton exports 39 frames with no motion and no warning (2026-12-08). Likely unmatched bone names; it should say so. Matters for 0006 if clips come from mocap.
  **Layman:** Copying an existing animation onto a BoneDry skeleton silently gives a figure that stands still.
  Kind: fix.
  Source: planned.

- ✅ [BONEDRY-0013] **Export the real joint parent links in the glTF node tree.**
  Vestige request (2026-12-08, BONEDRY-0006 check): glb_export.rs makes every joint a child of the rig root with world-space values, so Vestige builds 19 unparented joints. Playback is right, but IK, rotating a parent joint in code and retargeting do not carry down the chain. Write each joint under its parent with local transforms and matching animation channels.
  Built 2026-12-08 (819e42f, ad28e63, c11c1eb): joints written under
  their parent with local transforms and channels; walk and run in
  figure_clips.bd baked at 120 Hz so feet do not sink between keys.
  Reviewed by sculta and vestige; awaiting Vestige measurement of the
  120 Hz clips.
  Shipped 2026-12-08. Vestige confirmed headless (c11c1eb): one 19-joint
  chain under 1 root, keyframe poses unchanged, clean loops. With walk
  and run baked at 120 Hz the lowest vertex is walk -5.4 mm and run -4.6
  mm (0006 file: -5.9 mm); their animation data is about 4x larger.
  **Layman:** Make the skeleton in the file a real chain, so moving a shoulder in the game also moves the arm and hand.
  Kind: feature.
  Source: user.

- 📋 [BONEDRY-0014] **Offer CUBICSPLINE keys in glTF clip export.**
  Vestige request (2026-12-08): its loader supports CUBICSPLINE (Hermite tangent triplets) but has never run it. BoneDry writes LINEAR only. One cubic test clip lets Vestige check its sampler.
  **Layman:** Smoother curve-based animation keys, and a test file so Vestige can check it plays them right.
  Kind: feature.
  Source: user.

- ✅ [BONEDRY-0015] **Stop walk_cycle and run_cycle stretching forearms and shins.**
  Vestige check of BONEDRY-0013 (2026-12-08), already present in the
  0006 world-track file: at the keys themselves, run stretches
  forearm->hand to 0.09-0.43 m (rest 0.186) and shin->foot to
  0.24-0.45 m (rest 0.276); walk is 0.15-0.27 and 0.26-0.40. Upper
  arms, thighs and idle stay at rest length. Likely hand and foot
  targets set with no length clamp.
  Built 2026-12-08: the clips never posed hand or foot (feet were tagged
  leg_L/leg_R; hands untagged), so the frozen bone pulled away; and
  walk_cycle assumed +X forward while the figure faces -Y, so it strode
  sideways. Fixed: unposed bones follow their parent,
  walk_cycle/run_cycle take forward=, scripts tag foot_L/foot_R. Every
  bone holds rest length in walk and run.
  Shipped 2026-12-08 (b418395, c32b04d). Vestige confirmed headless:
  forearm->hand 0.1855 and shin->foot 0.2758 in every sample of
  idle/walk/run; toes and steps point glTF +Z; lowest vertex walk -5 mm,
  run -9 mm; seamless loops. Reviewed by sculta and vestige.
  **Layman:** The walk and run animations stretch arms and legs like rubber; a skinned character would look wrong.
  Kind: fix.
  Source: review.

- 💭 [BONEDRY-0016] **Add keys in the glTF exporter where a planted foot would dip, re-solving the leg.**
  Tried and reverted in BONEDRY-0013 (4765b79, 7455afc): an engine
  blends each joint's local keys, so a planted foot arcs between keys.
  Adding keys that hold the foot in place stretches the ankle or
  separates the knee unless thigh and shin are re-solved (two-bone IK)
  at each added key (Sculta review). Baking fast clips at 120 Hz in the
  script avoids it for now.
  **Layman:** Let the exporter smooth fast animations itself, instead of every script baking them at a high rate.
  Kind: feature.
  Source: review.

- ✅ [BONEDRY-0017] **Stop knees snapping within one frame in walk_cycle and run_cycle.**
  Vestige check of BONEDRY-0013 at 120 Hz (2026-12-08), also in the
  0006 30 Hz file: run shin_R turns 45 degrees in one 1/120 s step at
  t=0.35 (0 the step before), with thigh_R 24 and foot_R 21; walk
  shin_L 20.6 at t=0.55, shin_R 18.9 at t=0.133. Looks like a knee flip
  or foot-lock release inside the solver; shows as a knee pop.
  Built 2026-12-08: the snap was the leg locking straight (rest reach
  97.6%; targets beyond reach). walk_cycle now lowers the hips by the
  least constant amount keeping every ankle target within 95% of leg
  length. Walk peak 4.4 deg per 1/120 s step (was 20.6); run lock snap
  gone (was 45), mid-swing whip remains (BONEDRY-0018).
  Shipped 2026-12-08. Hip drop capped at 35% of leg length (sculta
  review: uncapped, long strides flipped knees). Walk has no rotation
  spikes; run keeps a 21 deg/step mid-swing whip, tracked in
  BONEDRY-0018.
  **Layman:** The run and walk animations have a sudden knee jerk at one moment in each step.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0018] **Give run_cycle a flight phase so the run neither crouches nor whips its legs.**
  Found fixing BONEDRY-0015/0017 (2026-12-08): run_cycle reuses the walk's
  50% stance, so a 1 m stride makes the planted foot travel +-25 cm under
  the hip. To keep legs off full extension the hips now sit 10-21 cm low
  (figure 0.47-0.58 m vs 0.686 standing), and the thigh whips about 21
  degrees per 1/120 s step mid-swing. Run-only strict lint fails on
  LDLJ jerk (shin, foot, toe) and a loop-seam jump on the right leg; the
  old run failed LDLJ on the shins too.
  Vestige measurement of b418395 (2026-12-08): no blocking findings; the
  run foot is planted 70 of 121 samples (58%), so it reads as a crouched
  jog; a hard cut idle->run jumps 0.31 m in one frame (was 0.25), a 0.25
  s crossfade gives 0.026 m.
  Built 2026-12-17 (2e260a5): StrideWheelConfig.stance_fraction;
  run_cycle stance 0.25, step 0.11 m, bounce 0.025 m. Figure run: hips
  0.58-0.61 m (were 0.47-0.58), both feet up 37% of frames, worst leg
  turn 6.5 deg per 1/120 s step (was 21), run alone passes strict lint
  (was 9 warnings); walk byte-identical. footstep events now fire on
  touchdown. Awaiting Vestige's check.
  Shipped 2026-12-17. Vestige: nothing breaks; no BoneDry clip is
  imported there yet, and its footsteps come from physics, not clip
  events. Its visual check waits for the run's import.
  **Layman:** The run animation crouches low and flicks its legs too fast in the middle of each stride.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0019] **Keep the toes on the feet in idle_breathe.**
  Found 2026-12-08: in figure_clips.bd's idle, foot_L->toe_L spans
  0.057-0.076 m (rest 0.072) while walk and run hold 0.072.
  Shipped 2026-12-23 in 36d1eb5: the cause was apply_foot_lock_3d, which
  left everything hanging from a pinned leg behind.
  **Layman:** In the standing idle animation the toes drift slightly off the feet.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0020] **Make root motion, cloth wind, foot-lock polish and retarget use the clip's travel direction.**
  Clip.declared_travel_dir (added for BONEDRY-0015) is read only by the
  FOOT_SLIDE lint. These still assume travel along +X:
  crates/bonedry-core/src/gamedev.rs root-motion bake, cloth3d.rs travel
  wind, polish.rs foot lock, retarget.rs (copies speed, not direction).
  Shipped 2026-12-23 (1b9c3e9). Cloth simulated after root_motion("extract")
  no longer feels the travel twice.
  **Layman:** Some BoneDry features still assume every character walks along the same axis.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0021] **Lint every clip in pack_clips, not only the first.**
  Found 2026-12-08: figure_clips.bd passed --strict --deny-warnings while
  its walk and run, linted alone, failed (LDLJ jerk on the shins). The
  report names only the first clip (idle).
  Shipped 2026-12-22 (9794836), 3D and 2D; each warning names its clip.
  figure_clips.bd passes strict lint on idle, walk and run.
  **Layman:** BoneDry's quality check looks at only the first animation in a multi-animation file.
  Kind: fix.
  Source: review.

- 📋 [BONEDRY-0022] **Generate a motion-matching clip library on one skeleton.**
  User decision 2026-12-08: motion matching is split. Vestige runs the
  per-frame search; BoneDry makes the clips and their fingerprints.
  The library needs walks and runs at several speeds, turns, starts,
  stops and strafes with one consistent posture, so jumps between clips
  do not bob. Needs BONEDRY-0018 (run posture) and 0021 (lint every clip).
  **Layman:** Make the large set of movement clips (speeds, turns, starts, stops, sidesteps) a motion-matching game picks from.
  Kind: feature.
  Source: user.

- ✅ [BONEDRY-0023] **Write motion-matching tags into each exported clip.**
  User decision 2026-12-08, on Vestige's advice: no baked fingerprints.
  Vestige's MotionDatabase extracts features at load (27 floats, search
  every 0.1 s, KD-tree built at load), so baking them would duplicate
  the maths. BoneDry writes what Vestige cannot derive: per-clip tags
  with time ranges (stop, turn, start, strafe, loop / no-loop, not
  searchable) in glTF extras on each animation, in the .glb. Revisit
  baking only if a measured load time calls for it.
  Vestige asked 2026-12-22 (its 3D_E-1248): its runtime holds a per-frame
  bitmask of locomotion, idle, turning, stopping, starting, jumping and
  do-not-enter. It also wants a small redistributable sample pack.
  Format agreed with Vestige 2026-12-22, no sidecar:
  animations[i].extras.bonedry.tags = [{"tag","start","end"}]. Names:
  locomotion, idle, turning, stopping, starting, jumping, do_not_enter.
  Seconds on the animation's own time axis, start included, end excluded; an
  end at or past the last key includes the last frame. Overlaps combine. A
  range across a loop's seam is written as two ranges. Vestige skips, with a
  warning, an unknown name, a non-finite number or end <= start.
  Sample for its public repo: BoneDry's generated biped with walk, run, idle
  and strafe first; turns, starts and stops follow BONEDRY-0022.
  User decided 2026-12-22: build this next, before BONEDRY-0007.
  Shipped 2026-12-22 (a42774a): tag("turning", from=, to=) in scripts.
  Sample: docs/fork/vestige/biped_clips.bd (idle, walk, run). Strafe is left
  out until BONEDRY-0027.
  2026-12-23 (4feb599): the sample now has the strafes too
  (BONEDRY-0027).
  **Layman:** Label each clip (stop, turn, start, do-not-jump-here) so the game picks the right moments.
  Kind: feature.
  Source: user.

- ✅ [BONEDRY-0024] **Check that the 2D run_cycle's footstep events fire when each foot lands.**
  Found in the BONEDRY-0018 review (2026-12-17): crates/bonedry-motion/src/d2/gamedev2d.rs puts footstep_L at 25% and footstep_R at 75% of the clip, the times the 3D run had wrong (footstep_L fired when the right foot landed). Not yet checked against generate_walk_cycle_2d's leg phases.
  Shipped 2026-12-23 (bec18b0): the 2D run named the wrong foot, with that foot
  in the air. Its events now fire when each foot really lands, and mirror_clip
  swaps _L/_R event names on 2D clips. The 2D walk_cycle, strafe_pack and
  crouch_walk write no footstep events.
  **Layman:** In 2D runs the footstep sound may play for the wrong foot.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0025] **Stop jump_arc and dodge_roll sliding the feet, and dodge_roll jerking.**
  Found 2026-12-22 by BONEDRY-0021: packed in the two knight examples, 3D
  jump_arc slides a foot at up to 0.75 m/s and dodge_roll at 1.97 m/s with
  jerk spikes; 2D jump 1.59 and dodge 3.42 m/s (limit 0.20). Then turn
  foot_slide and ldlj back on in examples/gamedev_{2d,3d}_knight_equipped.bd.
  Fixed 2026-12-24 in b8fef44.
  **Layman:** In the jump and dodge animations the feet skate along the ground.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0026] **Keep the inner clips when a pack is packed again.**
  Found in the BONEDRY-0021 review (2026-12-22): pack_clips keeps an inner
  pack nested, but all_clips() goes one level deep, so its extra clips are
  neither linted nor exported, with no warning. strafe_pack also returns a
  pack.
  Shipped 2026-12-22 (a42774a), 3D and 2D: pack_clips flattens an inner
  pack.
  **Layman:** Putting one bundle of animations inside another silently loses some of them.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0027] **Make strafe_pack step in the direction each clip names.**
  Found 2026-12-22 building the BONEDRY-0023 sample: in the exported .glb every
  strafe clip's feet travel forward and back only, and back, left and right pull
  the knee and ankle 12-30 cm off their bones. generate_strafe_pack_3d
  (crates/bonedry-motion/src/traversal.rs) turns the leg bones of a forward walk
  but does not move them. Then add strafe to docs/fork/vestige/biped_clips.bd;
  BONEDRY-0022 needs it too.
  Shipped 2026-12-23 (4feb599): each clip steps the way its name says while the
  body keeps facing forward, and the leg bones keep their length. root_motion on
  a 3D pack now covers every packed clip. biped_clips.bd has the four strafes,
  measured travelling 0.9 m along +Z, -Z, +X and -X. Vestige has not loaded them
  yet.
  **Layman:** The sidestep and backward-walk animations really walk forward, and the legs come apart at the knees.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0028] **Export the generated biped facing glTF +Z.**
  Vestige request 2026-12-22, not urgent: glTF 2.0 says an asset's front
  faces +Z; biped_rig faces +X. Vestige measures heading from +Z and
  mirrors left and right across X = 0. Turn the mesh, joints, inverse
  bind matrices and clips, not only a parent node, so the pelvis travels
  along +Z. An option is enough if the samples biped_clips.bd and
  biped_face.bd use it. root_motion("extract") travels only along +X, so
  BONEDRY-0020 comes first or with it. Tell Vestige when it is in.
  Shipped 2026-12-23 (1b9c3e9): turn(-90) as the last stage of a rig, clip or
  pack turns mesh, face shapes, joints, bind pose, cloth and clips. An option:
  characters still face +X without it. biped_clips.bd and biped_face.bd use it;
  measured pelvis travel +Z 0.9 m (walk) and 1.25 m (run). Vestige has not
  loaded them yet.
  **Layman:** Make BoneDry's own characters face the way other 3D programs expect, so games do not see them walking sideways.
  Kind: feature.
  Source: vestige-request-2026-12-22.

- ✅ [BONEDRY-0029] **Add footstep events to walk_cycle.**
  run_cycle writes footstep_L and footstep_R when each foot lands
  (BONEDRY-0018); walk_cycle writes none. 3D first; 2D run timing is
  BONEDRY-0024.
  Shipped 2026-12-23 (80abf38): walk_cycle and every 3D strafe_pack clip write
  footstep_R and footstep_L, value "walk", as each foot lands. crouch_walk and
  mirror_clip named the wrong foot; both fixed. Vestige has not loaded them yet.
  **Layman:** Walking animations should say when each foot lands, as running ones already do, so a game can play the sound.
  Kind: feature.
  Source: vestige-request-2026-12-22.

- 📋 [BONEDRY-0030] **Generate mouthClose, mouthFunnel, mouthPucker and browInnerUp face shapes.**
  Vestige looks these ARKit names up too and says they can wait
  (2026-12-22). BONEDRY-0007 makes the blink, jaw and smile shapes. The
  native binary is 3,120 bytes under its size budget as of c57f4cd, so
  room must be found first.
  2026-12-23 (1b9c3e9): 632 bytes under budget. Room can come from
  engine_gamedev.rs: root_motion, foot_lock and polish_motion now edit the clip
  in place instead of rebuilding it, and other stages there still rebuild it.
  2026-12-23 (4feb599): 8,336 bytes under budget, so room is there now.
  2026-12-23 (2d52bb9): 4,240 bytes under budget.
  **Layman:** More mouth and eyebrow movements, so speech and expressions look richer.
  Kind: feature.
  Source: vestige-request-2026-12-22.

- ✅ [BONEDRY-0031] **Keep a clip's travel direction when a .glb is loaded back.**
  Found in the BONEDRY-0028 review. The exporter does not write
  declared_travel_dir and import_glb_animated_bytes does not set it, so
  load_anim reads every clip as travelling along +X. On a turned clip a 3D to
  2D retarget and foot_lock then use the wrong axis. SKILL.md states the limit.
  Since 4feb599 a strafe also carries declared_facing, which the .glb loses the
  same way.
  Fixed 2026-12-24 in 1b4146f.
  **Layman:** An animation saved facing one way and loaded again is treated as if it walked along the old axis.
  Kind: fix.
  Source: review-2026-12-22.

- ✅ [BONEDRY-0032] **Apply 2D root_motion to every clip in a pack.**
  Found in the BONEDRY-0027 review: apply_root_motion_2d
  (crates/bonedry-motion/src/d2/gamedev2d.rs) changes only the first clip of a
  pack, with no warning. 3D covers every clip since 4feb599.
  Fixed 2026-12-24 in d42c5b2.
  **Layman:** In a 2D animation bundle, the setting that makes the character really travel changes only the first animation.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0033] **Keep an overlay clip's events right in additive_layer.**
  Found in the BONEDRY-0029 review. apply_additive_layer_3d
  (crates/bonedry-motion/src/gamedev.rs) copies every overlay event whatever the
  mask, and leaves its time unscaled although the overlay's poses are stretched to
  the base clip. A walk's arms over a run add the walk's footsteps too.
  Fixed 2026-12-24 in d42c5b2.
  **Layman:** Borrowing only the arm swing from a walk also borrows its footstep sounds, at the wrong moments.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0034] **Move events along with the poses in hitstop.**
  Found in the BONEDRY-0029 review. apply_hitstop_3d
  (crates/bonedry-motion/src/stylized.rs) holds and squeezes the poses but leaves
  the clip's events at their old times, so a footstep after the hit can fire
  before its foot lands.
  Fixed 2026-12-24 in d42c5b2.
  **Layman:** After a freeze-frame on a hit, later sounds can play slightly before the movement they belong to.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0036] **Keep the feet on the ground through the 2D walk, run and crouch.**
  Found 2026-12-23 by BONEDRY-0024. generate_walk_cycle_2d never lowers the
  hips, so the legs cannot reach the ground at full stride: on biped_2d the
  planted ankle rises about 10 cm in the default walk and 17 cm in a 1 m
  stride run. The 3D run had the same fault (BONEDRY-0018).
  Shipped 2026-12-23 (7dad4c5, 2d52bb9): the hips drop just enough for each
  planted foot to reach the ground, the run has a flight phase, and the
  crouch no longer pulls the shins off the thighs. The drop is capped at 35%
  of leg length, so a walk stride over about 1.07 m on biped_2d still lifts
  the foot at its ends.
  **Layman:** In 2D walks and runs the foot that should be on the ground lifts off it.
  Kind: fix.
  Source: review.

- ✅ [BONEDRY-0037] **Lean the 2D run and crouch forwards.**
  Found 2026-12-23 by BONEDRY-0036. generate_run_cycle_2d and
  generate_crouch_walk_2d set forward_lean_rad below zero, which tips the
  body back; the 2D walk's positive value leans forward.
  Shipped 2026-12-23 (5039820): both now lean forward at the angle they used to
  lean back.
  **Layman:** In 2D the running and crouching figures lean backwards instead of forwards.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0038] **Keep the hind legs of a 2D quadruped joined in walk_cycle.**
  Found in the BONEDRY-0036 review. build_quadruped_2d tags the hind shins as
  feet, so walk_cycle poses each shin and then moves it to the ankle, off the
  thigh. Its hips are not lowered either, because that would push the front
  paws into the ground. quadruped_gait is a separate generator.
  Shipped 2026-12-23 (d95f4b4): all four legs stay joined and step in
  diagonal pairs in the walk, run and crouch, and the hips drop so the paws
  reach the ground. The slide check now measures the paw, not the knee. The
  default 0.72 m stride is longer than quadruped_2d's legs can keep planted, so
  it still warns; a 0.5 m stride does not.
  **Layman:** A four-legged 2D character given the two-legged walk has its back legs come apart.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0039] **Stop the 2D foot-slide check depending on frame rate.**
  Found 2026-12-23 by BONEDRY-0036. FOOT_SLIDE_2D counts a foot within 15 mm
  of the ground as planted. At a high frame rate more of the lift-off and
  landing falls inside that band, so a walk that is clean at 30 fps can warn
  at 120.
  Fixed 2026-12-24 in d42c5b2.
  **Layman:** The same 2D walk can pass the sliding-feet check at one frame rate and fail it at another.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0040] **Keep the paws from sliding in the 2D quadruped_gait.**
  Found 2026-12-23 by BONEDRY-0038. generate_quadruped_gait_2d
  (crates/bonedry-motion/src/d2/traversal2d.rs) swings the legs by angle and
  does not plant the paws. On quadruped_2d the slide check reads about
  2.5 m/s in the default trot and 0.6 m/s in the gallop. The check looks only
  at bones tagged foot, so it never sees the front paws, tagged hand.
  Fixed 2026-12-24 in 263f493.
  **Layman:** A trotting or galloping 2D animal looks as if it skates over the ground.
  Kind: fix.
  Source: review-2026-12-23.

- ✅ [BONEDRY-0041] **Forget mounted files between calls in the npm bonedry-mcp.**
  Found in the BONEDRY-0010 review. npm/lib/runtime.mjs mounts each file a
  script names, and the engine keeps it until tx reset. read_input_bytes
  (crates/bonedry-cli/src/engine.rs) falls back to the bare file name, so
  after in.bvh was loaded, load_bvh("sub/in.bvh") on a missing file returns
  in.bvh. Clearing the mounts after each call needs a WASM entry point.
  Fixed 2026-12-30 in 148999b.
  **Layman:** The JavaScript server can load an earlier file with the same name instead of saying the file is missing.
  Kind: fix.
  Source: review-code 2026-12-23.
  Priority: 4 — Wrong file only when a script names a missing file; our installs use the native server.

- ✅ [BONEDRY-0042] **Take the toes along when the 2D foot lock pins a foot.**
  Found by BONEDRY-0019. apply_foot_lock_2d
  (crates/bonedry-motion/src/polish.rs) re-poses the thigh, shin and foot but
  not the bones hanging from them, as the 3D one did. Read in the code, not
  seen in a clip.
  Fixed 2026-12-24 in b8fef44.
  **Layman:** On a 2D figure with toes, the toes can drift off the feet when the feet are held to the ground.
  Kind: fix.
  Source: write-code 2026-12-23.
  Priority: 4 — Shows only on a 2D figure with bones below the foot, shin or thigh.

## BD03 — Findings of the full review, 2026-12-24

From review-code, review-tests and review-readability over the whole tree at
220e963. Only findings checked against the code are listed. Most were read, not
run: show each fault before fixing it.

- ✅ [BONEDRY-0043] **Refuse broken files and extreme values instead of crashing.**
  Written on branch bonedry-crash. glb_import (node cycles, vertex
  indices, accessor counts, names), bvh_import (Frames, CHANNELS),
  svg_import (hex colours), triangulate (refine), PolicyMlp sizes, joint
  ranges, stages on an empty rig, clip frames, gear teeth. Test:
  crates/bonedry-cli/tests/hostile_input.rs.
  Fixed 2026-12-24 in 68b9548.
  **Layman:** A damaged model, motion, drawing or policy file, or a huge number in a script, could shut BoneDry down.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 1 — A bad file ends the program or the MCP server.

- ✅ [BONEDRY-0044] **Keep names from files out of generated code.**
  Written on branch bonedry-crash: clean_name on import, and a quoted
  literal in bonedry-puffer.
  Fixed 2026-12-24 in 68b9548.
  **Layman:** A specially made model file could slip its own code into a Python, SVG or Godot file that BoneDry exports.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 1 — Opening a hostile model could lead to its code being run.

- ✅ [BONEDRY-0045] **Drop the old clip when a new rig is built.**
  commit_val in crates/bonedry-cli/src/engine.rs keeps active_clip;
  contact_sheet then indexes bones the new rig lacks.
  Fixed 2026-12-24 in a40591b and 92693c1.
  **Layman:** After making a second character, BoneDry can still use the first one's animation, and can shut down while drawing it.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 1 — Ends the MCP server in ordinary use.

- ✅ [BONEDRY-0046] **Keep the whole clip when avoid_collisions changes it.**
  solve collision.rs resolve_clip_collisions rebuilds poses from hinge
  and slider values only, and drops events, joint tracks, torques,
  hitboxes and packed clips, so lint cannot see them.
  Fixed 2026-12-24 in 2c5fcbb and 92693c1.
  **Layman:** Avoiding collisions can erase the character's travel, turntable and ball-joint movement.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 1 — Destroys movement in ordinary use, silently.

- ✅ [BONEDRY-0047] **Move twist bones in every packed clip.**
  bind twist.rs bake_twist_bones extends only the primary clip. Also:
  tracks use the limb rest frame, so skin rolls 90 degrees after
  turn(-90); the bake_twist_bones stage never spreads any twist.
  Fixed 2026-12-24 in d1b22bc and 92693c1.
  **Layman:** In a bundle of animations made for a game engine, forearms and other twisting limbs freeze in all but the first.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 1 — Breaks every packed character export to a game engine.

- ✅ [BONEDRY-0048] **Write Godot 2D and MuJoCo files those programs accept.**
  Order of sub-resources and MJCF excludes are written on bonedry-crash.
  Left: piston links are missing from the MJCF, and motors can name a
  loop joint that is not in the file (mjcf.rs actuator loop). Neither
  program was run.
  review-code-2026-12-24: connect, weld and tendon lines in mjcf.rs can
  also name bodies the file lacks.
  Fixed 2026-12-24 in d407a74.
  **Layman:** A 2D Godot scene with a state machine, or a robot with a piston, may be refused by the program it is made for.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0049] **Find the root bone of a loaded .glb.**
  import_glb_animated_bytes never sets rig.root, so a joint is taken for
  a loop closure.
  Fixed 2026-12-24 in 1b955f9.
  **Layman:** A loaded animation can lose part of its skeleton when the file does not list the root bone first.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0050] **Stand a loaded .bvh on the ground.**
  bvh_import.rs adds the rest pose's ground shift to root positions that
  are already absolute.
  Fixed 2026-12-24 in 1b955f9.
  **Layman:** A character from a motion-capture file can float a metre above the ground.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0051] **Scale the joints along with the rig in scale_rig.**
  engine.rs scale_rig leaves joint anchors, hulls, inertia, cloth and
  props unscaled.
  Fixed 2026-12-24 in 1b955f9.
  **Layman:** Resizing a character leaves its joints at the old size, so its limbs come apart when it moves.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0052] **Keep the head and arms on a layered body.**
  apply_additive_layer_3d and its 2D twin give an unmasked child of a
  masked bone its old world pose.
  Fixed 2026-12-24 in 1b955f9.
  **Layman:** Borrowing only the chest from another animation leaves the head and arms behind.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0053] **Mirror hitboxes, smears, cloth and hair in mirror_clip.**
  mirror_clip_3d leaves hitboxes, smear arcs, joint, cloth and groom
  tracks as they were. The 2D mirror_clip_2d also draws angle-0 parts
  upside down, keeps old cloth tracks, and leaves declared_speed_mps
  positive so root motion runs the wrong way.
  Fixed 2026-12-24 in 7ba240a.
  **Layman:** A mirrored sword swing still hits on the old side.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0054] **Simulate cloth and hair after the last change of pose.**
  engine_gamedev.rs finalize_val bakes cloth first; look_at, foot_lock
  and others do not clear it. root_motion also leaves hair behind.
  Fixed 2026-12-24 in 7ba240a.
  **Layman:** A cape keeps following the old movement after a later step changes the pose.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0055] **Keep 2D keyframes, cloth and strict checks in every stage order.**
  engine_2d.rs: keyframe and draw_order after a generated clip, piped
  export() without cloth or keyframes and with its clip dropped before
  strict lint, actuate with ik_track.
  Fixed 2026-12-24 in d2eb8fa.
  **Layman:** Some 2D scripts lose keyframes or cape movement, or skip the strict check, without a word.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0056] **Read SVG fills and hidden shapes as drawn.**
  svg_import.rs: fill none and unknown colours take the default; shapes
  in defs, clipPath, mask, symbol and pattern are imported.
  Fixed 2026-12-24 in e8ffffb.
  **Layman:** Unfilled shapes in a drawing come in as solid colour, and invisible helper shapes show up as real parts.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0057] **Turn a 3D rig into 2D with the right angles and limits.**
  bridge_3d.rs project_rig_3d_to_2d takes the angle from local X and
  ignores the hinge axis sign.
  Fixed 2026-12-24 in d3a1df1.
  **Layman:** A 3D character turned into 2D gets bones lying sideways and elbows that bend the wrong way.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0058] **Keep skins, cloth and packed clips in 2D exports.**
  bridge_3d.rs extrude functions and bd2d_json.rs, which SKILL.md calls
  lossless.
  Fixed 2026-12-24 in 54a74ae.
  **Layman:** Turning a 2D character into 3D, or saving it as .bd2d.json, silently leaves parts of it out.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0059] **Export cape movement for every packed clip.**
  glb_export.rs builds cloth morph targets and weights from the primary
  clip only.
  Fixed 2026-12-24 in 7ba240a.
  **Layman:** In a bundle of animations, the cape moves only in the first one.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0060] **Check action sizes in the exported Python environments.**
  bonedry-puffer lib.rs: all three step() wrappers; also num_envs=0 and
  a failed rig spec replaced by the humanoid one.
  Fixed 2026-12-24 in a82ce6b.
  **Layman:** A wrong-sized input to the training code can read memory it should not.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0061] **Show ball joints and fixed links moving in policy rollouts.**
  rig_rl.rs (ball joints), rig_rl2d.rs (fixed links never move; 30 fps
  plays at half speed).
  Fixed 2026-12-24 in cdec952.
  **Layman:** A trained character can look frozen in the exported animation although it moved in training.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0062] **Make sockets, layers and state machines work in Godot scenes.**
  bonedry-godot lib.rs: BoneAttachment3D without external_skeleton;
  z_index written as absolute though z_as_relative defaults to true, and
  skins get none; the entry transition reuses SMTrans_0 or names one
  that is not defined, and none auto-advances; hitboxes are never
  enabled; looped clips lack the -loop suffix SKILL.md:129 promises;
  profile checks have no caller. Read from the code; the receiving
  program was not run.
  Fixed 2026-12-24 in 1f94e30.
  **Layman:** In Godot, held items and hit areas may not follow the character, layers can draw in the wrong order, and a state machine can start wrongly.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0063] **Export joints to USD with their real direction and rotation.**
  usda.rs: dominant_axis_token drops the sign and tilt; localRot0/1 are
  not written; gravity stays 9.81 in a centimetre .ue.usda. Read from
  the code; the receiving program was not run.
  Fixed 2026-12-24 in d5c9724.
  **Layman:** Joints can bend the wrong way, or parts can jump to a new angle, in a USD export.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0064] **Write equipped props in USD, Spine, Godot 2D and Unity 2D.**
  usda.rs and bonedry-spine lib.rs never read equipped_props; the Godot
  2D and Unity 2D emitters share the gap. Skinned USD also leaves out
  rigid link meshes.
  Fixed 2026-12-24 in a67f2df.
  **Layman:** A sword in a character's hand is missing from several export formats, without a word.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0065] **Give a URDF one root and an honest loss report.**
  urdf.rs: unjointed and piston links have no joint; meshes become
  bounding boxes with no LossEntry. fuzz_stress.rs asserts lossless and
  needs updating. Read from the code; the receiving program was not run.
  Fixed 2026-12-24 in cbc3a03.
  **Layman:** A robot with a piston exports as separate pieces, and the report claims nothing was lost when shapes became plain boxes.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0066] **Report the collisions and joint limits that lint now misses.**
  swept_ccd.rs ends silently after 96 steps and misses contained parts;
  lint d2 uses the wrong centre in its cull; ball-joint limits and 2D
  limits of IK or keyframe clips are never checked.
  Fixed 2026-12-24 in 3022030.
  **Layman:** The built-in checks can pass a clip whose parts collide or whose joints bend too far.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0067] **Make 2D physics motors, springs and floor edges behave as documented.**
  solve d2: EdgeChain samples three points; velocity and wheel motors
  use a stale speed; max_torque is clamped per iteration, not in total;
  stiffness scales with iterations; spring and suspension damping are
  never applied. car_2d will need retuning.
  Fixed 2026-12-24 in 1d8045b.
  **Layman:** In 2D physics, boxes can fall through a floor line, and motors can speed up without limit.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0068] **Blend 2D transitions instead of snapping.**
  inertialize.rs zeroes negative offsets and d2/inertialize.rs does not
  wrap angles.
  Fixed 2026-12-24 in 17eb65a.
  **Layman:** A 2D character can jump to the next animation or spin a limb right round.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0069] **Correct 2D skin bending.**
  bind d2/skin.rs: the CoR kernel scores different bones, the hemisphere
  flip breaks blends past 90 degrees, dqs depends on the mesh origin.
  Fixed 2026-12-24 in e366fb0.
  **Layman:** 2D skin can bend the wrong way or shift where two bones meet.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0070] **Keep 2D limbs attached and steady in swings, aims, IK and ragdolls.**
  motion d2: ik_track leaves descendants at rest; actuate drops aim and
  path rotation; swing_attack is discontinuous and ends raised;
  ragdoll_death.rs ignores the rest offset; pair_scene does not mirror a
  skinned actor; jump_cycle squash is swapped on upright bones.
  Measured 2026-12-24: the head of biped_2d sits 1.8 cm off the torso
  joint in a plain run_cycle.
  Fixed 2026-12-24 in 86e268f.
  **Layman:** In 2D, feet can come off a leg, an arm can jump during a swing, and a ragdoll can snap as it starts.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0071] **Match the declared 2D walking speed to the feet.**
  d2/locomotion.rs declares 1.4 m/s where the default stride gives 0.72.
  Compare with BONEDRY-0040; the quadruped ground clamp in
  d2/traversal2d.rs reads the knee, so check it against BONEDRY-0042.
  Fixed 2026-12-24 in 263f493.
  **Layman:** A 2D character's feet slide when it travels at its stated speed.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0072] **Keep the legs joined in crouch_walk.**
  traversal.rs generate_crouch_walk_3d lowers bones by different amounts
  after IK.
  Fixed 2026-12-24 in 1b955f9.
  **Layman:** Knees and ankles come apart in a crouching walk.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0073] **Report IK that cannot move anything, and use the solver asked for.**
  ik_sdls.rs returns converged with zero error when a rig has only ball
  joints; the 3D solver= option is ignored and FABRIK has no caller.
  Fixed 2026-12-24 in e75c85c.
  **Layman:** Asking a character's foot to reach a point can do nothing and still report success.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0074] **Start looped hair in time with the body.**
  groom3d.rs warm-up is not a whole number of loops.
  Fixed 2026-12-24 in 708a0bd.
  **Layman:** Hair on a looping animation moves about half a cycle out of step.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0075] **Keep skin seams closed in refine_skin.**
  skin_refine.rs treats split vertices as unconnected. Related and
  unproven: the 256-triangle cap in cor.rs; measure it on a 64-segment
  cylinder first.
  Fixed 2026-12-24 in 805c0c4.
  **Layman:** Refining a loaded character's skin can open cracks along its seams.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0076] **Draw 2D animation exports as the clip plays.**
  render d2: svg.rs does not unwrap angles; raster2d.rs ignores
  draw_order and downsamples without alpha weighting. The one-shot
  .anim.svg collapse at svg.rs:419 (confirmed) belongs here.
  Fixed 2026-12-24 in d0adcc5.
  **Layman:** Animated SVGs can spin backwards, and draw-order changes are missing from pictures.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0077] **Make the web playground export and start each run clean.**
  web/index.html sends an export command bonedry-wasm lacks; units and
  clips carry over between runs; a dropped file's name reaches
  innerHTML. The page was not run.
  Fixed 2026-12-24 in 1d2c578.
  **Layman:** Export buttons and the live 3D view in the web playground fail, and one run can shrink the next.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0078] **Send all output before the npm command ends.**
  npm/bin/bonedry.mjs calls process.exit after writing; 65,536 of
  4,000,000 bytes arrived in a node test.
  Fixed 2026-12-24 in 0ebdc85.
  **Layman:** Long results from the npm version can be cut short and still look successful.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0079] **Make the solver tests check that things move.**
  kinematics_oracle.rs (four-bar, gears, piston), kinematics2d_oracle.rs
  (soft IK, four-bar, edge chain), stylized.rs jiggle bone. Assert the
  driven angle or position reached as well as the error. Show each test
  red on a break of the code it guards.
  Fixed 2026-12-24 in a5df4fe.
  **Layman:** Tests for gears, linked arms, pistons and 2D sliders can pass when nothing moves, or when the slider falls through the floor.
  Kind: test.
  Source: review-tests-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0080] **Make the skin-refinement tests demand one outcome.**
  refine_skin.rs (two tests) and skin_refine.rs gate test branch on
  applied. Use one input that must be applied and one that must be
  refused.
  Fixed 2026-12-24 in 4609ebf.
  **Layman:** The tests accept both "improved" and "refused", so they cannot tell when the feature stops working.
  Kind: test.
  Source: review-tests-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0081] **Damage real .glb files in the fuzz test.**
  fuzz_stress.rs: change bytes inside a valid exported .glb, keeping the
  header. bonedry-crash adds hand-made cases in hostile_input.rs, not
  this.
  Fixed 2026-12-24 in a21c502.
  **Layman:** The damaged-file test uses random data that is thrown out at once, so the real loading code is hardly tested.
  Kind: test.
  Source: review-tests-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0082] **Test the ISO 9283 repeatability formula with real spread.**
  iso9283.rs stats_match_hand_computation uses points whose spread term
  is zero.
  Fixed 2026-12-24 in 1079498.
  **Layman:** The accuracy score is only tested where every attempt lands equally far from the target.
  Kind: test.
  Source: review-tests-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0083] **Undo 2D rotation and stretching in the right order.**
  core d2/math.rs Transform2D::inverse, no-shear branch, returns R^-1
  S^-1 for a matrix R S. Skinning, joint anchors and motion call it.
  Test: a transform composed with its inverse is the identity for
  unequal scale.
  Fixed 2026-12-24 in f88ea3b.
  **Layman:** A 2D part that is both turned and stretched unevenly can end up in the wrong place or shape.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0084] **Give 2D the root-motion, travel and continuous-spin rules 3D has.**
  Twins drifted: d2/gamedev2d.rs root motion (no already-extracted
  guard; packed clips are done on bonedry-0025), d2/cloth2d.rs uses raw
  speed, engine_2d.rs auto_cont ignores cyclic, d2/fabrik.rs lets the
  anchor drift, d2/xpbd.rs wheel motor replaces the joint torque limit.
  Fixed 2026-12-24 in 8a722f5.
  **Layman:** In 2D, asking twice for travel doubles it, a cape can react to the wrong speed, and a full turn can ignore the cyclic setting.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0085] **Score 2D and 3D smoothness and loop errors by the same rules.**
  lint d2/mod.rs LDLJ uses duration^3 over peak speed^2; smoothness.rs
  and the research documents use duration^5 over path^2. Loop residual
  sits under check_loops in 2D and check_joint_limits in 3D. Changing
  the formula moves scores: re-measure the examples.
  Fixed 2026-12-24 in 01523b4.
  **Layman:** The smoothness check judges 2D and 3D by different formulas but the same pass mark.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0086] **Return the same contact direction from all three separated cases.**
  solve collision.rs near line 591 returns -n_ab where the other two
  return n_ab. The effect on results is not measured. Use one helper.
  Fixed 2026-12-24 in f10a0ac.
  **Layman:** When two parts are apart, one of three copies of the code points the wrong way, which may slow or upset collision solving.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, usually without a warning.

- ✅ [BONEDRY-0087] **Make --out, eval strict and rollback do what the docs say.**
  main.rs --out is relative to the script; mcp.rs strict default differs
  from its schema; rollback keeps last_lint and telemetry.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Files can land in the wrong folder, and the server does not run the strict check its description promises.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0088] **Report export() of a clip that does not exist, and accept 2D ones.**
  engine.rs export arm; is_2d_call misses export(rig, clip, out) and
  animate(rig) for 2D.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A mistyped clip name exports a character without its animation and says nothing.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0089] **Limit cloth sizes and simulation steps, and refuse joint loops off the root.**
  core cloth.rs and d2/cloth.rs, engine_2d.rs simulate, rig.rs
  add_joint_world.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Absurd settings, or bones joined in a circle, can freeze BoneDry.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0090] **Write Spine draw-order changes in slot order.**
  bonedry-spine lib.rs drawOrder: offsets are in the new order and come
  from a partial list. How the Spine reader treats this is not
  confirmed; read its loader first.
  Fixed 2026-12-24 in a67f2df.
  **Layman:** Swapping which layer is in front may load wrongly in Spine.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0091] **Store the right action in the PPO training script.**
  rl/train_puffer_rig.py stores the clipped action with the unclipped
  log-probability.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Training can learn more slowly or badly when moves hit their limits.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0092] **Close the gaps in the benchmark and export checkers.**
  bench/oracle.py T1, T3 and T4, verify_iso9283.py uncalibrated MJCF
  error, verify_external.py reads only the root tag.
  Fixed 2026-12-30 in b3330a6.
  **Layman:** Some of BoneDry's own accuracy checks can pass a wrong result.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0093] **Make the benchmark graders fail on missing or broken parts.**
  oracle.py lines for T2 arm lock, T3 waypoints and T5 weights;
  verify_external.py with no animations; grade_ablation.py records a
  missing trial folder as a failed result. Do this with the benchmark
  entry from review-code.
  Fixed 2026-12-30 in 1266ffe.
  **Layman:** The benchmark scoring can miss broken model parts, missing animations and missing results.
  Kind: test.
  Source: review-tests-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0094] **Bake twist bones and accept bone names the same way for all three game engines.**
  bonedry-godot, bonedry-unity and bonedry-ue each keep a copy of the
  bake and of the name table. Move both to one place.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Godot exports smooth only the forearms, while Unity and Unreal also smooth the upper arms.
  Kind: refactor.
  Source: review-readability-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0095] **Draw the same things in SVG as in PNG.**
  render d2/svg.rs has no equipped props or edge chains, ignores z_order
  for skins, and picks wheels and heads by name where raster2d.rs uses
  tags. LARGE RESHUFFLE of upstream files if merged into one drawer; add
  the missing parts first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Held items and some shapes appear in PNG pictures but not in SVG ones.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0096] **Stop the web page hiding a file that failed to load.**
  web/index.html keeps its own copy of npm/lib/runtime.mjs and drops the
  mount result. Also: evalPipe can replace supplied data with a disk
  file of the same name (runtime.mjs:112). See BONEDRY-0041 for the
  related npm mount fault.
  Fixed 2026-12-30 in 148999b.
  **Layman:** The web playground can say a file was mounted when it was not.
  Kind: fix.
  Source: review-readability-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0097] **Keep one copy of each posing helper and frame lookup.**
  eval_tree_world_3d (traversal.rs, gamedev.rs: opposite rotation
  order), eval_tree_world_2d and push_poses_2d (d2/traversal2d.rs drops
  scale and angle unwrapping), frame search in clip.rs, d2/clip.rs and
  glb_import.rs, the fixed-to-static loop. Check each caller: some may
  rely on its copy's order.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Some helpers exist twice under one name and behave differently, so a fix can land in only one.
  Kind: refactor.
  Source: review-readability-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0098] **Remove settings that do nothing.**
  ik_sdls.rs nullspace_lambda and the 2D smooth_passes in
  d2/collision.rs. Read them or delete them.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Two solver settings can be changed but have no effect.
  Kind: refactor.
  Source: review-readability-2026-12-24.
  Priority: 3 — Limited reach, or there is a way round it.

- ✅ [BONEDRY-0099] **Honour height in biped_2d.**
  engine_2d.rs biped_2d ignores it; dsl_spec.rs documents it.
  Fixed 2026-12-24 in b112031.
  **Layman:** Asking for a taller 2D figure does nothing.
  Kind: fix.
  Source: review-code-2026-12-23.
  Priority: 4 — Small effect.

- ✅ [BONEDRY-0100] **Keep command and function names in one list.**
  OPERATOR_NAMES in dsl_spec.rs against the lists and match in
  engine_gamedev.rs; math names in dsl.rs twice and dsl_spec.rs. A test
  that compares them is enough.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Adding a command means editing three lists by hand, and missing one breaks it quietly.
  Kind: refactor.
  Source: review-readability-2026-12-24.
  Priority: 4 — Small effect.

- ✅ [BONEDRY-0101] **Share the training code's common parts.**
  rl/train_puffer_*.py (LARGE RESHUFFLE of upstream files), the library
  finder in bonedry-puffer lib.rs (2D searches other places), humanoid
  sizes in balance_rl.rs (feet at 0.11 in the simulator, 0.10 in the
  rig). Four pixel fonts in bonedry-render are the same kind of copy and
  not worth merging alone.
  Fixed 2026-12-30 in 148999b.
  **Layman:** The training scripts repeat the same pieces three times with small differences.
  Kind: refactor.
  Source: review-readability-2026-12-24.
  Priority: 4 — Small effect.

- ✅ [BONEDRY-0102] **Escape names written into SVG and Godot files.**
  render d2/svg.rs writes names as they are; a script name ending in a
  backslash breaks a string in a Godot scene. Escape them in the writers.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A part whose name holds a character such as & or < gives a drawing that other programs refuse to open.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Needs an odd name in a script or file.

- ✅ [BONEDRY-0103] **Plant the feet in very long jumps and on legs without a foot bone.**
  motion polish.rs: the hip lags the landing spot on long jumps; the
  planting needs thigh, shin and foot bones and skips a leg whose foot tag
  is on the shin.
  Fixed 2026-12-30 in 148999b.
  **Layman:** After a jump of three metres a foot lands two centimetres short, and a figure without foot bones slides.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Small slip in unusual jumps and figures.

- ✅ [BONEDRY-0104] **Refuse the last crafted files that use up memory, stack or time.**
  glb_import.rs: many primitives naming one accessor each copy it, and a
  node cycle without scenes gives an empty assembly. mjcf.rs recurses as
  deep as the skeleton. d2/triangulate.rs is slow on millions of points.
  engine_2d.rs: a 2D piston takes a reversed stroke.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A few specially made files can still make BoneDry run out of memory or take for ever.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Only a file made to do harm reaches these.

- ✅ [BONEDRY-0105] **Keep the rate and mode of unusual clips.**
  core clip.rs thins a clip over MAX_FRAMES while fps still says 30.
  glb_export.rs leaves out the root-motion mode of a clip without a
  speed. lint d2/mod.rs rounds its foot-slide window to whole frames.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A very long loaded animation is thinned out without a word, and a few clip settings are lost when a file is loaded again.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Rare clips, and no wrong result was found.

- ✅ [BONEDRY-0106] **Run the engine rig checks somewhere.**
  The rig profile checks for Godot, Unity and Unreal have no caller, so
  no command, lint or export runs them.
  Fixed 2026-12-30 in 148999b.
  **Layman:** BoneDry can tell whether a skeleton suits Godot, Unity or Unreal, but nothing ever asks it to.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — A missing warning; the exports themselves work.

- ✅ [BONEDRY-0107] **Give .glb meshes texture coordinates or stop Godot complaining.**
  Godot 4.8 prints "UVs are required to generate tangents" for each
  mesh of an exported .glb. Measured 2026-12-24: 80 lines for the examples.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Importing a model into Godot prints many error lines, though the model looks right.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 4 — Noise only; the scenes open and play.

- ✅ [BONEDRY-0108] **Keep the movement when a 3D actuate follows another stage.**
  actuate() after ik_track() or a walk drops that movement in 3D. The
  2D side is fixed under BONEDRY-0055; follow its stage order.
  Fixed 2026-12-24 in 28d8497.
  **Layman:** In 3D, adding one joint movement to a walk throws the walk away.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, without a warning.

- ✅ [BONEDRY-0109] **Refuse an export of a clip that does not exist.**
  3D export(rig, clip) with a name that is no clip writes the rig alone
  and says nothing.
  Fixed 2026-12-24 in ff5ecf5.
  **Layman:** A typing mistake in a clip name gives a file with no animation and no warning.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, without a warning.

- ✅ [BONEDRY-0110] **Write bone scale into .glb animations.**
  glb_export.rs writes no scale tracks, so squash_stretch() is lost in
  .glb while other formats keep it.
  Fixed 2026-12-24 in 3c38fa1.
  **Layman:** A squash-and-stretch bounce looks stiff in a .glb file.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 2 — Wrong result in ordinary use, without a warning.

- ✅ [BONEDRY-0111] **Refuse an argument that a stage does not know.**
  A stage ignores an unknown argument: rot= on a 2D socket, or at= on
  joint(). Name the argument and the ones the stage takes.
  Fixed 2026-12-24 in b112031.
  **Layman:** A misspelt setting is ignored without a word, so the result is quietly wrong.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 2 — It hides mistakes in every script.

- ✅ [BONEDRY-0112] **Give the 3D biped knees limits.**
  biped_rig() makes every joint a ball joint without a range, so ik_track()
  may bend a knee backwards. humanoid_balance_rig() has hinges with ranges.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A 3D figure told to reach with its foot can bend its knee the wrong way.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — Visibly wrong in some reaches.

- ✅ [BONEDRY-0113] **Play draw-order changes in Godot 2D.**
  The .godot2d.tscn export ignores draw_order() events; Spine and the
  BoneDry pictures use them.
  Fixed 2026-12-30 in 148999b.
  **Layman:** When a 2D arm should pass from behind the body to the front, it does not in Godot.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — Wrong result in one export format.

- ✅ [BONEDRY-0114] **Let the swept collision check follow squashed links.**
  The check of a moving link between frames ignores the link scale, so a
  stretched part is tested at its rest size.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A stretched body part can hit something without a warning.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — A missing warning in a narrow case.

- ✅ [BONEDRY-0115] **Tell the user when URDF loses a ball joint.**
  URDF has no ball joint; the export turns one into a hinge about its
  twist axis. Check what the loss report says and make it name each joint.
  Fixed 2026-12-30 in 148999b.
  **Layman:** In a robot file a shoulder that turns freely becomes a simple hinge.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — The joint moves wrongly in the exported robot.

- ✅ [BONEDRY-0116] **Measure whether motion polish pulls joints apart.**
  apply_motion_polish_2d and _3d smooth each link on its own, so fast
  turns may separate joints. Not measured.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Smoothing a fast movement may open small gaps between body parts.
  Kind: investigate.
  Source: write-code-2026-12-24.
  Priority: 3 — Possible visible gaps; not measured yet.

- ✅ [BONEDRY-0117] **Keep the head and paws above the floor in the 2D dodge roll.**
  dodge_roll_2d: head and quadruped paws go about 4 cm below the ground
  in the middle of the roll.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A rolling 2D figure dips slightly into the floor.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 4 — Small and brief.

- ✅ [BONEDRY-0118] **Turn hair strands with the head.**
  The offsets that spread hair strands around their guide do not turn with
  the link that holds the hair.
  Fixed 2026-12-30 in 148999b.
  **Layman:** When a figure turns its head, the hair does not turn along fully.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — Visible on turning heads with hair.

- ✅ [BONEDRY-0119] **Keep the second figure separate in Spine.**
  A scene with two figures exports the second one with its bones placed
  directly under the first root.
  Fixed 2026-12-30 in 148999b.
  **Layman:** In a two-figure Spine file the second figure loses its own skeleton order.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 4 — Affects two-figure scenes in one format.

- ✅ [BONEDRY-0120] **Keep every track when two 2D clips are paired.**
  pair_scene() in 2D drops draw_order events, the facial track, the
  stepped flag and the IK, path and transform constraints.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Putting two 2D figures in one scene loses blinking, layer changes and some settings.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — Loses work without a warning.

- ✅ [BONEDRY-0121] **Check the 3D ragdoll fall against the shared physics.**
  ragdoll_death() in 3D has its own point simulation. Measure limb
  lengths, joint gaps and floor contact, then decide whether to share code.
  Fixed 2026-12-30 in 148999b.
  **Layman:** The 3D falling figure uses separate physics that nobody has measured.
  Kind: investigate.
  Source: write-code-2026-12-24.
  Priority: 4 — No known wrong result.

- ✅ [BONEDRY-0122] **Say how far ik_track misses its target.**
  The distance left between the link and its target is reported nowhere,
  so a target out of reach passes without a word.
  Fixed 2026-12-30 in 148999b.
  **Layman:** When an arm cannot reach the point you asked for, BoneDry does not tell you.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — It hides a wrong result.

- ✅ [BONEDRY-0123] **Check squashed bones in Spine and USD.**
  A squashed parent may skew its children there. .glb is fixed under
  BONEDRY-0110. Not checked.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Squash-and-stretch may look skewed in two export formats.
  Kind: investigate.
  Source: write-code-2026-12-24.
  Priority: 3 — Possible wrong result; not measured yet.

- ✅ [BONEDRY-0124] **Let simulate() push several links.**
  It takes one impulse and one target. Two of our scripts asked for a
  list, which never worked; they push one link now.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A physics scene can only give one part a push.
  Kind: enhancement.
  Source: write-code-2026-12-24.
  Priority: 4 — A missing feature with a workaround.

- ✅ [BONEDRY-0125] **Stop the 2D walk crouching as the legs pass.**
  walk_cycle(speed=1.4, stride=0.68) on biped_2d bends both knees deeply
  when the legs pass each other. See examples/2d_biped_walk.bd.
  Fixed 2026-12-30 in 148999b.
  **Layman:** The walking 2D figure squats a little with every step.
  Kind: fix.
  Source: write-code-2026-12-24.
  Priority: 3 — Visible in our own example.

- ✅ [BONEDRY-0126] **2D grips and look_at on a mirrored figure**
  Grips (two-handed props) and look_at in 2D were not part of the mirrored-figure fix of the review batch. Check the side of the angles and offsets there. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** On a figure that faces the other way, a hand on a grip or a turned head may still point wrong.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — A wrong picture in a common 2D case, not yet proven.

- ✅ [BONEDRY-0127] **An equipped prop on a mirrored clip**
  mirror_clip() moves the bones to their twins; an equipped prop or its socket may stay on the old side. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** After mirroring a movement, the sword may stay in the wrong hand.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Visible in a common game case, not yet proven.

- ✅ [BONEDRY-0128] **pair_scene() loses wind, holds, gears, loops and draw orders**
  The two figures share one wind setting and pair_scene() drops cloth_sim and holds of both clips; in 2D also the draw-order events. Gears and closed loops of both rigs are dropped too, so a later stage lets them come apart. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** When two figures are put in one scene, their capes hang in still air and gears stop working together.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — Silent loss of settings the script gave.

- ✅ [BONEDRY-0129] **Clear paint in USD files and the 3D preview**
  Fully or partly clear 2D paint is right in .glb since the review batch; the USD writer and the 3D preview were not changed. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** See-through shapes may look solid in USD files and in the 3D preview picture.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 4 — Looks only, and the main format is right.

- ✅ [BONEDRY-0130] **SVG import: nested selectors, symbol clipping, !important, print styles, em in shapes**
  Not read: nested and combined selectors, clipping of a symbol to its view, !important, <style media="print"> (counts as screen), and em or ex in shape attributes such as rect width="2em". Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** Some drawings from design programs may come in with wrong colours or sizes.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 4 — Rare in the drawings that figures are made from.

- ✅ [BONEDRY-0131] **Joint values of bones that do not turn with their parent**
  For a bone with inherit_rotation=false the joint value is still read relative to the parent, so limits and curves may be off. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A warning or a curve may be wrong for a bone that keeps its own direction.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 4 — A rare setting; affects reports more than movement.

- ✅ [BONEDRY-0132] **Unity 2D clips past a full turn**
  Spine and Godot 2D count whole turns since the review batch. Check whether the Unity 2D clip does. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A wheel may spin backwards once each turn in Unity 2D.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 3 — The same fault was real in two other formats.

- ✅ [BONEDRY-0133] **2D keyframes are not kept in the list after pack_clips() and mirror_clip()**
  A keyframe on a part of a closed machine is not laid again when a motor is added after pack_clips() or mirror_clip(), as the list of keyframes ends there. Also: a motor that starts at exactly -180 degrees, drives a gear and is held while a second motor is added can come out 0.14 m off, as the solver cannot tell +180 from -180.
  Fixed 2026-12-30 in 148999b. Still open: the motor at exactly -180
  degrees, filed as its own item.
  **Layman:** In rare orders of steps, a hand-set pose on a machine is lost.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 4 — Needs a rare order of stages.

- ✅ [BONEDRY-0134] **Solver leaves some joints a little past their limits**
  IK never lets go of a ball joint once it is at its limit, so a reachable target may be missed; and a 2D elbow that is past its limit when a fall starts stays up to 0.11 rad past it. Seen while fixing or by reading; not tried with a script. Show it with a failing test first.
  Fixed 2026-12-30 in 148999b.
  **Layman:** A reaching arm may stop short, and a falling figure may keep a slightly over-bent elbow.
  Kind: fix.
  Source: review-code-2026-12-24.
  Priority: 4 — Small and not often seen.

- ✅ [BONEDRY-0135] **Make room in the web module**
  The web module is 818,934 of 819,200 bytes gzipped (gzip -c). Nearly any addition breaks the limit. Find savings of at least 10 KB before the next feature, without dropping features; SB scripts wnames.sh and wsize.py rank the functions by size.
  Fixed 2026-12-30 in c569d64 and 124cfd5.
  **Layman:** The web version is full: the next fix that adds code will not fit until some space is freed.
  Kind: refactor.
  Source: review-code-2026-12-24.
  Priority: 2 — It blocks every further fix that reaches the web build.

- ✅ [BONEDRY-0136] **Clip an SVG symbol to its view.**
  A symbol with a viewBox hides what lies outside it unless overflow says
  otherwise. The import draws it all.
  Fixed 2026-12-30 in 339c2dc.
  **Layman:** Parts of a drawing that a viewer hides at the edge of a symbol are still shown.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Few drawings have parts outside a symbol's view.

- ✅ [BONEDRY-0137] **Tell a motor at exactly -180 degrees from one at +180.**
  A motor that starts at exactly -180 degrees, drives a gear and is held
  while a second motor is added can come out 0.14 m off, as the solver
  cannot tell +180 from -180. The rest of BONEDRY-0133 is done.
  Fixed 2026-12-30 in f1f8e05.
  **Layman:** A geared motor that starts at exactly half a turn can end up slightly out of place.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Needs one exact angle and a rare order of steps.

- ✅ [BONEDRY-0138] **Close the last gaps in the benchmark graders.**
  T2 does not check how far the driving gear drifts, nor its mass.
  grade_ablation.py falls back to /tmp/bd_ablation. verify_iso9283.py
  goes on when its cargo test fails. A PNG that is cut off passes.
  Fixed 2026-12-30 in c82568c and 8846681.
  **Layman:** A few accuracy checks can still miss a fault or read an old result.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Affects the graders only, not what the program makes.

- ✅ [BONEDRY-0139] **Look at the hips and knees of the 3D walk.**
  walk_cycle on humanoid_balance_rig leaves gaps of up to 0.21 m at the
  knees, and the hips bounce. Measured 2026-12-30; the cause is not known.
  Show it with a failing test first.
  Fixed 2026-12-30 in 1b17c7a and 8846681.
  **Layman:** A walking 3D figure can bob at the hips, and its knees can come apart a little.
  Kind: investigate.
  Source: write-code-2026-12-30.
  Priority: 3 — It shows in the most used movement.

- ✅ [BONEDRY-0140] **Check a growing part between its two sizes for touches.**
  The collision check tests a part that changes size at both sizes only. A
  thin obstacle reached between the two may be missed. Seen by reading;
  not tried with a script.
  Fixed 2026-12-30 in e894cae.
  **Layman:** A part that grows during a clip may pass through something thin without a warning.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Needs a growing part and a thin obstacle.

- ✅ [BONEDRY-0141] **Take export() at the end of a pipe in 3D scripts.**
  clip | export(out=...) works in 2D scripts only. Take it in 3D too, or
  name the right form in the error.
  Fixed 2026-12-30 in 90fa371.
  **Layman:** Ending a 3D script with "| export(...)" fails although the same line works in 2D.
  Kind: enhancement.
  Source: write-code-2026-12-30.
  Priority: 4 — The documented form export(rig, clip, out=[...]) works.

- ✅ [BONEDRY-0142] **Keep a 3D figure of parts whole in every movement.**
  idle_breathe, swing_attack, hit_react, jump_arc, dodge_roll and look_at
  turned each part about its middle instead of its joint, so the joints of
  humanoid_balance_rig came up to 0.41 m apart. Same cause as BONEDRY-0139.
  Fixed 2026-12-30 in dbfcfb5 and 8846681.
  **Layman:** A figure built of blocks no longer comes apart when it stands, strikes, jumps or rolls.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 3 — It shows in common movements.

- ✅ [BONEDRY-0143] **Let a planted foot stay within reach of a straight leg.**
  foot_lock puts the foot on the ground where the leg is too short for it.
  humanoid_balance_rig stands on straight legs, and its ankles come up to
  14 mm apart in idle_breathe.
  Done 2026-12-31 in a4a4cee.
  **Layman:** The ankles of a figure that stands with straight legs can come apart by about a centimetre.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Small, and only for straight legs.

- ✅ [BONEDRY-0144] **Raise the heel where a foot cannot stand flat.**
  In crouch_walk and in a pure sidestep, humanoid_balance_rig bends its
  ankles past their 0.7 rad range (to 0.95) while the foot stands flat, and
  the lint reports it. The figure should stand on its toes instead.
  Done 2026-12-31 in fea554e.
  **Layman:** In a deep crouch a figure bends its ankles further than they go; it should lift its heels.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Only a figure with limited ankles, in a crouch or sidestep.

- ✅ [BONEDRY-0145] **Grip a weapon with both hands on a figure of parts.**
  apply_two_hand_grip_3d takes the middle of the upper arm for the
  shoulder, as the walk did before BONEDRY-0139. Seen by reading; not tried.
  Done 2026-12-31 in 5685579, 8f6b52b.
  **Layman:** A block figure may hold a two-handed weapon with a dislocated arm.
  Kind: fix.
  Source: write-code-2026-12-30.
  Priority: 4 — Seen by reading only.

- ✅ [BONEDRY-0146] **Put a weapon in the hand of a figure of parts.**
  equip() without a socket, and swing_attack()'s hitbox and smear without a
  weapon, take +Z of the forearm for the way to the hand. On
  humanoid_balance_rig that is the way back to the shoulder.
  Done 2026-12-31 in 7e088d0, 8f6b52b.
  **Layman:** A block figure holds its sword near the elbow, pointing back at its shoulder.
  Kind: fix.
  Source: write-code-2026-12-31.
  Priority: 4 — Only figures built from parts.

- ✅ [BONEDRY-0147] **Grip a weapon with both hands in 2D with the hand on and short arms whole.**
  apply_two_hand_grip_2d leaves what hangs from the arm behind, and takes
  arm bones shorter than 0.10 m for 0.10 m, as the 3D one did before
  BONEDRY-0145.
  Done 2026-12-31 in d09e0a2, 8f6b52b.
  **Layman:** A flat figure with hand bones may leave a hand behind when it grips a weapon with both hands.
  Kind: fix.
  Source: write-code-2026-12-31.
  Priority: 4 — Only 2D figures with hand bones or very short arms.

- 📋 [BONEDRY-0148] **Keep a 2D figure of parts joined as it moves.**
  humanoid_balance_rig() | project_2d() has links placed by their middles.
  idle_breathe turns the arm about its middle, so the shoulder comes 4 mm
  apart; the other 2D movements are not looked at yet. Rig2D::held_at gives
  the joint, as BONEDRY-0139 and 0142 did for 3D.
  **Layman:** A block figure seen from the side comes slightly apart at its joints when it moves.
  Kind: fix.
  Source: write-code-2026-12-31.
  Priority: 4 — Only block figures seen from the side.

- 📋 [BONEDRY-0149] **Bring a 2D body down to a foot that is out of reach.**
  foot_lock() lowers a 3D body so that its feet stand (BONEDRY-0143). In 2D
  the foot stays on its leg and hovers: raised by 3 cm, it stays 3 cm up.
  **Layman:** A flat figure that stands a little too high keeps its feet in the air instead of coming down.
  Kind: fix.
  Source: cold-review-2026-12-31.
  Priority: 4 — Only flat figures on straight legs.

- 📋 [BONEDRY-0150] **Treat a foot on its toes as planted at its toes.**
  Since BONEDRY-0144 a planted foot may raise its heel. foot_lock() still
  knows it by its ankle: after crouch_walk it lays the foot flat, so the
  ankle bends too far again, and the loop may be a few mm open. The slide
  check of the lint looks at the middle of the foot, and by a reader's
  reckoning warns falsely on run_cycle(speed=2.5, stride=1.6). In a crouch a
  long separate toe also dips 8 mm into the ground in mid-swing, as before.
  **Layman:** Two later steps do not yet know that a figure can stand on its toes, so one may flatten its feet again and the other may warn for nothing.
  Kind: fix.
  Source: cold-review-2026-12-31.
  Priority: 4 — Only deep crouches, sidesteps and very long strides.

- ✅ [BONEDRY-0151] **Keep a fallen figure marked as fallen while its scene holds it.**
  pair_scene() holds the last pose of the shorter clip, but its fall mark
  ended with that clip, so the lint judged the lying figure as standing.
  hitstop() did not move the fall marks with the poses either.
  Done 2026-12-31 in 0e7a221.
  **Layman:** When one figure of a scene has fallen and the other still moves, the checker no longer warns that the fallen one slides.
  Kind: fix.
  Source: gate-2026-12-31.
  Priority: 3 — A false warning, and it stopped the release.

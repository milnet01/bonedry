<!-- ants-roadmap-format: 1 -->
<!-- Generated from the Ants Terminal roadmap store. Edit it with roadmap_log; hand edits are discarded by the next write. -->
<!-- ants-roadmap-id-high-water: BONEDRY=42 -->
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

- 📋 [BONEDRY-0025] **Stop jump_arc and dodge_roll sliding the feet, and dodge_roll jerking.**
  Found 2026-12-22 by BONEDRY-0021: packed in the two knight examples, 3D
  jump_arc slides a foot at up to 0.75 m/s and dodge_roll at 1.97 m/s with
  jerk spikes; 2D jump 1.59 and dodge 3.42 m/s (limit 0.20). Then turn
  foot_slide and ldlj back on in examples/gamedev_{2d,3d}_knight_equipped.bd.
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

- 📋 [BONEDRY-0031] **Keep a clip's travel direction when a .glb is loaded back.**
  Found in the BONEDRY-0028 review. The exporter does not write
  declared_travel_dir and import_glb_animated_bytes does not set it, so
  load_anim reads every clip as travelling along +X. On a turned clip a 3D to
  2D retarget and foot_lock then use the wrong axis. SKILL.md states the limit.
  Since 4feb599 a strafe also carries declared_facing, which the .glb loses the
  same way.
  **Layman:** An animation saved facing one way and loaded again is treated as if it walked along the old axis.
  Kind: fix.
  Source: review-2026-12-22.

- 📋 [BONEDRY-0032] **Apply 2D root_motion to every clip in a pack.**
  Found in the BONEDRY-0027 review: apply_root_motion_2d
  (crates/bonedry-motion/src/d2/gamedev2d.rs) changes only the first clip of a
  pack, with no warning. 3D covers every clip since 4feb599.
  **Layman:** In a 2D animation bundle, the setting that makes the character really travel changes only the first animation.
  Kind: fix.
  Source: review-2026-12-23.

- 📋 [BONEDRY-0033] **Keep an overlay clip's events right in additive_layer.**
  Found in the BONEDRY-0029 review. apply_additive_layer_3d
  (crates/bonedry-motion/src/gamedev.rs) copies every overlay event whatever the
  mask, and leaves its time unscaled although the overlay's poses are stretched to
  the base clip. A walk's arms over a run add the walk's footsteps too.
  **Layman:** Borrowing only the arm swing from a walk also borrows its footstep sounds, at the wrong moments.
  Kind: fix.
  Source: review-2026-12-23.

- 📋 [BONEDRY-0034] **Move events along with the poses in hitstop.**
  Found in the BONEDRY-0029 review. apply_hitstop_3d
  (crates/bonedry-motion/src/stylized.rs) holds and squeezes the poses but leaves
  the clip's events at their old times, so a footstep after the hit can fire
  before its foot lands.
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

- 📋 [BONEDRY-0039] **Stop the 2D foot-slide check depending on frame rate.**
  Found 2026-12-23 by BONEDRY-0036. FOOT_SLIDE_2D counts a foot within 15 mm
  of the ground as planted. At a high frame rate more of the lift-off and
  landing falls inside that band, so a walk that is clean at 30 fps can warn
  at 120.
  **Layman:** The same 2D walk can pass the sliding-feet check at one frame rate and fail it at another.
  Kind: fix.
  Source: review-2026-12-23.

- 📋 [BONEDRY-0040] **Keep the paws from sliding in the 2D quadruped_gait.**
  Found 2026-12-23 by BONEDRY-0038. generate_quadruped_gait_2d
  (crates/bonedry-motion/src/d2/traversal2d.rs) swings the legs by angle and
  does not plant the paws. On quadruped_2d the slide check reads about
  2.5 m/s in the default trot and 0.6 m/s in the gallop. The check looks only
  at bones tagged foot, so it never sees the front paws, tagged hand.
  **Layman:** A trotting or galloping 2D animal looks as if it skates over the ground.
  Kind: fix.
  Source: review-2026-12-23.

- 📋 [BONEDRY-0041] **Forget mounted files between calls in the npm bonedry-mcp.**
  Found in the BONEDRY-0010 review. npm/lib/runtime.mjs mounts each file a
  script names, and the engine keeps it until tx reset. read_input_bytes
  (crates/bonedry-cli/src/engine.rs) falls back to the bare file name, so
  after in.bvh was loaded, load_bvh("sub/in.bvh") on a missing file returns
  in.bvh. Clearing the mounts after each call needs a WASM entry point.
  **Layman:** The JavaScript server can load an earlier file with the same name instead of saying the file is missing.
  Kind: fix.
  Source: review-code 2026-12-23.
  Priority: 4 — Wrong file only when a script names a missing file; our installs use the native server.

- 📋 [BONEDRY-0042] **Take the toes along when the 2D foot lock pins a foot.**
  Found by BONEDRY-0019. apply_foot_lock_2d
  (crates/bonedry-motion/src/polish.rs) re-poses the thigh, shin and foot but
  not the bones hanging from them, as the 3D one did. Read in the code, not
  seen in a clip.
  **Layman:** On a 2D figure with toes, the toes can drift off the feet when the feet are held to the ground.
  Kind: fix.
  Source: write-code 2026-12-23.
  Priority: 4 — Shows only on a 2D figure with bones below the foot, shin or thigh.

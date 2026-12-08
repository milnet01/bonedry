<!-- ants-roadmap-format: 1 -->
# BoneDry (fork) — Roadmap

Work on the milnet01/bonedry fork only (branch ants-integration). Upstream keeps no roadmap.

> **Format:** v1 — see roadmap-format.md.
> Every actionable bullet carries a stable ID; ID is identity,
> position is priority.

**Legend** — 📋 planned · 🚧 in progress · ✅ shipped · 💭 considered · 🚫 dropped

## BD01 — Adoption and first fixes

- 🚧 [BONEDRY-0001] **Add a local gate script that pushes run first.**
  The pre-push hook has no local gate (git config ants.gate.command unset). Add scripts/local-ci.sh running the ci.yml checks, .ants/gate.conf and the git config key, per local-gate.md. Cargo runs with -j 4 under quiet-machine.
  **Layman:** Runs the same checks GitHub runs, on this machine, before anything is pushed.
  Kind: implement.
  Source: user.

- 🚧 [BONEDRY-0002] **Limit `bonedry mcp` file reads and writes to the --root folders.**
  eval's out, export's out, paths and path, and every file a script loads (load, load_anim, load_bvh, policy_rollout) must resolve inside a --root folder, symlinks followed. A bad --root exits 2. Modelled on Sculta's FORMA-0007 checker.
  **Layman:** Stops an AI agent using BoneDry from reading or writing files outside the project it works in.
  Kind: fix.
  Source: user.

- 📋 [BONEDRY-0003] **Fix the random bonedry-puffer build clash.**
  cargo test --release -p bonedry-cli builds bonedry-puffer (rlib + cdylib) twice with the same output file name; some builds then fail with "PufferAddon: BoneDryAddon is not satisfied" or "can't find crate for bonedry_cli". Seen 2026-12-08 (4 of 8 builds) on an unchanged upstream test (forma_planner_rl.rs launches the binary). Small upstream PR candidate.
  **Layman:** Some test builds fail at random for a reason unrelated to the code being tested.
  Kind: fix.
  Source: planned.

- 📋 [BONEDRY-0004] **Write pass marks for game-engine export and cloth.**
  adopt-project (2026-12-08): the README names game engines and cloth as purposes, but no document says what counts as working for either (exports load and play in the engine; a limit on cloth stretch or penetration).
  **Layman:** Decide how we would know BoneDry's game exports and cloth actually work.
  Kind: doc.
  Source: planned.

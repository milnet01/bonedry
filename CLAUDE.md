# BoneDry fork — session rules

Fork-only file: upstream's agent guide is `SKILL.md`.
Fork work is tracked in `docs/fork/ROADMAP.md`.

## Review of every change (user, 2026-12-16)

- **The author runs one cold reader itself before the commit**: `write-code` Phase 2 step 7 (`~/.claude/skills/_shared/sibling-review.md` § 3a). Security, deletion or several subsystems: `review-code`.
- **Ask a running session only what its own project knows**: for a change to something it uses, "what does this break or miss for you?", in three lines or fewer. Never ask a session to review or cold-read; that is the author's own lane.
- Fix or answer each finding before the push. The commit's `write-code:` line names the lane and counts its findings fixed and rejected.
- No push waits for another session to be free.

## Local gate

`scripts/local-ci.sh` runs what `.github/workflows/ci.yml` runs; the pre-push
hook calls it (`.ants/gate.conf`). Keep the two in step when either changes.

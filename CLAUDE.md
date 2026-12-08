# BoneDry fork — session rules

Fork-only file: upstream's agent guide is `SKILL.md`.
Fork work is tracked in `docs/fork/ROADMAP.md`.

## Peer review of every change (user, 2026-12-07)

Every code or document change in this repository is reviewed by another
Claude session running on this machine before it is pushed to
`ants-integration`.

- Find reviewers with `ListAgents`. Prefer Vestige, or another session
  whose project uses BoneDry or Sculta; otherwise any idle session. The
  author never reviews its own change.
- Send each reviewer the commit range and what to look at with
  `SendMessage`, in one message per reviewer.
- Fix or answer each finding before the push, and name the reviewers in the
  commit body.
- When no other session is running, commit locally and wait; do not push.

## Local gate

`scripts/local-ci.sh` runs what `.github/workflows/ci.yml` runs; the pre-push
hook calls it (`.ants/gate.conf`). Keep the two in step when either changes.

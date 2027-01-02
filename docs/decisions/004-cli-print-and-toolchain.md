# 4. Carry-over conventions: CLI output, C++ standard, deferred items

## Context
Three small decisions recurred during v2.0 and are recorded together so a reader does not mistake
them for oversights.

## Decision
- **CLI `print` is product output.** The soft-PLC, the probe and the agents print their state to
  stdout on purpose; this is the tool's interface, not stray debugging. The style rule "print only
  for debugging" applies to library code, not these command entry points.
- **C++ standard unchanged.** The IDS/controller C++ keeps the standard the project pinned; the
  coding preferences treat language/toolchain versions as fixed within a project, so v2.0 does not
  bump it.
- **Git LFS and the final tag/branch plan are deferred to release.** The v2.0.0 tag, the merge to
  `main` and the branch clean-up are release steps. There is no `legacy/v1` branch: `original-dissertation`
  keeps the dissertation code.

## Alternatives
- Replace CLI `print` with a logger. Rejected: these are user-facing commands; stdout is the
  contract.
- Bump the C++ standard opportunistically. Rejected: out of scope for a within-project refinement.

## Consequences
No behavioural change. The conventions are explicit so future reviews do not "fix" intended output
or churn the toolchain.

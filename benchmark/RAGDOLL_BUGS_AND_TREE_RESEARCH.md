# B012 follow-up: ragdoll correctness and coupled trees

Parent: `0b15bcf` (B012 baseline holdouts). This branch fixes two reproduced
correctness bugs and records a separate unsuccessful articulated-tree
experiment. **It is not approved for production.** The strict native
performance and ragdoll stability gates remain in effect; main is unchanged.

## Actual engine bugs fixed

1. **Antipodal spherical joint.** A relative rotation of exactly 180 degrees
   about a transverse axis gives a zero denominator in the twist Jacobian
   and a zero cone cross product. The native solver produced nonfinite
   angular velocity on the first frame. The fix disables undefined twist
   impulses at that singularity, resets their cache, and supplies a
   deterministic perpendicular recovery axis for the cone. The quaternion
   signs q and -q recover the same physical pose. Normal cone and twist
   limits share the same cross-product normalization instead of computing
   it twice. No additional iterations or substeps are introduced.
2. **Stale bullet inverse inertia after CCD.** FinalizeBodies caches the
   tensor at the predicted orientation, then the later bullet task may
   replace the orientation with the time-of-impact pose. The tensor was not
   refreshed. The fix refreshes it only in the bullet-hit branch; non-bullet
   CCD already updates inertia in FinalizeBodies. Rotating anisotropic
   box test: post-impact z=0.792003 m, sum of column-error norms for world
   inverse inertia 0.152471 before and 0.000000 after.

New unit tests: `TestSphericalAntipodal` (both quaternion polarities and
twist-only configuration) and `BulletCCDWorldInertia`. They fail against
the previous engine and pass with these repairs. The spherical cone
recovers from pi radians to 0.799998 rad for a 0.8 rad cone.

Release: all existing body, joint and full unit tests pass. Assert-enabled
UBSan: the BodyTest and JointTest suites and five ragdoll/chain stress
scenarios pass without sanitizer errors. The B011 full hybrid build
also passes its axial, support and stationary-gyro chain checks.

## Ragdoll holdouts

The benchmark now observes peak anchor error and its frame, peak cone
limit violation, peak twist/hinge-limit violation, and hinge-axis
misalignment (radians), using public APIs. The optional `--no-ccd` is
diagnostic only. It is not a mitigation. CCD remains on for all acceptance
cases. Existing physical checks continue to apply, including energy and
momentum in the free axial pair. The comparator additionally rejects
increases in angular violations greater than 0.01 radians.

Original humanoid, native masses, one copy at 60 Hz, four substeps:
peak anchor separation in metres (each test includes the subsequent
limb impulses at frames 60 and 180):

| Impact/kick speed | Native | Bug-fixed build | Tree projection, experimental |
|---|---:|---:|---:|
| 18 m/s | 0.1244 | 0.1244 | 0.138 |
| 40 m/s | 0.2098 | 0.1287 | 0.110 |
| 100 m/s | 0.4224 | 0.5377 | 0.297 |

At 100 m/s the repaired build reduces peak twist/hinge-limit violation
from 0.56 to 0.18 radians, but anchor stretching grows. These are not
overall ragdoll passes.

At 18 m/s and 10:1 the repaired humanoid peak error improves from 0.296
to 0.177 m, but at 100:1 it increases from 0.340 to 0.379 m.
Single-humanoid test cases with CCD enabled did not cross the wall or
escape. Four humanoids at 100 m/s with 100:1 contrast did fail badly:
2.965 m peak stretch and 7,645 wall-crossed body-frames in the
assertion/UBSan build. This is not safe gameplay physics.

Across 52 native-versus-bug-fixed accuracy cases, eight configurations
(24 metric comparisons) regress and 26 absolute target checks fail.
No nonfinite state was observed in these holdouts. The changes repair
specific mathematically invalid cases; they do not solve joint propagation.

## Coupled point/tree trial (not in engine build)

`research/articulated_tree_trial.patch` is an archived scratch experiment,
**not applied to this branch**. It operates on small awake islands with
a tree of spherical or revolute joints (filter joints ignored, exactly
one tree spans the island, at most 16 point constraints, at most one
static root, default tuning, no joint event thresholds). Island splitting
is conservatively excluded to avoid concurrent topology access.

First experiment: assemble 3x3 effective mass blocks from shared body
linear and angular response, eliminate leaf edges using a deterministic
minimum-degree order, and back-substitute impulses. It applies the
coupled point correction after the existing solver color stages, leaving
angular constraints and contacts on the original solver. This adds work
and isn't a production performance candidate. The maximum size is capped;
the scratch version uses dense block storage and scanning, not a claimed
linear-time implementation. A scaled positive-definite pivot guard and
finite solution checks precede writes.

Hard point corrections improve moderate loads but can exacerbate severe
ones. Soft bias solves add the same local compliance coefficient used by
the native constraint equation; relaxation remains hard. Example:
100:1 spherical chain native 5.692 m / 406 m/s; soft coupled trial
0.445 m / 42 m/s. The 1000:1 case remains unacceptable.

Second experiment: propagate each joint's current positional anchor error
through the tree, then remove the mass-weighted translation for a free
tree. Fixed roots remain static. Apply the same bounded fraction to all
body translations so there are no divergent local projection updates.
No velocity or rotation is directly overwritten. This is only a
diagnostic, not a general physical solve; it changes geometry and can
invalidate contact constraints or angular momentum.

At 1000:1, full projection capped to 0.2 m per body per substep reduced
spherical and revolute chain stretch from 8.639 and 8.944 m to 0.010 m
each; maximum body speeds fell from 424 and 420 m/s to about 43 m/s.
**Do not promote this by the chain benchmark alone.** Human impacts
still suffer stretch. The full 52-case gate returned 34 metric
regressions across 16 configurations, 14 absolute target failures and
only 4 of 10 timing configurations passed. The raw results are in
`research/tree_projection_holdouts.json`. This candidate is rejected.

Diagnostic CCD comparison at native human masses, 18 m/s: native
CCD enabled 0.124 m, disabled 0.049 m; projected tree CCD enabled
0.138 m, disabled 0.010 m. At 100 m/s, disabling CCD produces hundreds
or thousands of wall-crossed body-frames (719 native, 4,238 projected).
This supports investigating the interaction between per-body TOI
rollback and joint constraints. It does not prove that CCD causes all
stretching, and disabling CCD is not acceptable.

To reproduce the archived trial, check out the parent into a separate
worktree, apply the patch from this branch, enable
`-DBOX3D_EXPERIMENTAL_ARTICULATED_TREES` via C compiler flags, build a
Release engine, and run the holdouts as in RAGDOLL_STABILITY.md. Optional
trial defines: `B3_TREE_SOFT`, `B3_TREE_RELAX_ONLY`, `B3_TREE_BIAS_ONLY`,
or `B3_TREE_PROJECT` with `B3_TREE_PROJECT_FRACTION=1.0f` and
`B3_TREE_PROJECT_CAP=0.2f`. The projection trial uses only relaxation.
The screening JSON includes all variants and CCD diagnostics, omitting
one-off timing observations. The archived source has a shared gather
implementation; no engine build includes it by default.

## Strict performance gate

GCC 14.2, Release -O3, FP contraction disabled, native B012 baseline.
Six balanced paired samples for each scenario. Ragdoll: five of ten
timing configurations pass all three (median, mean, p95) ratios <= 1.
General solver: none of three scenes passes all five ratios.

| General scene | Total time ratio | Median ratio | p95 ratio |
|---|---:|---:|---:|
| convex_pile | 1.023 | 0.885 | 1.040 |
| large_pyramid | 1.062 | 0.990 | 1.169 |
| joint_grid | 1.045 | 1.039 | 1.039 |

Control: the *identical native executable* run in both roles with the
same six paired orders yields humanoid 32-copy four-worker median
1.052, mean 1.040 and p95 1.315. Thus the cloud timing has substantial
variance; this is not permission to relax the gate. The measurements
cannot establish zero regression, or attribute all differences to the
code. Main remains unchanged. The raw paired general frame traces and
ragdoll timing samples are retained; the A/A diagnostic retains paired
aggregate metrics only.

## Direction

Keep the two isolated correctness fixes auditable and separate from
experimental pose projection. Next investigate constraint-aware CCD
with synchronized articulated motion at time of impact, and a coupled
solver which includes angular constraints and active collision
constraints rather than treating contacts as an afterthought. The
general solver must retain the original performance baseline. The
ragdoll is the primary acceptance scene: both anchors and angles
must remain physically reasonable, without penetration, tunneling,
teleportation, artificial mass changes, or global iteration increases.

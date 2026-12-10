# Windows confirmation and additional SIMD screening

Windows archive: `BOX3D_AXIAL_20261210-041924-607976_SEND_ME.zip`
Revision: `e88bdc70d6436592dcb37957269d537145fd8d5c`; clean worktree.
Release, SIMD enabled, heavy validation disabled.

Six test checks passed, including native and candidate engine tests,
axial/support checks, joint-state and general-state fingerprints.
All 38 stack accuracy cases and 30 stack timing checks passed.
All 12 fallback/impact timing checks passed. Overall status remains
REVIEW REQUIRED because of five general workload failures.

Candidate/native ratios (lower is better):

| Windows workload | Median | Mean or total | P95 |
|---|---:|---:|---:|
| 800 falling boxes | 0.392174 | 0.426308 | 0.529412 |
| 3200 falling boxes | 0.631906 | 0.665569 | 0.689357 |
| Fallback 800 | 0.984770 | 0.999581 | 0.995962 |
| Fallback 3200 | 0.974598 | 0.975069 | 0.985490 |
| Impact 800 | 0.502940 | 0.566247 | 0.584406 |
| Impact 3200 | 0.739020 | 0.779453 | 0.754412 |
| Joint grid | 0.903048 | 0.883628 | 0.838256 |
| Convex pile | 1.013509 | 1.040385 | 1.069977 |
| Large pyramid | 0.996300 | 1.013515 | 1.046289 |

Identical-native diagnostic controls: convex (median/total/p95)
0.981434 / 0.998283 / 1.014421; pyramid 0.999271 / 0.984189 /
0.990756. These are diagnostic, not a waiver of the strict gate.

Unloading test: upward velocity 6.27619 -> 0 m/s; tilt 64.7186 -> 0 deg.
Staggered support: drift 0.0620225 -> 0.000803201 m; upward velocity
0.42451 -> 0 m/s, tilt 0.141274 -> 0.0442347 deg.

## Local additional trials

GCC Release, -O3 -DNDEBUG -ffp-contract=off; four workers pinned to
CPUs 0-3. Five rotating permutations of native/current/transpose/cache/mask
for each unchanged general benchmark. Candidate paths were built with both
experimental flags. No simultaneous builds during timing.

* transpose: contiguous recycled-contact matrix/center SIMD transpose
  instead of 21 strided scalar gathers.
* cache: precompute per-point normal angular responses for ordinary SIMD
  contacts.
* mask: skip redundant per-point masks when all lanes contain that point.

Median of paired ratios versus native (not selected best runs):

| Workload | Variant | Total | Median | P95 |
|---|---|---:|---:|---:|
| Pyramid | current | 0.920619 | 0.991465 | 0.903620 |
| Pyramid | transpose | 0.900461 | 0.975002 | 0.596574 |
| Pyramid | cache | 0.970922 | 1.002735 | 0.881726 |
| Pyramid | mask | 0.888266 | 0.971353 | 0.845764 |
| Convex | current | 0.976572 | 0.958789 | 0.977933 |
| Convex | transpose | 1.003194 | 1.007500 | 0.997761 |
| Convex | cache | 1.091453 | 1.000466 | 1.134983 |
| Convex | mask | 0.992647 | 0.975506 | 0.993083 |

All paired total-runtime ratios in execution order:

| Workload | Variant | 1 | 2 | 3 | 4 | 5 |
|---|---|---:|---:|---:|---:|---:|
| Pyramid | current | .881 | .921 | 1.340 | .333 | .996 |
| Pyramid | transpose | .900 | .973 | .560 | .367 | .919 |
| Pyramid | cache | .975 | .926 | .975 | .558 | .971 |
| Pyramid | mask | .875 | .888 | 1.183 | .566 | .965 |
| Convex | current | 1.008 | .961 | .977 | .940 | 1.066 |
| Convex | transpose | .969 | 1.117 | 1.003 | .962 | 1.048 |
| Convex | cache | 1.103 | 1.091 | 1.010 | .952 | 1.107 |
| Convex | mask | 1.050 | 1.061 | .993 | .920 | .971 |

Large timing outliers in pyramid indicate substantial host variation.
The current candidate passes all six local general performance metrics.
Transpose and cache fail at least one strict local general metric; mask
passes versus native, but is worse than current on all three convex
metrics. Therefore all three changes are rejected, not merged. No new
solver code is accepted, no production defaults changed, and the full
Windows zero-regression gate remains unsatisfied.

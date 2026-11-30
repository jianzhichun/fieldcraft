# Production linear statics for shell structures (FieldZ fork, branch `fieldz/sc-structural`)

Goal: a real sandwich-panel shell model of about 117 000 nodes (115 296 quad4, 32 tri3, 70 beams,
eight linear static load cases) read from its Abaqus input and solved without approximations,
then compared with a reference solver. Four milestones, each shipped as an engine build:

| | Feature | Read from Abaqus |
|---|---|---|
| M1 | Orthotropic laminae, layered shell sections, per-element material orientation, laminate ABD and transverse shear | `*ELASTIC, TYPE=LAMINA`, `*SHELL SECTION, COMPOSITE`, `*ORIENTATION`, `*DISTRIBUTION` (element orientation fields) |
| M2 | General linear multi-point constraints, translations and rotations | `*EQUATION`, `*KINEMATIC COUPLING`, model-level `*BOUNDARY` |
| M3 | Pressure with one value per element face | `*STEP`/`*STATIC`, `*DLOAD` (P*n and GRAV), `*CLOAD`, `*SYSTEM`, `*BEAM GENERAL SECTION`, zero density |
| M4 | The whole model on the build host: memory, time, one factorisation per step | — |

Merge gate per milestone: new synthetic oracle cases with closed-form references and stated
tolerances; every existing oracle and acceptance case passes; files written by an older engine
open unchanged. No real-model data or names appear in this repository.

## M1 design

### Model

- **Lamina material.** `Elastic::EngineeringConstants` already holds orthotropic constants.
  A lamina (`*ELASTIC, TYPE=LAMINA`: E1, E2, ν12, G12, G13, G23) maps to it with E3 = E2,
  ν13 = ν12, ν23 = 0 (unused by plane stress); the shell uses E1, E2, ν12, G12 in its plane and
  G13, G23 transversely.
- **Composite section.** `SectionKind::Composite { plies, offset, orientation }`; a ply is
  `{material, thickness, angle (degrees about the normal, from the material 1-axis), points}`.
  The section's own `material` is empty for a composite (the plies name theirs). `SectionKind`
  stops being `Copy` (it now owns a `Vec`); uses that copied it clone or borrow.
  Validation: at least one ply, positive finite thicknesses, |offset| ≤ 0.5, 1..=15 points per
  ply, every ply's material exists and has elastic constants usable in plane stress; checks,
  material rename and delete follow ply materials.
- **Orientation.** Part of the composite section: `orientation: {axis, rotation, elements}`.
  On each element the material 1-axis is the direction projected onto the element plane —
  `elements[label]` when given (an Abaqus element distribution, imported in bulk by deck.read;
  commands take only `axis` and `rotation`), else `axis` (global X by default); when that
  projection is shorter than sin 0.1° of the vector, global Z projected is used, then global X,
  Abaqus's rule for shells. `rotation` (degrees about the normal) adds to every ply angle.
- **File format.** No format number change (keeps the fork mergeable with upstream). A file with
  a composite section is refused by an older engine with serde's "unknown variant" error; files
  without one are byte-for-byte what they were.

### Element (crates/fem/src/shell.rs)

`ShellSection` becomes the section *as seen by one element*: ABD (6 × 6, about the reference
surface), the transverse shear stiffness H (2 × 2), the drilling modulus, the mass moments
m0, m1, m2 and, for stresses, the plies (z range, Q̄ in element axes). For a homogeneous
isotropic section every term equals today's, so existing results do not move.

- **ABD.** Classical lamination theory with z measured from the reference surface:
  A = Σ Q̄ₖ (zₖ − zₖ₋₁), B = ½ Σ Q̄ₖ (zₖ² − zₖ₋₁²), D = ⅓ Σ Q̄ₖ (zₖ³ − zₖ₋₁³); Q̄ₖ is the ply's plane
  stress matrix rotated by its angle plus the element's orientation angle.
- **Transverse shear.** Energy-consistent stiffness from the equilibrium shear stress
  distribution in cylindrical bending, per element axis (Whitney 1973, J. Compos. Mater. 7:192;
  the procedure of the Abaqus Theory Manual §3.6.8): for bending about axis α the shear stress
  is τ(z) = −Q / D̃ ∫₋ Q̄ₐₐ (ζ − z_n) dζ with z_n the bending neutral axis, and
  Hₐₐ = Q² / ∫ τ² / G_αz dz. Off-diagonal terms are zero (reported as an approximation for
  strongly anisotropic stacks). For one homogeneous ply this is exactly k = 5/6; for a sandwich
  with a soft core it tends to G_c d² / c (core shear modulus, distance between face centroids,
  core thickness), the sandwich-theory value, rather than 5/6 Σ G t, which the faces would
  dominate.
- **Drilling.** γ = 10⁻² A₆₆ (A₆₆ = G t for isotropic sections, as today).
- **Mass.** m0 = Σ ρₖ tₖ, m1 = Σ ρₖ ∫ z, m2 = Σ ρₖ ∫ z² over the plies.
- **Stresses.** Section forces as today; bottom, middle and top stresses use the ply found at
  that z and its Q̄; the middle reports the transverse shear stress from the distribution above.
  Ply-by-ply stress output is later work.

Shells of one composite section no longer share one stiffness: the solver builds each element's
`ShellSection` from the section, its orientation and the element axes (crates/solver/src/system.rs
keeps the shared path for homogeneous sections).

### Tools (M1b)

- `model.section.orientation {name, rule?, axis?, rotation?, path?, clear?}`: the rule
  (`vector`, or `first_edge`, Nastran's default), axis and rotation, and per-element directions
  from a CSV file (`label, x, y, z`); the journal keeps the path, not the table.
- `model.section.inspect {name, elements?}`: plies, thickness, offset, orientation summary,
  [[A, B], [B, D]] and transverse shear stiffness in the material axes; per element its normal,
  material angle and ply angles.
- `solve.static` reports `energy {strain_energy, external_work, residual}` (not stored with the
  result, so stored results keep their encoding).
- Mass properties (total mass, centre, inertia) come with M2.

### Commands, decks, documentation

- `model.section.create` takes `kind: {type: "composite", plies, offset?, orientation?}` and no
  section material.
- Abaqus reading: `*ELASTIC, TYPE=LAMINA`; `*SHELL SECTION, COMPOSITE` with `ORIENTATION=` and
  `OFFSET=` (data lines: thickness, points, material, angle or orientation name); `*ORIENTATION`
  (rectangular system, or a distribution name) with the additional-rotation line;
  `*DISTRIBUTION TABLE` with `COORD3D, COORD3D` and `*DISTRIBUTION, LOCATION=ELEMENT` (a default
  line with an empty label, then one line per element). Writing composite sections to decks is
  refused with a clear message until it is implemented.
- `docs/manual/structural/elements.md`: composite shells, orientation rule, limits.

### Verification (new oracle cases, all synthetic)

1. **Laminate stiffness.** A [0/90]s and an unsymmetric [0/90] plate strip in cylindrical
   bending: tip deflection against the closed form from D (and the B coupling); tolerance from a
   mesh study, about 0.5 %.
2. **Sandwich beam, shear dominated and bending dominated.** Simply supported sandwich strip
   under a central line load: w = P L³/(48 D) + P L/(4 S) with D from the faces and core,
   S = G_c b d² / c (Allen 1969). Two span/thickness ratios so that shear is about 60 % and
   about 5 % of the deflection; tolerance about 1 %.
3. **Orientation.** The same orthotropic plate with plies at 0° and with the material axis
   turned by 90° through an element orientation field: identical results to round-off.
4. **Regression.** Every existing shell oracle (Scordelis–Lo, pinched cylinder, skew plate,
   buckling) unchanged to 1e-12 relative.

These also calibrate the comparison tolerance against the reference solver: both solvers run the
two sandwich cases, and the difference of their errors bounds what the full-model comparison may
expect.

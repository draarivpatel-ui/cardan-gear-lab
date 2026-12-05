# CardanGearLab

**CardanGearLab, Tusi-Couple 2:1 Hypocycloid Straight-Line Gear CAD Kit** is a mathematics and procedural-CAD project with an offline, zero-dependency studio. It demonstrates the Tusi couple, also called the Cardan-circles theorem: when a circular planet gear rolls inside a fixed internal ring gear of exactly twice its pitch diameter, every point on the planet pitch circle travels on a straight diameter.

**Build status: CAD-render-only.** This repository contains procedural CAD, a deterministic geometry audit, documentation, and an offline browser simulation. It does **not** claim that the parts have been physically printed, assembled, measured, photographed, registered, or submitted anywhere.

The project brief targets an Instructables **Made with Math** entry with a stated deadline of **January 25, 2027**. Nothing here publishes or submits an entry. Verify the current official Instructables rules directly before relying on any deadline, eligibility, consent, judging, or prize information.

## Exact mathematics

Let the planet pitch radius be `r`. The fixed internal ring pitch radius is `2r`, so the planet center moves on a circle of radius `r`:

```text
C(theta) = (r cos theta, r sin theta)
```

For rolling inside a fixed ring, the planet spin relative to the frame is `-theta`. A marker at radius `d` on the planet's local +X ray therefore has position

```text
P(theta) = ((r + d) cos theta, (r - d) sin theta)
```

For a point on the pitch circle, `d = r`, so the vertical coefficient is exactly zero:

```text
P(theta) = (2r cos theta, 0)
```

With the default CAD dimensions, `r = 32 mm`, so the pitch-circle pointer traces the 128 mm ring-pitch diameter:

```text
x = 64 cos(theta) mm
y = 0 mm
```

For `d != r`, the same equation is an axis-aligned ellipse with semi-axes `|r+d|` and `|r-d|`. The offline studio compares that degenerate straight-line ellipse with interior and exterior elliptical trochoids.

There is no loss of generality in choosing the initial marker angle as local +X. If the marker begins at angular phase `delta`, sum-to-product identities give `P(theta) = 2r cos(theta - delta/2) (cos(delta/2), sin(delta/2))`, so every pitch-circle point still traverses a diameter; only the diameter's orientation changes.

## Generated CAD kit

Default gear parameters:

| Quantity | Value |
|---|---:|
| module | 4.0 mm |
| pressure angle used by width law | 20 deg |
| ring teeth | 32 |
| planet teeth | 16 |
| ring pitch radius | 64.0 mm |
| planet pitch radius | 32.0 mm |
| crank-center orbit radius | 32.0 mm |
| nominal total tooth backlash allowance | 0.60 mm |
| ring thickness | 12.0 mm |
| planet thickness | 9.5 mm |
| maximum part bed footprint | 172.0 x 172.0 mm |

The tooth curves are involute-inspired and faceted. Below the planet base circle the generator uses straight faceted root transitions so the exact STL boundary and the exact interference-audit boundary are the same polyline. These are educational demonstration gears, not precision conjugate power-transmission gears.

Generated artifacts:

| Part | File | Triangles | Signed volume mm³ | Bed span mm |
|---|---|---:|---:|---:|
| fixed internal ring gear | `cad/stl/cardan_ring_32t.stl` | 4,608 | 69,899.524 | 157.996 x 157.996 |
| planet gear with pitch pointer | `cad/stl/cardan_planet_16t_pointer.stl` | 2,594 | 28,589.531 | 72.000 x 72.000 |
| eccentric crank arm | `cad/stl/cardan_crank_arm.stl` | 2,114 | 5,150.036 | 56.000 x 28.000 |
| tabletop base plate | `cad/stl/cardan_baseplate.stl` | 1,952 | 178,622.157 | 172.000 x 172.000 |

Each printable STL is one watertight, connected solid. The generator boolean-unions embedded pins, collars, posts, and fences with their parent plates before export, removing internal overlap surfaces without relying on slicer repair. Volumes represent the fused material. Raw float32 STL regressions require zero over-45-degree surface area clipped above z=0.25 mm, exact-edge manifold pairing, and positive bed contact at z=0. No physical print result is implied.

Other CAD files:

- `cad/generate_cardan_gear.py`, parametric Python generator and audit with manifold3d solid fusion.
- `cad/cardan_gear_reference.scad` — human-readable OpenSCAD dimensional reference assembly using simplified trapezoidal tooth silhouettes. It is not the fabrication generator of record.
- `cad/dimensions.json` — deterministic manifest with dimensions, audit results, bounding boxes, triangle counts, volumes, byte counts, and SHA-256 hashes.

## Nominal assembly concept

The generated STLs are oriented individually with `z=0` at the print bed. In the nominal assembly:

| Feature | Assembly z interval or position |
|---|---:|
| base plate | 0 to 6 mm |
| ring gear | 6 to 18 mm |
| crank plate | 6 to 10 mm |
| planet gear | 10.6 to 20.1 mm |
| fixed center post top | 10.2 mm |
| crank planet-pin top | 20.8 mm |
| pointer pin top | 28.1 mm |

The fixed center post is short because the 72 mm diameter planet passes over the center during the Tusi orbit. It clears the planet bottom by a nominal 0.4 mm. A 0.6 mm high support collar around the eccentric pin carries the planet at its nominal bottom plane; that planar bearing contact is intentional and is not counted as interpenetration. The shallow circular fence on the base locates the stationary ring with nominal radial clearance.

## Collision and clearance audit

The generator audits exactly the faceted tooth polylines written to the STL files at 360 one-degree crank poses. At each pose the planet center is placed at radius 32 mm and the planet spin is `-theta`. The audit checks ring-inner-boundary/planet-outer-boundary crossings and segment-to-segment distance in their overlapping axial interval.

Current deterministic results:

| Audit metric | Value |
|---|---:|
| crank poses checked | 360 |
| rigid-body tooth-boundary collisions | 0 |
| minimum tooth boundary clearance | 0.460079296 mm |
| first pose of minimum tooth clearance | 16 deg, with symmetry-tied poses at 16, 74, 106, 164, 196, 254, 286, and 344 deg |
| maximum pose boundary clearance | 0.501049758 mm |
| minimum axle radial clearance | 0.298960438 mm |
| center-post to crank-bore radial clearance | 0.299290531 mm |
| planet-pin to planet-bore radial clearance | 0.298960438 mm |
| center-post to planet-bottom axial clearance | 0.400000000 mm |
| crank support collar to planet bottom | intentional 0.000000000 mm bearing contact |
| crank outer edge to ring tooth-tip horizontal clearance | 16.000000000 mm |
| ring to base locating-fence radial clearance | 0.350000000 mm |

This is an ideal rigid-body audit of nominal CAD geometry. It is not a measurement of printed plastic, friction, printer calibration, backlash, wear, or assembly force.

## Files

- `index.html` — single-file offline HTML5/Canvas studio; no CDN, fonts, images, scripts, analytics, or network dependency.
- `cad/generate_cardan_gear.py`, Python parametric binary-STL generator.
- `requirements.txt`, pinned manifold3d and NumPy versions for deterministic CAD generation.
- `cad/cardan_gear_reference.scad` — OpenSCAD reference assembly.
- `cad/stl/` — generated binary STL artifacts.
- `cad/dimensions.json` — generated deterministic CAD/audit manifest.
- `tests/test_suite.py` — deterministic unittest verification suite.
- `INSTRUCTABLES_WORKSHEET.md` — honest CAD-render-only planning worksheet.
- `LICENSE` — MIT license text.

## Run locally

The offline studio needs only a modern browser. CAD regeneration and its tests require Python 3 with the pinned geometry dependencies:

```sh
python3 -m pip install -r requirements.txt
```

Regenerate the CAD artifacts and manifest:

```sh
python3 cad/generate_cardan_gear.py
```

The generator is parametric. Valid options include module, backlash, tooth counts, output directory, metadata path, and audit pose count. The straight-line constraint is enforced: the ring tooth count must be exactly twice the planet tooth count. Example:

```sh
python3 cad/generate_cardan_gear.py --module-mm 4 --backlash-mm 0.6 --ring-teeth 32 --planet-teeth 16
```

Run the verification suite from the repository root:

```sh
python3 -m unittest
```

or explicitly:

```sh
python3 -m unittest discover -s tests -v
```

Open the offline studio:

```sh
open index.html
```

On platforms without `open`, double-click the file or open it in any modern local browser. No server is required.

## Offline studio features

- exact animated Tusi-couple construction
- proof that the pitch-circle point follows `x = 2r cos(theta), y = 0`
- comparison against interior and exterior elliptical trochoids
- adjustable custom marker radius ratio `d/r`
- orbit angle and speed controls
- pause, trace reset, and gear schematic toggle
- one-click 30-second judge demo with cancel and replay
- local SVG export of the current scene
- hidden deterministic runtime probe used by the test suite
- zero external runtime dependencies

## Printing notes, explicitly not print claims

These are untested starting points only:

- PLA or PETG
- 0.2 mm layer height
- 0.4 mm nozzle
- 4 perimeters
- 30 percent infill
- generated orientation, with each part's local bottom plane on the bed
- minimum nominal bed envelope: 180 x 180 mm

If a builder chooses to print the design, print and measure one axle/bore fit first. Printer calibration, shrinkage, extrusion width, material, surface finish, and post-processing all affect the real fit. These parts are educational demonstrators, not load-rated machine components. Do not use them in powered machinery, lifting devices, or safety-critical mechanisms.

## Verification scope

The test suite checks, among other things:

- exact straight-line deviation below `1e-12 mm`
- 360-pose faceted tooth-boundary collision audit
- positive-control detection of intentionally enlarged colliding geometry
- axle and axial clearances of at least 0.25 mm
- binary STL structure, triangle counts, exact watertight edge pairing, one connected shell per part, positive signed volumes, and bed fit
- zero over-45-degree area after clipping raw float32 triangle surfaces above z=0.25 mm, including cutoff-straddling faces
- deterministic regeneration and SHA-256 stability
- offline HTML structure and required demo/export controls
- a real headless-Chrome runtime probe when Chrome is available
- OpenSCAD reference presence and honesty markers
- documentation absence of fabricated physical-print claims, hardcoded local paths, and common PII patterns

## Honest limitations

- The CAD has not been physically printed or measured in this repository.
- The involute-inspired internal-gear teeth are for low-load demonstration geometry, not precision power transmission.
- The 360-pose audit is discrete in crank angle, although each pose uses exact segment-to-segment polyline geometry for the faceted STL boundary.
- The audit does not model elasticity, friction, backlash-induced impact, bearing tilt, fastener preload, or manufacturing error.
- The OpenSCAD file is a readable reference assembly with simplified teeth; the Python-generated STLs are the fabrication artifacts.
- This repository contains no contest registration, hosting deployment, or submission automation; any public preview hosting is managed outside these files.

## License

MIT License. See `LICENSE`.

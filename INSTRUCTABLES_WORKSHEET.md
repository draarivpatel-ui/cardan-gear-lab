# Instructables planning worksheet — CardanGearLab

This is a planning worksheet for a future builder-authored Instructables entry. It is **not** a finished entry, not a physical build report, and not evidence of contest participation.

**Current repository status: CAD-render-only.** The procedural CAD, mathematical proof, deterministic geometry audit, and offline browser simulation exist. No physical print, physical assembly, physical measurement, photograph, video, registration, publication, or contest submission is claimed.

Contest target noted in the project brief: Instructables **Made with Math**, stated deadline **January 25, 2027**. Before entering, read the current official rules directly and verify the deadline, eligibility, consent requirements, judging criteria, safety rules, and prize terms.

## Working title

CardanGearLab: a 3D-printable Tusi-couple gear that turns rolling circular motion into an exact straight line

## One-sentence project idea

A 32-tooth fixed internal ring gear and a 16-tooth planet gear demonstrate the Cardan-circles theorem: a pointer on the planet pitch circle traces an exact diameter while nearby interior and exterior points trace ellipses.

## Builder prompt: explain the math in your own words

Complete these blanks only in your own voice after you understand the mechanism:

- The ring pitch radius is ______ mm.
- The planet pitch radius is ______ mm.
- The ring pitch radius is exactly ______ times the planet pitch radius.
- The center of the planet moves on a circle of radius ______ mm because ______.
- The planet spin is ______ times the crank angle because ______.
- The general marker equation is ______.
- When marker radius `d` equals planet pitch radius `r`, the y coefficient becomes ______.
- Therefore the pitch point coordinates are ______.
- The traced straight line is a diameter because its endpoints are ______ and ______.
- An interior point traces an ellipse because ______.
- An exterior point traces an ellipse because ______.
- The semi-axes of the general ellipse are ______ and ______.
- One thing that surprised me when I moved the `d/r` slider was ______.
- One thing the gear teeth do in the physical model is ______.
- One thing the gear teeth do not need to do for the mathematical proof is ______.

## Math derivation outline for the entry

1. Draw the fixed internal ring pitch circle with radius `2r`.
2. Draw the planet pitch circle with radius `r` tangent internally to the ring.
3. Mark the planet center `C`; explain why `OC = r`.
4. Write `C(theta) = (r cos theta, r sin theta)`.
5. Explain why rolling inside the fixed ring gives spin `-theta` for the 2:1 radius ratio.
6. Write the marker vector for radius `d`: `(d cos theta, -d sin theta)`.
7. Add center and vector: `P(theta) = ((r+d) cos theta, (r-d) sin theta)`.
8. Substitute `d=r` and simplify exactly to `P(theta)=(2r cos theta,0)`.
9. Compare `d<r` and `d>r` points and identify their ellipses.
10. Emphasize that the straight line is not approximate curve fitting; the sine coefficient is exactly zero.

## Planned visual assets

Use honest labels on every asset. Do not call a CAD screenshot a photograph.

### CAD/software assets that may be captured now

- [ ] Screenshot of the offline studio showing the red pitch point on the diameter.
- [ ] Screenshot comparing interior and exterior elliptical trochoids.
- [ ] Screenshot of the 30-second judge-demo summary phase.
- [ ] SVG exported by the studio.
- [ ] CAD viewport or slicer screenshot of the ring gear STL.
- [ ] CAD viewport or slicer screenshot of the planet gear and pitch pointer.
- [ ] CAD viewport or slicer screenshot of the crank arm and base plate.

### Real photographs that must not be added until they exist

[INSERT REAL PHOTO OF COMPLETE PRINTED MECHANISM HERE]

Caption prompt: This real photograph shows ______ because ______.

[INSERT REAL CLOSE-UP PHOTO OF RING/PLANET TOOTH MESH HERE]

Caption prompt: This real close-up shows ______ because ______.

[INSERT REAL PHOTO OF POINTER TRACING OR MARKING A STRAIGHT LINE HERE]

Caption prompt: This real photograph shows the straight-line result because ______.

[INSERT REAL PHOTO OF MEASUREMENT OR TEST-FIT PROCESS HERE]

Caption prompt: This real photograph documents measurement by ______.

## Build plan, not a build report

These instructions are a cautious first-build plan. Edit them after real printing and real measurement.

1. Generate the CAD locally with `python3 cad/generate_cardan_gear.py`.
2. Inspect `cad/dimensions.json` and confirm the slicer bed can fit the 172 mm square base.
3. Slice one small axle-fit test or the crank/planet pair first rather than printing every part at once.
4. Measure the printed center post, crank bore, planet pin, and planet bore with a real measuring tool.
5. Record actual measured diameters; do not copy nominal CAD clearances as if they were measurements.
6. If the bore fit is too tight, adjust print settings or the generator parameters and document exactly what changed.
7. Print the ring, planet, crank, and base in their generated flat orientations.
8. Place the ring inside the base locating fence.
9. Place the crank center bore over the fixed center post.
10. Lower the planet bore onto the crank's eccentric planet pin.
11. Check by hand that the gear teeth mesh without forcing them.
12. Rotate the planet slowly through several full crank revolutions and observe the pointer path.
13. Mark or photograph the straight path only if that test is actually performed.

## Measurement table to complete only after real printing

| Measurement | Nominal CAD value | Real measured value | Difference | Method/tool |
|---|---:|---:|---:|---|
| center post diameter | 10.000 mm | ______ | ______ | ______ |
| crank center bore diameter | about 10.599 mm faceted inradius | ______ | ______ | ______ |
| crank planet pin diameter | 8.000 mm | ______ | ______ | ______ |
| planet bore diameter | about 8.598 mm faceted inradius | ______ | ______ | ______ |
| ring outer maximum diameter | about 157.996 mm | ______ | ______ | ______ |
| base plate width | 172.000 mm | ______ | ______ | ______ |
| pointer track straightness deviation | not specified for plastic | ______ | ______ | ______ |

## CAD verification facts that may be cited as software facts

These are nominal CAD/software audit facts, not physical measurements:

- The default ring has 32 internal teeth and the planet has 16 external teeth.
- The pitch radii are 64 mm and 32 mm.
- The generated audit checks 360 one-degree crank poses.
- In the nominal faceted CAD geometry, the tooth-boundary collision count is zero.
- The minimum tooth-boundary clearance in that audit is 0.460079297 mm.
- The minimum faceted axle radial clearance is 0.298960438 mm.
- All generated STL bed spans are within 180 x 180 mm.
- The browser studio computes the exact pitch-point line deviation as zero within floating-point precision.

## Draft entry outline

### Introduction

- Why circular motion usually makes curved paths.
- Why a straight line emerging from rolling circles is surprising.
- What the Tusi couple / Cardan-circles mechanism is.

### The math

- Derivation using center position plus rotating marker vector.
- Exact cancellation of the sine coefficient at `d=r`.
- Ellipse comparison for interior and exterior points.

### The CAD design

- Ring, planet, crank, base, axle fits, and pointer.
- Why the center post is short: the planet passes over the center.
- Honest explanation that the tooth profiles are demonstration geometry.

### The offline simulator

- What the canvas shows.
- How the 30-second judge demo works.
- How SVG export works.
- Emphasize offline operation.

### Print and assembly

- Fill this section only after real printing.
- Include real failures, measurements, adjustments, and photographs if they occur.

### Test and result

- Fill this section only after real testing.
- Do not claim straightness, smoothness, clearance, or durability without measurement.

### What I learned

- Write in the builder's own words.

## Safety notes for a future physical build

- Follow printer manufacturer instructions and adult supervision rules applicable to the builder.
- Keep fingers away from hot components and moving printer parts.
- Let parts cool before test fitting.
- Do not force tight gear teeth or axles together.
- Use eye protection if reaming, sanding, trimming, or cutting plastic.
- Treat the mechanism as a low-load educational demonstrator only.

## Honesty checklist before any submission

- [ ] I printed the parts before adding physical print claims.
- [ ] I measured real parts before quoting physical dimensions or clearances.
- [ ] I did not copy nominal CAD audit values into the physical-measurement table.
- [ ] Every photograph is real and accurately captioned.
- [ ] Every CAD screenshot or render is labeled as CAD/software, not a physical photo.
- [ ] I wrote the final explanation in my own words.
- [ ] I checked the current official contest rules and consent requirements.
- [ ] I understand that this repository does not submit the entry.
- [ ] I removed or corrected every placeholder that does not describe a real completed build.

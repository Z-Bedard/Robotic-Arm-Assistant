# 26:1 dual-disc cycloidal gearbox — Rev A engineering prototype

Independent design inspired by the publicly listed Sweep Dynamics 26:1 drive; NOT the vendor's CAD, BOM, materials or verified torque rating. All units mm. STL files are individual components, placed with flat printing faces near Z=0. STEP files are editable solid geometry for FreeCAD/Onshape; STEEL files are nominal machining references, not print parts. No physical prototype, FEA, fatigue, wear, thermal or full 3D dynamic interference validation has been performed. Do not install on a loaded arm before tests and engineering review. Use a guarded bench, torque limiting and an independent brake/support for gravity-loaded joints.

## Design
27 fixed Ø4 steel pins on Ø64 PCD, 26 lobes each disc, eccentricity 0.75, radial profile relief 0.12, six Ø5 output shoulders on Ø39 PCD, disc holes Ø6.9. Opposed cams. Discs A/B have different profile indexing, not interchangeable. Housing Ø86, output face Z64.2 relative to rear plate Z0. Adapter rear face Z-38 (nominal), total excluding motor ~102.2. The housing is intentionally larger than the reference 62×62×35 unit. It is not a dimensionally compatible replacement.

## Files / quantities
Print 01–06 and 11–13, 18–19, ONE 14 motor plate. 07–10 are dimensional spacer prototypes, use metal spacers for a powered build. 15 trial cams are hand-fit only, not powered; actual build needs a machined steel shaft and eccentric washers. 16,17,20,21,22 are fit coupons; print before full parts. Each file quantity is one. See BOM.csv. The CAD source is generate.py (Python, CadQuery, numpy, shapely, trimesh); assemble.py constructs a reference assembly with simplified hardware if desired. The generated mesh and kinematic validation JSONs document the tests. The STEP folder contains nominal part solids, including shaft and washers. All motor and bearing fits must be measured and tuned before manufacture.

## Axial stack (Z measured from rear plate motor-facing surface)
| Part | Z interval (mm) |
|---|---|
| Motor adapter | -38 to -30 |
| 8 metal standoffs | -30 to 0 |
| Rear input retainer | -3 to 0 |
| Rear plate | 0 to 10 |
| Rear 608 bearing | 0 to 7 |
| Ring chamber | 10 to 32 |
| Ring pins | 6 to 36 (2 mm nominal total end float in sockets) |
| Output pin heads | 11 to 15 |
| Disc A, bearing | 15.4 to 20.9; 15.9 to 20.9 |
| Disc B, bearing | 21.9 to 27.4; 22.4 to 27.4 |
| Output pin shoulder | 15 to 31 |
| Front input retainer | 28 to 31 |
| Output carrier | 31 to 58.2 |
| Front 608 | 31 to 38 |
| Front pin bridge | 32 to 39 |
| Output bearing housing | 39 to 58.2 |
| Rear inner/outer spacers | 39 to 40 |
| First 6810 bearing | 40 to 47 |
| Middle inner/outer spacers | 47 to 51 |
| Second 6810 bearing | 51 to 58 |
| Fixed front retainer | 58.2 to 62.2 |
| Rotating cap | 58 to 64.2 (0.2 mm nose, 6 mm face) |

## Machined input shaft (NOT printable for powered operation)
Use machinist-reviewed steel (e.g. 4140 prehard, appropriate finish), nominal Ø8 concentric end journals, 54 total length (Z -14 to 40); Ø12 eccentric bearing journals at Z15.9–20.9 (+0.75 X) and Z22.4–27.4 (-0.75 X), phase 180°. Two integral Ø14 eccentric shoulder faces at Z20.9–21.65 and 21.65–22.4. Nominal STEP is a geometry envelope, not a toleranced manufacturing drawing. Specify bearing-seat tolerances, shoulder fillets compatible with bearing chamfers, runout, material/heat treatment and surface finish with machinist. Verify shoulders contact only inner rings; alter diameter if supplier ring dimensions demand. Two steel eccentric washers Ø14 x1, Ø8.1 bore offset 0.75, locate at Z14.9–15.9 and 27.4–28.4, clock to their journals. Concentric steel spacers Ø8.1 ID/approx Ø10.5 OD, nominal length 7.9 rear (Z7–14.9), 2.6 front (Z28.4–31), tune with metal shims. Add suitable axial retention on shaft (rear split clamp collar or coupling acting as stop with appropriate shim and independently checked front shaft retention); provide a front shaft stop within the carrier bore using machinist-reviewed groove/retainer or threaded end and washer sized to contact inner race only. Front stop is not detailed in STEP; revise shaft and cap center access accordingly. Do not preload both support bearings inadvertently. The nominal model requires this axial retention detailing before a powered build. Printed cam files use 8.15 D bore with nominal flat at +Y3.55; hand-fit concept only, not replacements for steel journal assembly.

## Assembly order (provisional; dry fit before powered testing)
1. Print calibration coupons in chosen materials. Measure bearing OD and ID, pin diameters and actual printed holes. Ream as required; seats should not spin in operation, nor crack housing. Ensure fit at operating temperature/humidity. Hole clearance and outer race spacer contact must be verified on exact bearings. Do not simply scale entire parts.
2. Fit M3 inserts in rear plate, M2.5 inserts in carrier rear face, six M4 inserts in carrier front face. Use supplier-specific insert holes: nominal 4.1 / 3.5 / 5.5 respectively; change CAD if required. Drop six M4 hex nuts into deep carrier channels; use metal washers if required with axial stack corrected. Install front 608 and its retainer with flush countersunk screws, ensure bearing turns freely. Rear 608 has an external retainer. Retainers and spacers must contact intended bearing rings only; verify seal and cage clearance. Fit and clock the steel eccentric washers, bearings, discs and inner-race spacers on the shaft. Both disc lips face rear. Bearing outer rings should seat securely in discs; tune retention and avoid contact with seals. Set disc axial locations per table.
3. Disc A center +X, disc B -X at phase zero. Align six output hole sets to stationary output carrier hole pattern. With discs/shaft accessible, insert six Ø5 x16 shoulder screws from rear through both discs, then tighten into carrier captive nuts (8 mm M4 thread). Shoulder bottoms on carrier rear face, not on disc. Check clearance between screw heads and disc A (nominal 0.4), B and front retainer (0.6), and gap between discs (1). Install front input bearing onto shaft; use shims and retain shaft, no harmful preload. Rotate by hand before closing housing.
4. Fit rear plate and rear input bearing onto shaft from rear. Insert 27 Ø4 x30 hardened ground pins into rear sockets; ring chamber surrounds pins with internal diameter 70. Insert assembled disc/carrier stack, then front pin bridge from front; align pin sockets and tie holes. Pins trapped between supports, use thin steel shims if excessive end float. Check for pin wobble and ensure all pins fully seated; 30 mm pin has 4 mm minimum nominal engagement each end when centered (3 mm worst with float). If necessary source Ø4x32 and trim to fit; no axial preload of pins.
5. Fit fixed bearing housing, rear race shims, first 6810, middle inner/outer spacers, second 6810, and fixed retainer. Fit separate 0.2 mm outer-race shim as needed to remove stack end play; tune by measurement, do not force preload. Fit rotating cap, verify only intended inner race contact, no seal rubbing; six M4 cap bolts engage inserts. Mount link using those bolts only after qualification; for high load use a metal carrier and a mechanically locked metal interface. Keep fixed and rotating faces clear.
6. Fit chosen motor plate and 8 metal standoffs with continuous M4 tie rods, washers/nuts (nominal length ~115 mm; check stack). Motor pilot recess faces motor. Use metal flexible/clamp coupling 5→8 or 6.35→8 (8→8 if appropriate), verify actual shaft projection and coupling insertion length; change standoff length to match. Never use motor shaft alone as eccentric support. Check access, clearances and coupling axial gap.
7. Hand rotate for at least 26 input revolutions; output should rotate once in opposite direction. Check binding, backlash and axial play at multiple positions. Apply compatible lubricant recommended by polymer/bearing suppliers, guard pinch points and perform current-limited no-load testing, then instrumented incremental torque testing.

## Material / print starting point
- Discs: unfilled wear-resistant engineering nylon (PA12 or suitable PA6/66) for sliding on steel pins; compare PA-CF if wear coupons support it, as exposed fibers may abrade steel. Housing, motor plate, carrier, cap: PA-CF for stiffness and heat resistance. Loaded carrier preferably machined aluminum/steel if high torque is required. PLA or PETG for fit checks only. Vendor material not verified. Use hardened steel pins, metal bearings, steel shaft/coupling and metal race spacers. Material choices are proposed, not the Sweep Dynamics BOM.
- K1C: use dry filament and exact filament TDS temperatures, enclosure/ventilation, hardened nozzle, 0.12–0.16 mm layer height for discs, 0.16–0.20 for housing, 6–8 walls, 100% infill for discs/carrier, 60–100% housing with 100% near pin/bolt/bearing seats. Print discs flat with broad face on bed, lip down; keep output carrier and bridge on flat faces; check supports for blind pockets/overhangs (remove cleanly). For CF filament use nozzle diameter recommended by maker. Use slow outer walls (25–40 mm/s) as starting point, calibrate extrusion, first layer, shrinkage, elephant foot and dimensional compensation. No slicer G-code supplied.
- Nominal clearances: ring pins Ø4.10 sockets; profile 0.12 radial, output holes Ø6.90 (0.20 radial residual after eccentricity), 6801 OD seat Ø21.15, 608 Ø22.15, 6810 housing Ø65.20, output journal Ø49.85. These are geometry starting points, not universal fits. Aim for secure bearing seats with metal shims or engineered retention. Larger FDM errors can remove clearance and bind.

## Verification and mechanical limits
All 24 STLs passed CAD validity and watertight mesh, consistent winding and positive volume checks. Profile computed as inward normal offset of the ring pin center locus p(t)=32 exp(it)-0.75 exp(i27t). Motion sampled 181 positions over one revolution for both discs; min ring pin gap ~0.117 mm, output radial gap 0.20 mm, min disc web to center bore ~5.475 mm and outer edge ~6.18 mm. This is a planar rigid-body geometry check, NOT full tolerance-stack, loaded-contact, FEA, fatigue or life verification. No manufacturer torque rating applies to this design.
At illustrative eta=0.75 (not measured), T_out=26 eta T_in. 7 Nm requires 0.359 Nm input and a rough T_in/e scale ~479 N; 16 Nm requires 0.821 Nm input and ~1094 N. This is a force scale, not a resolved bearing reaction; SKF 61801 static rating about 915 N for one example bearing. Unequal load sharing and shocks can be severe. At 7 Nm, assuming three of six pins carry torque, force per pin =120 N; simple 10 mm cantilever bending estimate for 5 mm steel shoulder ~98 MPa; one pin alone ~293 MPa. At 16 Nm ~223 MPa even with three-pin sharing. Polymer creep, local contact stress, bolt inserts, shaft fatigue, and output bearing support are not verified. NEMA23 mounting does not imply safe use of full motor torque. Start with hand tests and an unloaded guarded bench, then small increments with torque measurement and external supports. No 7 Nm or 16 Nm working rating is established. Do not place a human near loaded arm; gravity axes need independent brake/counterbalance and safe retention.

## Public design references
- Sweep Dynamics listing: https://www.sweepdynamics.com/products/7961519849506 (26:1, 6–7 Nm, 62×62×35 mm; original files sold separately; detailed BOM/print tab inaccessible).
- Cycloidal geometry: https://cycloidaldrive.org/ ; https://www.fabworks.com/resources/calculators/power-transmission/cycloidal-drive ; https://doi.org/10.1016/j.aej.2024.01.077
- Motor dimensions: https://pic.hallikainen.org/techref/io/stepper/nemasizes.htm ; https://www.omc-stepperonline.com/nema-17-bipolar-59ncm-84oz-in-2a-42x48mm-4-wires-w-1m-cable-connector-17hs19-2004s1
- Bearing references: https://www.skf.com/mk/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-61801 ; https://www.skf.com/hr/products/rolling-bearings/ball-bearings/deep-groove-ball-bearings/productid-608 ; https://www.cdybearings.com/6800-series-thin-section-bearings/
- Shoulder screw: https://www.elesa-ganter.com/en/www/machine-elements--shoulder-screws--iso7379
- Nylon materials: https://wiki.polymaker.com/the-basics/3d-printing-materials/pa ; printer: https://www.creality.com/products/k1c-carbon-3d-printer

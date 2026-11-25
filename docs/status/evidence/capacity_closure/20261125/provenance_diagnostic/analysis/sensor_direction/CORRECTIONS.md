# Sensor experiment corrections

1. `qualify_combined.py` and preceding candidate qualifiers used an infinite plane for their full-field range comparison, although each SDF visual is a finite 20 m square with a 0.1–40 m measurement range. Their ROI results remain valid, but expected distances outside that geometry/range are not physical ground truth. Original reports and failed verdicts remain unchanged. The separately qualified `measure_frame_sequence.py` and `measure_projection_control.py` use the actual finite geometry and explicitly count false finite returns and missed hits; these points are not silently discarded.

2. First-frame-only points originate from the internal stitching canvas. The one-line hidden-canvas intervention passes native first/steady and unchanged-steady controls. This is distinct from persistent planar range errors and is not proof of the earlier scored run's six-cell cause.

3. `build_projection_control_attempt01.py` has an unterminated generated string. Python failed before creating the build directory or starting any native world. The file is preserved; the corrected builder uses a triple-quoted source string. This was an engineering setup error, not a product or scored failure.

4. The direct first-pass camera-depth hypothesis failed its old-view ROI gate (72.65 micrometres versus 20); it was not integrated. The projection candidate retains V2 reciprocal-depth reconstruction, with explicit optical aspect and qualified hidden canvas. No accuracy threshold was loosened.

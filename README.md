# Closed-Loop Reusable First-Stage Entry Guidance

End-to-end C++20 Flight Software & 3-DOF Simulation + Python Verification/Reporting Suite for reusable first-stage entry from boostback completion (`72 km`) to the landing-burn handoff gate (`3 km`).

## Repository Layout
- `cpp/include/ethrealx/` — Header-only modular C++20 architecture:
  - `units.hpp`: Compile-time dimensional SI framework (`Quantity<M, L, T, A>`)
  - `constants.hpp`, `types.hpp`: Strictly isolated `Truth` vs `NavMeasurement` / `Estimator` / `FSW` interfaces
  - `atmosphere.hpp`, `actuators.hpp`, `dynamics.hpp`, `integrator.hpp`: 3-DOF physics, left-handed `SEZ-derived` basis, rate/position-limited actuators, 100 Hz RK4 + cubic Hermite `3 km` event interpolation
  - `nav_sensor.hpp`, `estimator.hpp`: `0.20 s` delayed noisy nav + EKF latency compensator + online mass & density estimation
  - `mode_manager.hpp`, `guidance_predictor.hpp`, `guidance.hpp`: 5-mode hybrid FSM with hysteresis + warm-started Numerical Predictor-Corrector + proactive constrained Control Allocator
  - `simulator.hpp`: Strict closed-loop plant/FSW orchestration
- `cpp/src/main.cpp` — Runs Nominal (`100 Hz`), step-size convergence (`50/100/200/400 Hz`), and `120` deterministic seeded Monte Carlo cases (`100` 9D LHS + `20` adversarial corners)
- `cpp/tests/test_gnc_core.cpp` — C++ unit, sign, handedness, actuator-limit, mass-conservation, interpolation, and isolation checks
- `analysis/audit_and_plots.py` — Automated audit & generates all 18 deliverable plots (+ convergence plot) in `outputs/figures/`
- `analysis/build_documents.py` — Generates `DESIGN_DOCUMENT.md` and `DESIGN_DOCUMENT.docx`
- `analysis/tests/test_deliverables.py` — Pytest deliverable & constraint audit suite
- `DESIGN_DOCUMENT.md` — Complete technical design document & verification report

## Build, Run, and Verify
```bash
# 1. Build C++20 simulator & run CTest unit/sign/isolation tests
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure

# 2. Run Nominal, Convergence, and 120-case Monte Carlo campaign
./build/gnc_sim outputs

# 3. Generate all 18 deliverable plots (+ convergence) and run pytest verification
.venv/bin/python analysis/audit_and_plots.py
.venv/bin/pytest -v analysis/tests/test_deliverables.py

# 4. Regenerate Design Documents (Markdown, DOCX, and optional local PDF)
.venv/bin/python analysis/build_documents.py
libreoffice --headless --convert-to pdf DESIGN_DOCUMENT.docx
```

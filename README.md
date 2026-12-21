# SPARKPGA

**Zero-FPU, zero-heap, `pragma Pure` SPARK/Ada 2022 3D Projective Geometric Algebra ($\mathbb{R}_{3,0,1}$), Wildberger Rational Trigonometry, estimation, target tracking, and geometric control library.**

`SPARKPGA` performs 3D rigid-body kinematics, attitude estimation, target tracking, moving-target intercept, and geofenced flight control using **pure integer and fixed-point arithmetic** — zero floating-point types, zero `libm`/`Ada.Numerics`, zero dynamic allocation, and zero gimbal lock.

- **Interactive API Docs & Live CAD Playground Demos**: [`docs/index.html`](docs/index.html) (GitHub Pages workflow in `.github/workflows/pages.yml`, live at `https://docandrew.github.io/SPARKPGA/` once pushed & Pages enabled). Preview locally with `python3 -m http.server -d docs 8080`.

## Why Fixed-Point PGA + Rational Trigonometry?

- **Deterministic & bare-metal friendly**: compiles with `-mgeneral-regs-only` (verified zero x87/SSE/AVX instructions), requiring no FPU hardware or FPU context save/restore in ISRs or microcontrollers (STM32, Crazyflie, RP2040, RISC-V RV32IM, CuBit OS).
- **No Euler angles, no gimbal lock, no `atan2`/`acos` in hot paths**: rotations use `Spin(3)` rotors (`R = S + E23*e23 + E31*e31 + E12*e12`), rigid poses use 32-byte PGA motors (`M = R + eps*T`), and shortest-arc alignment uses exact `R ~ (1 + a·b) - (a × b)`!
- **Exact 64-bit geometry**: `Coord` (`16.16`) squares to a 100% bit-exact 64-bit `Quadrance` (`32.32`), and `Plane ^ Point` (`Unit * Coord`) evaluates to a 100% bit-exact 64-bit `Signed_Dist` (`20.44`).
- **Formally proved (SPARK Silver) & overflow-safe**: **1,505 / 1,505** GNATprove checks proved across all 9 packages (168 flow + 1,337 proof — initialization, non-aliasing, absence of run-time errors, loop termination, and contracts, with **0 unproved VCs** and **0 `pragma Assume`**; only the 10 one-line `Raw`/`To_*` `'Integer_Value`/`'Fixed_Value` leaf conversions use `SPARK_Mode => Off`). All constructors saturate cleanly to representable fixed-point bounds.

## Package Overview

| Package | Responsibility |
| --- | --- |
| `SPARKPGA` | Core fixed-point & modular types (`Coord`, `Unit`, `Spread`, `Quadrance`, `Signed_Dist`, `Turn`), saturating conversions, exact `Int_Sqrt`, polynomial `Sin`/`Cos`, octant `Atan2_Turn`. |
| `SPARKPGA.Geometry` | `Point`, `Vec3`, `Plane`, `Ray`, vector algebra, Wildberger `Point_Quadrance` / `Vec_Spread` / `Vec_Cross`, exact 64-bit `Eval`, `Project_Onto_Plane`, `Meet_Segment_Plane`, `Meet_Ray_Plane`, `Meet_Ray_Sphere`, `Closest_Point_On_Segment`. |
| `SPARKPGA.Rotors` | 3D `Spin(3)` rotors: `"*"`, `Rev`, zero-sqrt Newton `Renormalize`, `From_Axis_Turn`, Weierstrass `From_Axis_Slope`, `From_To`, `From_Angular_Step`, `Apply`, `Error`, `Axis_Error`, `Clamp_Slope`, `Nlerp`, `Basis_X/Y/Z`. |
| `SPARKPGA.Motors` | 32-byte PGA rigid-body `Motor`: `Translation`, `Rotation`, `From_Pose`, `"*"`, exact inverse `Rev`, `Relative`, `Blend`, `Extract_Translation`, `Apply` on `Point`/`Vec3`/`Plane`/`Ray`. |
| `SPARKPGA.Estimators` | Zero-trig `Spin(3)` complementary IMU attitude observer (`Update_IMU`) with configurable 16-bit ADC scaling, quadrance gravity trust gate, gyro bias learning, and horizontal magnetometer fusion (`Update_Heading`). |
| `SPARKPGA.Tracking` | Fixed-point 3D Alpha-Beta-Gamma (`g-h-k`) kinematic tracker with quadrance outlier gating, lookahead `Predict_Position`, `Closing_Speed`, `Aim_Rotor`, and exact quadratic 3D moving-target `Solve_Intercept`. |
| `SPARKPGA.Control` | Exact 64-bit PGA convex geofence clamping (`Is_Inside_Geofence`, `Clamp_To_Geofence`), `Tilt_For_Accel`, gimbal-lock-free `Spin(3)` `Step_Attitude_PID`, and X-quad mixer (`Mix_X_Quad`, `To_DShot`). |
| `SPARKPGA.Sensor_Fusion` | Multi-sensor 3D skew-ray `Triangulate_Rays`, 3-anchor `Trilaterate_3_Anchors`, convex 64-bit PGA `Protected_Zone` keep-out airspace with predictive breach alerts (`Evaluate_Zone_Threat`) & ray/laser safety interlock (`Check_Ray_Safety`), and zero-heap `Multi_Tracker`. |
| `SPARKPGA.Kinematics` | Zero-heap serial kinematic chains (`Ball_Link`, `Revolute_Link`, `Prismatic_Link`, up to 8 links), 32-byte PGA `Forward_Kinematics`, exact GA Swing-Twist `Project_Twist`, position IK (`Solve_CCD_IK`), and full 6-DOF position + tool/wrist orientation IK (`Solve_CCD_IK_Pose`) for CNC milling & welding robots. |

## Quick Start

```ada
with SPARKPGA;            use SPARKPGA;
with SPARKPGA.Geometry;   use SPARKPGA.Geometry;
with SPARKPGA.Rotors;     use SPARKPGA.Rotors;
with SPARKPGA.Motors;     use SPARKPGA.Motors;

--  Compose a 3D rigid pose and transform a point & plane with zero FPU:
Pose : constant Motor := From_Pose ((10.0, 2.0, -4.0), From_Axis_Turn (Axis_Y, Quarter_Turn));
P_W  : constant Point := Apply (Pose, (1.0, 0.0, 0.0));
P_L  : constant Point := Apply (Rev (Pose), P_W); -- Exact inverse via reversion!
```

## Build, Test, Benchmark & Verify

Using Nix (or any system with GNAT 15+ and GPRbuild):

```sh
nix develop -c make all       # Build library, run all tests, verify zero FPU instructions
nix develop -c make examples  # Run quadcopter FC & 3D target tracker demos
nix develop -c make bench     # Release-mode (-O3) ns/op micro-benchmarks
nix develop -c make prove     # Run GNATprove flow + proof (when gnatprove is installed)
```

Or with Alire:

```sh
alr build
```

## Numeric Precision Cheatsheet

| Type | Format | Size | Range | Resolution |
| --- | --- | --- | --- | --- |
| `Coord` | Signed `16.16` | 32-bit | `-32,767.0 .. +32,767.0` | `2^-16` (~15.3 µm if metres) |
| `Unit` | Signed `3.28` | 32-bit | `-3.99 .. +3.99` | `2^-28` (~3.7 × 10⁻⁹) |
| `Spread` | Unsigned `2.30` | 32-bit | `0.0 .. 1.0` | `2^-30` (~9.3 × 10⁻¹⁰) |
| `Quadrance` | Unsigned `32.32` | 64-bit | `0.0 .. 2,147,483,647.0` | `2^-32` (exact `Coord²`) |
| `Signed_Dist` | Signed `20.44` | 64-bit | `-500,000.0 .. +500,000.0` | `2^-44` (exact `Unit * Coord`) |
| `Turn` | Modular `16-bit` | 16-bit | `0 .. 65,535` (`1 turn = τ`) | `0.0055°` (branch-free wrap) |

### Real-World Scale & Precision Guide

Because `Coord` (`16.16`) is unitless, you choose what `1.0` represents. Every choice gives **~4.3 billion uniform steps per axis** (`±32,767` units at constant `1 / 65,536` unit resolution across the entire volume — no floating-point precision decay away from the origin), while `Unit` (`3.28`) provides **~3.7 nanoradians** (~0.8 milliarcseconds) of attitude/pointing resolution:

| If `1.0` = | Total Volume (`±32,767`) | Position Resolution (`2^-16`) | Typical Applications |
| --- | --- | --- | --- |
| **1 mm** | **65.5 m × 65.5 m** | **15.3 nm** | CNC, robotics cells, optical benches, spacecraft docking / formation flight |
| **1 cm** | **655 m × 655 m** | **0.15 µm** | Drone arenas, warehouses, stadiums / sports tracking |
| **1 m** | **65.5 km × 65.5 km** | **15.3 µm** | Airfields, counter-UAS perimeters, autonomous vehicles, city-wide drone ops |
| **10 m** | **655 km × 655 km** | **0.15 mm** | Regional radar, air defense, coastal surveillance |
| **1 km** | **±32,767 km** (LEO–MEO / GPS) | **1.5 cm** | Earth-centered LEO / MEO satellite tracking |
| **2 km** | **±65,534 km** (past GEO) | **3.1 cm** | Full geostationary orbit tracking |

**Tips for choosing a unit scale:**
- Position, velocity (`units/s`), and acceleration (`units/s²`) all use `Coord`, so choose a scale where peak speeds stay under `32,767 units/s` (at `1.0 = 1 m`, that's ~Mach 96).
- For applications needing both planetary range *and* sub-millimetre precision simultaneously, keep a coarse 64-bit origin anchor outside and run `SPARKPGA` in a local relative frame around the sensor or vehicle.

## License

Licensed under **Apache-2.0 WITH LLVM-exception**.

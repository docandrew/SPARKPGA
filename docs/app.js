/* SPARKPGA Interactive Documentation Logic & Complete API Catalog */
(function () {
  "use strict";

  const DEMOS = {
    slicer: {
      id: "slicer",
      label: "CAD Plane Slicer",
      pkg: "SPARKPGA · SPARKPGA.Geometry",
      filterPkg: "Geometry",
      title: "Exact 64-Bit PGA Plane Slicer",
      desc: "Twelve progressive PGA plane cuts carve a cube into an 18-face machined solid. Every vertex sidedness test uses exact 64-bit Plane.Eval (P ^ X) and every crossing edge is clipped with zero-trig rational Meet_Edge_Plane — zero floating point, zero rounding drift.",
      calls: ["Make_Plane", "Eval", "Meet_Edge_Plane", "Meet_Segment_Plane", "Point_Quadrance", "Vec_Spread"],
      code:
`Pl  : constant Plane := Make_Plane ((0.55, 0.55, 0.55), Normalize (1.0, 1.0, 1.0));
DA  : constant Signed_Dist := Eval (Pl, Vertex_A);  -- Exact 64-bit (2^-44)
DB  : constant Signed_Dist := Eval (Pl, Vertex_B);
Cut : constant Point := Meet_Edge_Plane (Vertex_A, Vertex_B, DA, DB);`
    },
    arm_ik: {
      id: "arm_ik",
      label: "4-Link Robot Arm IK",
      pkg: "SPARKPGA.Rotors",
      filterPkg: "Rotors",
      title: "Zero-Trig 4-Link Articulated Robot Arm IK",
      desc: "A 4-link industrial robot arm traces a 3D figure-8 orbit using Cyclic Coordinate Descent driven by exact GA vector-to-vector rotors (From_To = 1 + b·a) and Wildberger Rational Trigonometry cone joint limits (Clamp_Slope) — zero acos, zero atan2, zero gimbal lock.",
      calls: ["From_To", "Clamp_Slope", "From_Axis_Slope", "From_Axis_Turn", "Apply", "Renormalize", "Nlerp"],
      code:
`-- Align link vector Cur_Dir onto Target_Dir without atan2 or acos:
Step_R  : constant Rotor := From_To (Cur_Dir, Target_Dir);
Joint_R : constant Rotor := Clamp_Slope (Renormalize (Step_R * Joint_R), Max_Tan_Half => 1.25);
Tip_Pos : constant Point := Apply (Joint_R, Link_Offset);`
    },
    physics: {
      id: "physics",
      label: "7-Body OBB Physics",
      pkg: "SPARKPGA.Motors",
      filterPkg: "Motors",
      title: "7-Body 3D OBB Rigid-Body Tower Smash",
      desc: "A heavy spinning crimson striker smashes a 3-tier block pyramid at 240 Hz. Each body's complete 6-DOF pose is stored in a 32-byte PGA Motor (R + eps·T). Contact points map effortlessly between local and world frames using exact motor reversion Rev (M) with zero matrix inversion.",
      calls: ["From_Pose", "Motor * Motor", "Rev", "Relative", "Apply (Point/Plane/Ray)", "Blend"],
      code:
`-- Compose pose & map a world contact point into body-local coordinates:
Body_Pose  : constant Motor := From_Pose (Pos, Attitude);
Local_Hit  : constant Point := Apply (Rev (Body_Pose), World_Hit);
World_Pl   : constant Plane := Apply (Body_Pose, Local_Face_Plane);`
    },
    drone: {
      id: "drone",
      label: "Spin(3) Drone & Geofence",
      pkg: "SPARKPGA.Estimators · SPARKPGA.Control",
      filterPkg: "Control",
      title: "175° Inverted Spin(3) Recovery + PGA Geofence",
      desc: "Dropped 175° upside-down with violent spin, the quadcopter fuses 16-bit raw IMU counts directly on Spin(3), enforces a 6-plane exact 64-bit PGA geofence cage, flips upright with zero gimbal lock via geometric PID, and outputs integer DShot (48..2047) motor commands.",
      calls: ["Update_IMU", "Update_Heading", "Clamp_To_Geofence", "Tilt_For_Accel", "Step_Attitude_PID", "Mix_X_Quad", "To_DShot"],
      code:
`Estimators.Update_IMU (Filter, Gyro_Raw, Accel_Raw, Rate_Hz => 256);
Control.Clamp_To_Geofence (Goal, Arena_Planes, Safe_Goal, Was_Clamped);
Des_Att := Control.Tilt_For_Accel (Accel_Cmd);
Control.Step_Attitude_PID (Ctrl, Estimators.Attitude (Filter), Des_Att, Rates, 256, Cmd);
Motors  := Control.To_DShot (Control.Mix_X_Quad (0.45, Roll_U, Pitch_U, Yaw_U));`
    },
    tracker: {
      id: "tracker",
      label: "3D Target Tracker",
      pkg: "SPARKPGA.Tracking",
      filterPkg: "Tracking",
      title: "Fixed-Point 3D ABG Tracker & Lead Intercept",
      desc: "Powered live by SPARKPGA.Tracking: noisy 3D detections (white) are smoothed into a cyan Alpha-Beta-Gamma state estimate while wild glitch spikes (red) are rejected by the exact quadrance gate. Solve_Intercept computes the exact golden lead-aim point and Aim_Rotor locks the turret gimbal onto it.",
      calls: ["Create", "Update", "Predict_Position", "Line_Of_Sight", "Closing_Speed", "Aim_Rotor", "Solve_Intercept"],
      code:
`Tracking.Update (Trk, Measured_Pos, Rate_Hz => 50);
Tracking.Solve_Intercept (Turret_Pos, Speed => 30.0, Target_Pos => Trk.Pos,
                          Target_Vel => Trk.Vel, Rate_Hz => 50,
                          Aim_Point => Aim, TTI_Ticks => TTI, Solvable => Ok);
Gimbal := Tracking.Aim_Rotor (Turret_Pos, Axis_Z, Aim);`
    },
    sensor_fusion: {
      id: "sensor_fusion",
      label: "Sensor Fusion & Keep-Out",
      pkg: "SPARKPGA.Sensor_Fusion",
      filterPkg: "Sensor_Fusion",
      title: "Multi-Sensor Triangulation & Protected Airspace Alerts",
      desc: "Powered live by SPARKPGA.Sensor_Fusion: two bearing-only ground stations triangulate an inbound intruder while a radar tracks a safe emerald bypass target concurrently. Exact 64-bit PGA Cyrus-Beck clipping fires an Amber Alert_Predicted_Breach with exact wall Entry_Point before crossing, then escalates to Crimson Alert_Intrusion on entry.",
      calls: ["Triangulate_Rays", "Trilaterate_3_Anchors", "Make_Box_Zone", "Evaluate_Zone_Threat", "Ingest_Bearing_Pair", "End_Frame"],
      code:
`Keep_Out := Sensor_Fusion.Make_Box_Zone ((-4.0, 0.0, -4.0), (4.0, 6.0, 4.0));
Sensor_Fusion.Begin_Frame (MT, Rate_Hz => 20);
Sensor_Fusion.Ingest_Position (MT, Radar_Fix, 20, Slot);
Sensor_Fusion.Ingest_Bearing_Pair (MT, Ray_W, Ray_E, 0.5, 20, Slot, Ok);
Sensor_Fusion.End_Frame (MT, Keep_Out, Horizon_Ticks => 25, Rate_Hz => 20);`
    },
    mosquito_zapper: {
      id: "mosquito_zapper",
      label: "Laser Mosquito Zapper",
      pkg: "SPARKPGA.Sensor_Fusion · SPARKPGA.Tracking",
      filterPkg: "Sensor_Fusion",
      title: "Photonic-Fence Mosquito Tracker & 64-Bit Eye-Safety Interlock",
      desc: "Powered live by SPARKPGA.Sensor_Fusion + Tracking: stereo IR cameras triangulate a bobbing mosquito in 3D, Aim_Rotor locks the galvo turret onto the predicted lead point (~3.7 nrad resolution), and Check_Ray_Safety enforces a SPARK-proved 64-bit PGA human keep-out cage — cutting the beam at the exact wall Entry_Point the instant the bug passes behind a person, then re-locking cleanly once clear.",
      calls: ["Ingest_Bearing_Pair", "Predict_Position", "Aim_Rotor", "Make_Box_Zone", "Check_Ray_Safety"],
      code:
`Lead_Pt := Tracking.Predict_Position (MT.Tracks (Slot).State, Lead_Ticks => 2, Rate_Hz => 100);
Beam    := (Start => Turret, Dir => Normalize (Lead_Pt - Turret));
Galvo_R := Tracking.Aim_Rotor (Turret, Axis_Z, Lead_Pt);
Sensor_Fusion.Check_Ray_Safety (Human_Box, Beam, Max_Range => 8.0, Result => Safety);
if not Safety.Intersects then
   Fire_Pulse (Galvo_R); -- Formally proved clear of human keep-out zone!
end if;`
    },
    ball_catcher: {
      id: "ball_catcher",
      label: "Ball-Catching Arm",
      pkg: "SPARKPGA.Kinematics · SPARKPGA.Tracking",
      filterPkg: "Kinematics",
      title: "Parabolic Baseball Intercept & 4-Link Rotor CCD Arm Catch",
      desc: "Powered live by SPARKPGA.Sensor_Fusion + Tracking + Kinematics: stereo cameras triangulate a pitched baseball flying under gravity, an Alpha-Beta-Gamma filter learns (Pos, Vel, Acc) in pure fixed-point, Predict_Position forecasts the exact catch-plane intercept (amber arc & gold ring), and Kinematics.Solve_CCD_IK drives the 4-link arm's mitt to intercept the ball within 2.4 mm.",
      calls: ["Triangulate_Rays", "Tracking.Update", "Predict_Position", "Kinematics.Create", "Solve_CCD_IK", "End_Effector"],
      code:
`Sensor_Fusion.Triangulate_Rays (Cam_L_Ray, Cam_R_Ray, Meas, Miss_Q, Ok);
Tracking.Update (Ball_Trk, Meas, Rate_Hz => 100);
Catch_Pt := Tracking.Predict_Position (Ball_Trk, Lead_Ticks => Rem_Ticks, Rate_Hz => 100);
Catch_Pt.Z := 0.0;
Kinematics.Solve_CCD_IK (Arm, Catch_Pt, Iterations => 6, Damping => 0.625);`
    }
  };

  const API_CATALOG = [
    /* ================= SPARKPGA ================= */
    {
      pkg: "SPARKPGA",
      name: "Raw / To_Coord / To_Unit / To_Spread / To_Quadrance / To_Signed_Dist",
      sig: "function Raw (V : Coord) return I64;  function To_Coord (V : I64) return Coord;",
      desc: "Convert between fixed-point domain types and exact 64-bit integer counts. All To_* constructors saturate cleanly to representable bounds so sensor spikes never raise Constraint_Error.",
      note: "Isolated leaf conversions keep the rest of SPARKPGA 100% SPARK flow-clean.",
      code: "Raw_X : constant I64   := Raw (Pos.X);\nSafe  : constant Coord := To_Coord (Raw_X * 2);",
      demo: "slicer"
    },
    {
      pkg: "SPARKPGA",
      name: "Int_Sqrt / Int_Sqrt_I64 / Sqrt_Quadrance",
      sig: "function Int_Sqrt (N : U64) return U32;  function Sqrt_Quadrance (Q : Quadrance) return Coord;",
      desc: "Exact 64-bit binary digit-by-digit floor square root with zero division, zero FPU, and deterministic O(32) loop count. Sqrt_Quadrance converts 32.32 squared distance straight into 16.16 Coord.",
      note: "SPARK Postcondition: Int_Sqrt(N)^2 <= N.",
      code: "Dist : constant Coord := Sqrt_Quadrance (Point_Quadrance (A, B));",
      demo: "slicer"
    },
    {
      pkg: "SPARKPGA",
      name: "Sin / Cos (Turn)",
      sig: "function Sin (A : Turn) return Unit;  function Cos (A : Turn) return Unit;",
      desc: "Pure-integer degree-9 Horner polynomial sine & cosine over modular tau-turns (0..65535). Achieves < 3.6e-6 max error across the full circle with zero lookup tables and zero FPU.",
      note: "Use Degrees_To_Turn / Millidegrees_To_Turn for human-friendly inputs.",
      code: "S : constant Unit := Sin (Degrees_To_Turn (45));\nC : constant Unit := Cos (Quarter_Turn);",
      demo: "arm_ik"
    },
    {
      pkg: "SPARKPGA",
      name: "Atan2_Turn",
      sig: "function Atan2_Turn (Y, X : Coord) return Turn;",
      desc: "Pure-integer octant rational atan2 returning a branch-free modular Turn in [0..65535]. Useful for extracting compass headings or azimuth angles (< 0.08 deg error) without libm.",
      note: "Returns 0 safely for (0.0, 0.0).",
      code: "Hdg_Deg : constant Natural := Turn_To_Degrees (Atan2_Turn (Vel.Y, Vel.X));",
      demo: "tracker"
    },

    /* ================= SPARKPGA.Geometry ================= */
    {
      pkg: "Geometry",
      name: "Point & Vec3 Algebra (+, -, Scale, Midpoint, Lerp, Dot, Cross, Normalize, Advance)",
      sig: "function Dot (U, V : Vec3) return Unit;  function Cross (U, V : Vec3) return Vec3;  function Normalize (P : Point) return Vec3;",
      desc: "Complete overflow-safe 3D point and unit-vector algebra in pure 64-bit integer intermediates. Normalize safely downshifts huge inputs before squaring and falls back to Axis_Z on zero vectors.",
      note: "Advance (Start, Dir, Dist) steps cleanly along any unit Ray or normal.",
      code: "Dir  : constant Vec3  := Normalize (Target - Origin);\nNext : constant Point := Advance (Origin, Dir, Dist => 12.5);",
      demo: "slicer"
    },
    {
      pkg: "Geometry",
      name: "Point_Quadrance / Norm_Quadrance / Distance",
      sig: "function Point_Quadrance (A, B : Point) return Quadrance;",
      desc: "Computes exact 64-bit squared Euclidean distance dx^2 + dy^2 + dz^2 at 2^-32 resolution without sqrt. Ideal for waypoint arrival checks, collision broadphase, and outlier gating.",
      note: "Zero sqrt in hot loops — compare directly against Radius^2.",
      code: "if Point_Quadrance (Drone_Pos, Waypoint) <= 0.25 then\n   Advance_Waypoint;\nend if;",
      demo: "drone"
    },
    {
      pkg: "Geometry",
      name: "Vec_Spread / Vec_Cross",
      sig: "function Vec_Spread (U, V : Vec3) return Spread;  function Vec_Cross (U, V : Vec3) return Spread;",
      desc: "Wildberger Rational Trigonometry angular measures: Spread = sin^2(theta) and Cross = cos^2(theta) strictly in [0.0, 1.0] (30 fractional bits), satisfying Spread + Cross = 1 without trig or sqrt.",
      note: "Benchmarked at 17 ns/op (-O3, zero FPU).",
      code: "S : constant Spread := Vec_Spread (Wing_Normal, Airflow_Dir); -- 0=parallel, 1=perp",
      demo: "slicer"
    },
    {
      pkg: "Geometry",
      name: "Make_Plane / Plane_From_Points / Eval / Signed_Distance / Project_Onto_Plane",
      sig: "function Eval (Pl : Plane; Pt : Point) return Signed_Dist;  function Project_Onto_Plane (Pt : Point; Pl : Plane) return Point;",
      desc: "Construct PGA planes (grade-1 vectors) and evaluate exact 64-bit outer product P ^ X = A*x + B*y + C*z + D at 2^-44 precision. Zero rounding ambiguity on plane sidedness.",
      note: "Eval runs in 11 ns/op (-O3, zero FPU).",
      code: "Floor : constant Plane := Make_Plane ((0.0, 0.0, 0.0), Axis_Y);\nSide  : constant Signed_Dist := Eval (Floor, Pt); -- >0 above, <0 below",
      demo: "slicer"
    },
    {
      pkg: "Geometry",
      name: "Meet_Edge_Plane / Meet_Segment_Plane",
      sig: "procedure Meet_Segment_Plane (A, B : Point; Pl : Plane; Hit : out Point; Intersected : out Boolean);",
      desc: "Exact rational PGA Meet intersecting a 3D edge or line segment with a plane using precomputed 64-bit Signed_Dist values (zero trig, zero sqrt). Powers solid mesh slicing and frustum clipping.",
      note: "Automatically rescales large denominators to stay overflow-free.",
      code: "Meet_Segment_Plane (Edge_A, Edge_B, Cut_Plane, Hit, Intersected);",
      demo: "slicer"
    },
    {
      pkg: "Geometry",
      name: "Meet_Ray_Plane / Meet_Ray_Sphere / Closest_Point_On_Segment",
      sig: "procedure Meet_Ray_Sphere (R : Ray; Center : Point; Radius : Coord; Hit : out Point; T_Dist : out Coord; Intersected : out Boolean);",
      desc: "Forward ray-plane and exact quadrance-discriminant ray-sphere intersection (t >= 0), plus zero-sqrt closest point on a 3D segment. Ideal for virtual LiDAR, line-of-sight, and obstacle checks.",
      note: "Handles rays starting inside a sphere cleanly.",
      code: "Meet_Ray_Sphere ((Start => Cam, Dir => Ray_Dir), Target_Pos, 1.5, Hit, Range_M, Hit_Ok);",
      demo: "tracker"
    },

    /* ================= SPARKPGA.Rotors ================= */
    {
      pkg: "Rotors",
      name: "Rotor \"*\" / Rev / Norm_Sq / Renormalize / Exact_Normalize",
      sig: "function \"*\" (L, R : Rotor) return Rotor;  function Renormalize (R : Rotor) return Rotor;",
      desc: "Compose 3D Spin(3) rotations with L * R, invert unit rotors cleanly via sign-flip reversion Rev (R), and maintain unit length with zero-sqrt, zero-division Newton step R * (3 - R*~R) / 2.",
      note: "Rotor * Rotor + Renormalize runs in 28 ns/op (-O3).",
      code: "Attitude := Renormalize (Attitude * Step_Rotor);\nInv_Att  := Rev (Attitude);",
      demo: "arm_ik"
    },
    {
      pkg: "Rotors",
      name: "From_Axis_Turn / From_Axis_Slope",
      sig: "function From_Axis_Turn (Axis : Vec3; Angle : Turn) return Rotor;  function From_Axis_Slope (Axis : Vec3; Half_Slope : Unit) return Rotor;",
      desc: "Build right-handed Spin(3) rotors either from tau-based Turn angles or purely rational Weierstrass Half_Slope = tan(theta/2) with zero trigonometric functions.",
      note: "From_Axis_Slope (Axis_Z, 1.0) produces an exact 90-degree rotation.",
      code: "R_Yaw  : constant Rotor := From_Axis_Turn (Axis_Y, Quarter_Turn);\nR_Tilt : constant Rotor := From_Axis_Slope (Axis_X, 0.25);",
      demo: "arm_ik"
    },
    {
      pkg: "Rotors",
      name: "From_To",
      sig: "function From_To (From, To : Vec3) return Rotor;",
      desc: "Exact zero-trig GA shortest-arc rotor rotating unit vector From directly onto To via R ~ (1 + a·b) - (a x b)_B. Safely handles antiparallel 180-degree flips without singularities.",
      note: "Powers zero-trig Robot Arm IK, drone tilt alignment, and gimbal aiming.",
      code: "R_Align : constant Rotor := From_To (Current_Forward, Desired_Forward);",
      demo: "arm_ik"
    },
    {
      pkg: "Rotors",
      name: "From_Angular_Step",
      sig: "function From_Angular_Step (Omega : Point; Rate_Hz : Sample_Rate_Hz) return Rotor;",
      desc: "Integrates a body-frame angular velocity vector Omega (rad/s in 16.16 Coord) over one discrete tick at Rate_Hz via dR = Renormalize (1 - (dt/2) * Omega_B).",
      note: "Stable across 1,000+ steps with |Norm_Sq - 1| < 1e-4.",
      code: "Att := Renormalize (Att * From_Angular_Step (Gyro_RadS, Rate_Hz => 256));",
      demo: "drone"
    },
    {
      pkg: "Rotors",
      name: "Apply (Vec3 / Point) & Basis_X / Basis_Y / Basis_Z",
      sig: "function Apply (R : Rotor; P : Point) return Point;  function Basis_Y (R : Rotor) return Vec3;",
      desc: "Fast PGA bivector sandwich product R * v * ~R rotating 3D vectors or points in 17 ns/op (-O3). Basis_X/Y/Z extract the rotated body axes directly in world coordinates.",
      note: "Apply (Rev (Att), World_Vec) converts world vectors into body frame.",
      code: "Up_World   : constant Vec3  := Basis_Y (Drone_Att);\nAir_Body   : constant Point := Apply (Rev (Drone_Att), Air_World);",
      demo: "drone"
    },
    {
      pkg: "Rotors",
      name: "Error / Axis_Error / Clamp_Slope / Nlerp",
      sig: "function Axis_Error (Current, Target : Rotor) return Point;  function Clamp_Slope (R : Rotor; Max_Tan_Half : Unit) return Rotor;",
      desc: "Shortest-arc attitude error (S >= 0 prevents 360° unwinding), body-frame radian error vector for PID control, rational cone-angle clamping (zero acos), and smooth shortest-arc Nlerp.",
      note: "Clamp_Slope enforces joint cone limits in pure rational arithmetic.",
      code: "Err_Rad : constant Point := Axis_Error (Est_Att, Des_Att);\nMid_R   : constant Rotor := Nlerp (Start_Att, Goal_Att, 0.5);",
      demo: "arm_ik"
    },

    /* ================= SPARKPGA.Motors ================= */
    {
      pkg: "Motors",
      name: "Translation / Rotation / From_Pose",
      sig: "function From_Pose (Position : Point; Attitude : Rotor) return Motor;",
      desc: "Construct compact 32-byte 3D PGA Motors (M = R + eps*T) encoding full 6-DOF rigid-body translation and orientation in a single algebraic object.",
      note: "Half the size of a 4x4 float matrix with zero drift or shear.",
      code: "Cam_Pose : constant Motor := From_Pose ((0.0, 2.5, 8.0), Cam_Att);",
      demo: "physics"
    },
    {
      pkg: "Motors",
      name: "Motor \"*\" / Rev / Relative / Renormalize / Blend",
      sig: "function \"*\" (L, R : Motor) return Motor;  function Rev (M : Motor) return Motor;  function Blend (A, B : Motor; T : Unit) return Motor;",
      desc: "Chain kinematic links or camera-relative transforms via L * R (53 ns/op), invert ANY rigid pose exactly via sign-flip Rev (M), compute relative frame transforms, or blend poses smoothly.",
      note: "Relative (A, B) = ~A * B transforms frame A directly into frame B.",
      code: "World_Tip : constant Motor := Base_Pose * Link1 * Link2;\nView_Obj  : constant Motor := Relative (Camera_Pose, Object_Pose);",
      demo: "physics"
    },
    {
      pkg: "Motors",
      name: "Extract_Translation / Extract_Rotation / Apply (Point, Vec3, Plane, Ray)",
      sig: "function Apply (M : Motor; P : Point) return Point;  function Apply (M : Motor; Pl : Plane) return Plane;",
      desc: "Extract world position (-2 * bivector(T * ~R)) or rotor, and apply one unified Motor sandwich M * X * ~M to transform Points, directions, Planes, and Rays consistently.",
      note: "Transforming a plane with Apply (M, Pl) needs no inverse-transpose matrix!",
      code: "P_W  : constant Point := Apply (Body_Pose, Corner_Local);\nPl_W : constant Plane := Apply (Body_Pose, Face_Plane_Local);",
      demo: "physics"
    },

    /* ================= SPARKPGA.Estimators ================= */
    {
      pkg: "Estimators",
      name: "Create / Update_IMU",
      sig: "procedure Update_IMU (Filter : in out Attitude_Filter; Gyro_Raw, Accel_Raw : Raw_Sample; Rate_Hz : Sample_Rate_Hz := 256);",
      desc: "Fuses raw 16-bit signed SPI/I2C gyro and accelerometer ADC counts directly on Spin(3). Integrates gyro rates, gates accel gravity by exact quadrance to reject shocks, and learns steady gyro bias.",
      note: "215 ns/op (-O3) — 17,000x faster than a 256 Hz flight loop! Configurable LSB scales for MPU-6000 / ICM-42688 / BMI088.",
      code: "F : Attitude_Filter := Estimators.Create (Default_IMU_Config);\nEstimators.Update_IMU (F, Gyro_Raw, Accel_Raw, Rate_Hz => 256);",
      demo: "drone"
    },
    {
      pkg: "Estimators",
      name: "Update_Heading & Accessors (Attitude, Gyro_Bias, Body_Rates, Gravity_Trusted)",
      sig: "procedure Update_Heading (Filter : in out Attitude_Filter; Mag_Body : Vec3; Ref_North : Vec3 := Axis_X; Mag_Shift : Gain_Shift := 5);",
      desc: "Projects magnetometer/heading measurements orthogonal to World_Up so magnetic dip never perturbs roll or pitch, then applies a smooth world-frame yaw correction rotor.",
      note: "Check Gravity_Trusted (F) to see if the quadrance gate accepted the last accel sample.",
      code: "Estimators.Update_Heading (F, Mag_Body => Mag_Vec, Ref_North => Axis_X);\nEst_R := Estimators.Attitude (F);",
      demo: "drone"
    },

    /* ================= SPARKPGA.Tracking ================= */
    {
      pkg: "Tracking",
      name: "Create / Reset / Predict / Update (Tracker_3D)",
      sig: "procedure Update (T : in out Tracker_3D; Measured_Pos : Point; Rate_Hz : Sample_Rate_Hz);",
      desc: "Fixed-point 3D Alpha-Beta-Gamma (g-h-k) kinematic state estimator tracking position, velocity, and acceleration in O(1) time (68 ns/op). Built-in Max_Gate_Q quadrance gate automatically rejects outlier glitches.",
      note: "Call Predict (T, Rate_Hz) to coast cleanly across dropped sensor frames.",
      code: "T : Tracker_3D := Tracking.Create ((Alpha => 0.34375, Beta => 0.078125, Gamma => 0.0, Max_Gate_Q => 16.0));\nTracking.Update (T, Radar_Pt, Rate_Hz => 50);",
      demo: "tracker"
    },
    {
      pkg: "Tracking",
      name: "Predict_Position / Line_Of_Sight / Closing_Speed / Aim_Rotor",
      sig: "function Predict_Position (T : Tracker_3D; Lead_Ticks : Natural; Rate_Hz : Sample_Rate_Hz) return Point;  function Aim_Rotor (Chaser_Pos : Point; Forward_Axis : Vec3; Target_Pos : Point) return Rotor;",
      desc: "Extrapolate target trajectory p + v*dt + 0.5*a*dt^2, compute unit line-of-sight and closing speed, and generate an instantaneous zero-trig Spin(3) gimbal/vehicle pointing rotor.",
      note: "Zero atan2, zero Euler yaw/pitch gimbal lock straight overhead.",
      code: "Future : constant Point := Tracking.Predict_Position (T, Lead_Ticks => 25, Rate_Hz => 50);\nGimbal := Tracking.Aim_Rotor (Turret_Pos, Axis_Z, Future);",
      demo: "tracker"
    },
    {
      pkg: "Tracking",
      name: "Solve_Intercept",
      sig: "procedure Solve_Intercept (Chaser_Pos : Point; Chaser_Speed : Coord; Target_Pos, Target_Vel : Point; Rate_Hz : Sample_Rate_Hz; Aim_Point : out Point; TTI_Ticks : out Natural; Solvable : out Boolean);",
      desc: "Solves the exact 3D moving-target quadratic quadrance equation ||(Pt - Pc) + Vt*t||^2 = (Speed*t)^2 for the smallest positive time-to-intercept and world lead Aim_Point. Reports Solvable = False when target is unreachable.",
      note: "Uses a single integer Int_Sqrt on the reduced discriminant — zero trig, zero FPU.",
      code: "Tracking.Solve_Intercept (Origin, 30.0, T.Pos, T.Vel, 50, Aim, TTI, Ok);",
      demo: "tracker"
    },

    /* ================= SPARKPGA.Control ================= */
    {
      pkg: "Control",
      name: "Is_Inside_Geofence / Clamp_To_Geofence",
      sig: "procedure Clamp_To_Geofence (Goal : Point; Fences : Plane_Array; Clamped : out Point; Was_Clamped : out Boolean; Passes : Positive := 2);",
      desc: "Tests or projects any 3D waypoint cleanly onto the interior/boundary of a convex set of inward-pointing PGA planes using exact 64-bit Eval (P ^ X >= 0). Multi-pass handles box/polytope corners.",
      note: "Ideal safety cage wrapping pilot, autonomous planner, or LLM waypoints.",
      code: "Control.Clamp_To_Geofence (Raw_Goal, Arena_Planes, Safe_Goal, Was_Clamped);",
      demo: "drone"
    },
    {
      pkg: "Control",
      name: "Tilt_For_Accel",
      sig: "function Tilt_For_Accel (Accel_Cmd : Point; Thrust_Axis : Vec3 := Axis_Y; Yaw_Heading : Rotor := Identity) return Rotor;",
      desc: "Converts any desired 3D world thrust/acceleration vector into a shortest-arc Spin(3) attitude rotor (composed with optional yaw heading) without Euler angles.",
      note: "Drop-in bridge between an outer-loop position controller and Step_Attitude_PID.",
      code: "Des_Att := Control.Tilt_For_Accel ((Ax_Des, Ay_Des + 9.81, Az_Des));",
      demo: "drone"
    },
    {
      pkg: "Control",
      name: "Create / Reset / Step_Attitude_PID",
      sig: "procedure Step_Attitude_PID (Ctrl : in out Attitude_Controller; Current, Desired : Rotor; Body_Rates : Point; Rate_Hz : Sample_Rate_Hz; Command : out Torque_Command);",
      desc: "Gimbal-lock-free Spin(3) geometric attitude PID controller computing body-frame Roll/Yaw/Pitch torque commands with anti-windup integral clamping and output saturation.",
      note: "Recovers cleanly from 175° inverted drops and rejects steady wind torque.",
      code: "Control.Step_Attitude_PID (Ctrl, Est_Att, Des_Att, Body_Rates, 256, Cmd);",
      demo: "drone"
    },
    {
      pkg: "Control",
      name: "Mix_X_Quad / To_DShot",
      sig: "function Mix_X_Quad (Collective : Throttle_Unit; Roll_Cmd, Pitch_Cmd, Yaw_Cmd : Unit) return Quad_Throttle;  function To_DShot (Q : Quad_Throttle) return Quad_DShot;",
      desc: "Orthogonal right-handed X-quadcopter motor mixer (+X nose, +Y up, +Z right) outputting clamped normalized [0.0..1.0] throttles and integer DShot (48..2047) digital ESC commands.",
      note: "PID + Mix + DShot combined runs in 89 ns/op (-O3, zero FPU).",
      code: "DS := Control.To_DShot (Control.Mix_X_Quad (0.45, Roll_U, Pitch_U, Yaw_U));",
      demo: "drone"
    },

    /* ================= SPARKPGA.Sensor_Fusion ================= */
    {
      pkg: "Sensor_Fusion",
      name: "Sensor_Ray_To_World / Closest_Point_On_Ray",
      sig: "function Sensor_Ray_To_World (Sensor_Pose : Motor; Local_Bearing : Vec3) return Ray;  function Closest_Point_On_Ray (Pt : Point; R : Ray) return Point;",
      desc: "Transform a camera pixel ray, acoustic DoA, or RF AoA bearing into world space using the sensor's 32-byte PGA Motor, and project 3D points orthogonally onto forward bearing rays.",
      note: "Zero matrix inversion — composes seamlessly with moving drone/gimbal sensors.",
      code: "World_Ray := Sensor_Fusion.Sensor_Ray_To_World (Cam_Pose, Local_Dir);",
      demo: "sensor_fusion"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Triangulate_Rays",
      sig: "procedure Triangulate_Rays (R1, R2 : Ray; Position : out Point; Miss_Q : out Quadrance; Valid : out Boolean; Min_Spread : Spread := 0.00390625);",
      desc: "Exact zero-trig 3D triangulation of two skew bearing rays in front of both sensors. Returns the minimal-distance midpoint plus exact Miss_Q quadrance so callers can reject ghost crossings and near-parallel rays.",
      note: "Benchmarked at 77 ns/op (-O3, zero FPU).",
      code: "Sensor_Fusion.Triangulate_Rays (Ray_West, Ray_East, Fix_Pos, Miss_Q, Ok);",
      demo: "sensor_fusion"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Trilaterate_3_Anchors",
      sig: "procedure Trilaterate_3_Anchors (A1, A2, A3 : Point; R1, R2, R3 : Coord; Above_Side : Vec3; Position : out Point; Residual_Q : out Quadrance; Valid : out Boolean);",
      desc: "Exact zero-trig 3-anchor range trilateration for UWB (DW3000 / Crazyflie Loco), acoustic TDOA, or radar range fixes. Selects the hemisphere along Above_Side and reports max squared residual Residual_Q.",
      note: "Uses a single integer Int_Sqrt for elevation above the anchor plane.",
      code: "Sensor_Fusion.Trilaterate_3_Anchors (A1, A2, A3, R1, R2, R3, Axis_Y, Fix, Res_Q, Ok);",
      demo: "sensor_fusion"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Protected_Zone / Make_Box_Zone / Add_Plane / Is_Inside_Zone",
      sig: "function Make_Box_Zone (Min_Pt, Max_Pt : Point) return Protected_Zone;  function Is_Inside_Zone (Z : Protected_Zone; Pt : Point) return Boolean;",
      desc: "Define convex 3D protected keep-out airspace volumes (up to 12 inward-pointing PGA planes: boxes, corridors, hexagonal domes, frustums) and test containment with exact 64-bit Plane.Eval (P ^ X >= 0).",
      note: "Zero floating-point boundary ambiguity or NaN failure modes.",
      code: "Zone : Protected_Zone := Sensor_Fusion.Make_Box_Zone ((-4.0, 0.0, -4.0), (4.0, 6.0, 4.0));\nInside : constant Boolean := Sensor_Fusion.Is_Inside_Zone (Zone, Drone_Pos);",
      demo: "sensor_fusion"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Evaluate_Zone_Threat",
      sig: "procedure Evaluate_Zone_Threat (Z : Protected_Zone; Trk : Tracker_3D; Horizon_Ticks : Positive; Rate_Hz : Sample_Rate_Hz; Alert : out Zone_Alert);",
      desc: "Combines 3D ABG trajectory prediction with exact 64-bit PGA Cyrus-Beck convex plane clipping: returns Alert_Intrusion if inside, Alert_Predicted_Breach with exact 3D Entry_Point and Ticks_To_Breach if heading into Z, or Alert_Clear.",
      note: "Benchmarked at 162 ns/op (-O3) for a full 6-plane keep-out box.",
      code: "Sensor_Fusion.Evaluate_Zone_Threat (Keep_Out, Trk, Horizon_Ticks => 25, Rate_Hz => 20, Alert => A);",
      demo: "sensor_fusion"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Check_Ray_Safety",
      sig: "procedure Check_Ray_Safety (Z : Protected_Zone; Beam : Ray; Max_Range : Nonneg_Coord; Result : out Beam_Safety_Result);",
      desc: "Exact 64-bit PGA ray-vs-Protected_Zone laser and beam safety interlock. Clips the beam segment against every inward plane of Z and returns Intersects => True plus exact Entry_Dist, Exit_Dist, and Entry_Point if the beam touches or originates inside the keep-out volume.",
      note: "100% SPARK Silver proved, 137 ns/op (-O3, ~7.3M interlock checks/sec).",
      code: "Sensor_Fusion.Check_Ray_Safety (Human_Box, Laser_Ray, Max_Range => 8.0, Result => Safety);\nif Safety.Intersects then\n   Hold_Fire;\nend if;",
      demo: "mosquito_zapper"
    },
    {
      pkg: "Sensor_Fusion",
      name: "Multi_Tracker (Create / Begin_Frame / Ingest_Position / Ingest_Bearing / Ingest_Bearing_Pair / End_Frame)",
      sig: "procedure Ingest_Bearing_Pair (M : in out Multi_Tracker; R1, R2 : Ray; Max_Miss_Q : Quadrance; Rate_Hz : Sample_Rate_Hz; Assigned_Slot : out Track_Slot_Count; Triangulated : out Boolean);",
      desc: "Zero-heap 16-slot multi-target tracker fusing heterogeneous 3D radar/UWB fixes and bearing-only optical/RF/acoustic rays (gated via exact Quadrance and Wildberger Spread). Manages Tentative/Confirmed/Coasting lifecycles and ranks Protected_Zone threats every frame.",
      note: "Outputs live Confirmed_Count, Breach_Warning_Count, Intrusion_Count & Highest_Threat_Slot.",
      code: "Sensor_Fusion.Begin_Frame (MT, 20);\nSensor_Fusion.Ingest_Position (MT, Radar_Pt, 20, Slot);\nSensor_Fusion.Ingest_Bearing_Pair (MT, R1, R2, 0.5, 20, Slot, Ok);\nSensor_Fusion.End_Frame (MT, Keep_Out, 25, 20);",
      demo: "sensor_fusion"
    },

    /* ================= SPARKPGA.Kinematics ================= */
    {
      pkg: "Kinematics",
      name: "Arm_Chain (Ball_Link / Revolute_Link / Prismatic_Link / Create / Forward_Kinematics / End_Effector_Pose)",
      sig: "function Revolute_Link (Length : Nonneg_Coord; Axis : Vec3; Max_Tan_Half : Nonneg_Slope := 2.0) return Link_Spec;  function Prismatic_Link (Axis : Vec3; Min_Slide, Max_Slide : Coord; Base_Offset : Point := Origin) return Link_Spec;",
      desc: "Zero-heap serial kinematic chain (1..8 links) supporting 3-DOF spherical ball joints, 1-DOF revolute hinges, and 1-DOF prismatic linear slides (CNC gantries & quills). Forward_Kinematics composes exact 32-byte PGA Motors for every joint frame.",
      note: "Mix joint kinds freely to model 5-axis CNC mills, 6-DOF welding arms, SCARA, or gimbals.",
      code: "CNC := Kinematics.Create (Motors.Identity, 5,\n  [1 => Prismatic_Link (Axis_X, -200.0, 200.0), 2 => Prismatic_Link (Axis_Y, -200.0, 200.0),\n   3 => Prismatic_Link (Axis_Z, -150.0, 150.0), 4 => Revolute_Link_Offset (Origin, Axis_Y, 3.99),\n   5 => Revolute_Link_Offset (Origin, Axis_X, 1.5), others => Ball_Link (0.0)]);",
      demo: "ball_catcher"
    },
    {
      pkg: "Kinematics",
      name: "Project_Twist / Orientation_Error_Spread",
      sig: "function Project_Twist (R : Rotor; Axis : Vec3) return Rotor;  function Orientation_Error_Spread (Current, Target : Rotor) return Spread;",
      desc: "Exact zero-trig Geometric Algebra Swing-Twist projection extracting the pure 1-DOF rotation about any unit hinge Axis, plus Wildberger Rational Trigonometry sin^2(err/2) orientation convergence metric.",
      note: "Zero acos, zero atan2, zero gimbal lock.",
      code: "Hinge_R := Kinematics.Project_Twist (Raw_Rotor, Axis_Y);\nOri_Err := Kinematics.Orientation_Error_Spread (End_Effector_Pose (Arm).R, Goal_Rot);",
      demo: "arm_ik"
    },
    {
      pkg: "Kinematics",
      name: "Solve_CCD_IK / Solve_CCD_IK_Pose",
      sig: "procedure Solve_CCD_IK (Chain : in out Arm_Chain; Target : Point; Iterations : IK_Iterations := 6; Damping : Gain_Unit := 0.625);  procedure Solve_CCD_IK_Pose (Chain : in out Arm_Chain; Target_Pose : Motor; Iterations : IK_Iterations := 10; Damping : Gain_Unit := 0.625; Orientation_Weight : Gain_Unit := 0.5);",
      desc: "Zero-trig Cyclic Coordinate Descent IK for 3D position targeting (Solve_CCD_IK) or full 6-DOF position + desired tool/wrist orientation (Solve_CCD_IK_Pose). Respects every joint's Ball/Revolute/Prismatic axis and mechanical travel stops.",
      note: "Benchmarked at 557 ns/op (4-link position IK) and 918 ns/op (6-DOF all-revolute welding arm pose IK).",
      code: "Seam_Pose := Motors.From_Pose (Seam_Point, Torch_Rotor);\nKinematics.Solve_CCD_IK_Pose (Welder, Seam_Pose, Iterations => 16, Damping => 0.75, Orientation_Weight => 0.0);",
      demo: "ball_catcher"
    }
  ];

  const BENCHMARKS = [
    { name: "Plane.Eval (64-bit exact)", ns: 11, ops: "~90M ops/sec", note: "Exact 2^-44 PGA outer product P ^ X" },
    { name: "Vec_Spread (RationalTrig)", ns: 17, ops: "~58M ops/sec", note: "Exact sin^2(theta), zero trig/sqrt" },
    { name: "Rotor.Apply (Point)",       ns: 18, ops: "~55M ops/sec", note: "Full 3D sandwich rotation R * P * ~R" },
    { name: "Rotor * Rotor + Renorm",    ns: 33, ops: "~30M ops/sec", note: "Composition + zero-sqrt Newton step" },
    { name: "Motor * Motor",             ns: 51, ops: "~19M ops/sec", note: "Full 32-byte 6-DOF pose composition" },
    { name: "Tracking.Update (3D ABG)",  ns: 72, ops: "~14M ops/sec", note: "3D predict + quadrance gate + update" },
    { name: "Sensor_Fusion.Triangulate", ns: 80, ops: "~12M ops/sec", note: "Exact 3D skew-ray triangulation + miss Q" },
    { name: "Control.PID + X-Quad Mix",  ns: 94, ops: "~10M ops/sec", note: "Spin(3) PID + 4-motor DShot mixer" },
    { name: "Sensor_Fusion.Ray_Safety",  ns: 134, ops: "~7.4M ops/sec", note: "6-plane 64-bit laser safety interlock" },
    { name: "Sensor_Fusion.Zone_Threat", ns: 176, ops: "~5.6M ops/sec", note: "6-plane exact 64-bit predictive breach test" },
    { name: "Estimators.Update_IMU",     ns: 245, ops: "~4.0M ops/sec", note: "6-DOF Spin(3) fusion + bias observer" },
    { name: "Kinematics.CCD_IK (4-lnk)", ns: 557, ops: "~1.79M ops/sec", note: "4-link zero-trig rotor IK + cone limits" },
    { name: "Kinematics.6DOF_Weld_IK",   ns: 918, ops: "~1.09M ops/sec", note: "6-DOF revolute arm position + wrist pose" }
  ];

  /* ---- State ---- */
  let activeDemo = "slicer";
  let activePkg = "all";
  let searchQuery = "";
  let animated = true;

  const $ = (id) => document.getElementById(id);

  function mediaSrc(demoId, forceAnimated) {
    const useAnim = forceAnimated !== undefined ? forceAnimated : animated;
    return `media/${demoId}.${useAnim ? "webp" : "png"}`;
  }

  /* ---- Demo Showcase ---- */
  function renderShowcase(demoId) {
    const d = DEMOS[demoId] || DEMOS.slicer;
    activeDemo = d.id;

    document.querySelectorAll(".demo-tab").forEach((btn) => {
      const isAct = btn.dataset.demo === d.id;
      btn.classList.toggle("active", isAct);
      btn.setAttribute("aria-selected", String(isAct));
    });

    $("showcaseImg").src = mediaSrc(d.id);
    $("showcaseImg").alt = `Zero-FPU Ada PGA ${d.title} demo`;
    $("showcaseBadge").textContent = animated
      ? "LIVE ANIMATED CAPTURE · ZERO-FPU ADA"
      : "STILL KEYFRAME · ZERO-FPU ADA";
    $("showcasePkg").textContent = d.pkg;
    $("showcaseTitle").textContent = d.title;
    $("showcaseDesc").textContent = d.desc;
    $("showcaseCalls").innerHTML = d.calls
      .map((c) => `<span class="call-chip">${escapeHtml(c)}</span>`)
      .join("");
    $("showcaseCode").querySelector("code").textContent = d.code;
    $("filterByDemoBtn").textContent = `Filter API Table to ${d.filterPkg}`;
  }

  /* ---- Interactive API Table ---- */
  function renderApiTable() {
    const q = searchQuery.trim().toLowerCase();
    const rows = API_CATALOG.filter((item) => {
      if (activePkg !== "all" && item.pkg !== activePkg) return false;
      if (!q) return true;
      const hay = `${item.pkg} ${item.name} ${item.sig} ${item.desc} ${item.note} ${item.code}`.toLowerCase();
      return hay.includes(q);
    });

    $("apiCount").textContent = `Showing ${rows.length} of ${API_CATALOG.length} API groups`;
    $("apiEmpty").hidden = rows.length > 0;

    const tbody = $("apiTableBody");
    tbody.innerHTML = rows
      .map((item, idx) => {
        const d = DEMOS[item.demo];
        return `
          <tr>
            <td>
              <span class="pkg-tag pkg-${item.pkg}">${item.pkg === "SPARKPGA" ? "SPARKPGA" : "SPARKPGA." + item.pkg}</span>
              <div class="api-name">${escapeHtml(item.name)}</div>
              <div class="api-sig">${escapeHtml(item.sig)}</div>
            </td>
            <td>
              <p class="api-desc">${escapeHtml(item.desc)}</p>
              <p class="api-note">${escapeHtml(item.note)}</p>
              <details class="snippet-details">
                <summary>Show Ada 2022 usage</summary>
                <pre><code>${escapeHtml(item.code)}</code></pre>
              </details>
            </td>
            <td>
              <button class="demo-thumb-btn" type="button" data-open-api="${API_CATALOG.indexOf(item)}" aria-label="Open live ${escapeHtml(d.label)} demo for ${escapeHtml(item.name)}">
                <img src="media/${d.id}.png" alt="${escapeHtml(d.label)} capture" loading="lazy" width="320" height="190">
                <div class="demo-thumb-cap">
                  <span>${escapeHtml(d.label)}</span>
                  <span>Play &#9654;</span>
                </div>
              </button>
            </td>
          </tr>`;
      })
      .join("");
  }

  /* ---- Benchmarks ---- */
  function renderBenchmarks() {
    const maxNs = Math.max(...BENCHMARKS.map((b) => b.ns));
    $("benchGrid").innerHTML = BENCHMARKS.map((b) => {
      const pct = Math.max(8, Math.round((b.ns / maxNs) * 100));
      return `
        <div class="bench-card">
          <div class="bench-head">
            <span class="bench-name">${escapeHtml(b.name)}</span>
            <span class="bench-ns">${b.ns} ns/op</span>
          </div>
          <div class="bench-bar-track">
            <div class="bench-bar-fill" style="width:${pct}%"></div>
          </div>
          <div class="bench-meta"><strong>${escapeHtml(b.ops)}</strong> &middot; ${escapeHtml(b.note)}</div>
        </div>`;
    }).join("");
  }

  /* ---- Lightbox Modal ---- */
  function openModal(apiIndex) {
    const item = API_CATALOG[apiIndex];
    if (!item) return;
    const d = DEMOS[item.demo];
    $("modalPkg").textContent = `${item.pkg === "SPARKPGA" ? "SPARKPGA" : "SPARKPGA." + item.pkg} · Demo: ${d.title}`;
    $("modalTitle").textContent = item.name;
    $("modalImg").src = mediaSrc(d.id, true);
    $("modalImg").alt = `Animated zero-FPU Ada capture of ${d.title}`;
    $("modalDesc").textContent = `${item.desc} ${item.note}`;
    $("modalCode").querySelector("code").textContent = item.code;
    $("demoModal").hidden = false;
    document.body.style.overflow = "hidden";
  }

  function closeModal() {
    $("demoModal").hidden = true;
    document.body.style.overflow = "";
  }

  /* ---- Utilities ---- */
  function escapeHtml(str) {
    return String(str)
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function wireEvents() {
    // Demo tabs
    document.querySelectorAll(".demo-tab").forEach((btn) => {
      btn.addEventListener("click", () => renderShowcase(btn.dataset.demo));
    });

    // Motion play/pause
    $("motionToggle").addEventListener("click", () => {
      animated = !animated;
      $("motionToggle").textContent = animated ? "Pause Animation" : "Play Animation";
      $("motionToggle").setAttribute("aria-pressed", String(animated));
      renderShowcase(activeDemo);
    });

    // Filter API table from active demo
    $("filterByDemoBtn").addEventListener("click", () => {
      const targetPkg = DEMOS[activeDemo].filterPkg;
      activePkg = targetPkg;
      document.querySelectorAll(".filter-pill").forEach((p) => {
        p.classList.toggle("active", p.dataset.pkg === targetPkg);
      });
      renderApiTable();
      document.getElementById("api").scrollIntoView({ behavior: "smooth" });
    });

    // Package filters
    $("pkgFilters").addEventListener("click", (e) => {
      const btn = e.target.closest(".filter-pill");
      if (!btn) return;
      activePkg = btn.dataset.pkg;
      document.querySelectorAll(".filter-pill").forEach((p) => {
        p.classList.toggle("active", p === btn);
      });
      renderApiTable();
    });

    // Search input
    $("apiSearch").addEventListener("input", (e) => {
      searchQuery = e.target.value;
      renderApiTable();
    });

    // Delegate demo thumbnail clicks & copy buttons
    document.addEventListener("click", (e) => {
      const thumb = e.target.closest("[data-open-api]");
      if (thumb) {
        openModal(Number(thumb.dataset.openApi));
        return;
      }
      if (e.target.closest("[data-close-modal]")) {
        closeModal();
        return;
      }
      const copyBtn = e.target.closest(".copy-btn");
      if (copyBtn) {
        const el = $(copyBtn.dataset.copyTarget);
        if (el && navigator.clipboard) {
          navigator.clipboard.writeText(el.innerText).then(() => {
            const orig = copyBtn.textContent;
            copyBtn.textContent = "Copied!";
            setTimeout(() => { copyBtn.textContent = orig; }, 1200);
          });
        }
      }
    });

    document.addEventListener("keydown", (e) => {
      if (e.key === "Escape" && !$("demoModal").hidden) closeModal();
    });

    // Light / Dark theme toggle
    $("themeToggle").addEventListener("click", () => {
      const html = document.documentElement;
      const next = html.getAttribute("data-theme") === "dark" ? "light" : "dark";
      html.setAttribute("data-theme", next);
      $("themeToggle").textContent = next === "dark" ? "Light Theme" : "Dark Theme";
    });
  }

  renderShowcase("slicer");
  renderApiTable();
  renderBenchmarks();
  wireEvents();
})();

------------------------------------------------------------------------------
--  SPARKPGA.Rotors — 3D Spin(3) Rotors (Gimbal-Lock-Free Rotations)
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Even subalgebra of R_{3,0,1}: R = S + E23*e23 + E31*e31 + E12*e12.
--  Right-handed rotation by angle theta around unit axis (ax, ay, az):
--    R = cos(theta/2) - sin(theta/2) * (ax*e23 + ay*e31 + az*e12).
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;

package SPARKPGA.Rotors with Pure, SPARK_Mode is

   type Rotor is record
      S, E23, E31, E12 : Unit := 0.0;
   end record;

   Identity : constant Rotor := (S => 1.0, E23 => 0.0, E31 => 0.0, E12 => 0.0);

   ---------------------------------------------------------------------------
   --  Algebraic Operations
   ---------------------------------------------------------------------------

   --  Geometric product of two rotors: L * R (applies R first, then L).
   function "*" (L, R : Rotor) return Rotor;

   --  Reversion (~R): flips bivector signs; exact inverse for unit rotors.
   function Rev (R : Rotor) return Rotor;

   --  Quadrance (squared norm) of rotor: S^2 + E23^2 + E31^2 + E12^2.
   function Norm_Sq (R : Rotor) return Unit;

   --  Zero-sqrt, zero-division Newton renormalization: R <- R * (3 - R*~R) / 2.
   --  Converges quadratically to unit length in 1 step when already near 1.
   function Renormalize (R : Rotor) return Rotor;

   --  Exact integer-sqrt normalization (safe for arbitrary non-zero rotors).
   function Exact_Normalize (R : Rotor) return Rotor;

   ---------------------------------------------------------------------------
   --  Constructors
   ---------------------------------------------------------------------------

   --  Turn-based rotor around unit Axis using pure-integer polynomial sin/cos.
   function From_Axis_Turn (Axis : Vec3; Angle : Turn) return Rotor;

   --  Purely rational Weierstrass rotor with Half_Slope = tan(theta / 2).
   --  Zero trigonometric functions; Axis must be unit-length.
   function From_Axis_Slope (Axis : Vec3; Half_Slope : Unit) return Rotor;

   --  Exact zero-trig GA shortest-arc rotor rotating unit From onto unit To:
   --    R ~ (1 + From . To) - (From x To)_B
   --  Handles antiparallel (180 deg) vectors safely without NaN/singularity.
   function From_To (From, To : Vec3) return Rotor;

   --  Integrate body-frame angular velocity Omega (rad/s in 16.16 Coord) over
   --  one discrete tick at Rate_Hz via exact Spin(3) kinematic step:
   --    dR = Renormalize (1 - (dt / 2) * Omega_B).
   function From_Angular_Step
     (Omega   : Point;
      Rate_Hz : Sample_Rate_Hz) return Rotor;

   ---------------------------------------------------------------------------
   --  Action, Error Extraction, Clamping & Interpolation
   ---------------------------------------------------------------------------

   --  Sandwich product R * V * ~R on a 3D unit/direction vector.
   function Apply (R : Rotor; V : Vec3) return Vec3;

   --  Sandwich product R * P * ~R on a 3D Point around the origin.
   function Apply (R : Rotor; P : Point) return Point;

   --  Shortest-arc relative error rotor from Current to Target: ~Current * Target
   --  with S >= 0 guaranteed (prevents 360-degree unwinding).
   function Error (Current, Target : Rotor) return Rotor;

   --  Extract body-frame attitude error vector (in 16.16 Coord radians, scaled
   --  from 2 * bivector(Error)) suitable for direct geometric PID control.
   --  Positive component means Current needs positive rotation around that axis
   --  to reach Target.
   function Axis_Error (Current, Target : Rotor) return Point;

   --  Clamp rotor rotation angle to at most Max_Tan_Half = tan(theta_max / 2)
   --  using pure Rational Trig comparison (zero acos, zero trig).
   function Clamp_Slope (R : Rotor; Max_Tan_Half : Unit) return Rotor;

   --  Shortest-arc normalized linear interpolation (NLERP) for T in [0.0, 1.0].
   --  Zero trig, zero acos, smooth and unit-length.
   function Nlerp (A, B : Rotor; T : Unit) return Rotor;

   --  Extract rotated world-space basis axes of the body frame.
   function Basis_X (R : Rotor) return Vec3;
   function Basis_Y (R : Rotor) return Vec3;
   function Basis_Z (R : Rotor) return Vec3;

end SPARKPGA.Rotors;

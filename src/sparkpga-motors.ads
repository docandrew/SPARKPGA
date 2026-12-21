------------------------------------------------------------------------------
--  SPARKPGA.Motors — 3D Projective Geometric Algebra (R_{3,0,1}) Motors
--  Unified 32-Byte Rigid-Body Transformations (Rotation + Translation)
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  M = R + eps * T, where eps = -e0123 (eps^2 = 0).
--  * Composing two poses is one motor product (L * R).
--  * Inverting any rigid pose is simply reversion Rev (M) (zero matrix invert).
--  * The same Motor transforms Points, Directions, Planes, and Rays cleanly.
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;

package SPARKPGA.Motors with Pure, SPARK_Mode is

   type Trans_Quat is record
      S, E23, E31, E12 : Coord := 0.0;
   end record;

   --  32-byte compact rigid-body Motor (4 x Unit + 4 x Coord).
   type Motor is record
      R : Rotor      := SPARKPGA.Rotors.Identity;
      T : Trans_Quat := (others => 0.0);
   end record;

   Identity : constant Motor :=
     (R => (S => 1.0, E23 => 0.0, E31 => 0.0, E12 => 0.0),
      T => (S => 0.0, E23 => 0.0, E31 => 0.0, E12 => 0.0));

   ---------------------------------------------------------------------------
   --  Constructors
   ---------------------------------------------------------------------------

   function Translation (DX, DY, DZ : Coord) return Motor;
   function Translation (Offset : Point)     return Motor;
   function Rotation    (R : Rotor)          return Motor;

   --  Construct a rigid body pose at world Position with orientation Attitude
   --  (equivalent to Translation (Position) * Rotation (Attitude)).
   function From_Pose (Position : Point; Attitude : Rotor) return Motor;

   ---------------------------------------------------------------------------
   --  Algebraic Operations
   ---------------------------------------------------------------------------

   --  Compose two rigid motions: L * R (applies R first, then L).
   function "*" (L, R : Motor) return Motor;

   --  Motor reversion (~M): exact inverse of any unit rigid motion!
   function Rev (M : Motor) return Motor;

   --  Relative rigid transform taking frame From_Pose to frame To_Pose:
   --    ~From_Pose * To_Pose.
   function Relative (From_Pose, To_Pose : Motor) return Motor;

   --  Zero-sqrt Newton renormalization of the rotor/motor pair.
   function Renormalize (M : Motor) return Motor;

   --  Smooth rigid-body pose blend for T in [0.0, 1.0] (NLERP + linear pos).
   function Blend (A, B : Motor; T : Unit) return Motor;

   ---------------------------------------------------------------------------
   --  Extraction & Sandwich Actions (M * X * ~M)
   ---------------------------------------------------------------------------

   function Extract_Translation (M : Motor) return Point;
   function Extract_Rotation    (M : Motor) return Rotor is (M.R);

   function Apply (M : Motor; P  : Point) return Point;
   function Apply (M : Motor; V  : Vec3)  return Vec3;
   function Apply (M : Motor; Pl : Plane) return Plane;
   function Apply (M : Motor; R  : Ray)   return Ray;

end SPARKPGA.Motors;

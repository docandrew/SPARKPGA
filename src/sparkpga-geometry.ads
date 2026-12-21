------------------------------------------------------------------------------
--  SPARKPGA.Geometry — 3D Points, Vectors, Planes, Rays, Wildberger Rational
--  Trigonometry, and Exact 64-Bit PGA Incidence & Meet Operations.
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package SPARKPGA.Geometry with Pure, SPARK_Mode is

   --  Finite 3D Point (PGA dual grade-3 trivector: 1*e123 + x*e032 + y*e013 + z*e021).
   type Point is record
      X, Y, Z : Coord := 0.0;
   end record;

   Origin : constant Point := (X => 0.0, Y => 0.0, Z => 0.0);

   --  3D Direction / Unit Normal (Euclidean 1-vector: a*e1 + b*e2 + c*e3).
   type Vec3 is record
      X, Y, Z : Unit := 0.0;
   end record;

   Axis_X : constant Vec3 := (X => 1.0, Y => 0.0, Z => 0.0);
   Axis_Y : constant Vec3 := (X => 0.0, Y => 1.0, Z => 0.0);
   Axis_Z : constant Vec3 := (X => 0.0, Y => 0.0, Z => 1.0);

   --  3D Plane (PGA grade-1 vector: a*e1 + b*e2 + c*e3 + d*e0), representing:
   --    A*x + B*y + C*z + D = 0, with unit normal (A, B, C).
   type Plane is record
      A, B, C : Unit  := 0.0;
      D       : Coord := 0.0;
   end record;

   type Plane_Array is array (Positive range <>) of Plane;

   --  3D Directed Ray (Origin + unit Direction).
   type Ray is record
      Start : Point := Origin;
      Dir   : Vec3  := Axis_Z;
   end record;

   ---------------------------------------------------------------------------
   --  Point & Vector Algebra (Saturating, Zero-FPU)
   ---------------------------------------------------------------------------

   function "+" (L, R : Point) return Point;
   function "-" (L, R : Point) return Point;
   function "-" (P : Point)    return Point;

   function Scale (P : Point; Factor : Unit)  return Point;
   function Scale (P : Point; Factor : Coord) return Point;
   function Midpoint (A, B : Point) return Point;
   function Lerp (A, B : Point; T : Unit) return Point;

   function "+" (L, R : Vec3) return Vec3;
   function "-" (L, R : Vec3) return Vec3;
   function "-" (V : Vec3)    return Vec3;
   function Scale (V : Vec3; Factor : Unit) return Vec3;

   function Dot (U, V : Vec3) return Unit;
   function Cross (U, V : Vec3) return Vec3;

   --  Exact integer-sqrt normalization (returns Axis_Z if input is zero).
   function Normalize (X, Y, Z : Coord) return Vec3;
   function Normalize (P : Point) return Vec3;
   function Normalize (V : Vec3) return Vec3;

   --  Convert unit direction scaled by Coord length into a Point displacement.
   function Advance (Start : Point; Dir : Vec3; Dist : Coord) return Point;

   ---------------------------------------------------------------------------
   --  Wildberger Rational Trigonometry (Zero sqrt, Zero acos, Zero atan2)
   ---------------------------------------------------------------------------

   --  Exact 64-bit Quadrance (squared Euclidean distance): dx^2 + dy^2 + dz^2.
   function Point_Quadrance (A, B : Point) return Quadrance;

   --  Quadrance of a displacement vector from the origin.
   function Norm_Quadrance (P : Point) return Quadrance;

   --  Euclidean distance (uses single integer sqrt on exact Quadrance).
   function Distance (A, B : Point) return Coord;

   --  Wildberger's Spread: s = ||u x v||^2 / (||u||^2 * ||v||^2) = sin^2(theta).
   function Vec_Spread (U, V : Vec3) return Spread;

   --  Wildberger's Cross: c = (u . v)^2 / (||u||^2 * ||v||^2) = cos^2(theta).
   function Vec_Cross (U, V : Vec3) return Spread;

   ---------------------------------------------------------------------------
   --  Exact 64-Bit PGA Planes, Projections, Closest Point & Meet Operations
   ---------------------------------------------------------------------------

   --  Construct a PGA plane from a point on it and a unit normal vector.
   function Make_Plane (On_Plane : Point; Normal : Vec3) return Plane;

   --  Construct a PGA plane through 3 non-collinear points (right-hand normal).
   function Plane_From_Points (A, B, C : Point) return Plane;

   --  Exact 64-bit PGA outer product P ^ X = (A*x + B*y + C*z + D) at 2^-44.
   --  > 0: front/positive half-space; < 0: back half-space; = 0: on plane.
   function Eval (Pl : Plane; Pt : Point) return Signed_Dist;

   --  Signed perpendicular distance in Coord units (16.16).
   function Signed_Distance (Pl : Plane; Pt : Point) return Coord;

   --  Orthogonal projection of Pt onto plane Pl.
   function Project_Onto_Plane (Pt : Point; Pl : Plane) return Point;

   --  Exact rational PGA Meet of edge A->B with plane given precomputed DA, DB.
   function Meet_Edge_Plane
     (A, B   : Point;
      DA, DB : Signed_Dist) return Point;

   --  Segment-plane intersection test & exact rational hit point.
   procedure Meet_Segment_Plane
     (A, B        : Point;
      Pl          : Plane;
      Hit         : out Point;
      Intersected : out Boolean);

   --  Ray-plane intersection (forward t >= 0 only).
   procedure Meet_Ray_Plane
     (R           : Ray;
      Pl          : Plane;
      Hit         : out Point;
      T_Dist      : out Coord;
      Intersected : out Boolean);

   --  Ray-sphere intersection using exact quadrance discriminant (nearest t >= 0).
   procedure Meet_Ray_Sphere
     (R           : Ray;
      Center      : Point;
      Radius      : Coord;
      Hit         : out Point;
      T_Dist      : out Coord;
      Intersected : out Boolean);

   --  Closest point on line segment A..B to query point Pt (zero sqrt!).
   function Closest_Point_On_Segment (Pt, A, B : Point) return Point;

end SPARKPGA.Geometry;

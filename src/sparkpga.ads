------------------------------------------------------------------------------
--  SPARKPGA — Zero-FPU, Zero-Heap SPARK/Ada 2022 Fixed-Point 3D Projective
--  Geometric Algebra (R_{3,0,1}) & Wildberger Rational Trigonometry Core.
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Design invariants:
--    * Zero floating-point types or FPU/SIMD instructions (-mgeneral-regs-only)
--    * Zero heap allocation, zero libm / Ada.Numerics dependencies
--    * pragma Pure across all library packages (thread- & ISR-safe)
--    * Tight domain subtypes & saturating constructors enable SPARK proof of
--      absence of run-time errors (overflow, range, division-by-zero)
------------------------------------------------------------------------------
pragma Ada_2022;
with Interfaces;

package SPARKPGA with Pure, SPARK_Mode is

   subtype I64 is Interfaces.Integer_64;
   subtype U64 is Interfaces.Unsigned_64;
   subtype U32 is Interfaces.Unsigned_32;
   subtype U16 is Interfaces.Unsigned_16;
   subtype I16 is Interfaces.Integer_16;
   use type Interfaces.Integer_64, Interfaces.Unsigned_64;

   ---------------------------------------------------------------------------
   --  Strong Fixed-Point & Modular Domain Types
   ---------------------------------------------------------------------------

   --  3D spatial coordinate: signed 16.16 fixed-point (32-bit).
   --  Uniform precision (~15.26 um if in metres) across [-32767, +32767].
   type Coord is delta 2.0**(-16) range -32_767.0 .. 32_767.0
     with Small => 2.0**(-16), Size => 32;

   --  Bounded rotor / unit-normal / dimensionless factor: signed 3.28 (32-bit).
   --  28 fractional bits (4 more than IEEE float32) with headroom up to +/-3.99
   --  so 4-term sums of products (Rotor*Rotor, Dot, Eval) never overflow I64!
   type Unit is delta 2.0**(-28) range -3.99 .. 3.99
     with Small => 2.0**(-28), Size => 32;

   --  Wildberger's Spread (sin^2 theta) and Cross (cos^2 theta): strictly [0, 1].
   --  30 fractional bits of precision in 32 bits, zero wasted exponent bits.
   type Spread is delta 2.0**(-30) range 0.0 .. 1.0
     with Small => 2.0**(-30), Size => 32;

   --  Exact 64-bit Quadrance (squared Euclidean distance = dx^2 + dy^2 + dz^2).
   --  Because Coord'Small = 2^-16, Coord * Coord is 100% bit-exact at 2^-32.
   type Quadrance is delta 2.0**(-32) range 0.0 .. 2_147_483_647.0
     with Small => 2.0**(-32), Size => 64;

   --  Exact 64-bit signed plane-point evaluation (Unit * Coord = 2^-44).
   --  Zero rounding error when testing which side of a PGA plane a point lies on.
   type Signed_Dist is delta 2.0**(-44) range -500_000.0 .. 500_000.0
     with Small => 2.0**(-44), Size => 64;

   --  Tau-based angle in full turns: 0 = 0, 16384 = tau/4 (90 deg), 32768 = tau/2.
   --  Modular arithmetic gives branch-free cyclic wrap-around automatically.
   type Turn is mod 2**16;

   Quarter_Turn : constant Turn := 16_384;
   Half_Turn    : constant Turn := 32_768;

   --  Discrete control / estimation sample rate in Hz (e.g. 64, 100, 256, 1000).
   subtype Sample_Rate_Hz is Positive range 1 .. 10_000;

   --  Non-negative spatial / gain domain subtypes
   subtype Nonneg_Coord is Coord range 0.0 .. 32_767.0;
   subtype Gain_Coord   is Coord range 0.0 .. 1_024.0;
   subtype Gain_Unit    is Unit  range 0.0 .. 1.0;

   --  Scale constants for exact 64-bit integer arithmetic
   Coord_Scale       : constant I64 := 2**16;
   Unit_Scale        : constant I64 := 2**28;
   Spread_Scale      : constant I64 := 2**30;
   Quadrance_Scale   : constant I64 := 2**32;
   Signed_Dist_Scale : constant I64 := 2**44;

   Coord_Raw_Limit       : constant I64 := 32_767 * Coord_Scale;
   Unit_Raw_Limit        : constant I64 := 1_071_057_469; --  floor(3.99 * 2^28)
   Quadrance_Raw_Max     : constant I64 := 2_147_483_647 * Quadrance_Scale;
   Signed_Dist_Raw_Limit : constant I64 := 500_000 * Signed_Dist_Scale;

   ---------------------------------------------------------------------------
   --  Tight Domain-Specific Raw Integer Subtypes (For SPARK Overflow Proofs)
   ---------------------------------------------------------------------------

   subtype Raw_Coord       is I64 range -Coord_Raw_Limit       .. Coord_Raw_Limit;
   subtype Raw_Unit        is I64 range -Unit_Raw_Limit        .. Unit_Raw_Limit;
   subtype Raw_Spread      is I64 range 0                      .. Spread_Scale;
   subtype Raw_Quadrance   is I64 range 0                      .. Quadrance_Raw_Max;
   subtype Raw_Signed_Dist is I64 range -Signed_Dist_Raw_Limit .. Signed_Dist_Raw_Limit;
   subtype Sqrt_Result_I64 is I64 range 0                      .. 3_037_000_499;
   subtype Sign_Factor     is I64 range -1                     .. 1;
   subtype Rate_I64        is I64 range 1                      .. 10_000;
   subtype Param_30        is I64 range 0                      .. 2**30;
   subtype Raw_Delta_Coord is I64 range -2 * Coord_Raw_Limit   .. 2 * Coord_Raw_Limit;

   ---------------------------------------------------------------------------
   --  Exact Raw Integer <-> Fixed-Point Helpers (Saturating on Construction)
   ---------------------------------------------------------------------------

   function Raw (V : Coord)       return Raw_Coord
     with Post => (if V >= 0.0 then Raw'Result >= 0)
                  and then (if V in 0.0 .. 1_024.0 then Raw'Result in 0 .. 1_024 * Coord_Scale),
          Inline;
   function Raw (V : Unit)        return Raw_Unit        with Inline;
   function Raw (V : Spread)      return Raw_Spread      with Inline;
   function Raw (V : Quadrance)   return Raw_Quadrance   with Inline;
   function Raw (V : Signed_Dist) return Raw_Signed_Dist with Inline;

   function To_Coord       (V : I64) return Coord       with Inline;
   function To_Unit        (V : I64) return Unit
     with Post => (if V in 0 .. Unit_Scale then To_Unit'Result in 0.0 .. 1.0),
          Inline;
   function To_Spread      (V : I64) return Spread      with Inline;
   function To_Quadrance   (V : I64) return Quadrance   with Inline;
   function To_Signed_Dist (V : I64) return Signed_Dist with Inline;

   --  Convert integer/millidegree angles to tau-based Turn
   function Degrees_To_Turn (Deg : Integer) return Turn with Inline;
   function Millidegrees_To_Turn (Mdeg : Integer) return Turn with Inline;
   function Turn_To_Degrees (A : Turn) return Natural
     with Post => Turn_To_Degrees'Result < 360, Inline;

   --  Clamping utilities
   function Clamp_I64 (V, Lo, Hi : I64) return I64
     with Pre  => Lo <= Hi,
          Post => Clamp_I64'Result in Lo .. Hi,
          Inline;

   function Clamp_Coord (V, Lo, Hi : Coord) return Coord
     with Pre  => Lo <= Hi,
          Post => Clamp_Coord'Result in Lo .. Hi,
          Inline;

   function Clamp_Unit (V, Lo, Hi : Unit) return Unit
     with Pre  => Lo <= Hi,
          Post => Clamp_Unit'Result in Lo .. Hi,
          Inline;

   ---------------------------------------------------------------------------
   --  Pure-Integer Math Primitives (Zero FPU, Zero Lookup Tables)
   ---------------------------------------------------------------------------

   --  Exact 64-bit floor integer square root (binary digit-by-digit).
   --  Zero division, zero FPU, deterministic O(32) iterations.
   function Int_Sqrt (N : U64) return U32;

   --  Signed convenience overload (returns 0 for N <= 0, bounded by 2^31.5).
   function Int_Sqrt_I64 (N : I64) return Sqrt_Result_I64
     with Post => (if N <= 0 then Int_Sqrt_I64'Result = 0);

   --  Pure-integer degree-9 polynomial sine/cosine on tau-turns [0, 65535].
   --  Returns Unit in [-1.0, +1.0] with < 3.6e-6 error, zero FPU, zero LUTs.
   function Sin (A : Turn) return Unit;
   function Cos (A : Turn) return Unit;

   --  Pure-integer octant rational atan2(Y, X) returning tau-based Turn.
   --  Returns 0 for (0, 0). Accuracy < 0.08 deg across all 4 quadrants.
   function Atan2_Turn (Y, X : Coord) return Turn;

   --  Convert exact Quadrance (distance^2 in 32.32) to Coord distance (16.16).
   function Sqrt_Quadrance (Q : Quadrance) return Coord;

end SPARKPGA;

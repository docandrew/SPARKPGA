------------------------------------------------------------------------------
--  SPARKPGA — Core Fixed-Point & Integer Math Primitives
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA with SPARK_Mode is
   use type U16;

   function Clamp_I64 (V, Lo, Hi : I64) return I64 is
   begin
      if V < Lo then
         return Lo;
      elsif V > Hi then
         return Hi;
      else
         return V;
      end if;
   end Clamp_I64;

   function Clamp_Coord (V, Lo, Hi : Coord) return Coord is
   begin
      if V < Lo then
         return Lo;
      elsif V > Hi then
         return Hi;
      else
         return V;
      end if;
   end Clamp_Coord;

   function Clamp_Unit (V, Lo, Hi : Unit) return Unit is
   begin
      if V < Lo then
         return Lo;
      elsif V > Hi then
         return Hi;
      else
         return V;
      end if;
   end Clamp_Unit;

   --  GNAT fixed-point integer-value conversions are isolated in these tiny
   --  saturating leaf functions so all callers receive tight domain subtypes.
   function Raw (V : Coord) return Raw_Coord with SPARK_Mode => Off is
   begin
      return Raw_Coord (I64'Integer_Value (V));
   end Raw;

   function Raw (V : Unit) return Raw_Unit with SPARK_Mode => Off is
   begin
      return Raw_Unit (I64'Integer_Value (V));
   end Raw;

   function Raw (V : Spread) return Raw_Spread with SPARK_Mode => Off is
   begin
      return Raw_Spread (I64'Integer_Value (V));
   end Raw;

   function Raw (V : Quadrance) return Raw_Quadrance with SPARK_Mode => Off is
   begin
      return Raw_Quadrance (I64'Integer_Value (V));
   end Raw;

   function Raw (V : Signed_Dist) return Raw_Signed_Dist with SPARK_Mode => Off is
   begin
      return Raw_Signed_Dist (I64'Integer_Value (V));
   end Raw;

   function To_Coord (V : I64) return Coord with SPARK_Mode => Off is
   begin
      return Coord'Fixed_Value (Clamp_I64 (V, -Coord_Raw_Limit, Coord_Raw_Limit));
   end To_Coord;

   function To_Unit (V : I64) return Unit with SPARK_Mode => Off is
   begin
      return Unit'Fixed_Value (Clamp_I64 (V, -Unit_Raw_Limit, Unit_Raw_Limit));
   end To_Unit;

   function To_Spread (V : I64) return Spread with SPARK_Mode => Off is
   begin
      return Spread'Fixed_Value (Clamp_I64 (V, 0, Spread_Scale));
   end To_Spread;

   function To_Quadrance (V : I64) return Quadrance with SPARK_Mode => Off is
   begin
      return Quadrance'Fixed_Value (Clamp_I64 (V, 0, Quadrance_Raw_Max));
   end To_Quadrance;

   function To_Signed_Dist (V : I64) return Signed_Dist with SPARK_Mode => Off is
   begin
      return Signed_Dist'Fixed_Value
        (Clamp_I64 (V, -Signed_Dist_Raw_Limit, Signed_Dist_Raw_Limit));
   end To_Signed_Dist;

   function Degrees_To_Turn (Deg : Integer) return Turn is
      D : constant I64 := I64 (Deg) mod 360;
      R : constant I64 := (D * 65_536 + 180) / 360;
   begin
      return Turn (R mod 65_536);
   end Degrees_To_Turn;

   function Millidegrees_To_Turn (Mdeg : Integer) return Turn is
      M : constant I64 := I64 (Mdeg) mod 360_000;
      R : constant I64 := (M * 65_536 + 180_000) / 360_000;
   begin
      return Turn (R mod 65_536);
   end Millidegrees_To_Turn;

   function Turn_To_Degrees (A : Turn) return Natural is
      V : constant I64 := (I64 (A) * 360 + 32_768) / 65_536;
   begin
      return Natural (V mod 360);
   end Turn_To_Degrees;

   function Int_Sqrt (N : U64) return U32 is
      X   : U64 := N;
      Res : U64 := 0;
      Bit : U64 := Interfaces.Shift_Left (1, 62);
   begin
      while Bit > X loop
         pragma Loop_Variant (Decreases => Bit);
         Bit := Interfaces.Shift_Right (Bit, 2);
      end loop;

      while Bit /= 0 loop
         pragma Loop_Variant (Decreases => Bit);
         if Bit <= U64'Last - Res and then X >= Res + Bit then
            X   := X - (Res + Bit);
            Res := Interfaces.Shift_Right (Res, 1) + Bit;
         else
            Res := Interfaces.Shift_Right (Res, 1);
         end if;
         Bit := Interfaces.Shift_Right (Bit, 2);
      end loop;

      if Res > U64 (U32'Last) then
         return U32'Last;
      end if;
      return U32 (Res);
   end Int_Sqrt;

   function Int_Sqrt_I64 (N : I64) return Sqrt_Result_I64 is
      R : U32;
   begin
      if N <= 0 then
         return 0;
      end if;
      R := Int_Sqrt (U64 (N));
      if I64 (R) > Sqrt_Result_I64'Last then
         return Sqrt_Result_I64'Last;
      end if;
      return Sqrt_Result_I64 (R);
   end Int_Sqrt_I64;

   function Sin (A : Turn) return Unit is
      Neg : Boolean := False;
      Q   : U16     := U16 (A);
      X   : I64;
      X2  : I64;
      --  Degree-9 odd Taylor polynomial for sin(pi/2 * u) on u in [0, 1] at 2^28:
      --  Max error < 3.6e-6 across the entire circle!
      C1  : constant I64 := 421_657_428; --  (pi/2)          * 2^28
      C3  : constant I64 := 173_399_660; --  (pi/2)^3 / 6    * 2^28
      C5  : constant I64 :=  21_392_326; --  (pi/2)^5 / 120  * 2^28
      C7  : constant I64 :=   1_256_754; --  (pi/2)^7 / 5040 * 2^28
      C9  : constant I64 :=      43_067; --  (pi/2)^9 / 9!   * 2^28
      Res : I64;
   begin
      if Q >= 32_768 then
         Neg := True;
         Q   := Q - 32_768;
      end if;
      if Q > 16_384 then
         Q := 32_768 - Q;
      end if;

      X   := I64 (Q) * 16_384; --  Q in [0..16384] -> u in [0..2^28]
      X2  := (X * X) / Unit_Scale;
      pragma Assert (X in 0 .. Unit_Scale and then X2 in 0 .. Unit_Scale);
      Res := C7 - (X2 * C9) / Unit_Scale;
      pragma Assert (Res in 0 .. C7);
      Res := C5 - (X2 * Res) / Unit_Scale;
      pragma Assert (Res in 0 .. C5);
      Res := C3 - (X2 * Res) / Unit_Scale;
      pragma Assert (Res in 0 .. C3);
      Res := C1 - (X2 * Res) / Unit_Scale;
      pragma Assert (Res in 0 .. C1);
      Res := (X * Res) / Unit_Scale;

      if Res > Unit_Scale then
         Res := Unit_Scale;
      end if;
      if Neg then
         Res := -Res;
      end if;
      return To_Unit (Res);
   end Sin;

   function Cos (A : Turn) return Unit is
   begin
      return Sin (A + Quarter_Turn);
   end Cos;

   function Atan2_Turn (Y, X : Coord) return Turn is
      Yr  : constant Raw_Coord := Raw (Y);
      Xr  : constant Raw_Coord := Raw (X);
      Ay  : constant I64       := abs Yr;
      Ax  : constant I64       := abs Xr;
      R   : I64;
      R2  : I64;
      Oct : I64;
      Ang : I64;
   begin
      if Ax = 0 and then Ay = 0 then
         return 0;
      end if;

      if Ax >= Ay then
         R := (Ay * 65_536) / Ax;
      else
         R := (Ax * 65_536) / Ay;
      end if;

      R2  := (R * R) / 65_536;
      Oct := 3_104 - (R2 * 866) / 65_536;
      Oct := 10_430 - (R2 * Oct) / 65_536;
      Oct := (R * Oct) / 65_536;

      if Ay > Ax then
         Oct := 16_384 - Oct;
      end if;

      if Xr >= 0 then
         if Yr >= 0 then
            Ang := Oct;
         else
            Ang := 65_536 - Oct;
         end if;
      else
         if Yr >= 0 then
            Ang := 32_768 - Oct;
         else
            Ang := 32_768 + Oct;
         end if;
      end if;

      return Turn (Ang mod 65_536);
   end Atan2_Turn;

   function Sqrt_Quadrance (Q : Quadrance) return Coord is
      R : constant Raw_Quadrance := Raw (Q);
   begin
      return To_Coord (Int_Sqrt_I64 (R));
   end Sqrt_Quadrance;

end SPARKPGA;

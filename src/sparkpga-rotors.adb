------------------------------------------------------------------------------
--  SPARKPGA.Rotors — 3D Spin(3) Rotor Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Rotors with SPARK_Mode is

   function "*" (L, R : Rotor) return Rotor is
      Ls : constant I64 := Raw (L.S);
      L1 : constant I64 := Raw (L.E23);
      L2 : constant I64 := Raw (L.E31);
      L3 : constant I64 := Raw (L.E12);
      Rs : constant I64 := Raw (R.S);
      R1 : constant I64 := Raw (R.E23);
      R2 : constant I64 := Raw (R.E31);
      R3 : constant I64 := Raw (R.E12);
   begin
      return
        (S   => To_Unit ((Ls * Rs - L1 * R1 - L2 * R2 - L3 * R3) / Unit_Scale),
         E23 => To_Unit ((Ls * R1 + L1 * Rs - L2 * R3 + L3 * R2) / Unit_Scale),
         E31 => To_Unit ((Ls * R2 + L2 * Rs - L3 * R1 + L1 * R3) / Unit_Scale),
         E12 => To_Unit ((Ls * R3 + L3 * Rs - L1 * R2 + L2 * R1) / Unit_Scale));
   end "*";

   function Rev (R : Rotor) return Rotor is
     (S   => R.S,
      E23 => To_Unit (-Raw (R.E23)),
      E31 => To_Unit (-Raw (R.E31)),
      E12 => To_Unit (-Raw (R.E12)));

   function Norm_Sq (R : Rotor) return Unit is
      S  : constant I64 := Raw (R.S);
      B1 : constant I64 := Raw (R.E23);
      B2 : constant I64 := Raw (R.E31);
      B3 : constant I64 := Raw (R.E12);
   begin
      return To_Unit ((S * S + B1 * B1 + B2 * B2 + B3 * B3) / Unit_Scale);
   end Norm_Sq;

   function Renormalize (R : Rotor) return Rotor is
      N2     : constant I64 := Raw (Norm_Sq (R));
      Factor : constant I64 := (3 * Unit_Scale - N2) / 2;
   begin
      return
        (S   => To_Unit ((Raw (R.S)   * Factor) / Unit_Scale),
         E23 => To_Unit ((Raw (R.E23) * Factor) / Unit_Scale),
         E31 => To_Unit ((Raw (R.E31) * Factor) / Unit_Scale),
         E12 => To_Unit ((Raw (R.E12) * Factor) / Unit_Scale));
   end Renormalize;

   function Exact_Normalize (R : Rotor) return Rotor is
      S20  : constant I64 := Raw (R.S)   / 256;
      B120 : constant I64 := Raw (R.E23) / 256;
      B220 : constant I64 := Raw (R.E31) / 256;
      B320 : constant I64 := Raw (R.E12) / 256;
      Len  : constant I64 :=
        Int_Sqrt_I64 (S20 * S20 + B120 * B120 + B220 * B220 + B320 * B320);
   begin
      if Len = 0 then
         return Identity;
      end if;
      return
        (S   => To_Unit ((S20  * Unit_Scale) / Len),
         E23 => To_Unit ((B120 * Unit_Scale) / Len),
         E31 => To_Unit ((B220 * Unit_Scale) / Len),
         E12 => To_Unit ((B320 * Unit_Scale) / Len));
   end Exact_Normalize;

   function From_Axis_Turn (Axis : Vec3; Angle : Turn) return Rotor is
      Half : constant Turn := Angle / 2;
      C    : constant I64  := Raw (Cos (Half));
      S    : constant I64  := Raw (Sin (Half));
   begin
      return
        (S   => To_Unit (C),
         E23 => To_Unit (-(S * Raw (Axis.X)) / Unit_Scale),
         E31 => To_Unit (-(S * Raw (Axis.Y)) / Unit_Scale),
         E12 => To_Unit (-(S * Raw (Axis.Z)) / Unit_Scale));
   end From_Axis_Turn;

   function From_Axis_Slope (Axis : Vec3; Half_Slope : Unit) return Rotor is
      T20   : constant I64 := Raw (Half_Slope) / 256;
      One20 : constant I64 := 2**20;
      Den20 : constant Sqrt_Result_I64 := Int_Sqrt_I64 (One20 * One20 + T20 * T20);
   begin
      if Den20 = 0 then
         return Identity;
      end if;
      declare
         Cos_H : constant I64 := Clamp_I64 ((One20 * Unit_Scale) / Den20, 0, Unit_Scale);
         Sin_H : constant I64 := Clamp_I64 ((T20   * Unit_Scale) / Den20, -Unit_Scale, Unit_Scale);
      begin
         return
           (S   => To_Unit (Cos_H),
            E23 => To_Unit (-(Sin_H * Raw (Axis.X)) / Unit_Scale),
            E31 => To_Unit (-(Sin_H * Raw (Axis.Y)) / Unit_Scale),
            E12 => To_Unit (-(Sin_H * Raw (Axis.Z)) / Unit_Scale));
      end;
   end From_Axis_Slope;

   function From_To (From, To : Vec3) return Rotor is
      D : constant I64  := Raw (Dot (From, To));
      C : constant Vec3 := Cross (From, To);
   begin
      if D < -Unit_Scale + 4_096 then
         --  Antiparallel edge case: 180-deg flip around any unit axis perp From.
         declare
            Ref  : constant Vec3 :=
              (if abs Raw (From.X) < (Unit_Scale * 3) / 4
               then Axis_X
               else Axis_Y);
            Orth : constant Vec3 := Cross (From, Ref);
            Ox   : constant I64  := Raw (Orth.X) / 256;
            Oy   : constant I64  := Raw (Orth.Y) / 256;
            Oz   : constant I64  := Raw (Orth.Z) / 256;
            Len  : constant I64  := Int_Sqrt_I64 (Ox * Ox + Oy * Oy + Oz * Oz);
         begin
            if Len = 0 then
               return (S => 0.0, E23 => -1.0, E31 => 0.0, E12 => 0.0);
            end if;
            return
              (S   => 0.0,
               E23 => To_Unit (((-Ox) * Unit_Scale) / Len),
               E31 => To_Unit (((-Oy) * Unit_Scale) / Len),
               E12 => To_Unit (((-Oz) * Unit_Scale) / Len));
         end;
      end if;

      declare
         S20  : constant I64 := (Unit_Scale + D) / 256;
         B120 : constant I64 := -Raw (C.X) / 256;
         B220 : constant I64 := -Raw (C.Y) / 256;
         B320 : constant I64 := -Raw (C.Z) / 256;
         Len  : constant I64 :=
           Int_Sqrt_I64 (S20 * S20 + B120 * B120 + B220 * B220 + B320 * B320);
      begin
         if Len = 0 then
            return Identity;
         end if;
         return
           (S   => To_Unit ((S20  * Unit_Scale) / Len),
            E23 => To_Unit ((B120 * Unit_Scale) / Len),
            E31 => To_Unit ((B220 * Unit_Scale) / Len),
            E12 => To_Unit ((B320 * Unit_Scale) / Len));
      end;
   end From_To;

   function From_Angular_Step
     (Omega   : Point;
      Rate_Hz : Sample_Rate_Hz) return Rotor
   is
      --  Convert 16.16 rad/s -> 4.28 half-angle increment:
      --    Raw(Omega) * (2^28 / 2^16) / (2 * Rate_Hz) = Raw(Omega) * 4096 / (2 * Rate_Hz).
      Half_Den : constant I64 := 2 * I64 (Rate_Hz);
      Max_Step : constant I64 := Unit_Scale / 2;
      B1 : constant I64 := Clamp_I64 (((-Raw (Omega.X)) * 4_096) / Half_Den, -Max_Step, Max_Step);
      B2 : constant I64 := Clamp_I64 (((-Raw (Omega.Y)) * 4_096) / Half_Den, -Max_Step, Max_Step);
      B3 : constant I64 := Clamp_I64 (((-Raw (Omega.Z)) * 4_096) / Half_Den, -Max_Step, Max_Step);
   begin
      return Renormalize
        ((S   => 1.0,
          E23 => To_Unit (B1),
          E31 => To_Unit (B2),
          E12 => To_Unit (B3)));
   end From_Angular_Step;

   function Apply (R : Rotor; V : Vec3) return Vec3 is
      Half_Unit : constant I64 := Unit_Scale / 2;
      Max_T     : constant I64 := 2**31;
      S  : constant Raw_Unit := Raw (R.S);
      B1 : constant Raw_Unit := Raw (R.E23);
      B2 : constant Raw_Unit := Raw (R.E31);
      B3 : constant Raw_Unit := Raw (R.E12);
      Vx : constant Raw_Unit := Raw (V.X);
      Vy : constant Raw_Unit := Raw (V.Y);
      Vz : constant Raw_Unit := Raw (V.Z);
      Tx : constant I64 := Clamp_I64 ((Vy * B3 - Vz * B2) / Half_Unit, -Max_T, Max_T);
      Ty : constant I64 := Clamp_I64 ((Vz * B1 - Vx * B3) / Half_Unit, -Max_T, Max_T);
      Tz : constant I64 := Clamp_I64 ((Vx * B2 - Vy * B1) / Half_Unit, -Max_T, Max_T);
      Rx : constant I64 := Vx + (S * Tx + (Ty * B3 - Tz * B2)) / Unit_Scale;
      Ry : constant I64 := Vy + (S * Ty + (Tz * B1 - Tx * B3)) / Unit_Scale;
      Rz : constant I64 := Vz + (S * Tz + (Tx * B2 - Ty * B1)) / Unit_Scale;
   begin
      return (X => To_Unit (Rx), Y => To_Unit (Ry), Z => To_Unit (Rz));
   end Apply;

   function Apply (R : Rotor; P : Point) return Point is
      Half_Unit : constant I64 := Unit_Scale / 2;
      Max_H     : constant I64 := 2**31;
      S  : constant Raw_Unit  := Raw (R.S);
      B1 : constant Raw_Unit  := Raw (R.E23);
      B2 : constant Raw_Unit  := Raw (R.E31);
      B3 : constant Raw_Unit  := Raw (R.E12);
      Vx : constant Raw_Coord := Raw (P.X);
      Vy : constant Raw_Coord := Raw (P.Y);
      Vz : constant Raw_Coord := Raw (P.Z);
      --  Half-t = (v x b) / Unit_Scale keeps every intermediate product < 2^61:
      Hx : constant I64 := Clamp_I64 ((Vy * B3 - Vz * B2) / Unit_Scale, -Max_H, Max_H);
      Hy : constant I64 := Clamp_I64 ((Vz * B1 - Vx * B3) / Unit_Scale, -Max_H, Max_H);
      Hz : constant I64 := Clamp_I64 ((Vx * B2 - Vy * B1) / Unit_Scale, -Max_H, Max_H);
      Rx : constant I64 := Vx + (S * Hx + (Hy * B3 - Hz * B2)) / Half_Unit;
      Ry : constant I64 := Vy + (S * Hy + (Hz * B1 - Hx * B3)) / Half_Unit;
      Rz : constant I64 := Vz + (S * Hz + (Hx * B2 - Hy * B1)) / Half_Unit;
   begin
      return (X => To_Coord (Rx), Y => To_Coord (Ry), Z => To_Coord (Rz));
   end Apply;

   function Error (Current, Target : Rotor) return Rotor is
      E    : constant Rotor := Rev (Current) * Target;
      Sign : constant I64   := (if Raw (E.S) < 0 then -1 else 1);
   begin
      return
        (S   => To_Unit (Sign * Raw (E.S)),
         E23 => To_Unit (Sign * Raw (E.E23)),
         E31 => To_Unit (Sign * Raw (E.E31)),
         E12 => To_Unit (Sign * Raw (E.E12)));
   end Error;

   function Axis_Error (Current, Target : Rotor) return Point is
      --  For R_err = cos(e/2) - sin(e/2)*(ax*e23 + ay*e31 + az*e12),
      --  2 * (-B) ~= e * axis in radians. Shift 4.28 -> 16.16 is / 4096,
      --  so * 2 / 4096 = / 2048.
      E : constant Rotor := Error (Current, Target);
   begin
      return
        (X => To_Coord (-Raw (E.E23) / 2_048),
         Y => To_Coord (-Raw (E.E31) / 2_048),
         Z => To_Coord (-Raw (E.E12) / 2_048));
   end Axis_Error;

   function Clamp_Slope (R : Rotor; Max_Tan_Half : Unit) return Rotor is
      Sign : constant I64 := (if Raw (R.S) < 0 then -1 else 1);
      S20  : constant I64 := (Sign * Raw (R.S))   / 256;
      B120 : constant I64 := (Sign * Raw (R.E23)) / 256;
      B220 : constant I64 := (Sign * Raw (R.E31)) / 256;
      B320 : constant I64 := (Sign * Raw (R.E12)) / 256;
      B_Sq : constant I64 := B120 * B120 + B220 * B220 + B320 * B320;
      T20  : constant I64 := Raw (Max_Tan_Half) / 256;
      Lim  : constant I64 := (S20 * T20) / (2**20);
   begin
      if T20 < 0 then
         return Identity;
      end if;
      if B_Sq <= Lim * Lim or else B_Sq = 0 then
         return
           (S   => To_Unit (Sign * Raw (R.S)),
            E23 => To_Unit (Sign * Raw (R.E23)),
            E31 => To_Unit (Sign * Raw (R.E31)),
            E12 => To_Unit (Sign * Raw (R.E12)));
      end if;

      declare
         One20 : constant I64             := 2**20;
         B_Len : constant Sqrt_Result_I64 := Int_Sqrt_I64 (B_Sq);
         Den20 : constant Sqrt_Result_I64 := Int_Sqrt_I64 (One20 * One20 + T20 * T20);
      begin
         if B_Len = 0 or else Den20 = 0 then
            return Identity;
         end if;
         declare
            New_S  : constant I64 := Clamp_I64 ((One20 * Unit_Scale) / Den20, 0, Unit_Scale);
            New_Bm : constant I64 := Clamp_I64 ((T20   * Unit_Scale) / Den20, 0, Unit_Scale);
         begin
            return
              (S   => To_Unit (New_S),
               E23 => To_Unit ((B120 * New_Bm) / B_Len),
               E31 => To_Unit ((B220 * New_Bm) / B_Len),
               E12 => To_Unit ((B320 * New_Bm) / B_Len));
         end;
      end;
   end Clamp_Slope;

   function Nlerp (A, B : Rotor; T : Unit) return Rotor is
      Tf : constant I64 := Clamp_I64 (Raw (T), 0, Unit_Scale);
      Om : constant I64 := Unit_Scale - Tf;
      --  Choose shortest-arc hemisphere via 4D dot product A . B >= 0:
      Dot4 : constant I64 :=
        (Raw (A.S)   * Raw (B.S)
       + Raw (A.E23) * Raw (B.E23)
       + Raw (A.E31) * Raw (B.E31)
       + Raw (A.E12) * Raw (B.E12)) / Unit_Scale;
      Sign : constant I64 := (if Dot4 < 0 then -1 else 1);
      Blend : constant Rotor :=
        (S   => To_Unit ((Om * Raw (A.S)   + Sign * Tf * Raw (B.S))   / Unit_Scale),
         E23 => To_Unit ((Om * Raw (A.E23) + Sign * Tf * Raw (B.E23)) / Unit_Scale),
         E31 => To_Unit ((Om * Raw (A.E31) + Sign * Tf * Raw (B.E31)) / Unit_Scale),
         E12 => To_Unit ((Om * Raw (A.E12) + Sign * Tf * Raw (B.E12)) / Unit_Scale));
   begin
      return Exact_Normalize (Blend);
   end Nlerp;

   function Basis_X (R : Rotor) return Vec3 is (Apply (R, Axis_X));
   function Basis_Y (R : Rotor) return Vec3 is (Apply (R, Axis_Y));
   function Basis_Z (R : Rotor) return Vec3 is (Apply (R, Axis_Z));

end SPARKPGA.Rotors;

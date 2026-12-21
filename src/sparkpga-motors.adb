------------------------------------------------------------------------------
--  SPARKPGA.Motors — 3D PGA Motor Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Motors with SPARK_Mode is

   function Mul_RT (L : Rotor; R : Trans_Quat) return Trans_Quat is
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
        (S   => To_Coord ((Ls * Rs - L1 * R1 - L2 * R2 - L3 * R3) / Unit_Scale),
         E23 => To_Coord ((Ls * R1 + L1 * Rs - L2 * R3 + L3 * R2) / Unit_Scale),
         E31 => To_Coord ((Ls * R2 + L2 * Rs - L3 * R1 + L1 * R3) / Unit_Scale),
         E12 => To_Coord ((Ls * R3 + L3 * Rs - L1 * R2 + L2 * R1) / Unit_Scale));
   end Mul_RT;

   function Mul_TR (L : Trans_Quat; R : Rotor) return Trans_Quat is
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
        (S   => To_Coord ((Ls * Rs - L1 * R1 - L2 * R2 - L3 * R3) / Unit_Scale),
         E23 => To_Coord ((Ls * R1 + L1 * Rs - L2 * R3 + L3 * R2) / Unit_Scale),
         E31 => To_Coord ((Ls * R2 + L2 * Rs - L3 * R1 + L1 * R3) / Unit_Scale),
         E12 => To_Coord ((Ls * R3 + L3 * Rs - L1 * R2 + L2 * R1) / Unit_Scale));
   end Mul_TR;

   function Translation (DX, DY, DZ : Coord) return Motor is
     (R => SPARKPGA.Rotors.Identity,
      T => (S   => 0.0,
            E23 => To_Coord (-Raw (DX) / 2),
            E31 => To_Coord (-Raw (DY) / 2),
            E12 => To_Coord (-Raw (DZ) / 2)));

   function Translation (Offset : Point) return Motor is
     (Translation (Offset.X, Offset.Y, Offset.Z));

   function Rotation (R : Rotor) return Motor is
     (R => R, T => (S => 0.0, E23 => 0.0, E31 => 0.0, E12 => 0.0));

   function From_Pose (Position : Point; Attitude : Rotor) return Motor is
     (Translation (Position) * Rotation (Attitude));

   function "*" (L, R : Motor) return Motor is
      T1 : constant Trans_Quat := Mul_RT (L.R, R.T);
      T2 : constant Trans_Quat := Mul_TR (L.T, R.R);
   begin
      return
        (R => L.R * R.R,
         T => (S   => To_Coord (Raw (T1.S)   + Raw (T2.S)),
               E23 => To_Coord (Raw (T1.E23) + Raw (T2.E23)),
               E31 => To_Coord (Raw (T1.E31) + Raw (T2.E31)),
               E12 => To_Coord (Raw (T1.E12) + Raw (T2.E12))));
   end "*";

   function Rev (M : Motor) return Motor is
     (R => Rev (M.R),
      T => (S   => M.T.S,
            E23 => To_Coord (-Raw (M.T.E23)),
            E31 => To_Coord (-Raw (M.T.E31)),
            E12 => To_Coord (-Raw (M.T.E12))));

   function Relative (From_Pose, To_Pose : Motor) return Motor is
     (Rev (From_Pose) * To_Pose);

   function Renormalize (M : Motor) return Motor is
      N2     : constant I64 := Raw (Norm_Sq (M.R));
      Factor : constant I64 := (3 * Unit_Scale - N2) / 2;
      New_R  : constant Rotor :=
        (S   => To_Unit ((Raw (M.R.S)   * Factor) / Unit_Scale),
         E23 => To_Unit ((Raw (M.R.E23) * Factor) / Unit_Scale),
         E31 => To_Unit ((Raw (M.R.E31) * Factor) / Unit_Scale),
         E12 => To_Unit ((Raw (M.R.E12) * Factor) / Unit_Scale));
      New_T  : constant Trans_Quat :=
        (S   => To_Coord ((Raw (M.T.S)   * Factor) / Unit_Scale),
         E23 => To_Coord ((Raw (M.T.E23) * Factor) / Unit_Scale),
         E31 => To_Coord ((Raw (M.T.E31) * Factor) / Unit_Scale),
         E12 => To_Coord ((Raw (M.T.E12) * Factor) / Unit_Scale));
   begin
      return (R => New_R, T => New_T);
   end Renormalize;

   function Extract_Translation (M : Motor) return Point is
      TR : constant Trans_Quat := Mul_TR (M.T, Rev (M.R));
   begin
      return
        (X => To_Coord ((-2) * Raw (TR.E23)),
         Y => To_Coord ((-2) * Raw (TR.E31)),
         Z => To_Coord ((-2) * Raw (TR.E12)));
   end Extract_Translation;

   function Blend (A, B : Motor; T : Unit) return Motor is
      Pos : constant Point := Lerp (Extract_Translation (A), Extract_Translation (B), T);
      Att : constant Rotor := Nlerp (A.R, B.R, T);
   begin
      return From_Pose (Pos, Att);
   end Blend;

   function Apply (M : Motor; P : Point) return Point is
      RP : constant Point := Apply (M.R, P);
      V  : constant Point := Extract_Translation (M);
   begin
      return RP + V;
   end Apply;

   function Apply (M : Motor; V : Vec3) return Vec3 is
     (Apply (M.R, V));

   function Apply (M : Motor; Pl : Plane) return Plane is
      N_Rot : constant Vec3  := Apply (M.R, (Pl.A, Pl.B, Pl.C));
      V     : constant Point := Extract_Translation (M);
      Shift : constant I64   :=
        (Raw (N_Rot.X) * Raw (V.X)
       + Raw (N_Rot.Y) * Raw (V.Y)
       + Raw (N_Rot.Z) * Raw (V.Z)) / Unit_Scale;
   begin
      return
        (A => N_Rot.X,
         B => N_Rot.Y,
         C => N_Rot.Z,
         D => To_Coord (Raw (Pl.D) - Shift));
   end Apply;

   function Apply (M : Motor; R : Ray) return Ray is
     (Start => Apply (M, R.Start),
      Dir   => Apply (M.R, R.Dir));

end SPARKPGA.Motors;

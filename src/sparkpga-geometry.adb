------------------------------------------------------------------------------
--  SPARKPGA.Geometry — 3D Geometry, Rational Trig & Exact PGA Meet
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Geometry with SPARK_Mode is

   function "+" (L, R : Point) return Point is
     (X => To_Coord (Raw (L.X) + Raw (R.X)),
      Y => To_Coord (Raw (L.Y) + Raw (R.Y)),
      Z => To_Coord (Raw (L.Z) + Raw (R.Z)));

   function "-" (L, R : Point) return Point is
     (X => To_Coord (Raw (L.X) - Raw (R.X)),
      Y => To_Coord (Raw (L.Y) - Raw (R.Y)),
      Z => To_Coord (Raw (L.Z) - Raw (R.Z)));

   function "-" (P : Point) return Point is
     (X => To_Coord (-Raw (P.X)),
      Y => To_Coord (-Raw (P.Y)),
      Z => To_Coord (-Raw (P.Z)));

   function Scale (P : Point; Factor : Unit) return Point is
      F : constant I64 := Raw (Factor);
   begin
      return
        (X => To_Coord ((Raw (P.X) * F) / Unit_Scale),
         Y => To_Coord ((Raw (P.Y) * F) / Unit_Scale),
         Z => To_Coord ((Raw (P.Z) * F) / Unit_Scale));
   end Scale;

   function Scale (P : Point; Factor : Coord) return Point is
      F : constant I64 := Raw (Factor);
   begin
      return
        (X => To_Coord ((Raw (P.X) * F) / Coord_Scale),
         Y => To_Coord ((Raw (P.Y) * F) / Coord_Scale),
         Z => To_Coord ((Raw (P.Z) * F) / Coord_Scale));
   end Scale;

   function Midpoint (A, B : Point) return Point is
     (X => To_Coord ((Raw (A.X) + Raw (B.X)) / 2),
      Y => To_Coord ((Raw (A.Y) + Raw (B.Y)) / 2),
      Z => To_Coord ((Raw (A.Z) + Raw (B.Z)) / 2));

   function Lerp (A, B : Point; T : Unit) return Point is
      Tf : constant I64 := Raw (T);
   begin
      return
        (X => To_Coord (Raw (A.X) + ((Raw (B.X) - Raw (A.X)) * Tf) / Unit_Scale),
         Y => To_Coord (Raw (A.Y) + ((Raw (B.Y) - Raw (A.Y)) * Tf) / Unit_Scale),
         Z => To_Coord (Raw (A.Z) + ((Raw (B.Z) - Raw (A.Z)) * Tf) / Unit_Scale));
   end Lerp;

   function "+" (L, R : Vec3) return Vec3 is
     (X => To_Unit (Raw (L.X) + Raw (R.X)),
      Y => To_Unit (Raw (L.Y) + Raw (R.Y)),
      Z => To_Unit (Raw (L.Z) + Raw (R.Z)));

   function "-" (L, R : Vec3) return Vec3 is
     (X => To_Unit (Raw (L.X) - Raw (R.X)),
      Y => To_Unit (Raw (L.Y) - Raw (R.Y)),
      Z => To_Unit (Raw (L.Z) - Raw (R.Z)));

   function "-" (V : Vec3) return Vec3 is
     (X => To_Unit (-Raw (V.X)),
      Y => To_Unit (-Raw (V.Y)),
      Z => To_Unit (-Raw (V.Z)));

   function Scale (V : Vec3; Factor : Unit) return Vec3 is
      F : constant I64 := Raw (Factor);
   begin
      return
        (X => To_Unit ((Raw (V.X) * F) / Unit_Scale),
         Y => To_Unit ((Raw (V.Y) * F) / Unit_Scale),
         Z => To_Unit ((Raw (V.Z) * F) / Unit_Scale));
   end Scale;

   function Dot (U, V : Vec3) return Unit is
      Acc : constant I64 :=
        (Raw (U.X) * Raw (V.X)
       + Raw (U.Y) * Raw (V.Y)
       + Raw (U.Z) * Raw (V.Z)) / Unit_Scale;
   begin
      return To_Unit (Acc);
   end Dot;

   function Cross (U, V : Vec3) return Vec3 is
      Ux : constant I64 := Raw (U.X);
      Uy : constant I64 := Raw (U.Y);
      Uz : constant I64 := Raw (U.Z);
      Vx : constant I64 := Raw (V.X);
      Vy : constant I64 := Raw (V.Y);
      Vz : constant I64 := Raw (V.Z);
   begin
      return
        (X => To_Unit ((Uy * Vz - Uz * Vy) / Unit_Scale),
         Y => To_Unit ((Uz * Vx - Ux * Vz) / Unit_Scale),
         Z => To_Unit ((Ux * Vy - Uy * Vx) / Unit_Scale));
   end Cross;

   function Normalize (X, Y, Z : Coord) return Vec3 is
      Ix  : I64 := Raw (X);
      Iy  : I64 := Raw (Y);
      Iz  : I64 := Raw (Z);
      Len : I64;
   begin
      --  Prevent 64-bit overflow when squaring large coordinates (> ~18000):
      while abs Ix > 2**29 or else abs Iy > 2**29 or else abs Iz > 2**29 loop
         pragma Loop_Variant
           (Decreases => (if abs Ix >= abs Iy and then abs Ix >= abs Iz then abs Ix
                          elsif abs Iy >= abs Iz then abs Iy
                          else abs Iz));
         Ix := Ix / 2;
         Iy := Iy / 2;
         Iz := Iz / 2;
      end loop;
      Len := Int_Sqrt_I64 (Ix * Ix + Iy * Iy + Iz * Iz);
      if Len = 0 then
         return Axis_Z;
      end if;
      --  Keep Ix * Unit_Scale inside signed 64-bit:
      while Len > 2**32 loop
         pragma Loop_Variant (Decreases => Len);
         Ix  := Ix / 2;
         Iy  := Iy / 2;
         Iz  := Iz / 2;
         Len := Len / 2;
      end loop;
      if Len = 0 then
         return Axis_Z;
      end if;
      return
        (X => To_Unit ((Ix * Unit_Scale) / Len),
         Y => To_Unit ((Iy * Unit_Scale) / Len),
         Z => To_Unit ((Iz * Unit_Scale) / Len));
   end Normalize;

   function Normalize (P : Point) return Vec3 is
     (Normalize (P.X, P.Y, P.Z));

   function Normalize (V : Vec3) return Vec3 is
      Ix  : constant I64 := Raw (V.X) / 256;
      Iy  : constant I64 := Raw (V.Y) / 256;
      Iz  : constant I64 := Raw (V.Z) / 256;
      Len : constant I64 := Int_Sqrt_I64 (Ix * Ix + Iy * Iy + Iz * Iz);
   begin
      if Len = 0 then
         return Axis_Z;
      end if;
      return
        (X => To_Unit ((Ix * Unit_Scale) / Len),
         Y => To_Unit ((Iy * Unit_Scale) / Len),
         Z => To_Unit ((Iz * Unit_Scale) / Len));
   end Normalize;

   function Advance (Start : Point; Dir : Vec3; Dist : Coord) return Point is
      D : constant I64 := Raw (Dist);
   begin
      return
        (X => To_Coord (Raw (Start.X) + (Raw (Dir.X) * D) / Unit_Scale),
         Y => To_Coord (Raw (Start.Y) + (Raw (Dir.Y) * D) / Unit_Scale),
         Z => To_Coord (Raw (Start.Z) + (Raw (Dir.Z) * D) / Unit_Scale));
   end Advance;

   function Point_Quadrance (A, B : Point) return Quadrance is
      DX : constant I64 := Raw (B.X) - Raw (A.X);
      DY : constant I64 := Raw (B.Y) - Raw (A.Y);
      DZ : constant I64 := Raw (B.Z) - Raw (A.Z);
      --  Guard against 64-bit overflow when |DX| > 2^30 (~16384 units):
      Max_C : constant I64 := 2**30;
   begin
      if abs DX > Max_C or else abs DY > Max_C or else abs DZ > Max_C then
         return To_Quadrance (Quadrance_Raw_Max);
      end if;
      return To_Quadrance (DX * DX + DY * DY + DZ * DZ);
   end Point_Quadrance;

   function Norm_Quadrance (P : Point) return Quadrance is
     (Point_Quadrance (Origin, P));

   function Distance (A, B : Point) return Coord is
     (Sqrt_Quadrance (Point_Quadrance (A, B)));

   function Vec_Cross (U, V : Vec3) return Spread is
      subtype Comp_17 is I64 range -131_072 .. 131_072;
      subtype Quad_28 is I64 range 0 .. 2**28;
      subtype Dot_28  is I64 range -2**28 .. 2**28;

      Ux     : constant Comp_17 := Raw (U.X) / 8_192;
      Uy     : constant Comp_17 := Raw (U.Y) / 8_192;
      Uz     : constant Comp_17 := Raw (U.Z) / 8_192;
      Vx     : constant Comp_17 := Raw (V.X) / 8_192;
      Vy     : constant Comp_17 := Raw (V.Y) / 8_192;
      Vz     : constant Comp_17 := Raw (V.Z) / 8_192;
      Dot_S  : constant Dot_28  := (Ux * Vx + Uy * Vy + Uz * Vz) / 256;
      QU_S   : constant Quad_28 := (Ux * Ux + Uy * Uy + Uz * Uz) / 256;
      QV_S   : constant Quad_28 := (Vx * Vx + Vy * Vy + Vz * Vz) / 256;
      Den    : I64              := QU_S * QV_S;
      Num    : I64              := Dot_S * Dot_S;
   begin
      if Den <= 0 then
         return 0.0;
      end if;
      if Num >= Den then
         return 1.0;
      end if;
      while Den > 2**46 loop
         pragma Loop_Variant (Decreases => Den);
         pragma Loop_Invariant (Num >= 0 and then Num <= Den);
         Den := Den / 2;
         Num := Num / 2;
      end loop;
      if Den <= 0 then
         return 0.0;
      end if;
      return To_Spread (((Num * 32_768) / Den) * 32_768);
   end Vec_Cross;

   function Vec_Spread (U, V : Vec3) return Spread is
      subtype Comp_17  is I64 range -131_072 .. 131_072;
      subtype Quad_28  is I64 range 0 .. 2**28;
      subtype Cross_27 is I64 range -2**27 .. 2**27;

      Ux   : constant Comp_17  := Raw (U.X) / 8_192;
      Uy   : constant Comp_17  := Raw (U.Y) / 8_192;
      Uz   : constant Comp_17  := Raw (U.Z) / 8_192;
      Vx   : constant Comp_17  := Raw (V.X) / 8_192;
      Vy   : constant Comp_17  := Raw (V.Y) / 8_192;
      Vz   : constant Comp_17  := Raw (V.Z) / 8_192;
      Cx   : constant Cross_27 := (Uy * Vz - Uz * Vy) / 256;
      Cy   : constant Cross_27 := (Uz * Vx - Ux * Vz) / 256;
      Cz   : constant Cross_27 := (Ux * Vy - Uy * Vx) / 256;
      QU_S : constant Quad_28  := (Ux * Ux + Uy * Uy + Uz * Uz) / 256;
      QV_S : constant Quad_28  := (Vx * Vx + Vy * Vy + Vz * Vz) / 256;
      Den  : I64               := QU_S * QV_S;
      Num  : I64               := Cx * Cx + Cy * Cy + Cz * Cz;
   begin
      if Den <= 0 then
         return 0.0;
      end if;
      if Num >= Den then
         return 1.0;
      end if;
      while Den > 2**46 loop
         pragma Loop_Variant (Decreases => Den);
         pragma Loop_Invariant (Num >= 0 and then Num <= Den);
         Den := Den / 2;
         Num := Num / 2;
      end loop;
      if Den <= 0 then
         return 0.0;
      end if;
      return To_Spread (((Num * 32_768) / Den) * 32_768);
   end Vec_Spread;

   function Make_Plane (On_Plane : Point; Normal : Vec3) return Plane is
      D_Raw : constant I64 :=
        -(Raw (Normal.X) * Raw (On_Plane.X)
        + Raw (Normal.Y) * Raw (On_Plane.Y)
        + Raw (Normal.Z) * Raw (On_Plane.Z)) / Unit_Scale;
   begin
      return (A => Normal.X, B => Normal.Y, C => Normal.Z, D => To_Coord (D_Raw));
   end Make_Plane;

   function Plane_From_Points (A, B, C : Point) return Plane is
      E1 : constant Vec3 := Normalize (B - A);
      E2 : constant Vec3 := Normalize (C - A);
      N  : constant Vec3 := Normalize (Cross (E1, E2));
   begin
      return Make_Plane (A, N);
   end Plane_From_Points;

   function Eval (Pl : Plane; Pt : Point) return Signed_Dist is
      Acc : constant I64 :=
        Raw (Pl.A) * Raw (Pt.X)
      + Raw (Pl.B) * Raw (Pt.Y)
      + Raw (Pl.C) * Raw (Pt.Z)
      + Raw (Pl.D) * Unit_Scale;
   begin
      return To_Signed_Dist (Acc);
   end Eval;

   function Signed_Distance (Pl : Plane; Pt : Point) return Coord is
     (To_Coord (Raw (Eval (Pl, Pt)) / Unit_Scale));

   function Project_Onto_Plane (Pt : Point; Pl : Plane) return Point is
      Dist : constant I64 :=
        Clamp_I64 (Raw (Eval (Pl, Pt)) / Unit_Scale, -Coord_Raw_Limit, Coord_Raw_Limit);
   begin
      return
        (X => To_Coord (Raw (Pt.X) - (Dist * Raw (Pl.A)) / Unit_Scale),
         Y => To_Coord (Raw (Pt.Y) - (Dist * Raw (Pl.B)) / Unit_Scale),
         Z => To_Coord (Raw (Pt.Z) - (Dist * Raw (Pl.C)) / Unit_Scale));
   end Project_Onto_Plane;

   function Meet_Edge_Plane
     (A, B   : Point;
      DA, DB : Signed_Dist) return Point
   is
      A_Raw   : I64 := Raw (DA) / 2;
      Den     : I64 := A_Raw - Raw (DB) / 2;
      T_30    : I64;
      DX      : constant I64 := Raw (B.X) - Raw (A.X);
      DY      : constant I64 := Raw (B.Y) - Raw (A.Y);
      DZ      : constant I64 := Raw (B.Z) - Raw (A.Z);
      Scale30 : constant I64 := 2**30;
   begin
      if Den = 0 then
         return A;
      end if;
      if Den < 0 then
         Den   := -Den;
         A_Raw := -A_Raw;
      end if;
      while Den > 2**32 or else abs A_Raw > 2**32 loop
         pragma Loop_Variant (Decreases => (if Den >= abs A_Raw then Den else abs A_Raw));
         pragma Loop_Invariant (Den >= 0);
         Den   := Den / 2;
         A_Raw := A_Raw / 2;
      end loop;
      if Den <= 0 then
         return A;
      end if;
      T_30 := Clamp_I64 ((A_Raw * Scale30) / Den, -Scale30, Scale30);
      return
        (X => To_Coord (Raw (A.X) + (DX * T_30) / Scale30),
         Y => To_Coord (Raw (A.Y) + (DY * T_30) / Scale30),
         Z => To_Coord (Raw (A.Z) + (DZ * T_30) / Scale30));
   end Meet_Edge_Plane;

   procedure Meet_Segment_Plane
     (A, B        : Point;
      Pl          : Plane;
      Hit         : out Point;
      Intersected : out Boolean)
   is
      DA  : constant Signed_Dist := Eval (Pl, A);
      DB  : constant Signed_Dist := Eval (Pl, B);
      RA  : constant I64         := Raw (DA);
      RB  : constant I64         := Raw (DB);
   begin
      if (RA > 0 and then RB > 0) or else (RA < 0 and then RB < 0) then
         Hit         := Origin;
         Intersected := False;
      elsif RA = 0 then
         Hit         := A;
         Intersected := True;
      elsif RB = 0 then
         Hit         := B;
         Intersected := True;
      else
         Hit         := Meet_Edge_Plane (A, B, DA, DB);
         Intersected := True;
      end if;
   end Meet_Segment_Plane;

   procedure Meet_Ray_Plane
     (R           : Ray;
      Pl          : Plane;
      Hit         : out Point;
      T_Dist      : out Coord;
      Intersected : out Boolean)
   is
      Den : constant I64 :=
        (Raw (Pl.A) * Raw (R.Dir.X)
       + Raw (Pl.B) * Raw (R.Dir.Y)
       + Raw (Pl.C) * Raw (R.Dir.Z)) / Unit_Scale;
      Num : constant I64 := -(Raw (Eval (Pl, R.Start)) / Unit_Scale);
      T16 : I64;
   begin
      if abs Den < 1_024 then
         Hit         := Origin;
         T_Dist      := 0.0;
         Intersected := False;
         return;
      end if;
      --  t = -Eval(Pl, Start) / (N . Dir), both scaled cleanly to 16.16 Coord:
      declare
         Num_S : I64 := Num;
         Den_S : I64 := Den;
      begin
         if Den_S < 0 then
            Den_S := -Den_S;
            Num_S := -Num_S;
         end if;
         if Num_S < 0 then
            Hit         := Origin;
            T_Dist      := 0.0;
            Intersected := False;
            return;
         end if;
         while abs Num_S > 2**34 loop
            pragma Loop_Variant (Decreases => abs Num_S);
            Num_S := Num_S / 2;
            Den_S := Den_S / 2;
         end loop;
         if Den_S = 0 then
            Hit         := Origin;
            T_Dist      := 0.0;
            Intersected := False;
            return;
         end if;
         T16 := (Num_S * Unit_Scale) / Den_S;
         if T16 > Coord_Raw_Limit then
            Hit         := Origin;
            T_Dist      := 0.0;
            Intersected := False;
            return;
         end if;
         T_Dist      := To_Coord (T16);
         Hit         := Advance (R.Start, R.Dir, T_Dist);
         Intersected := True;
      end;
   end Meet_Ray_Plane;

   procedure Meet_Ray_Sphere
     (R           : Ray;
      Center      : Point;
      Radius      : Coord;
      Hit         : out Point;
      T_Dist      : out Coord;
      Intersected : out Boolean)
   is
      --  Scale displacement & radius by 1/4 (14.14 fixed-point) so M^2 and B^2 - C
      --  never overflow signed 64-bit for any points in [-32767..+32767]:
      Mx  : constant I64 := (Raw (R.Start.X) - Raw (Center.X)) / 4;
      My  : constant I64 := (Raw (R.Start.Y) - Raw (Center.Y)) / 4;
      Mz  : constant I64 := (Raw (R.Start.Z) - Raw (Center.Z)) / 4;
      B14 : constant I64 :=
        Clamp_I64
          ((Mx * Raw (R.Dir.X) + My * Raw (R.Dir.Y) + Mz * Raw (R.Dir.Z)) / Unit_Scale,
           -2**30, 2**30);
      Rad : constant I64 := Raw (Radius) / 4;
      C28 : constant I64 := Mx * Mx + My * My + Mz * Mz - Rad * Rad;
      D28 : constant I64 := B14 * B14 - C28;
      S14 : I64;
      T14 : I64;
   begin
      if Rad <= 0 or else D28 < 0 then
         Hit         := Origin;
         T_Dist      := 0.0;
         Intersected := False;
         return;
      end if;

      S14 := Int_Sqrt_I64 (D28);
      T14 := -B14 - S14;
      if T14 < 0 then
         T14 := -B14 + S14;
      end if;
      if T14 < 0 or else T14 > Coord_Raw_Limit / 4 then
         Hit         := Origin;
         T_Dist      := 0.0;
         Intersected := False;
         return;
      end if;

      T_Dist      := To_Coord (T14 * 4);
      Hit         := Advance (R.Start, R.Dir, T_Dist);
      Intersected := True;
   end Meet_Ray_Sphere;

   function Closest_Point_On_Segment (Pt, A, B : Point) return Point is
      --  Downshift deltas by 4 (14.14) so 3-term squared norms never overflow I64:
      ABx : constant I64 := (Raw (B.X) - Raw (A.X)) / 4;
      ABy : constant I64 := (Raw (B.Y) - Raw (A.Y)) / 4;
      ABz : constant I64 := (Raw (B.Z) - Raw (A.Z)) / 4;
      APx : constant I64 := (Raw (Pt.X) - Raw (A.X)) / 4;
      APy : constant I64 := (Raw (Pt.Y) - Raw (A.Y)) / 4;
      APz : constant I64 := (Raw (Pt.Z) - Raw (A.Z)) / 4;
      Den : I64          := ABx * ABx + ABy * ABy + ABz * ABz;
      Num : I64          := APx * ABx + APy * ABy + APz * ABz;
      T28 : I64;
   begin
      if Den <= 0 or else Num <= 0 then
         return A;
      elsif Num >= Den then
         return B;
      end if;
      while Den > 2**34 loop
         pragma Loop_Variant (Decreases => Den);
         pragma Loop_Invariant (Num >= 0 and then Num <= Den);
         Den := Den / 2;
         Num := Num / 2;
      end loop;
      if Den <= 0 then
         return A;
      end if;
      T28 := Clamp_I64 ((Num * Unit_Scale) / Den, 0, Unit_Scale);
      return
        (X => To_Coord (Raw (A.X) + ((Raw (B.X) - Raw (A.X)) * T28) / Unit_Scale),
         Y => To_Coord (Raw (A.Y) + ((Raw (B.Y) - Raw (A.Y)) * T28) / Unit_Scale),
         Z => To_Coord (Raw (A.Z) + ((Raw (B.Z) - Raw (A.Z)) * T28) / Unit_Scale));
   end Closest_Point_On_Segment;

end SPARKPGA.Geometry;

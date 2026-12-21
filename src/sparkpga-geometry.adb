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
      Ux     : constant I64 := Raw (U.X) / 4_096;
      Uy     : constant I64 := Raw (U.Y) / 4_096;
      Uz     : constant I64 := Raw (U.Z) / 4_096;
      Vx     : constant I64 := Raw (V.X) / 4_096;
      Vy     : constant I64 := Raw (V.Y) / 4_096;
      Vz     : constant I64 := Raw (V.Z) / 4_096;
      Dot_UV : constant I64 := Ux * Vx + Uy * Vy + Uz * Vz;
      Q_U    : constant I64 := Ux * Ux + Uy * Uy + Uz * Uz;
      Q_V    : constant I64 := Vx * Vx + Vy * Vy + Vz * Vz;
      Den    : constant I64 := (Q_U / 256) * (Q_V / 256);
      Num    : I64;
   begin
      if Den <= 0 then
         return 0.0;
      end if;
      Num := (Dot_UV / 256) * (Dot_UV / 256);
      if Num >= Den then
         return 1.0;
      end if;
      return To_Spread (((Num * 32_768) / Den) * 32_768);
   end Vec_Cross;

   function Vec_Spread (U, V : Vec3) return Spread is
      Ux  : constant I64 := Raw (U.X) / 4_096;
      Uy  : constant I64 := Raw (U.Y) / 4_096;
      Uz  : constant I64 := Raw (U.Z) / 4_096;
      Vx  : constant I64 := Raw (V.X) / 4_096;
      Vy  : constant I64 := Raw (V.Y) / 4_096;
      Vz  : constant I64 := Raw (V.Z) / 4_096;
      Cx  : constant I64 := (Uy * Vz - Uz * Vy) / 256;
      Cy  : constant I64 := (Uz * Vx - Ux * Vz) / 256;
      Cz  : constant I64 := (Ux * Vy - Uy * Vx) / 256;
      Q_U : constant I64 := Ux * Ux + Uy * Uy + Uz * Uz;
      Q_V : constant I64 := Vx * Vx + Vy * Vy + Vz * Vz;
      Den : constant I64 := (Q_U / 256) * (Q_V / 256);
      Num : constant I64 := Cx * Cx + Cy * Cy + Cz * Cz;
   begin
      if Den <= 0 then
         return 0.0;
      end if;
      if Num >= Den then
         return 1.0;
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
      Dist : constant I64 := Raw (Eval (Pl, Pt)) / Unit_Scale;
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
      A_Raw   : I64 := Raw (DA);
      Den     : I64 := A_Raw - Raw (DB);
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
         Den   := Den / 2;
         A_Raw := A_Raw / 2;
      end loop;
      if Den = 0 then
         return A;
      end if;
      T_30 := (A_Raw * Scale30) / Den;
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
      --  Solve ||(Start + t*Dir) - Center||^2 = Radius^2 with unit Dir:
      --    M = Start - Center;  b = M . Dir;  c = Q(M) - Radius^2
      --    disc = b^2 - c;  t = -b - sqrt(disc)  (or -b + sqrt(disc) if inside)
      Mx  : constant I64 := Raw (R.Start.X) - Raw (Center.X);
      My  : constant I64 := Raw (R.Start.Y) - Raw (Center.Y);
      Mz  : constant I64 := Raw (R.Start.Z) - Raw (Center.Z);
      B16 : constant I64 :=
        (Mx * Raw (R.Dir.X) + My * Raw (R.Dir.Y) + Mz * Raw (R.Dir.Z)) / Unit_Scale;
      Rad : constant I64 := Raw (Radius);
      C32 : constant I64 := Mx * Mx + My * My + Mz * Mz - Rad * Rad;
      D32 : constant I64 := B16 * B16 - C32;
      S16 : I64;
      T16 : I64;
   begin
      if Rad <= 0 or else D32 < 0 then
         Hit         := Origin;
         T_Dist      := 0.0;
         Intersected := False;
         return;
      end if;

      S16 := Int_Sqrt_I64 (D32);
      T16 := -B16 - S16;
      if T16 < 0 then
         T16 := -B16 + S16;
      end if;
      if T16 < 0 or else T16 > Coord_Raw_Limit then
         Hit         := Origin;
         T_Dist      := 0.0;
         Intersected := False;
         return;
      end if;

      T_Dist      := To_Coord (T16);
      Hit         := Advance (R.Start, R.Dir, T_Dist);
      Intersected := True;
   end Meet_Ray_Sphere;

   function Closest_Point_On_Segment (Pt, A, B : Point) return Point is
      ABx : constant I64 := Raw (B.X) - Raw (A.X);
      ABy : constant I64 := Raw (B.Y) - Raw (A.Y);
      ABz : constant I64 := Raw (B.Z) - Raw (A.Z);
      APx : constant I64 := Raw (Pt.X) - Raw (A.X);
      APy : constant I64 := Raw (Pt.Y) - Raw (A.Y);
      APz : constant I64 := Raw (Pt.Z) - Raw (A.Z);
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
         Den := Den / 2;
         Num := Num / 2;
      end loop;
      if Den = 0 then
         return A;
      end if;
      T28 := (Num * Unit_Scale) / Den;
      return
        (X => To_Coord (Raw (A.X) + (ABx * T28) / Unit_Scale),
         Y => To_Coord (Raw (A.Y) + (ABy * T28) / Unit_Scale),
         Z => To_Coord (Raw (A.Z) + (ABz * T28) / Unit_Scale));
   end Closest_Point_On_Segment;

end SPARKPGA.Geometry;

------------------------------------------------------------------------------
--  SPARKPGA.Tracking — 3D Alpha-Beta-Gamma Tracker & Intercept Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Tracking with SPARK_Mode is

   function Create
     (Config : Tracker_Config := Default_Tracker_Config) return Tracker_3D
   is
   begin
      return
        (Config         => Config,
         Initialized    => False,
         Pos            => Origin,
         Vel            => Origin,
         Acc            => Origin,
         Last_Residual  => 0.0,
         Last_Accepted  => False,
         Update_Count   => 0,
         Rejected_Count => 0);
   end Create;

   procedure Reset
     (T           : in out Tracker_3D;
      Initial_Pos : Point;
      Initial_Vel : Point := Origin)
   is
   begin
      T.Initialized    := True;
      T.Pos            := Initial_Pos;
      T.Vel            := Initial_Vel;
      T.Acc            := Origin;
      T.Last_Residual  := 0.0;
      T.Last_Accepted  := True;
      T.Update_Count   := 1;
      T.Rejected_Count := 0;
   end Reset;

   procedure Predict
     (T       : in out Tracker_3D;
      Rate_Hz : Sample_Rate_Hz)
   is
      Hz  : constant I64 := I64 (Rate_Hz);
      Hz2 : constant I64 := 2 * Hz * Hz;
   begin
      if not T.Initialized then
         return;
      end if;

      --  Pos <- Pos + Vel / Hz + Acc / (2 * Hz^2)
      --  Vel <- Vel + Acc / Hz
      T.Pos :=
        (X => To_Coord (Raw (T.Pos.X) + Raw (T.Vel.X) / Hz + Raw (T.Acc.X) / Hz2),
         Y => To_Coord (Raw (T.Pos.Y) + Raw (T.Vel.Y) / Hz + Raw (T.Acc.Y) / Hz2),
         Z => To_Coord (Raw (T.Pos.Z) + Raw (T.Vel.Z) / Hz + Raw (T.Acc.Z) / Hz2));

      T.Vel :=
        (X => To_Coord (Raw (T.Vel.X) + Raw (T.Acc.X) / Hz),
         Y => To_Coord (Raw (T.Vel.Y) + Raw (T.Acc.Y) / Hz),
         Z => To_Coord (Raw (T.Vel.Z) + Raw (T.Acc.Z) / Hz));
   end Predict;

   procedure Update
     (T            : in out Tracker_3D;
      Measured_Pos : Point;
      Rate_Hz      : Sample_Rate_Hz)
   is
      Hz    : constant I64 := I64 (Rate_Hz);
      Alpha : constant I64 := Raw (T.Config.Alpha);
      Beta  : constant I64 := Raw (T.Config.Beta);
      Gamma : constant I64 := Raw (T.Config.Gamma);
   begin
      if not T.Initialized then
         Reset (T, Measured_Pos, Origin);
         return;
      end if;

      Predict (T, Rate_Hz);

      declare
         Res_P : constant Point     := Measured_Pos - T.Pos;
         Res_Q : constant Quadrance := Norm_Quadrance (Res_P);
      begin
         T.Last_Residual := Res_Q;
         if Raw (T.Config.Max_Gate_Q) > 0 and then Raw (Res_Q) > Raw (T.Config.Max_Gate_Q) then
            T.Last_Accepted := False;
            if T.Rejected_Count < Natural'Last then
               T.Rejected_Count := T.Rejected_Count + 1;
            end if;
            return;
         end if;

         T.Last_Accepted := True;
         if T.Update_Count < Natural'Last then
            T.Update_Count := T.Update_Count + 1;
         end if;

         --  Alpha-Beta-Gamma state updates (exact 64-bit integer arithmetic):
         --    Pos <- Pos + Alpha * r
         --    Vel <- Vel + (Beta * Hz) * r
         --    Acc <- Acc + (2 * Gamma * Hz^2) * r
         declare
            Rx : constant I64 := Raw (Res_P.X);
            Ry : constant I64 := Raw (Res_P.Y);
            Rz : constant I64 := Raw (Res_P.Z);
         begin
            T.Pos :=
              (X => To_Coord (Raw (T.Pos.X) + (Alpha * Rx) / Unit_Scale),
               Y => To_Coord (Raw (T.Pos.Y) + (Alpha * Ry) / Unit_Scale),
               Z => To_Coord (Raw (T.Pos.Z) + (Alpha * Rz) / Unit_Scale));

            T.Vel :=
              (X => To_Coord (Raw (T.Vel.X) + ((Beta * Rx) / Unit_Scale) * Hz),
               Y => To_Coord (Raw (T.Vel.Y) + ((Beta * Ry) / Unit_Scale) * Hz),
               Z => To_Coord (Raw (T.Vel.Z) + ((Beta * Rz) / Unit_Scale) * Hz));

            if Gamma /= 0 then
               declare
                  G_Scale : constant I64 := Clamp_I64 (2 * Gamma * Hz, 0, 2**30);
                  D_Ax    : constant I64 :=
                    Clamp_I64 (((G_Scale * Rx) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
                  D_Ay    : constant I64 :=
                    Clamp_I64 (((G_Scale * Ry) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
                  D_Az    : constant I64 :=
                    Clamp_I64 (((G_Scale * Rz) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
               begin
                  T.Acc :=
                    (X => To_Coord (Raw (T.Acc.X) + D_Ax),
                     Y => To_Coord (Raw (T.Acc.Y) + D_Ay),
                     Z => To_Coord (Raw (T.Acc.Z) + D_Az));
               end;
            end if;
         end;
      end;
   end Update;

   function Predict_Position
     (T          : Tracker_3D;
      Lead_Ticks : Natural;
      Rate_Hz    : Sample_Rate_Hz) return Point
   is
      N    : constant I64      := Clamp_I64 (I64 (Lead_Ticks), 0, 100_000);
      Hz   : constant Rate_I64 := I64 (Rate_Hz);
      Hz2  : constant I64      := 2 * Hz * Hz;
      Vx   : constant I64      := Clamp_I64 ((Raw (T.Vel.X) * N) / Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
      Vy   : constant I64      := Clamp_I64 ((Raw (T.Vel.Y) * N) / Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
      Vz   : constant I64      := Clamp_I64 ((Raw (T.Vel.Z) * N) / Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
      A1x  : constant I64      := Clamp_I64 ((Raw (T.Acc.X) * N) / Hz2, -Coord_Raw_Limit, Coord_Raw_Limit);
      A1y  : constant I64      := Clamp_I64 ((Raw (T.Acc.Y) * N) / Hz2, -Coord_Raw_Limit, Coord_Raw_Limit);
      A1z  : constant I64      := Clamp_I64 ((Raw (T.Acc.Z) * N) / Hz2, -Coord_Raw_Limit, Coord_Raw_Limit);
      Ax   : constant I64      := Clamp_I64 (A1x * N, -Coord_Raw_Limit, Coord_Raw_Limit);
      Ay   : constant I64      := Clamp_I64 (A1y * N, -Coord_Raw_Limit, Coord_Raw_Limit);
      Az   : constant I64      := Clamp_I64 (A1z * N, -Coord_Raw_Limit, Coord_Raw_Limit);
   begin
      if not T.Initialized or else Lead_Ticks = 0 then
         return T.Pos;
      end if;
      return
        (X => To_Coord (Raw (T.Pos.X) + Vx + Ax),
         Y => To_Coord (Raw (T.Pos.Y) + Vy + Ay),
         Z => To_Coord (Raw (T.Pos.Z) + Vz + Az));
   end Predict_Position;

   function Line_Of_Sight (Chaser, Target : Point) return Vec3 is
     (Normalize (Target - Chaser));

   function Closing_Speed
     (Chaser_Pos, Chaser_Vel : Point;
      Target_Pos, Target_Vel : Point) return Coord
   is
      LOS : constant Vec3  := Line_Of_Sight (Chaser_Pos, Target_Pos);
      --  Relative velocity of chaser toward target = (Chaser_Vel - Target_Vel) . LOS
      RV  : constant Point := Chaser_Vel - Target_Vel;
      Acc : constant I64   :=
        (Raw (RV.X) * Raw (LOS.X)
       + Raw (RV.Y) * Raw (LOS.Y)
       + Raw (RV.Z) * Raw (LOS.Z)) / Unit_Scale;
   begin
      return To_Coord (Acc);
   end Closing_Speed;

   function Aim_Rotor
     (Chaser_Pos   : Point;
      Forward_Axis : Vec3;
      Target_Pos   : Point) return Rotor
   is
   begin
      return From_To (Forward_Axis, Line_Of_Sight (Chaser_Pos, Target_Pos));
   end Aim_Rotor;

   procedure Solve_Intercept
     (Chaser_Pos   : Point;
      Chaser_Speed : Coord;
      Target_Pos   : Point;
      Target_Vel   : Point;
      Rate_Hz      : Sample_Rate_Hz;
      Aim_Point    : out Point;
      TTI_Ticks    : out Natural;
      Solvable     : out Boolean)
   is
      Dx : I64 := (Raw (Target_Pos.X) - Raw (Chaser_Pos.X)) / 256;
      Dy : I64 := (Raw (Target_Pos.Y) - Raw (Chaser_Pos.Y)) / 256;
      Dz : I64 := (Raw (Target_Pos.Z) - Raw (Chaser_Pos.Z)) / 256;
      Vx : I64 := Raw (Target_Vel.X) / 256;
      Vy : I64 := Raw (Target_Vel.Y) / 256;
      Vz : I64 := Raw (Target_Vel.Z) / 256;
      S  : I64 := Raw (Chaser_Speed) / 256;

      subtype Coeff_30 is I64 range -2**30 .. 2**30;
      subtype Quad_Num is I64 range -2**33 .. 2**33;

      A, B, C : Coeff_30;
      T_16    : I64; --  Time-to-intercept in 16.16 seconds
   begin
      Aim_Point := Target_Pos;
      TTI_Ticks := 0;
      Solvable  := False;

      if S <= 0 then
         return;
      end if;

      --  Uniformly scale (D, V, S) until every component <= 2^14 so A, B, C < 2^30
      --  and discriminant B^2 - A*C < 2^61 (100% overflow-free in signed 64-bit!):
      while abs Dx > 2**14 or else abs Dy > 2**14 or else abs Dz > 2**14
        or else abs Vx > 2**14 or else abs Vy > 2**14 or else abs Vz > 2**14
        or else S > 2**14
      loop
         pragma Loop_Variant
           (Decreases => I64'Max (I64'Max (I64'Max (abs Dx, abs Dy), I64'Max (abs Dz, S)),
                                  I64'Max (abs Vx, I64'Max (abs Vy, abs Vz))));
         pragma Loop_Invariant (S >= 0);
         Dx := Dx / 2;
         Dy := Dy / 2;
         Dz := Dz / 2;
         Vx := Vx / 2;
         Vy := Vy / 2;
         Vz := Vz / 2;
         S  := S / 2;
      end loop;

      declare
         subtype Scaled_14 is I64 range -2**14 .. 2**14;
         subtype Sq_28     is I64 range 0 .. 2**28;

         Dx_S : constant Scaled_14 := Dx;
         Dy_S : constant Scaled_14 := Dy;
         Dz_S : constant Scaled_14 := Dz;
         Vx_S : constant Scaled_14 := Vx;
         Vy_S : constant Scaled_14 := Vy;
         Vz_S : constant Scaled_14 := Vz;
         S_S  : constant Scaled_14 := S;

         Dx2 : constant Sq_28 := Dx_S * Dx_S;
         Dy2 : constant Sq_28 := Dy_S * Dy_S;
         Dz2 : constant Sq_28 := Dz_S * Dz_S;
         Vx2 : constant Sq_28 := Vx_S * Vx_S;
         Vy2 : constant Sq_28 := Vy_S * Vy_S;
         Vz2 : constant Sq_28 := Vz_S * Vz_S;
         S2  : constant Sq_28 := S_S * S_S;
      begin
         A := (Vx2 + Vy2 + Vz2) - S2;
         B := Dx_S * Vx_S + Dy_S * Vy_S + Dz_S * Vz_S;
         C := Dx2 + Dy2 + Dz2;
      end;

      if S <= 0 then
         return;
      end if;
      if C = 0 then
         Solvable := True;
         return;
      end if;

      if abs A < 16 then
         if B >= 0 then
            return;
         end if;
         T_16 := Clamp_I64 ((C * Coord_Scale) / ((-2) * B), 0, 2**30);
      else
         declare
            Disc : constant I64 := B * B - A * C;
            Rt   : Sqrt_Result_I64;
            T1   : I64;
            T2   : I64;

            function Div_T16 (Num : Quad_Num; Den : Coeff_30) return I64 is
               N : Quad_Num := Num;
               D : Coeff_30 := Den;
            begin
               if D < 0 then
                  N := -N;
                  D := -D;
               end if;
               if D <= 0 or else N < 0 then
                  return -1;
               end if;
               return Clamp_I64 ((N * Coord_Scale) / D, 0, 2**30);
            end Div_T16;
         begin
            if Disc < 0 then
               return;
            end if;
            Rt := Int_Sqrt_I64 (Disc);
            T1 := Div_T16 (-B - Rt, A);
            T2 := Div_T16 (-B + Rt, A);

            if T1 >= 0 and then T2 >= 0 then
               T_16 := (if T1 < T2 then T1 else T2);
            elsif T1 >= 0 then
               T_16 := T1;
            elsif T2 >= 0 then
               T_16 := T2;
            else
               return;
            end if;
         end;
      end if;

      if T_16 < 0 then
         return;
      end if;
      T_16 := Clamp_I64 (T_16, 0, 2**30);

      declare
         Ticks_I64 : constant I64 := (T_16 * I64 (Rate_Hz) + Coord_Scale / 2) / Coord_Scale;
      begin
         if Ticks_I64 > I64 (Natural'Last) then
            TTI_Ticks := Natural'Last;
         else
            TTI_Ticks := Natural (Ticks_I64);
         end if;
      end;

      Aim_Point :=
        (X => To_Coord (Raw (Target_Pos.X) + (Raw (Target_Vel.X) * T_16) / Coord_Scale),
         Y => To_Coord (Raw (Target_Pos.Y) + (Raw (Target_Vel.Y) * T_16) / Coord_Scale),
         Z => To_Coord (Raw (Target_Pos.Z) + (Raw (Target_Vel.Z) * T_16) / Coord_Scale));
      Solvable := True;
   end Solve_Intercept;

end SPARKPGA.Tracking;

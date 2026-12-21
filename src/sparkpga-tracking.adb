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
                  --  Avoid intermediate overflow: apply (Gamma * R / Unit_Scale) first,
                  --  or keep precision for small Gamma via 2*Hz*(Gamma*Hz/Unit_Scale).
                  G_Scale : constant I64 := Clamp_I64 (2 * Gamma * Hz, -2**42, 2**42);
                  D_Ax    : constant I64 := ((G_Scale * Rx) / Unit_Scale) * Hz;
                  D_Ay    : constant I64 := ((G_Scale * Ry) / Unit_Scale) * Hz;
                  D_Az    : constant I64 := ((G_Scale * Rz) / Unit_Scale) * Hz;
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
      N   : constant I64 := I64 (Lead_Ticks);
      Hz  : constant I64 := I64 (Rate_Hz);
      Hz2 : constant I64 := 2 * Hz * Hz;
   begin
      if not T.Initialized or else Lead_Ticks = 0 then
         return T.Pos;
      end if;
      --  p(t + N/Hz) = Pos + Vel * N / Hz + Acc * N^2 / (2 * Hz^2)
      return
        (X => To_Coord (Raw (T.Pos.X) + (Raw (T.Vel.X) * N) / Hz
                        + ((Raw (T.Acc.X) * N) / Hz2) * N),
         Y => To_Coord (Raw (T.Pos.Y) + (Raw (T.Vel.Y) * N) / Hz
                        + ((Raw (T.Acc.Y) * N) / Hz2) * N),
         Z => To_Coord (Raw (T.Pos.Z) + (Raw (T.Vel.Z) * N) / Hz
                        + ((Raw (T.Acc.Z) * N) / Hz2) * N));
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
      --  Solve: a * t^2 + 2 * b * t + c = 0, where:
      --    D = Target_Pos - Chaser_Pos
      --    a = ||V||^2 - S^2
      --    b = D . V
      --    c = ||D||^2
      --  Scale D, V, S down by 2^8 (8.8 fixed-point, resolution 1/256 ~= 0.004)
      --  so squares & discriminants stay comfortably within signed 64-bit!
      Dx : constant I64 := (Raw (Target_Pos.X) - Raw (Chaser_Pos.X)) / 256;
      Dy : constant I64 := (Raw (Target_Pos.Y) - Raw (Chaser_Pos.Y)) / 256;
      Dz : constant I64 := (Raw (Target_Pos.Z) - Raw (Chaser_Pos.Z)) / 256;
      Vx : constant I64 := Raw (Target_Vel.X) / 256;
      Vy : constant I64 := Raw (Target_Vel.Y) / 256;
      Vz : constant I64 := Raw (Target_Vel.Z) / 256;
      S  : constant I64 := Raw (Chaser_Speed) / 256;

      A  : constant I64 := (Vx * Vx + Vy * Vy + Vz * Vz) - S * S;
      B  : constant I64 := Dx * Vx + Dy * Vy + Dz * Vz;
      C  : constant I64 := Dx * Dx + Dy * Dy + Dz * Dz;

      T_16 : I64; --  Time-to-intercept in 16.16 seconds
   begin
      Aim_Point := Target_Pos;
      TTI_Ticks := 0;
      Solvable  := False;

      if S <= 0 then
         return;
      end if;
      if C = 0 then
         Solvable := True;
         return;
      end if;

      if abs A < 16 then
         --  Near-equal speed (linear equation: 2*b*t + c = 0 -> t = -c / (2*b))
         if B >= 0 then
            return; --  Target moving away at same speed
         end if;
         declare
            Num : I64 := C;
            Den : I64 := (-2) * B;
         begin
            while Num > 2**45 loop
               pragma Loop_Variant (Decreases => Num);
               Num := Num / 2;
               Den := Den / 2;
            end loop;
            if Den <= 0 then
               return;
            end if;
            T_16 := (Num * Coord_Scale) / Den;
         end;
      else
         --  Quadratic reduced discriminant: disc = b^2 - a*c
         declare
            Disc : constant I64 := B * B - A * C;
            Rt   : I64;
            T1   : I64;
            T2   : I64;

            function Div_T16 (Num, Den : I64) return I64 is
               N : I64 := Num;
               D : I64 := Den;
            begin
               if D < 0 then
                  N := -N;
                  D := -D;
               end if;
               if D = 0 or else N < 0 then
                  return -1;
               end if;
               while N > 2**45 loop
                  pragma Loop_Variant (Decreases => N);
                  N := N / 2;
                  D := D / 2;
               end loop;
               if D = 0 then
                  return -1;
               end if;
               return (N * Coord_Scale) / D;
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

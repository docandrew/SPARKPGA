------------------------------------------------------------------------------
--  SPARKPGA.Sensor_Fusion — Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Sensor_Fusion with SPARK_Mode is

   function Sensor_Ray_To_World
     (Sensor_Pose   : Motor;
      Local_Bearing : Vec3) return Ray
   is
   begin
      return
        (Start => Extract_Translation (Sensor_Pose),
         Dir   => Normalize (Apply (Sensor_Pose, Local_Bearing)));
   end Sensor_Ray_To_World;

   function Closest_Point_On_Ray (Pt : Point; R : Ray) return Point is
      Dx : constant I64 := (Raw (Pt.X) - Raw (R.Start.X)) / 2;
      Dy : constant I64 := (Raw (Pt.Y) - Raw (R.Start.Y)) / 2;
      Dz : constant I64 := (Raw (Pt.Z) - Raw (R.Start.Z)) / 2;
      T  : constant I64 :=
        (Dx * Raw (R.Dir.X) + Dy * Raw (R.Dir.Y) + Dz * Raw (R.Dir.Z)) / (Unit_Scale / 2);
   begin
      if T <= 0 then
         return R.Start;
      end if;
      return Advance (R.Start, R.Dir, To_Coord (T));
   end Closest_Point_On_Ray;

   procedure Triangulate_Rays
     (R1, R2     : Ray;
      Position   : out Point;
      Miss_Q     : out Quadrance;
      Valid      : out Boolean;
      Min_Spread : Spread := 0.00390625)
   is
      S_Cross : constant Spread := Vec_Spread (R1.Dir, R2.Dir);
      B       : constant Raw_Unit := Raw (Dot (R1.Dir, R2.Dir));
      W0x     : constant I64    := (Raw (R1.Start.X) - Raw (R2.Start.X)) / 2;
      W0y     : constant I64    := (Raw (R1.Start.Y) - Raw (R2.Start.Y)) / 2;
      W0z     : constant I64    := (Raw (R1.Start.Z) - Raw (R2.Start.Z)) / 2;
      D16     : constant I64    :=
        Clamp_I64
          ((W0x * Raw (R1.Dir.X) + W0y * Raw (R1.Dir.Y) + W0z * Raw (R1.Dir.Z)) / (Unit_Scale / 2),
           -2**32, 2**32);
      E16     : constant I64    :=
        Clamp_I64
          ((W0x * Raw (R2.Dir.X) + W0y * Raw (R2.Dir.Y) + W0z * Raw (R2.Dir.Z)) / (Unit_Scale / 2),
           -2**32, 2**32);
      B2      : constant I64    := (B * B) / Unit_Scale;
      Den28   : constant I64    := Unit_Scale - B2;
   begin
      Position := Origin;
      Miss_Q   := 0.0;
      Valid    := False;

      if Raw (S_Cross) < Raw (Min_Spread) or else Den28 < 1_024 then
         return;
      end if;

      declare
         Num1 : I64 := (B * E16) / Unit_Scale - D16;
         Num2 : I64 := E16 - (B * D16) / Unit_Scale;
         Den  : I64 := Den28;
         T1   : I64;
         T2   : I64;
      begin
         if Num1 <= 0 or else Num2 <= 0 then
            return;
         end if;

         while (Num1 > 2**34 or else Num2 > 2**34) and then Den > 2 loop
            pragma Loop_Variant (Decreases => Den);
            pragma Loop_Invariant (Num1 >= 0 and then Num2 >= 0);
            Num1 := Num1 / 2;
            Num2 := Num2 / 2;
            Den  := Den / 2;
         end loop;

         if Den <= 0 or else Num1 > 2**34 or else Num2 > 2**34 then
            return;
         end if;

         T1 := (Num1 * Unit_Scale) / Den;
         T2 := (Num2 * Unit_Scale) / Den;

         if T1 > Coord_Raw_Limit or else T2 > Coord_Raw_Limit then
            return;
         end if;

         declare
            P1 : constant Point := Advance (R1.Start, R1.Dir, To_Coord (T1));
            P2 : constant Point := Advance (R2.Start, R2.Dir, To_Coord (T2));
         begin
            Position := Midpoint (P1, P2);
            Miss_Q   := Point_Quadrance (P1, P2);
            Valid    := True;
         end;
      end;
   end Triangulate_Rays;

   procedure Trilaterate_3_Anchors
     (A1, A2, A3 : Point;
      R1, R2, R3 : Coord;
      Above_Side : Vec3;
      Position   : out Point;
      Residual_Q : out Quadrance;
      Valid      : out Boolean)
   is
      --  Construct orthonormal local frame on the anchor triangle (A1, A2, A3):
      --    ex = Normalize(A2 - A1), d = ||A2 - A1||
      --    v  = A3 - A1, i = v . ex, ez_raw = v - i*ex, ey = Normalize(ez_raw), j = v . ey
      --    ez = Normalize(Cross(ex, ey)) aligned with Above_Side
      --  Closed-form exact trilateration in local (x, y, z):
      --    x = (R1^2 - R2^2 + d^2) / (2*d)
      --    y = (R1^2 - R3^2 + i^2 + j^2 - 2*i*x) / (2*j)
      --    z = sqrt(max(0, R1^2 - x^2 - y^2))
      V12 : constant Point := A2 - A1;
      V13 : constant Point := A3 - A1;
      D   : constant Coord := Distance (A1, A2);
      D16 : constant I64   := Raw (D);
   begin
      Position   := Origin;
      Residual_Q := 0.0;
      Valid      := False;

      if D16 < 256 or else Raw (R1) <= 0 or else Raw (R2) <= 0 or else Raw (R3) <= 0 then
         return;
      end if;

      declare
         Ex : constant Vec3 := Normalize (V12);
         I16 : constant I64 :=
           Clamp_I64
             ((Raw (V13.X) * Raw (Ex.X) + Raw (V13.Y) * Raw (Ex.Y) + Raw (V13.Z) * Raw (Ex.Z))
              / Unit_Scale,
              -Coord_Raw_Limit, Coord_Raw_Limit);
         Perp : constant Point :=
           (X => To_Coord (Raw (V13.X) - (I16 * Raw (Ex.X)) / Unit_Scale),
            Y => To_Coord (Raw (V13.Y) - (I16 * Raw (Ex.Y)) / Unit_Scale),
            Z => To_Coord (Raw (V13.Z) - (I16 * Raw (Ex.Z)) / Unit_Scale));
         J   : constant Coord := Distance (Origin, Perp);
         J16 : constant I64   := Raw (J);
      begin
         if J16 < 256 then
            return; --  Anchors are collinear!
         end if;

         declare
            Ey  : constant Vec3 := Normalize (Perp);
            Ez0 : constant Vec3 := Normalize (Cross (Ex, Ey));
            Ez  : constant Vec3 := (if Raw (Dot (Ez0, Above_Side)) < 0 then -Ez0 else Ez0);

            --  Scale distances down by 2^5 (11.11 fixed-point, <= 2^26) so squares <= 2^52
            --  and all intermediate sums/products stay overflow-free in signed 64-bit:
            R1s   : constant I64 := Raw (R1) / 32;
            R2s   : constant I64 := Raw (R2) / 32;
            R3s   : constant I64 := Raw (R3) / 32;
            Ds    : constant I64 := D16 / 32;
            I_Val : constant I64 := I16 / 32;
            Js    : constant I64 := J16 / 32;

            X11 : constant I64 :=
              Clamp_I64 ((R1s * R1s - R2s * R2s + Ds * Ds) / (2 * Ds), -2**26, 2**26);
            Y11 : constant I64 :=
              Clamp_I64
                ((R1s * R1s - R3s * R3s + I_Val * I_Val + Js * Js - 2 * I_Val * X11) / (2 * Js),
                 -2**26, 2**26);
            Z2  : constant I64 := R1s * R1s - X11 * X11 - Y11 * Y11;
            Z11 : constant I64 := (if Z2 > 0 then Int_Sqrt_I64 (Z2) else 0);

            X16 : constant I64 := Clamp_I64 (X11 * 32, -Coord_Raw_Limit, Coord_Raw_Limit);
            Y16 : constant I64 := Clamp_I64 (Y11 * 32, -Coord_Raw_Limit, Coord_Raw_Limit);
            Z16 : constant I64 := Clamp_I64 (Z11 * 32, -Coord_Raw_Limit, Coord_Raw_Limit);

            P_Out : constant Point :=
              (X => To_Coord (Raw (A1.X) + (X16 * Raw (Ex.X) + Y16 * Raw (Ey.X) + Z16 * Raw (Ez.X))
                              / Unit_Scale),
               Y => To_Coord (Raw (A1.Y) + (X16 * Raw (Ex.Y) + Y16 * Raw (Ey.Y) + Z16 * Raw (Ez.Y))
                              / Unit_Scale),
               Z => To_Coord (Raw (A1.Z) + (X16 * Raw (Ex.Z) + Y16 * Raw (Ey.Z) + Z16 * Raw (Ez.Z))
                              / Unit_Scale));

            Q1 : constant I64 := abs (Raw (Point_Quadrance (P_Out, A1)) - Raw (R1) * Raw (R1));
            Q2 : constant I64 := abs (Raw (Point_Quadrance (P_Out, A2)) - Raw (R2) * Raw (R2));
            Q3 : constant I64 := abs (Raw (Point_Quadrance (P_Out, A3)) - Raw (R3) * Raw (R3));
            Max_Res : constant I64 :=
              (if Q1 >= Q2 and then Q1 >= Q3 then Q1
               elsif Q2 >= Q3 then Q2
               else Q3);
         begin
            Position   := P_Out;
            Residual_Q := To_Quadrance (Max_Res);
            Valid      := True;
         end;
      end;
   end Trilaterate_3_Anchors;

   ---------------------------------------------------------------------------
   --  Protected Airspace (Convex 64-Bit PGA Keep-Out Volume)
   ---------------------------------------------------------------------------

   function Make_Box_Zone (Min_Pt, Max_Pt : Point) return Protected_Zone is
      Z : Protected_Zone := Empty_Zone;
   begin
      Add_Plane (Z, Make_Plane (Min_Pt,  Axis_X));
      Add_Plane (Z, Make_Plane (Max_Pt, -Axis_X));
      Add_Plane (Z, Make_Plane (Min_Pt,  Axis_Y));
      Add_Plane (Z, Make_Plane (Max_Pt, -Axis_Y));
      Add_Plane (Z, Make_Plane (Min_Pt,  Axis_Z));
      Add_Plane (Z, Make_Plane (Max_Pt, -Axis_Z));
      return Z;
   end Make_Box_Zone;

   procedure Add_Plane (Z : in out Protected_Zone; Pl : Plane) is
   begin
      if Z.Count < Max_Zone_Planes then
         Z.Count := Z.Count + 1;
         Z.Planes (Z.Count) := Pl;
      end if;
   end Add_Plane;

   function Is_Inside_Zone (Z : Protected_Zone; Pt : Point) return Boolean is
   begin
      if Z.Count = 0 then
         return False;
      end if;
      for I in 1 .. Z.Count loop
         if Raw (Eval (Z.Planes (I), Pt)) < 0 then
            return False;
         end if;
      end loop;
      return True;
   end Is_Inside_Zone;

   procedure Evaluate_Zone_Threat
     (Z             : Protected_Zone;
      Trk           : Tracker_3D;
      Horizon_Ticks : Positive;
      Rate_Hz       : Sample_Rate_Hz;
      Alert         : out Zone_Alert)
   is
   begin
      Alert := No_Alert;
      if Z.Count = 0 or else not Trk.Initialized then
         return;
      end if;

      --  1. Instantaneous exact 64-bit intrusion check
      if Is_Inside_Zone (Z, Trk.Pos) then
         Alert :=
           (Level           => Alert_Intrusion,
            Ticks_To_Breach => 0,
            Entry_Point     => Trk.Pos);
         return;
      end if;

      --  2. Predictive convex keep-out breach test via exact PGA Cyrus-Beck
      --     half-space clipping of segment A = Pos -> B = Predict_Position!
      --     Clip parametric interval [T_Enter, T_Exit] in [0 .. 2^30] against
      --     every inward-pointing plane of Z. If T_Enter <= T_Exit, the
      --     trajectory enters Z at exact parameter T_Enter!
      declare
         A       : constant Point := Trk.Pos;
         B       : constant Point := Predict_Position (Trk, Horizon_Ticks, Rate_Hz);
         Scale30 : constant I64   := 2**30;
         T_Enter : Param_30       := 0;
         T_Exit  : Param_30       := Scale30;
      begin
         for I in 1 .. Z.Count loop
            declare
               DA    : constant I64 := Raw (Eval (Z.Planes (I), A)) / 2;
               DB    : constant I64 := Raw (Eval (Z.Planes (I), B)) / 2;
               Den   : I64          := DA - DB;
               Num   : I64          := DA;
               T_Hit : I64;
            begin
               if DA < 0 and then DB < 0 then
                  return;
               elsif DA < 0 and then DB >= 0 then
                  Den := -Den;
                  Num := -Num;
                  while Den > 2**32 or else abs Num > 2**32 loop
                     pragma Loop_Variant
                       (Decreases => (if Den >= abs Num then Den else abs Num));
                     pragma Loop_Invariant (Den >= 0 and then Num >= 0);
                     Den := Den / 2;
                     Num := Num / 2;
                  end loop;
                  if Den > 0 then
                     T_Hit := Clamp_I64 ((Num * Scale30) / Den, 0, Scale30);
                     if T_Hit > T_Enter then
                        T_Enter := Param_30 (T_Hit);
                     end if;
                  end if;
               elsif DA >= 0 and then DB < 0 then
                  while Den > 2**32 or else abs Num > 2**32 loop
                     pragma Loop_Variant
                       (Decreases => (if Den >= abs Num then Den else abs Num));
                     pragma Loop_Invariant (Den >= 0 and then Num >= 0);
                     Den := Den / 2;
                     Num := Num / 2;
                  end loop;
                  if Den > 0 then
                     T_Hit := Clamp_I64 ((Num * Scale30) / Den, 0, Scale30);
                     if T_Hit < T_Exit then
                        T_Exit := Param_30 (T_Hit);
                     end if;
                  end if;
               end if;
               if T_Enter > T_Exit then
                  return;
               end if;
            end;
         end loop;

         declare
            DX    : constant Raw_Delta_Coord := Raw (B.X) - Raw (A.X);
            DY    : constant Raw_Delta_Coord := Raw (B.Y) - Raw (A.Y);
            DZ    : constant Raw_Delta_Coord := Raw (B.Z) - Raw (A.Z);
            Entry_Pt : constant Point :=
              (X => To_Coord (Raw (A.X) + (DX * T_Enter) / Scale30),
               Y => To_Coord (Raw (A.Y) + (DY * T_Enter) / Scale30),
               Z => To_Coord (Raw (A.Z) + (DZ * T_Enter) / Scale30));
            Ticks : constant I64 := (I64 (Horizon_Ticks) * T_Enter + Scale30 / 2) / Scale30;
         begin
            Alert :=
              (Level           => Alert_Predicted_Breach,
               Ticks_To_Breach => Natural (Clamp_I64 (Ticks, 1, I64 (Horizon_Ticks))),
               Entry_Point     => Entry_Pt);
         end;
      end;
   end Evaluate_Zone_Threat;

   procedure Check_Ray_Safety
     (Z         : Protected_Zone;
      Beam      : Ray;
      Max_Range : Nonneg_Coord;
      Result    : out Beam_Safety_Result)
   is
      A       : constant Point := Beam.Start;
      B       : constant Point := Advance (Beam.Start, Beam.Dir, Max_Range);
      Scale30 : constant I64   := 2**30;
      T_Enter : Param_30       := 0;
      T_Exit  : Param_30       := Scale30;
   begin
      Result := Beam_Clear;
      if Z.Count = 0 then
         return;
      end if;

      for I in 1 .. Z.Count loop
         declare
            DA    : constant I64 := Raw (Eval (Z.Planes (I), A)) / 2;
            DB    : constant I64 := Raw (Eval (Z.Planes (I), B)) / 2;
            Den   : I64          := DA - DB;
            Num   : I64          := DA;
            T_Hit : I64;
         begin
            if DA < 0 and then DB < 0 then
               return;
            elsif DA < 0 and then DB >= 0 then
               Den := -Den;
               Num := -Num;
               while Den > 2**32 or else abs Num > 2**32 loop
                  pragma Loop_Variant
                    (Decreases => (if Den >= abs Num then Den else abs Num));
                  pragma Loop_Invariant (Den >= 0 and then Num >= 0);
                  Den := Den / 2;
                  Num := Num / 2;
               end loop;
               if Den > 0 then
                  T_Hit := Clamp_I64 ((Num * Scale30) / Den, 0, Scale30);
                  if T_Hit > T_Enter then
                     T_Enter := Param_30 (T_Hit);
                  end if;
               end if;
            elsif DA >= 0 and then DB < 0 then
               while Den > 2**32 or else abs Num > 2**32 loop
                  pragma Loop_Variant
                    (Decreases => (if Den >= abs Num then Den else abs Num));
                  pragma Loop_Invariant (Den >= 0 and then Num >= 0);
                  Den := Den / 2;
                  Num := Num / 2;
               end loop;
               if Den > 0 then
                  T_Hit := Clamp_I64 ((Num * Scale30) / Den, 0, Scale30);
                  if T_Hit < T_Exit then
                     T_Exit := Param_30 (T_Hit);
                  end if;
               end if;
            end if;
            if T_Enter > T_Exit then
               return;
            end if;
         end;
      end loop;

      declare
         DX  : constant Raw_Delta_Coord := Raw (B.X) - Raw (A.X);
         DY  : constant Raw_Delta_Coord := Raw (B.Y) - Raw (A.Y);
         DZ  : constant Raw_Delta_Coord := Raw (B.Z) - Raw (A.Z);
         Rng : constant Raw_Coord       := Raw (Max_Range);
      begin
         Result :=
           (Intersects  => True,
            Entry_Dist  => To_Coord ((Rng * T_Enter) / Scale30),
            Exit_Dist   => To_Coord ((Rng * T_Exit) / Scale30),
            Entry_Point =>
              (X => To_Coord (Raw (A.X) + (DX * T_Enter) / Scale30),
               Y => To_Coord (Raw (A.Y) + (DY * T_Enter) / Scale30),
               Z => To_Coord (Raw (A.Z) + (DZ * T_Enter) / Scale30)));
      end;
   end Check_Ray_Safety;

   ---------------------------------------------------------------------------
   --  Multi-Target Tracker & Heterogeneous Sensor Fusion
   ---------------------------------------------------------------------------

   function Create (Config : Fusion_Config := Default_Fusion_Config) return Multi_Tracker is
      M : Multi_Tracker;
   begin
      M.Config := Config;
      for I in Track_Slot_Index loop
         M.Tracks (I).State := Create (Config.Tracker_Cfg);
      end loop;
      return M;
   end Create;

   procedure Begin_Frame
     (M       : in out Multi_Tracker;
      Rate_Hz : Sample_Rate_Hz)
   is
   begin
      for I in Track_Slot_Index loop
         M.Tracks (I).Updated_Frame := False;
         if M.Tracks (I).Status /= Track_Empty then
            Predict (M.Tracks (I).State, Rate_Hz);
         end if;
      end loop;
   end Begin_Frame;

   procedure Apply_Track_Hit
     (Entry_Rec : in out Track_Entry;
      Meas      : Point;
      Rate_Hz   : Sample_Rate_Hz;
      Confirm_N : Positive)
   is
      Hz    : constant Rate_I64 := I64 (Rate_Hz);
      Alpha : constant I64      := Clamp_I64 (Raw (Entry_Rec.State.Config.Alpha), 0, Unit_Scale);
      Beta  : constant I64      := Clamp_I64 (Raw (Entry_Rec.State.Config.Beta),  0, Unit_Scale);
      Res_P : constant Point    := Meas - Entry_Rec.State.Pos;
      Rx    : constant Raw_Coord := Raw (Res_P.X);
      Ry    : constant Raw_Coord := Raw (Res_P.Y);
      Rz    : constant Raw_Coord := Raw (Res_P.Z);
      Dvx   : constant I64      :=
        Clamp_I64 (((Beta * Rx) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
      Dvy   : constant I64      :=
        Clamp_I64 (((Beta * Ry) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
      Dvz   : constant I64      :=
        Clamp_I64 (((Beta * Rz) / Unit_Scale) * Hz, -Coord_Raw_Limit, Coord_Raw_Limit);
   begin
      --  Note: Begin_Frame already called Predict, so apply innovation directly!
      Entry_Rec.State.Last_Residual := Norm_Quadrance (Res_P);
      Entry_Rec.State.Last_Accepted := True;

      Entry_Rec.State.Pos :=
        (X => To_Coord (Raw (Entry_Rec.State.Pos.X) + (Alpha * Rx) / Unit_Scale),
         Y => To_Coord (Raw (Entry_Rec.State.Pos.Y) + (Alpha * Ry) / Unit_Scale),
         Z => To_Coord (Raw (Entry_Rec.State.Pos.Z) + (Alpha * Rz) / Unit_Scale));

      Entry_Rec.State.Vel :=
        (X => To_Coord (Raw (Entry_Rec.State.Vel.X) + Dvx),
         Y => To_Coord (Raw (Entry_Rec.State.Vel.Y) + Dvy),
         Z => To_Coord (Raw (Entry_Rec.State.Vel.Z) + Dvz));

      if Entry_Rec.State.Update_Count < Natural'Last then
         Entry_Rec.State.Update_Count := Entry_Rec.State.Update_Count + 1;
      end if;
      if Entry_Rec.Hit_Count < Natural'Last then
         Entry_Rec.Hit_Count := Entry_Rec.Hit_Count + 1;
      end if;
      Entry_Rec.Miss_Streak   := 0;
      Entry_Rec.Updated_Frame := True;

      if Entry_Rec.Hit_Count >= Confirm_N then
         Entry_Rec.Status := Track_Confirmed;
      elsif Entry_Rec.Status = Track_Coasting then
         Entry_Rec.Status := Track_Confirmed;
      end if;
   end Apply_Track_Hit;

   procedure Ingest_Position
     (M             : in out Multi_Tracker;
      Meas          : Point;
      Rate_Hz       : Sample_Rate_Hz;
      Assigned_Slot : out Track_Slot_Count)
   is
      Best_Slot : Track_Slot_Count := 0;
      Best_Q    : I64              := Raw (M.Config.Assoc_Gate_Q) + 1;
      Free_Slot : Track_Slot_Count := 0;
   begin
      for I in Track_Slot_Index loop
         if M.Tracks (I).Status = Track_Empty then
            if Free_Slot = 0 then
               Free_Slot := I;
            end if;
         elsif not M.Tracks (I).Updated_Frame then
            declare
               Q : constant I64 := Raw (Point_Quadrance (M.Tracks (I).State.Pos, Meas));
            begin
               if Q < Best_Q then
                  Best_Q    := Q;
                  Best_Slot := I;
               end if;
            end;
         end if;
      end loop;

      if Best_Slot /= 0 then
         Apply_Track_Hit (M.Tracks (Best_Slot), Meas, Rate_Hz, M.Config.Confirm_Hits);
         Assigned_Slot := Best_Slot;
      elsif Free_Slot /= 0 then
         M.Tracks (Free_Slot).ID            := M.Next_ID;
         M.Tracks (Free_Slot).Status        :=
           (if M.Config.Confirm_Hits = 1 then Track_Confirmed else Track_Tentative);
         M.Tracks (Free_Slot).State         := Create (M.Config.Tracker_Cfg);
         Reset (M.Tracks (Free_Slot).State, Meas, Origin);
         M.Tracks (Free_Slot).Hit_Count     := 1;
         M.Tracks (Free_Slot).Miss_Streak   := 0;
         M.Tracks (Free_Slot).Updated_Frame := True;
         M.Tracks (Free_Slot).Alert         := No_Alert;
         if M.Next_ID < Positive'Last then
            M.Next_ID := M.Next_ID + 1;
         end if;
         Assigned_Slot := Free_Slot;
      else
         Assigned_Slot := 0;
      end if;
   end Ingest_Position;

   procedure Ingest_Bearing
     (M            : in out Multi_Tracker;
      Sensor_Ray   : Ray;
      Rate_Hz      : Sample_Rate_Hz;
      Matched_Slot : out Track_Slot_Count)
   is
      Best_Slot : Track_Slot_Count := 0;
      Best_S    : I64              := Raw (M.Config.Bearing_Gate_S) + 1;
   begin
      for I in Track_Slot_Index loop
         if M.Tracks (I).Status /= Track_Empty and then not M.Tracks (I).Updated_Frame then
            declare
               Rel : constant Point := M.Tracks (I).State.Pos - Sensor_Ray.Start;
               Dot_Fwd : constant I64 :=
                 (Raw (Rel.X) * Raw (Sensor_Ray.Dir.X)
                + Raw (Rel.Y) * Raw (Sensor_Ray.Dir.Y)
                + Raw (Rel.Z) * Raw (Sensor_Ray.Dir.Z)) / Unit_Scale;
            begin
               if Dot_Fwd > 0 then
                  declare
                     LOS : constant Vec3 := Normalize (Rel);
                     S   : constant I64  := Raw (Vec_Spread (LOS, Sensor_Ray.Dir));
                  begin
                     if S < Best_S then
                        Best_S    := S;
                        Best_Slot := I;
                     end if;
                  end;
               end if;
            end;
         end if;
      end loop;

      if Best_Slot /= 0 then
         declare
            --  Fuse perpendicular residual by projecting predicted position onto the ray!
            Pseudo_Fix : constant Point :=
              Closest_Point_On_Ray (M.Tracks (Best_Slot).State.Pos, Sensor_Ray);
         begin
            Apply_Track_Hit (M.Tracks (Best_Slot), Pseudo_Fix, Rate_Hz, M.Config.Confirm_Hits);
         end;
      end if;
      Matched_Slot := Best_Slot;
   end Ingest_Bearing;

   procedure Ingest_Bearing_Pair
     (M             : in out Multi_Tracker;
      R1, R2        : Ray;
      Max_Miss_Q    : Quadrance;
      Rate_Hz       : Sample_Rate_Hz;
      Assigned_Slot : out Track_Slot_Count;
      Triangulated  : out Boolean)
   is
      Pos    : Point;
      Miss_Q : Quadrance;
      Ok     : Boolean;
   begin
      Triangulate_Rays (R1, R2, Pos, Miss_Q, Ok);
      if Ok and then Raw (Miss_Q) <= Raw (Max_Miss_Q) then
         Ingest_Position (M, Pos, Rate_Hz, Assigned_Slot);
         Triangulated := True;
      else
         Assigned_Slot := 0;
         Triangulated  := False;
      end if;
   end Ingest_Bearing_Pair;

   procedure End_Frame
     (M             : in out Multi_Tracker;
      Zone          : Protected_Zone;
      Horizon_Ticks : Positive;
      Rate_Hz       : Sample_Rate_Hz)
   is
      Conf_N   : Track_Slot_Count := 0;
      Intr_N   : Track_Slot_Count := 0;
      Warn_N   : Track_Slot_Count := 0;
      Top_Slot : Track_Slot_Count := 0;
      Top_Lvl  : Zone_Alert_Level := Alert_Clear;
      Top_TTB  : Natural          := Natural'Last;
   begin
      for I in Track_Slot_Index loop
         pragma Loop_Invariant (Conf_N < I and then Intr_N < I and then Warn_N < I);
         if M.Tracks (I).Status /= Track_Empty then
            if not M.Tracks (I).Updated_Frame then
               if M.Tracks (I).Miss_Streak < Natural'Last then
                  M.Tracks (I).Miss_Streak := M.Tracks (I).Miss_Streak + 1;
               end if;
               if M.Tracks (I).Status = Track_Tentative
                 and then M.Tracks (I).Miss_Streak >= 2
               then
                  M.Tracks (I).Status := Track_Empty;
                  M.Tracks (I).Alert  := No_Alert;
               elsif M.Tracks (I).Miss_Streak > M.Config.Max_Coast_Frames then
                  M.Tracks (I).Status := Track_Empty;
                  M.Tracks (I).Alert  := No_Alert;
               elsif M.Tracks (I).Status = Track_Confirmed then
                  M.Tracks (I).Status := Track_Coasting;
               end if;
            end if;

            if M.Tracks (I).Status in Track_Confirmed | Track_Coasting then
               Conf_N := Conf_N + 1;
               Evaluate_Zone_Threat
                 (Zone, M.Tracks (I).State, Horizon_Ticks, Rate_Hz, M.Tracks (I).Alert);

               case M.Tracks (I).Alert.Level is
                  when Alert_Intrusion =>
                     Intr_N := Intr_N + 1;
                     if Top_Lvl /= Alert_Intrusion then
                        Top_Lvl  := Alert_Intrusion;
                        Top_Slot := I;
                        Top_TTB  := 0;
                     end if;
                  when Alert_Predicted_Breach =>
                     Warn_N := Warn_N + 1;
                     if Top_Lvl = Alert_Clear
                       or else (Top_Lvl = Alert_Predicted_Breach
                                and then M.Tracks (I).Alert.Ticks_To_Breach < Top_TTB)
                     then
                        Top_Lvl  := Alert_Predicted_Breach;
                        Top_Slot := I;
                        Top_TTB  := M.Tracks (I).Alert.Ticks_To_Breach;
                     end if;
                  when Alert_Clear =>
                     null;
               end case;
            else
               M.Tracks (I).Alert := No_Alert;
            end if;
         end if;
      end loop;

      M.Confirmed_Count      := Conf_N;
      M.Intrusion_Count      := Intr_N;
      M.Breach_Warning_Count := Warn_N;
      M.Highest_Threat_Slot  := Top_Slot;
   end End_Frame;

end SPARKPGA.Sensor_Fusion;

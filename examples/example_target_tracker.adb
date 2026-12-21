------------------------------------------------------------------------------
--  SPARKPGA Example: Zero-FPU 3D Moving Target Tracker & Lead-Intercept
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;        use type Interfaces.Integer_64;
with SPARKPGA;          use SPARKPGA;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;
with SPARKPGA.Tracking;

procedure Example_Target_Tracker is
   package IO  renames Ada.Text_IO;
   package Trk renames SPARKPGA.Tracking;

   Hz : constant Sample_Rate_Hz := 50;
   T  : Trk.Tracker_3D :=
     Trk.Create ((Alpha => 0.30, Beta => 0.05, Gamma => 0.0, Max_Gate_Q => 16.0));
   Aim : Point;
   TTI : Natural;
   Ok  : Boolean;
begin
   IO.Put_Line ("=== SPARKPGA Example: 3D Target Tracker & Lead Intercept ===");

   --  Feed 100 periodic detections (2 s at 50 Hz) of a target cruising at (12, 1, -4) m/s
   for K in 0 .. 100 loop
      declare
         P : constant Point :=
           (X => To_Coord (Raw (Coord'(20.0)) + (I64 (K) * Raw (Coord'(12.0))) / I64 (Hz)),
            Y => To_Coord (Raw (Coord'(15.0)) + (I64 (K) * Raw (Coord'(1.0)))  / I64 (Hz)),
            Z => To_Coord (Raw (Coord'(80.0)) + (I64 (K) * Raw (Coord'(-4.0))) / I64 (Hz)));
      begin
         if K = 42 then
            Trk.Update (T, (999.0, 999.0, 999.0), Hz); --  Glitch detection rejected by gate
         else
            Trk.Update (T, P, Hz);
         end if;
      end;
   end loop;

   IO.Put_Line ("  Estimated Pos: (" & T.Pos.X'Image & "," & T.Pos.Y'Image & "," & T.Pos.Z'Image & ")");
   IO.Put_Line ("  Estimated Vel: (" & T.Vel.X'Image & "," & T.Vel.Y'Image & "," & T.Vel.Z'Image & ")");
   IO.Put_Line ("  Outliers rejected:" & Natural'Image (T.Rejected_Count));

   --  Solve 3D intercept for a 30 m/s pursuer starting at Origin
   Trk.Solve_Intercept
     (Chaser_Pos   => Origin,
      Chaser_Speed => 30.0,
      Target_Pos   => T.Pos,
      Target_Vel   => T.Vel,
      Rate_Hz      => Hz,
      Aim_Point    => Aim,
      TTI_Ticks    => TTI,
      Solvable     => Ok);

   if Ok then
      declare
         Gimbal : constant Rotor := Trk.Aim_Rotor (Origin, Axis_Z, Aim);
         Boresight : constant Vec3 := Apply (Gimbal, Axis_Z);
      begin
         IO.Put_Line ("  Intercept TTI:" & Natural'Image (TTI) & " ticks (@50 Hz)");
         IO.Put_Line ("  Lead Aim Pt:  (" & Aim.X'Image & "," & Aim.Y'Image & "," & Aim.Z'Image & ")");
         IO.Put_Line ("  Aim Dir:      (" & Boresight.X'Image & "," & Boresight.Y'Image
                      & "," & Boresight.Z'Image & ")");
      end;
   end if;
end Example_Target_Tracker;

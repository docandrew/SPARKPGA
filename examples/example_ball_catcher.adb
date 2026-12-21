------------------------------------------------------------------------------
--  SPARKPGA Example: Zero-FPU Ball-Catching Robot Arm (Tracking + CCD IK)
--
--  Demonstrates fusing 3D parabolic tracking with 4-link PGA inverse kinematics:
--    1. Stereo cameras triangulate a pitched baseball flying under gravity
--    2. Alpha-Beta-Gamma tracker learns (Pos, Vel, Acc) in pure fixed-point
--    3. Predict_Position forecasts where the ball crosses the arm's catch plane
--    4. SPARKPGA.Kinematics.Solve_CCD_IK drives a 4-link robot arm to the
--       exact intercept point with Rational Trig Clamp_Slope joint limits!
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;             use type Interfaces.Integer_64;
with SPARKPGA;               use SPARKPGA;
with SPARKPGA.Geometry;      use SPARKPGA.Geometry;
with SPARKPGA.Motors;
with SPARKPGA.Tracking;
with SPARKPGA.Sensor_Fusion;
with SPARKPGA.Kinematics;

procedure Example_Ball_Catcher is
   package IO  renames Ada.Text_IO;
   package Trk renames SPARKPGA.Tracking;
   package Fus renames SPARKPGA.Sensor_Fusion;
   package Kin renames SPARKPGA.Kinematics;

   Hz    : constant Sample_Rate_Hz := 100;
   Cam_L : constant Point := (-3.0, 2.2, 1.5);
   Cam_R : constant Point := ( 3.0, 2.2, 1.5);

   --  4-link robot arm mounted at (0, 0, 0) with 2.4 m total reach
   Specs : constant Kin.Link_Spec_Array :=
     [1 => Kin.Ball_Link (0.75, 1.6),
      2 => Kin.Ball_Link (0.65, 1.6),
      3 => Kin.Ball_Link (0.55, 1.6),
      4 => Kin.Ball_Link (0.45, 1.6),
      others => Kin.Ball_Link (0.0, 1.0)];
   Arm   : Kin.Arm_Chain := Kin.Create (SPARKPGA.Motors.Identity, 4, Specs);

   --  ABG tracker with Gamma > 0 so it estimates gravitational acceleration!
   Ball_Trk : Trk.Tracker_3D :=
     Trk.Create ((Alpha => 0.50, Beta => 0.1875, Gamma => 0.03125, Max_Gate_Q => 0.0));

   --  Pitcher at (-0.6, 1.2, 9.0) throwing toward catch plane Z = 0.0 in 0.90 s
   --  with gravity g = -9.8 m/s^2:
   --    x(t) = -0.6 + 1.5 * t
   --    y(t) =  1.2 + 4.7 * t - 4.9 * t^2   (peaks ~2.33 m, arrives ~1.46 m at t=0.90 s)
   --    z(t) =  9.0 - 10.0 * t              (arrives at Z = 0.0 at t = 0.90 s)
   function True_Ball (Tick : Natural) return Point is
      T  : constant I64 := I64 (Tick);
      X  : constant I64 := Raw (Coord'(-0.6)) + (Raw (Coord'(1.5)) * T) / I64 (Hz);
      Y  : constant I64 :=
        Raw (Coord'(1.2))
        + (Raw (Coord'(4.7)) * T) / I64 (Hz)
        - (((Raw (Coord'(4.9)) * T) / I64 (Hz)) * T) / I64 (Hz);
      Z  : constant I64 := Raw (Coord'(9.0)) - (Raw (Coord'(10.0)) * T) / I64 (Hz);
   begin
      return (X => To_Coord (X), Y => To_Coord (Y), Z => To_Coord (Z));
   end True_Ball;

   Catch_Target : Point := (0.0, 1.6, 0.0);
begin
   IO.Put_Line ("=== SPARKPGA Example: Zero-FPU Ball-Catching Robot Arm ===");

   for K in 0 .. 90 loop
      declare
         B_True : constant Point := True_Ball (K);
         R_L    : constant Ray   := (Start => Cam_L, Dir => Normalize (B_True - Cam_L));
         R_R    : constant Ray   := (Start => Cam_R, Dir => Normalize (B_True - Cam_R));
         Meas   : Point;
         Miss_Q : Quadrance;
         Ok     : Boolean;
      begin
         Fus.Triangulate_Rays (R_L, R_R, Meas, Miss_Q, Ok);
         if Ok then
            Trk.Update (Ball_Trk, Meas, Hz);
         end if;

         --  Forecast intercept with Z = 0 catch plane once velocity is established
         if K >= 10 and then Ball_Trk.Vel.Z < -1.0 then
            declare
               Rem_Ticks : constant I64 :=
                 Clamp_I64 ((Raw (Ball_Trk.Pos.Z) * I64 (Hz)) / (-Raw (Ball_Trk.Vel.Z)), 0, 100);
            begin
               Catch_Target :=
                 Trk.Predict_Position (Ball_Trk, Lead_Ticks => Natural (Rem_Ticks), Rate_Hz => Hz);
               Catch_Target.Z := 0.0;
            end;
         end if;

         Kin.Solve_CCD_IK (Arm, Catch_Target, Iterations => 6, Damping => 0.625);

         if K in 30 | 60 | 90 then
            declare
               Tip : constant Point := Kin.End_Effector (Arm);
               Err : constant Coord := Distance (Tip, B_True);
            begin
               IO.Put_Line
                 ("  t=" & Natural'Image (K * 10) & " ms | ball=("
                  & Coord'Image (B_True.X) & "," & Coord'Image (B_True.Y) & ","
                  & Coord'Image (B_True.Z) & ") | mitt=("
                  & Coord'Image (Tip.X) & "," & Coord'Image (Tip.Y) & ","
                  & Coord'Image (Tip.Z) & ") | dist=" & Coord'Image (Err) & " m");
            end;
         end if;
      end;
   end loop;
end Example_Ball_Catcher;

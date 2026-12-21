------------------------------------------------------------------------------
--  SPARKPGA Comprehensive Test Suite
--  Exercises all 9 packages and asserts mathematical & control invariants.
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;          use Interfaces;
with SPARKPGA;            use SPARKPGA;
with SPARKPGA.Geometry;   use SPARKPGA.Geometry;
with SPARKPGA.Rotors;     use SPARKPGA.Rotors;
with SPARKPGA.Motors;     use SPARKPGA.Motors;
with SPARKPGA.Estimators;
with SPARKPGA.Tracking;
with SPARKPGA.Control;
with SPARKPGA.Sensor_Fusion;
with SPARKPGA.Kinematics;

procedure Test_SPARKPGA is
   package IO  renames Ada.Text_IO;
   package Rot renames SPARKPGA.Rotors;
   package Mot renames SPARKPGA.Motors;
   package Est renames SPARKPGA.Estimators;
   package Trk renames SPARKPGA.Tracking;
   package Ctl renames SPARKPGA.Control;
   package Fus renames SPARKPGA.Sensor_Fusion;
   package Kin renames SPARKPGA.Kinematics;

   Passed : Natural := 0;

   procedure Check (Cond : Boolean; Label : String) is
   begin
      if not Cond then
         IO.Put_Line ("FAIL: " & Label);
         raise Program_Error with "Test failed: " & Label;
      end if;
      Passed := Passed + 1;
   end Check;

   function Near_Coord (A, B, Tol : Coord) return Boolean is
     (abs (Raw (A) - Raw (B)) <= Raw (Tol));

   function Near_Unit (A, B, Tol : Unit) return Boolean is
     (abs (Raw (A) - Raw (B)) <= Raw (Tol));

   function Near_Point (A, B : Point; Tol : Coord) return Boolean is
     (Near_Coord (A.X, B.X, Tol)
      and then Near_Coord (A.Y, B.Y, Tol)
      and then Near_Coord (A.Z, B.Z, Tol));

   function Near_Vec (A, B : Vec3; Tol : Unit) return Boolean is
     (Near_Unit (A.X, B.X, Tol)
      and then Near_Unit (A.Y, B.Y, Tol)
      and then Near_Unit (A.Z, B.Z, Tol));

   procedure Test_Core is
   begin
      --  Exact 64-bit integer square root
      Check (Int_Sqrt (0) = 0, "Int_Sqrt(0)");
      Check (Int_Sqrt (1) = 1, "Int_Sqrt(1)");
      Check (Int_Sqrt (144) = 12, "Int_Sqrt(144)");
      Check (Int_Sqrt (1_000_000_000_000) = 1_000_000, "Int_Sqrt(1e12)");
      Check (Int_Sqrt (U64'Last) = U32'Last, "Int_Sqrt(U64'Last)");

      --  Sin / Cos cardinal turns and Pythagorean identity
      Check (Near_Unit (Sin (0), 0.0, 0.0001), "Sin(0)");
      Check (Near_Unit (Cos (0), 1.0, 0.0001), "Cos(0)");
      Check (Near_Unit (Sin (Quarter_Turn), 1.0, 0.0001), "Sin(tau/4)");
      Check (Near_Unit (Cos (Quarter_Turn), 0.0, 0.0001), "Cos(tau/4)");
      Check (Near_Unit (Sin (Half_Turn), 0.0, 0.0001), "Sin(tau/2)");
      Check (Near_Unit (Cos (Half_Turn), -1.0, 0.0001), "Cos(tau/2)");

      for Deg in 0 .. 359 loop
         declare
            A  : constant Turn := Degrees_To_Turn (Deg);
            S  : constant I64  := Raw (Sin (A));
            C  : constant I64  := Raw (Cos (A));
            S2 : constant I64  := (S * S + C * C) / Unit_Scale;
         begin
            Check (abs (S2 - Unit_Scale) < 8_000, "Sin^2 + Cos^2 = 1");
         end;
      end loop;

      --  Octant rational Atan2_Turn accuracy across all 4 quadrants
      Check (Atan2_Turn (0.0, 10.0) = 0, "Atan2(0, +X)");
      Check (abs (Integer (Turn_To_Degrees (Atan2_Turn (10.0, 10.0))) - 45) <= 1, "Atan2(45 deg)");
      Check (Turn_To_Degrees (Atan2_Turn (10.0, 0.0)) = 90, "Atan2(90 deg)");
      Check (Turn_To_Degrees (Atan2_Turn (0.0, -10.0)) = 180, "Atan2(180 deg)");
      Check (Turn_To_Degrees (Atan2_Turn (-10.0, 0.0)) = 270, "Atan2(270 deg)");
      Check (abs (Integer (Turn_To_Degrees (Atan2_Turn (-10.0, 10.0))) - 315) <= 1, "Atan2(315 deg)");

      --  Saturation safety (no Constraint_Error on huge raw inputs)
      Check (To_Coord (I64'Last) = 32_767.0, "To_Coord saturate high");
      Check (To_Coord (I64'First) = -32_767.0, "To_Coord saturate low");
      Check (To_Spread (-100) = 0.0 and then To_Spread (Spread_Scale * 2) = 1.0, "To_Spread clamp");
   end Test_Core;

   procedure Test_Geometry is
      A   : constant Point := (1.0, 2.0, 3.0);
      B   : constant Point := (4.0, 6.0, 3.0);
      Pl  : constant Plane := Make_Plane ((0.0, 5.0, 0.0), Axis_Y);
      Hit : Point;
      T   : Coord;
      Ok  : Boolean;
   begin
      --  3-4-5 triangle: Quadrance = 25.0 exact, Distance = 5.0 exact
      Check (Point_Quadrance (A, B) = 25.0, "Exact Point_Quadrance 3-4-5");
      Check (Distance (A, B) = 5.0, "Exact Distance 3-4-5");

      --  Wildberger fundamental identity: Spread(u, v) + Cross(u, v) = 1
      declare
         U : constant Vec3   := Normalize (3.0, 4.0, 5.0);
         V : constant Vec3   := Normalize (-2.0, 5.0, 1.0);
         S : constant Spread := Vec_Spread (U, V);
         C : constant Spread := Vec_Cross (U, V);
      begin
         Check (abs (Raw (S) + Raw (C) - Spread_Scale) < 100_000, "Spread + Cross = 1");
         Check (Vec_Spread (Axis_X, Axis_Y) = 1.0, "Perp Spread = 1");
         Check (Vec_Cross (Axis_X, Axis_Y) = 0.0, "Perp Cross = 0");
      end;

      --  Plane sidedness, projection, segment meet, ray-plane & ray-sphere meet
      Check (Signed_Distance (Pl, (10.0, 8.0, -4.0)) = 3.0, "Plane Signed_Distance +3");
      Check (Signed_Distance (Pl, (10.0, 2.0, -4.0)) = -3.0, "Plane Signed_Distance -3");
      Check (Near_Point (Project_Onto_Plane ((3.0, 11.0, -7.0), Pl), (3.0, 5.0, -7.0), 0.001),
             "Project_Onto_Plane");

      Meet_Segment_Plane ((0.0, 2.0, 0.0), (6.0, 8.0, 0.0), Pl, Hit, Ok);
      Check (Ok and then Near_Point (Hit, (3.0, 5.0, 0.0), 0.002), "Meet_Segment_Plane");

      Meet_Ray_Plane ((Start => (0.0, 10.0, 0.0), Dir => (0.0, -1.0, 0.0)), Pl, Hit, T, Ok);
      Check (Ok and then Near_Coord (T, 5.0, 0.002)
             and then Near_Point (Hit, (0.0, 5.0, 0.0), 0.002), "Meet_Ray_Plane");

      Meet_Ray_Sphere
        (R => (Start => (0.0, 0.0, -10.0), Dir => Axis_Z),
         Center => Origin, Radius => 2.0, Hit => Hit, T_Dist => T, Intersected => Ok);
      Check (Ok and then Near_Coord (T, 8.0, 0.002)
             and then Near_Point (Hit, (0.0, 0.0, -2.0), 0.002), "Meet_Ray_Sphere");

      Check (Near_Point (Closest_Point_On_Segment ((3.0, 4.0, 0.0), Origin, (10.0, 0.0, 0.0)),
                         (3.0, 0.0, 0.0), 0.002), "Closest_Point_On_Segment");
   end Test_Geometry;

   procedure Test_Rotors_And_Motors is
      R90 : constant Rotor := From_Axis_Turn (Axis_Z, Quarter_Turn);
      R_I : constant Rotor := R90 * Rev (R90);
      V1  : constant Vec3  := Apply (R90, Axis_X);
   begin
      --  90 deg CCW around +Z maps +X -> +Y
      Check (Near_Vec (V1, Axis_Y, 0.001), "Rotor 90 deg +X -> +Y");
      Check (Near_Unit (R_I.S, 1.0, 0.0001) and then Near_Unit (R_I.E12, 0.0, 0.0001),
             "R * ~R = Identity");

      --  Weierstrass rational slope tan(90/2) = 1.0 matches 90 deg rotation
      declare
         Rw : constant Rotor := From_Axis_Slope (Axis_Z, 1.0);
      begin
         Check (Near_Vec (Apply (Rw, Axis_X), Axis_Y, 0.001), "From_Axis_Slope 90 deg");
      end;

      --  From_To normal and antiparallel (180 deg)
      declare
         U    : constant Vec3  := Normalize (1.0, 2.0, 3.0);
         W    : constant Vec3  := Normalize (-3.0, 1.0, 2.0);
         R_UW : constant Rotor := From_To (U, W);
         R180 : constant Rotor := From_To (Axis_X, -Axis_X);
      begin
         Check (Near_Vec (Apply (R_UW, U), W, 0.002), "Rotor From_To general");
         Check (Near_Vec (Apply (R180, Axis_X), -Axis_X, 0.002), "Rotor From_To antiparallel");
      end;

      --  1,000 consecutive angular integration steps preserve unit norm via Newton Renormalize
      declare
         R : Rotor := Rot.Identity;
         W : constant Point := (0.7, -1.2, 0.9);
      begin
         for Step in 1 .. 1_000 loop
            R := Renormalize (R * From_Angular_Step (W, 256));
         end loop;
         Check (Near_Unit (Norm_Sq (R), 1.0, 0.0001), "1000-step Spin(3) unit norm");
      end;

      --  Axis_Error sign convention & Nlerp midpoint
      declare
         R_Tgt : constant Rotor := From_Axis_Turn (Axis_X, Degrees_To_Turn (20));
         Err   : constant Point := Axis_Error (Rot.Identity, R_Tgt);
         Mid   : constant Rotor := Nlerp (Rot.Identity, R90, 0.5);
         Vm    : constant Vec3  := Apply (Mid, Axis_X);
      begin
         Check (Err.X > 0.30 and then Err.X < 0.38, "Axis_Error +20 deg ~= +0.349 rad");
         Check (Near_Unit (Vm.X, 0.7071, 0.002) and then Near_Unit (Vm.Y, 0.7071, 0.002),
                "Nlerp 45 deg midpoint");
      end;

      --  Motor composition, exact reversion inverse, Point/Plane/Ray transform, Blend
      declare
         M1  : constant Motor := From_Pose ((10.0, -5.0, 3.0), R90);
         M2  : constant Motor := From_Pose ((2.0, 4.0, -1.0), From_Axis_Turn (Axis_Y, Degrees_To_Turn (30)));
         Mc  : constant Motor := M1 * M2;
         P0  : constant Point := (3.0, -2.0, 7.0);
         P1  : constant Point := Apply (Mc, P0);
         P2  : constant Point := Apply (Rev (Mc), P1);
         Pl0 : constant Plane := Make_Plane ((0.0, 2.0, 0.0), Axis_Y);
         Pl1 : constant Plane := Apply (M1, Pl0);
         PtW : constant Point := Apply (M1, (5.0, 2.0, -3.0));
      begin
         Check (Near_Point (P2, P0, 0.01), "Motor Rev exact Point roundtrip");
         Check (abs (Signed_Distance (Pl1, PtW)) < 0.01, "Motor Transform_Plane incidence");
         Check (Near_Point (Extract_Translation (Blend (Mot.Identity, Translation (10.0, 0.0, 0.0), 0.5)),
                            (5.0, 0.0, 0.0), 0.01), "Motor Blend midpoint");
      end;
   end Test_Rotors_And_Motors;

   procedure Test_Estimators is
      F    : Est.Attitude_Filter :=
        Est.Create (Initial_Guess => From_Axis_Turn (Axis_Z, Degrees_To_Turn (30)));
      --  True vehicle is level (+Y up), steady +0.2 rad/s gyro bias on X (+205 LSB)
      Gyro_Biased : constant Est.Raw_Sample := (X => 205, Y => 0, Z => 0);
      Acc_Level   : constant Est.Raw_Sample := (X => 0, Y => 2_048, Z => 0);
      Acc_Shock   : constant Est.Raw_Sample := (X => 0, Y => 9_000, Z => 0);
   begin
      --  High-G shock must be rejected by the quadrance trust gate
      Est.Update_IMU (F, (0, 0, 0), Acc_Shock, 256);
      Check (not Est.Gravity_Trusted (F), "High-G shock rejected by quadrance gate");

      --  Run 256 Hz filter for 4 seconds with biased gyro & level accel
      for Tick in 1 .. 1_024 loop
         Est.Update_IMU (F, Gyro_Biased, Acc_Level, 256);
      end loop;
      Check (Est.Gravity_Trusted (F), "1g accel accepted");
      Check (Near_Vec (Basis_Y (Est.Attitude (F)), Axis_Y, 0.03),
             "Spin(3) IMU filter converged from 30 deg tilt despite gyro bias");

      --  Magnetometer horizontal heading fusion converges yaw without disturbing level roll/pitch
      declare
         Fm : Est.Attitude_Filter :=
           Est.Create (Initial_Guess => From_Axis_Turn (Axis_Y, Degrees_To_Turn (40)));
      begin
         for Tick in 1 .. 256 loop
            Est.Update_Heading (Fm, Mag_Body => Axis_X, Ref_North => Axis_X, Mag_Shift => 4);
         end loop;
         Check (Near_Vec (Basis_X (Est.Attitude (Fm)), Axis_X, 0.02),
                "Magnetometer heading converged");
         Check (Near_Vec (Basis_Y (Est.Attitude (Fm)), Axis_Y, 0.005),
                "Magnetometer kept vertical unaffected");
      end;
   end Test_Estimators;

   procedure Test_Tracking is
      Cfg : constant Trk.Tracker_Config :=
        (Alpha => 0.30, Beta => 0.05, Gamma => 0.0, Max_Gate_Q => 25.0);
      T   : Trk.Tracker_3D := Trk.Create (Cfg);
      Hz  : constant Sample_Rate_Hz := 50;
      Aim : Point;
      TTI : Natural;
      Ok  : Boolean;
   begin
      --  Track target moving at constant (10.0, -2.0, 5.0) m/s over 3 seconds (150 ticks)
      for K in 0 .. 150 loop
         declare
            P_True : constant Point :=
              (X => To_Coord ((I64 (K) * Raw (Coord'(10.0))) / I64 (Hz)),
               Y => To_Coord ((I64 (K) * Raw (Coord'(-2.0))) / I64 (Hz)),
               Z => To_Coord ((I64 (K) * Raw (Coord'(5.0)))  / I64 (Hz)));
         begin
            --  Inject a wild outlier spike at tick 80; gate must reject it!
            if K = 80 then
               Trk.Update (T, (500.0, 500.0, 500.0), Hz);
               Check (not T.Last_Accepted and then T.Rejected_Count = 1,
                      "Tracker innovation quadrance gate rejected outlier");
            else
               Trk.Update (T, P_True, Hz);
               Check (T.Last_Accepted, "Tracker accepted normal sample");
            end if;
         end;
      end loop;

      Check (Near_Point (T.Vel, (10.0, -2.0, 5.0), 0.35),
             "Tracker converged to true 3D velocity");
      Check (Near_Point (Trk.Predict_Position (T, 50, Hz), (40.0, -8.0, 20.0), 0.5),
             "Tracker 1s lookahead prediction");

      --  Exact 3D moving-target intercept:
      --  Chaser at Origin (speed 25 m/s), Target at (0, 0, 100) moving at (15, 0, 0).
      --  Exact intercept at t = 5.0 s -> Aim = (75, 0, 100), dist = sqrt(75^2 + 100^2) = 125 = 25*5!
      Trk.Solve_Intercept
        (Chaser_Pos   => Origin,
         Chaser_Speed => 25.0,
         Target_Pos   => (0.0, 0.0, 100.0),
         Target_Vel   => (15.0, 0.0, 0.0),
         Rate_Hz      => 100,
         Aim_Point    => Aim,
         TTI_Ticks    => TTI,
         Solvable     => Ok);
      Check (Ok and then abs (Integer (TTI) - 500) <= 2
             and then Near_Point (Aim, (75.0, 0.0, 100.0), 0.25),
             "Exact 3D Intercept 3-4-5 triangle (t=5.0s, Aim=(75,0,100))");

      --  Unreachable target (faster than chaser and flying directly away)
      Trk.Solve_Intercept
        (Chaser_Pos   => Origin,
         Chaser_Speed => 10.0,
         Target_Pos   => (100.0, 0.0, 0.0),
         Target_Vel   => (20.0, 0.0, 0.0),
         Rate_Hz      => 100,
         Aim_Point    => Aim,
         TTI_Ticks    => TTI,
         Solvable     => Ok);
      Check (not Ok, "Unreachable target reports Solvable=False");

      --  Aim_Rotor aligns Axis_Z directly onto target direction
      declare
         R_Aim : constant Rotor := Trk.Aim_Rotor (Origin, Axis_Z, (10.0, 0.0, 10.0));
         Dir   : constant Vec3  := Apply (R_Aim, Axis_Z);
      begin
         Check (Near_Vec (Dir, Normalize (10.0, 0.0, 10.0), 0.002), "Aim_Rotor points at target");
      end;
   end Test_Tracking;

   procedure Test_Control is
      --  Box geofence: X in [-10..10], Y in [0..20], Z in [-10..10]
      Fences : constant Plane_Array :=
        [Make_Plane ((-10.0, 0.0, 0.0),  Axis_X),
         Make_Plane (( 10.0, 0.0, 0.0), -Axis_X),
         Make_Plane ((  0.0, 0.0, 0.0),  Axis_Y),
         Make_Plane ((  0.0, 20.0, 0.0), -Axis_Y),
         Make_Plane ((  0.0, 0.0, -10.0),  Axis_Z),
         Make_Plane ((  0.0, 0.0,  10.0), -Axis_Z)];
      Clamped : Point;
      Flag    : Boolean;
   begin
      Check (Ctl.Is_Inside_Geofence ((5.0, 10.0, -5.0), Fences), "Geofence inside");
      Check (not Ctl.Is_Inside_Geofence ((25.0, 30.0, -15.0), Fences), "Geofence outside");

      Ctl.Clamp_To_Geofence ((25.0, 30.0, -15.0), Fences, Clamped, Flag);
      Check (Flag and then Near_Point (Clamped, (10.0, 20.0, -10.0), 0.01)
             and then Ctl.Is_Inside_Geofence (Clamped, Fences),
             "Geofence corner clamp");

      --  Closed-loop Spin(3) Attitude PID convergence from 45-deg roll disturbance
      --  (includes steady external wind torque to verify integral rejection!)
      declare
         Ctrl  : Ctl.Attitude_Controller := Ctl.Create;
         Att   : Rotor := From_Axis_Turn (Axis_X, Degrees_To_Turn (45));
         Omega : Point := Origin;
         Cmd   : Ctl.Torque_Command;
      begin
         for Tick in 1 .. 2_048 loop
            Ctl.Step_Attitude_PID (Ctrl, Att, Rot.Identity, Omega, 256, Cmd);
            --  Apply PID torque + steady +1.0 rad/s^2 wind torque disturbance on roll:
            Omega :=
              (X => To_Coord (Raw (Omega.X) + (Raw (Cmd.Roll) + Coord_Scale) / 256),
               Y => To_Coord (Raw (Omega.Y) + Raw (Cmd.Yaw)   / 256),
               Z => To_Coord (Raw (Omega.Z) + Raw (Cmd.Pitch) / 256));
            Att := Renormalize (Att * From_Angular_Step (Omega, 256));
         end loop;
         Check (Near_Vec (Basis_Y (Att), Axis_Y, 0.015),
                "Spin(3) Attitude PID stabilized 45-deg step & rejected steady torque");
      end;

      --  X-Quad mixer & DShot bounds
      declare
         M  : constant Ctl.Quad_Throttle := Ctl.Mix_X_Quad (0.5, 0.1, 0.0, 0.0);
         DS : constant Ctl.Quad_DShot    := Ctl.To_DShot (M);
      begin
         Check (M.FL > M.FR and then M.BL > M.BR, "Mix_X_Quad +Roll differential");
         Check (DS.FL'Valid and then DS.FL > DS.FR, "To_DShot range & ordering");
      end;
   end Test_Control;

   procedure Test_Sensor_Fusion is
      use type Fus.Zone_Alert_Level;
      Pos   : Point;
      MissQ : Quadrance;
      Ok    : Boolean;
   begin
      --  1. Exact 3D Bearing Ray Triangulation (intersecting, skew, parallel, behind)
      declare
         S1 : constant Point := (-10.0, 0.0, 0.0);
         S2 : constant Point := ( 10.0, 0.0, 0.0);
         T0 : constant Point := (  0.0, 5.0, 10.0);
         R1 : constant Ray   := (Start => S1, Dir => Normalize (T0 - S1));
         R2 : constant Ray   := (Start => S2, Dir => Normalize (T0 - S2));
         --  Skew rays offset by 2.0 in Y -> midpoint at Y=1.0, Miss_Q = 4.0
         Rs1 : constant Ray  := (Start => (-10.0, 0.0, 0.0), Dir => Axis_X);
         Rs2 : constant Ray  := (Start => (  0.0, 2.0, -10.0), Dir => Axis_Z);
         --  Parallel rays must be rejected
         Rp1 : constant Ray  := (Start => Origin, Dir => Axis_Z);
         Rp2 : constant Ray  := (Start => (5.0, 0.0, 0.0), Dir => Axis_Z);
      begin
         Fus.Triangulate_Rays (R1, R2, Pos, MissQ, Ok);
         Check (Ok and then Near_Point (Pos, T0, 0.05) and then MissQ < 0.01,
                "Triangulate_Rays exact crossing");

         Fus.Triangulate_Rays (Rs1, Rs2, Pos, MissQ, Ok);
         Check (Ok and then Near_Point (Pos, (0.0, 1.0, 0.0), 0.02)
                and then abs (Raw (MissQ) - Raw (Quadrance'(4.0))) < 50_000_000,
                "Triangulate_Rays skew midpoint & miss quadrance");

         Fus.Triangulate_Rays (Rp1, Rp2, Pos, MissQ, Ok);
         Check (not Ok, "Triangulate_Rays rejects parallel rays");
      end;

      --  2. Exact 3-Anchor UWB / Acoustic Range Trilateration
      declare
         A1   : constant Point := ( 0.0, 0.0, 0.0);
         A2   : constant Point := (10.0, 0.0, 0.0);
         A3   : constant Point := ( 0.0, 0.0, 10.0);
         TrueP : constant Point := (3.0, 4.0, 5.0);
         ResQ : Quadrance;
      begin
         Fus.Trilaterate_3_Anchors
           (A1, A2, A3,
            Distance (TrueP, A1), Distance (TrueP, A2), Distance (TrueP, A3),
            Above_Side => Axis_Y,
            Position   => Pos,
            Residual_Q => ResQ,
            Valid      => Ok);
         Check (Ok and then Near_Point (Pos, TrueP, 0.05) and then ResQ < 0.5,
                "Trilaterate_3_Anchors 3D fix");
      end;

      --  3. Exact 64-Bit PGA Protected Airspace (Keep-Out Zone) & Predictive Breach
      declare
         Zone  : constant Fus.Protected_Zone :=
           Fus.Make_Box_Zone ((-5.0, 0.0, -5.0), (5.0, 10.0, 5.0));
         T_In  : Trk.Tracker_3D := Trk.Create;
         T_App : Trk.Tracker_3D := Trk.Create;
         T_Clr : Trk.Tracker_3D := Trk.Create;
         A_In, A_App, A_Clr : Fus.Zone_Alert;
      begin
         Check (Fus.Is_Inside_Zone (Zone, (0.0, 5.0, 0.0)), "Is_Inside_Zone interior");
         Check (not Fus.Is_Inside_Zone (Zone, (12.0, 5.0, 0.0)), "Is_Inside_Zone exterior");

         Trk.Reset (T_In,  (0.0, 5.0, 0.0), (0.0, 0.0, 0.0));
         Trk.Reset (T_App, (-15.0, 4.0, 0.0), (10.0, 0.0, 0.0)); --  Enters X=-5 at t=1.0s (50 ticks)
         Trk.Reset (T_Clr, (-15.0, 4.0, 8.0), (10.0, 0.0, 0.0)); --  Flies past at Z=8 (clear!)

         Fus.Evaluate_Zone_Threat (Zone, T_In,  100, 50, A_In);
         Fus.Evaluate_Zone_Threat (Zone, T_App, 100, 50, A_App);
         Fus.Evaluate_Zone_Threat (Zone, T_Clr, 100, 50, A_Clr);

         Check (A_In.Level = Fus.Alert_Intrusion and then A_In.Ticks_To_Breach = 0,
                "Protected_Zone immediate intrusion alert");
         Check (A_App.Level = Fus.Alert_Predicted_Breach
                and then abs (Integer (A_App.Ticks_To_Breach) - 50) <= 1
                and then Near_Point (A_App.Entry_Point, (-5.0, 4.0, 0.0), 0.05),
                "Protected_Zone predictive breach exact entry point & countdown");
         Check (A_Clr.Level = Fus.Alert_Clear,
                "Protected_Zone safe bypass stays clear");
      end;

      --  4. Zero-Heap Multi_Tracker Heterogeneous Fusion + Keep-Out Alert Escalation
      declare
         Zone   : constant Fus.Protected_Zone :=
           Fus.Make_Box_Zone ((-4.0, 0.0, -4.0), (4.0, 8.0, 4.0));
         MT     : Fus.Multi_Tracker := Fus.Create;
         Hz     : constant Sample_Rate_Hz := 20;
         Sen1   : constant Point := (-12.0, 0.0, 12.0);
         Sen2   : constant Point := ( 12.0, 0.0, 12.0);
         Slot   : Fus.Track_Slot_Count;
         Tri_Ok : Boolean;
         Saw_Warning   : Boolean := False;
         Saw_Intrusion : Boolean := False;
      begin
         --  Simulate 45 ticks (2.25 s):
         --    Target A: safe transit outside zone at Z = -9.0 (3D radar fixes)
         --    Target B: intruder flying from (-10, 3, 0) at (+4, 0, 0) m/s (triangulated from 2 bearing sensors!)
         for K in 0 .. 45 loop
            declare
               Safe_P : constant Point :=
                 (To_Coord (Raw (Coord'(-10.0)) + (I64 (K) * Raw (Coord'(4.0))) / I64 (Hz)),
                  3.0, -9.0);
               Intr_P : constant Point :=
                 (To_Coord (Raw (Coord'(-10.0)) + (I64 (K) * Raw (Coord'(4.0))) / I64 (Hz)),
                  3.0, 0.0);
               R1 : constant Ray := (Start => Sen1, Dir => Normalize (Intr_P - Sen1));
               R2 : constant Ray := (Start => Sen2, Dir => Normalize (Intr_P - Sen2));
            begin
               Fus.Begin_Frame (MT, Hz);
               Fus.Ingest_Position (MT, Safe_P, Hz, Slot);
               Check (Slot /= 0, "Multi_Tracker radar ingest");
               Fus.Ingest_Bearing_Pair (MT, R1, R2, 0.5, Hz, Slot, Tri_Ok);
               Check (Tri_Ok and then Slot /= 0, "Multi_Tracker bearing-pair triangulation");
               Fus.End_Frame (MT, Zone, Horizon_Ticks => 25, Rate_Hz => Hz);

               if MT.Breach_Warning_Count > 0 then
                  Saw_Warning := True;
               end if;
               if MT.Intrusion_Count > 0 then
                  Saw_Intrusion := True;
               end if;
            end;
         end loop;

         Check (MT.Confirmed_Count = 2, "Multi_Tracker confirmed both targets");
         Check (Saw_Warning, "Multi_Tracker fired predictive keep-out breach warning");
         Check (Saw_Intrusion, "Multi_Tracker escalated to active keep-out intrusion");
         Check (MT.Highest_Threat_Slot /= 0
                and then MT.Tracks (MT.Highest_Threat_Slot).Alert.Level = Fus.Alert_Intrusion,
                "Multi_Tracker ranked active intruder as highest threat");
      end;

      --  Ray-vs-Protected_Zone laser / beam safety interlock
      declare
         Human : constant Fus.Protected_Zone :=
           Fus.Make_Box_Zone ((-2.0, 0.0, -2.0), (2.0, 4.0, 2.0));
         Res   : Fus.Beam_Safety_Result;
      begin
         --  Beam hitting human keep-out box at X = -2 (distance 6 .. 10)
         Fus.Check_Ray_Safety (Human, ((-8.0, 2.0, 0.0), Axis_X), 20.0, Res);
         Check (Res.Intersects, "Check_Ray_Safety trips interlock on intersecting beam");
         Check (Near_Coord (Res.Entry_Dist, 6.0, 0.02), "Check_Ray_Safety entry distance = 6");
         Check (Near_Coord (Res.Exit_Dist, 10.0, 0.02), "Check_Ray_Safety exit distance = 10");
         Check (Near_Coord (Res.Entry_Point.X, -2.0, 0.02), "Check_Ray_Safety entry X = -2");

         --  Same beam stopped before box (Max_Range = 5.0)
         Fus.Check_Ray_Safety (Human, ((-8.0, 2.0, 0.0), Axis_X), 5.0, Res);
         Check (not Res.Intersects, "Check_Ray_Safety clear when Max_Range stops short");

         --  Beam aimed safely above box
         Fus.Check_Ray_Safety (Human, ((-8.0, 5.0, 0.0), Axis_X), 20.0, Res);
         Check (not Res.Intersects, "Check_Ray_Safety clear on safe overhead beam");

         --  Beam originating inside keep-out zone
         Fus.Check_Ray_Safety (Human, ((0.0, 2.0, 0.0), Axis_X), 20.0, Res);
         Check (Res.Intersects and then Near_Coord (Res.Entry_Dist, 0.0, 0.01)
                and then Near_Coord (Res.Exit_Dist, 2.0, 0.02),
                "Check_Ray_Safety trips when origin is inside zone");
      end;
   end Test_Sensor_Fusion;

   procedure Test_Kinematics is
      --  1. 4-Link spherical ball-joint arm (position IK)
      Specs : constant Kin.Link_Spec_Array :=
        [1 => Kin.Ball_Link (1.2, 1.5),
         2 => Kin.Ball_Link (1.0, 1.5),
         3 => Kin.Ball_Link (0.9, 1.5),
         4 => Kin.Ball_Link (0.7, 1.5),
         others => Kin.Ball_Link (0.0, 1.0)];
      Arm   : Kin.Arm_Chain := Kin.Create (Mot.Identity, 4, Specs);
      Tgt   : constant Point := (1.8, 1.9, 1.1);
   begin
      Check (Near_Coord (Kin.Max_Reach (Arm), 3.8, 0.01), "Kinematics Max_Reach = 3.8");
      Check (Near_Coord (Kin.End_Effector (Arm).Y, 3.8, 0.01), "Kinematics rest tip Y = 3.8");

      Kin.Solve_CCD_IK (Arm, Tgt, Iterations => 10, Damping => 0.75);
      Check (Point_Quadrance (Kin.End_Effector (Arm), Tgt) < 0.01,
             "Kinematics CCD IK reaches 3D target within 0.1");

      --  Verify exact rigid link lengths are preserved after IK
      for I in 1 .. Arm.Num_Links loop
         Check (Near_Coord (Distance (Arm.Joint_Pos (I), Arm.Joint_Pos (I + 1)),
                            Distance (Origin, Specs (I).Offset), 0.02),
                "Kinematics rigid link length preserved");
      end loop;

      --  Out-of-reach target saturates cleanly at <= Max_Reach
      Kin.Solve_CCD_IK (Arm, (12.0, 2.0, 0.0), Iterations => 8, Damping => 0.75);
      Check (Distance (Origin, Kin.End_Effector (Arm)) <= 3.85,
             "Kinematics unreachable target bounded by Max_Reach");

      Kin.Reset_Pose (Arm);
      Check (Near_Coord (Kin.End_Effector (Arm).Y, 3.8, 0.01), "Kinematics Reset_Pose restores upright");

      --  2. Swing-Twist projection & Orientation_Error_Spread
      declare
         R_Y    : constant Rotor := From_Axis_Turn (Axis_Y, Degrees_To_Turn (60));
         R_Mix  : constant Rotor := Renormalize (R_Y * From_Axis_Turn (Axis_X, Degrees_To_Turn (30)));
         Tw_Y   : constant Rotor := Kin.Project_Twist (R_Mix, Axis_Y);
      begin
         --  Pure Y-twist must have zero E23 (X) and E12 (Z) bivector components!
         Check (abs Tw_Y.E23 < 0.001 and then abs Tw_Y.E12 < 0.001,
                "Project_Twist zeroes off-axis bivector components");
         Check (Kin.Orientation_Error_Spread (R_Y, R_Y) < 0.0001,
                "Orientation_Error_Spread(R, R) == 0");
         Check (abs (Kin.Orientation_Error_Spread (Rot.Identity, From_Axis_Turn (Axis_Y, Quarter_Turn)) - 0.5) < 0.002,
                "Orientation_Error_Spread(90 deg) == sin^2(45 deg) == 0.5");
      end;

      --  3. 5-Axis CNC Milling Machine (3 Prismatic X/Y/Z + 2 Revolute C/A spindle head)
      declare
         CNC_Specs : constant Kin.Link_Spec_Array :=
           [1 => Kin.Prismatic_Link (Axis_X, -10.0, 10.0),
            2 => Kin.Prismatic_Link (Axis_Y, -10.0, 10.0),
            3 => Kin.Prismatic_Link (Axis_Z, -10.0, 10.0),
            4 => Kin.Revolute_Link_Offset (Origin, Axis_Y, 3.99),
            5 => Kin.Revolute_Link_Offset (Origin, Axis_X, 1.5),
            others => Kin.Ball_Link (0.0, 1.0)];
         CNC       : Kin.Arm_Chain := Kin.Create (Mot.Identity, 5, CNC_Specs);
         Tool_Rot  : constant Rotor :=
           Renormalize (From_Axis_Turn (Axis_Y, Degrees_To_Turn (35))
                        * From_Axis_Turn (Axis_X, Degrees_To_Turn (25)));
         Tool_Pose : constant Motor := From_Pose ((3.5, -2.25, 4.75), Tool_Rot);
      begin
         Kin.Solve_CCD_IK_Pose (CNC, Tool_Pose, Iterations => 10, Damping => 0.875, Orientation_Weight => 0.5);
         Check (Point_Quadrance (Kin.End_Effector (CNC), (3.5, -2.25, 4.75)) < 0.001,
                "5-axis CNC gantry reaches exact 3D tool position");
         Check (Kin.Orientation_Error_Spread (Kin.End_Effector_Pose (CNC).R, Tool_Rot) < 0.001,
                "5-axis CNC rotary head matches desired spindle orientation");
         Check (Near_Coord (CNC.Joint_Slides (1), 3.5, 0.02)
                and then Near_Coord (CNC.Joint_Slides (2), -2.25, 0.02)
                and then Near_Coord (CNC.Joint_Slides (3), 4.75, 0.02),
                "5-axis CNC prismatic slides report exact X/Y/Z axis positions");
      end;

      --  4. 6-DOF All-Revolute Welding Robot Arm (waist + shoulder + elbow + 3-axis spherical wrist)
      declare
         Weld_Specs : constant Kin.Link_Spec_Array :=
           [1 => Kin.Revolute_Link (0.4, Axis_Y, 3.99),          --  Waist yaw
            2 => Kin.Revolute_Link (1.2, Axis_X, 2.5),           --  Shoulder pitch
            3 => Kin.Revolute_Link (1.0, Axis_X, 2.5),           --  Elbow pitch
            4 => Kin.Revolute_Link_Offset (Origin, Axis_Y, 3.99),--  Wrist roll
            5 => Kin.Revolute_Link_Offset (Origin, Axis_X, 2.5), --  Wrist pitch
            6 => Kin.Revolute_Link_Offset (Origin, Axis_Z, 3.99),--  Flange twist
            others => Kin.Ball_Link (0.0, 1.0)];
         Welder     : Kin.Arm_Chain := Kin.Create (Mot.Identity, 6, Weld_Specs);
         Seam_Rot   : constant Rotor :=
           Renormalize (From_Axis_Turn (Axis_Y, Degrees_To_Turn (40))
                        * From_Axis_Turn (Axis_X, Degrees_To_Turn (55)));
         Seam_Pose  : constant Motor := From_Pose ((0.75, 1.35, 1.05), Seam_Rot);
      begin
         Kin.Solve_CCD_IK_Pose (Welder, Seam_Pose, Iterations => 16, Damping => 0.75, Orientation_Weight => 0.0);
         Check (Point_Quadrance (Kin.End_Effector (Welder), (0.75, 1.35, 1.05)) < 0.01,
                "6-DOF revolute welding arm reaches 3D seam position");
         Check (Kin.Orientation_Error_Spread (Kin.End_Effector_Pose (Welder).R, Seam_Rot) < 0.01,
                "6-DOF revolute wrist locks desired torch orientation");
         --  Verify every revolute joint stayed strictly on its hinge axis!
         Check (abs Welder.Joint_Rotors (1).E23 < 0.002 and then abs Welder.Joint_Rotors (1).E12 < 0.002,
                "Welding arm waist revolute stays strictly on Axis_Y");
         Check (abs Welder.Joint_Rotors (2).E31 < 0.002 and then abs Welder.Joint_Rotors (2).E12 < 0.002,
                "Welding arm shoulder revolute stays strictly on Axis_X");
      end;
   end Test_Kinematics;

begin
   Test_Core;
   Test_Geometry;
   Test_Rotors_And_Motors;
   Test_Estimators;
   Test_Tracking;
   Test_Control;
   Test_Sensor_Fusion;
   Test_Kinematics;
   IO.Put_Line ("ALL PASS:" & Natural'Image (Passed) & " assertions verified (SPARKPGA).");
end Test_SPARKPGA;

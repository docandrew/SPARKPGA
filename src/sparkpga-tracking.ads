------------------------------------------------------------------------------
--  SPARKPGA.Tracking — Zero-FPU 3D Target Tracking, Prediction & Intercept
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Designed for real-time optical, radar, RF, and drone guidance pipelines:
--    * Fixed-point 3D Alpha-Beta-Gamma (g-h-k) kinematic state tracker
--    * Exact quadrance Mahalanobis-style innovation gating (outlier rejection)
--    * Lookahead trajectory prediction & closing-speed calculation
--    * Zero-trig moving-target 3D lead/intercept point solver
--    * Instantaneous Spin(3) gimbal/vehicle Aim_Rotor
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;

package SPARKPGA.Tracking with Pure, SPARK_Mode is

   --  Tuning parameters for the fixed-point 3D Alpha-Beta-Gamma tracker.
   --  Gains are dimensionless Unit factors in (0.0 .. 1.0]:
   --    Alpha: position correction weight
   --    Beta:  velocity correction weight
   --    Gamma: acceleration correction weight (0.0 => pure Alpha-Beta constant-vel)
   --    Max_Gate_Q: reject measurements whose squared residual exceeds Max_Gate_Q
   --                (0.0 disables outlier gating).
   type Tracker_Config is record
      Alpha      : Gain_Unit := 0.34375;   --  11 / 32
      Beta       : Gain_Unit := 0.078125;  --   5 / 64
      Gamma      : Gain_Unit := 0.0078125; --   1 / 128
      Max_Gate_Q : Quadrance := 0.0;
   end record;

   Default_Tracker_Config : constant Tracker_Config := (others => <>);

   type Tracker_3D is record
      Config         : Tracker_Config := Default_Tracker_Config;
      Initialized    : Boolean        := False;
      Pos            : Point          := Origin;
      Vel            : Point          := Origin; --  units / second
      Acc            : Point          := Origin; --  units / second^2
      Last_Residual  : Quadrance      := 0.0;
      Last_Accepted  : Boolean        := False;
      Update_Count   : Natural        := 0;
      Rejected_Count : Natural        := 0;
   end record;

   function Create (Config : Tracker_Config := Default_Tracker_Config) return Tracker_3D;

   --  Seed tracker directly with a known initial position (and optional velocity).
   procedure Reset
     (T           : in out Tracker_3D;
      Initial_Pos : Point;
      Initial_Vel : Point := Origin);

   --  Advance state estimate forward by 1 tick at Rate_Hz (coast without measurement).
   procedure Predict
     (T       : in out Tracker_3D;
      Rate_Hz : Sample_Rate_Hz);

   --  Predict 1 tick and fuse a new 3D position measurement (with optional gate).
   procedure Update
     (T            : in out Tracker_3D;
      Measured_Pos : Point;
      Rate_Hz      : Sample_Rate_Hz);

   --  Extrapolate target position Lead_Ticks into the future:
   --    p(t + dt) = Pos + Vel*dt + 0.5*Acc*dt^2.
   function Predict_Position
     (T          : Tracker_3D;
      Lead_Ticks : Natural;
      Rate_Hz    : Sample_Rate_Hz) return Point;

   ---------------------------------------------------------------------------
   --  Zero-Trig 3D Bearing, Line-of-Sight, Aiming & Moving-Target Intercept
   ---------------------------------------------------------------------------

   --  Unit line-of-sight vector pointing from Chaser toward Target.
   function Line_Of_Sight (Chaser, Target : Point) return Vec3;

   --  Closing speed (> 0 means distance is shrinking) in units/s.
   function Closing_Speed
     (Chaser_Pos, Chaser_Vel : Point;
      Target_Pos, Target_Vel : Point) return Coord;

   --  Instantaneous Spin(3) rotor pointing Forward_Axis directly from
   --  Chaser_Pos toward Target_Pos (zero atan2, zero gimbal lock!).
   function Aim_Rotor
     (Chaser_Pos   : Point;
      Forward_Axis : Vec3;
      Target_Pos   : Point) return Rotor;

   --  Exact zero-trig 3D moving-target lead/intercept solver.
   --  Given a chaser at Chaser_Pos capable of Chaser_Speed (> 0) and a target
   --  at Target_Pos moving at constant Target_Vel, solves the quadratic
   --  quadrance equation:
   --    || (Target_Pos - Chaser_Pos) + Target_Vel * t ||^2 = (Chaser_Speed * t)^2
   --  for the smallest positive time-to-intercept t (returned as TTI_Ticks at
   --  Rate_Hz) and world Aim_Point = Target_Pos + Target_Vel * t.
   procedure Solve_Intercept
     (Chaser_Pos   : Point;
      Chaser_Speed : Coord;
      Target_Pos   : Point;
      Target_Vel   : Point;
      Rate_Hz      : Sample_Rate_Hz;
      Aim_Point    : out Point;
      TTI_Ticks    : out Natural;
      Solvable     : out Boolean);

end SPARKPGA.Tracking;

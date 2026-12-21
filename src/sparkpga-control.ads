------------------------------------------------------------------------------
--  SPARKPGA.Control — Geometric Spin(3) Control, PGA Geofencing & Mixers
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Building blocks for bare-metal UAV/drone & robotic motion controllers:
--    * Exact 64-bit PGA Convex Geofence Clamping (P ^ X >= 0)
--    * Zero-trig desired acceleration vector -> Tilt Rotor (Tilt_For_Accel)
--    * Gimbal-lock-free Spin(3) Geometric Attitude PID Controller
--    * Orthogonal X-Quad Motor Mixer (normalized Unit [0..1] or DShot 48..2047)
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;

package SPARKPGA.Control with Pure, SPARK_Mode is

   ---------------------------------------------------------------------------
   --  Exact 64-Bit PGA Convex Geofencing
   ---------------------------------------------------------------------------

   --  Returns True iff Pt lies on the legal (non-negative) side of every
   --  inward-pointing half-space plane in Fences (Eval(Pl, Pt) >= 0).
   function Is_Inside_Geofence
     (Pt     : Point;
      Fences : Plane_Array) return Boolean;

   --  Clamp Goal onto the interior/boundary of a convex set of inward-pointing
   --  PGA planes. Performs up to Passes orthogonal projections for corners.
   procedure Clamp_To_Geofence
     (Goal        : Point;
      Fences      : Plane_Array;
      Clamped     : out Point;
      Was_Clamped : out Boolean;
      Passes      : Positive := 2);

   ---------------------------------------------------------------------------
   --  Desired Thrust/Acceleration -> Spin(3) Attitude Rotor
   ---------------------------------------------------------------------------

   --  Compute shortest-arc Spin(3) attitude rotor tilting body Thrust_Axis
   --  (e.g. Axis_Y) to align with desired world acceleration Accel_Cmd, then
   --  applying optional Yaw_Heading around Thrust_Axis.
   function Tilt_For_Accel
     (Accel_Cmd   : Point;
      Thrust_Axis : Vec3  := Axis_Y;
      Yaw_Heading : Rotor := SPARKPGA.Rotors.Identity) return Rotor;

   ---------------------------------------------------------------------------
   --  Gimbal-Lock-Free Spin(3) Geometric Attitude PID Controller
   ---------------------------------------------------------------------------

   type PID_Gains is record
      Kp_Roll   : Gain_Coord   := 32.0;
      Ki_Roll   : Gain_Coord   := 8.0;
      Kd_Roll   : Gain_Coord   := 11.0;
      Kp_Yaw    : Gain_Coord   := 24.0;
      Ki_Yaw    : Gain_Coord   := 6.0;
      Kd_Yaw    : Gain_Coord   := 10.0;
      Kp_Pitch  : Gain_Coord   := 32.0;
      Ki_Pitch  : Gain_Coord   := 8.0;
      Kd_Pitch  : Gain_Coord   := 11.0;
      Max_Int   : Nonneg_Coord := 0.25;  --  Anti-windup integral clamp (rad*s)
      Max_Out   : Nonneg_Coord := 64.0;  --  Torque command saturation
   end record;

   Default_PID_Gains : constant PID_Gains := (others => <>);

   type Torque_Command is record
      Roll  : Coord := 0.0; --  Body X torque/accel command
      Yaw   : Coord := 0.0; --  Body Y torque/accel command
      Pitch : Coord := 0.0; --  Body Z torque/accel command
   end record;

   type Attitude_Controller is record
      Gains    : PID_Gains := Default_PID_Gains;
      Int_Err  : Point     := Origin;
      Last_Err : Point     := Origin;
   end record;

   function Create (Gains : PID_Gains := Default_PID_Gains) return Attitude_Controller;

   procedure Reset (Ctrl : in out Attitude_Controller);

   --  Compute body-frame Roll/Yaw/Pitch commands from current & desired
   --  Spin(3) rotors and measured body angular rates (rad/s in 16.16 Coord).
   procedure Step_Attitude_PID
     (Ctrl       : in out Attitude_Controller;
      Current    : Rotor;
      Desired    : Rotor;
      Body_Rates : Point;
      Rate_Hz    : Sample_Rate_Hz;
      Command    : out Torque_Command);

   ---------------------------------------------------------------------------
   --  Orthogonal X-Quad Motor Mixer (Normalized & DShot 48..2047)
   ---------------------------------------------------------------------------

   subtype Throttle_Unit is Unit range 0.0 .. 1.0;

   type Quad_Throttle is record
      FL, FR, BL, BR : Throttle_Unit := 0.0;
   end record;

   --  DShot digital ESC protocol throttle range: 48 = armed idle, 2047 = full.
   subtype DShot_Cmd is U16 range 48 .. 2_047;

   type Quad_DShot is record
      FL, FR, BL, BR : DShot_Cmd := 48;
   end record;

   --  Right-handed X-quad mixer (+X nose, +Y up, +Z right):
   --    FL (+X,-Z, CW):  +Collective +Roll +Pitch +Yaw
   --    FR (+X,+Z, CCW): +Collective -Roll +Pitch -Yaw
   --    BL (-X,-Z, CCW): +Collective +Roll -Pitch -Yaw
   --    BR (-X,+Z, CW):  +Collective -Roll -Pitch +Yaw
   function Mix_X_Quad
     (Collective : Throttle_Unit;
      Roll_Cmd   : Unit;
      Pitch_Cmd  : Unit;
      Yaw_Cmd    : Unit) return Quad_Throttle;

   function To_DShot (Q : Quad_Throttle) return Quad_DShot;

end SPARKPGA.Control;

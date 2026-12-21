------------------------------------------------------------------------------
--  SPARKPGA.Kinematics — Zero-FPU Serial-Chain Forward & 6-DOF Inverse Kinematics
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Exact 32-byte PGA Motor forward kinematics and zero-trig Cyclic Coordinate
--  Descent (CCD) inverse kinematics supporting:
--    * Joint_Ball      — 3-DOF spherical cone joint (Rational Trig Clamp_Slope)
--    * Joint_Revolute  — 1-DOF hinge constrained via exact GA Swing-Twist
--                        projection (Project_Twist) + +/-Max_Tan_Half stops
--    * Joint_Prismatic — 1-DOF linear axis (gantry / CNC quill) with travel stops
--    * Position-only IK (Solve_CCD_IK) and full 6-DOF position + tool/wrist
--      orientation IK (Solve_CCD_IK_Pose) for welding, CNC milling & pick-place!
--
--  Zero heap allocation, zero FPU, zero trig, 100% SPARK-provable.
------------------------------------------------------------------------------
pragma Ada_2022;

with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;
with SPARKPGA.Motors;   use SPARKPGA.Motors;

package SPARKPGA.Kinematics with Pure, SPARK_Mode is

   Max_Links : constant := 8;
   subtype Link_Index    is Positive range 1 .. Max_Links;
   subtype Joint_Index   is Positive range 1 .. Max_Links + 1;
   subtype IK_Iterations is Positive range 1 .. 16;
   subtype Nonneg_Slope  is Unit     range 0.0 .. Unit'Last;

   type Joint_Kind is
     (Joint_Ball,       --  3-DOF spherical cone joint (clamped by Max_Tan_Half)
      Joint_Revolute,   --  1-DOF hinge rotating strictly around local Axis
      Joint_Prismatic); --  1-DOF linear slide along local Axis (Min_Slide .. Max_Slide)

   type Link_Spec is record
      Kind         : Joint_Kind   := Joint_Ball;
      --  Rigid link vector from joint I to joint I+1 in link I's local frame
      Offset       : Point        := (X => 0.0, Y => 1.0, Z => 0.0);
      --  Local unit hinge axis (Joint_Revolute) or slide axis (Joint_Prismatic)
      Axis         : Vec3         := Axis_X;
      --  Angular limit tan(|theta_max| / 2) for Ball/Revolute joints (1.0 = 90 deg)
      Max_Tan_Half : Nonneg_Slope := 1.5;
      --  Linear travel bounds along Axis for Joint_Prismatic
      Min_Slide    : Coord        := 0.0;
      Max_Slide    : Coord        := 1.0;
   end record;

   --  Ergonomic Link_Spec constructors for common industrial & robotic joints
   function Ball_Link
     (Length       : Nonneg_Coord;
      Max_Tan_Half : Nonneg_Slope := 1.5) return Link_Spec;

   function Revolute_Link
     (Length       : Nonneg_Coord;
      Axis         : Vec3;
      Max_Tan_Half : Nonneg_Slope := 2.0) return Link_Spec;

   function Revolute_Link_Offset
     (Offset       : Point;
      Axis         : Vec3;
      Max_Tan_Half : Nonneg_Slope := 2.0) return Link_Spec;

   function Prismatic_Link
     (Axis        : Vec3;
      Min_Slide   : Coord;
      Max_Slide   : Coord;
      Base_Offset : Point := Origin) return Link_Spec
     with Pre => Min_Slide <= Max_Slide;

   type Link_Spec_Array is array (Link_Index)  of Link_Spec;
   type Rotor_Array     is array (Link_Index)  of Rotor;
   type Coord_Array     is array (Link_Index)  of Coord;
   type Point_Array     is array (Joint_Index) of Point;
   type Motor_Array     is array (Joint_Index) of Motor;

   type Arm_Chain is record
      Base_Pose    : Motor           := Motors.Identity;
      Num_Links    : Link_Index      := 4;
      Links        : Link_Spec_Array := [others => <>];
      --  Local Spin(3) joint rotation per link (used by Ball & Revolute joints)
      Joint_Rotors : Rotor_Array     := [others => Rotors.Identity];
      --  Local linear extension per link along Axis (used by Prismatic joints)
      Joint_Slides : Coord_Array     := [others => 0.0];
      --  World joint positions: 1 = base, Num_Links + 1 = end-effector tip
      Joint_Pos    : Point_Array     := [others => Origin];
      --  World 32-byte PGA Motor frame at each joint (1 = base .. Num_Links + 1 = tip)
      Joint_Motors : Motor_Array     := [others => Motors.Identity];
   end record;

   --  Create a serial arm chain at Base_Pose with neutral joints and compute FK.
   function Create
     (Base_Pose : Motor;
      Num_Links : Link_Index;
      Links     : Link_Spec_Array) return Arm_Chain;

   --  Reset all joint rotors to Identity and slides to clamped 0.0, then run FK.
   procedure Reset_Pose (Chain : in out Arm_Chain);

   --  Compute world-frame 32-byte PGA Motors and joint positions from joint state.
   procedure Forward_Kinematics (Chain : in out Arm_Chain);

   --  Current world position of the end-effector tip (Joint_Pos (Num_Links + 1)).
   function End_Effector (Chain : Arm_Chain) return Point;

   --  Current world 32-byte PGA Motor pose of the end-effector tip.
   function End_Effector_Pose (Chain : Arm_Chain) return Motor;

   --  Maximum straight-line reach (sum of all active link lengths + positive slides).
   function Max_Reach (Chain : Arm_Chain) return Coord;

   --  Exact zero-trig GA Swing-Twist projection: extracts the pure 1-DOF rotation
   --  component of R strictly about unit Axis (with shortest-hemisphere S >= 0).
   function Project_Twist (R : Rotor; Axis : Vec3) return Rotor;

   --  Wildberger Rational Trigonometry orientation error between two rotors:
   --  returns sin^2(angle_error / 2) in [0.0 .. 1.0] (0.0 = exact match, 0.5 = 90 deg).
   function Orientation_Error_Spread (Current, Target : Rotor) return Spread;

   --  Position-only zero-trig CCD Inverse Kinematics supporting Ball, Revolute,
   --  and Prismatic joints with smooth Nlerp damping and mechanical joint stops.
   procedure Solve_CCD_IK
     (Chain      : in out Arm_Chain;
      Target     : Point;
      Iterations : IK_Iterations := 6;
      Damping    : Gain_Unit     := 0.625);

   --  Full 6-DOF (Position + Desired Tool/Wrist Orientation) zero-trig CCD IK:
   --  simultaneously drives End_Effector_Pose toward Target_Pose (both translation
   --  and orientation!) while respecting every joint's Ball/Revolute/Prismatic
   --  constraints and mechanical limits. Ideal for CNC milling, welding & pick-place.
   procedure Solve_CCD_IK_Pose
     (Chain              : in out Arm_Chain;
      Target_Pose        : Motor;
      Iterations         : IK_Iterations := 10;
      Damping            : Gain_Unit     := 0.625;
      Orientation_Weight : Gain_Unit     := 0.5);

end SPARKPGA.Kinematics;

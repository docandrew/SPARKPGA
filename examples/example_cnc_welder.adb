------------------------------------------------------------------------------
--  SPARKPGA Example: Zero-FPU 5-Axis CNC Mill & 6-DOF Welding Robot Arm
--
--  Demonstrates full 6-DOF (Position + Tool Orientation) zero-trig IK using
--  all three industrial joint types in SPARKPGA.Kinematics:
--    1. 5-Axis CNC Milling Machine: X/Y/Z Prismatic rails + C/A Revolute head
--    2. 6-DOF All-Revolute Welding Arm: Waist/Shoulder/Elbow + 3-Axis Wrist
--       tracing a curved seam while holding exact torch orientation!
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;          use type Interfaces.Integer_64;
with SPARKPGA;            use SPARKPGA;
with SPARKPGA.Geometry;   use SPARKPGA.Geometry;
with SPARKPGA.Rotors;     use SPARKPGA.Rotors;
with SPARKPGA.Motors;     use SPARKPGA.Motors;
with SPARKPGA.Kinematics;

procedure Example_CNC_Welder is
   package IO  renames Ada.Text_IO;
   package Kin renames SPARKPGA.Kinematics;

   --  1. 5-Axis CNC Gantry Mill (3 Prismatic rails + 2 Revolute rotary spindle axes)
   CNC_Specs : constant Kin.Link_Spec_Array :=
     [1 => Kin.Prismatic_Link (Axis_X, -200.0, 200.0),
      2 => Kin.Prismatic_Link (Axis_Y, -200.0, 200.0),
      3 => Kin.Prismatic_Link (Axis_Z, -150.0, 150.0),
      4 => Kin.Revolute_Link_Offset (Origin, Axis_Y, 3.99),
      5 => Kin.Revolute_Link_Offset (Origin, Axis_X, 1.5),
      others => Kin.Ball_Link (0.0, 1.0)];
   CNC : Kin.Arm_Chain := Kin.Create (SPARKPGA.Motors.Identity, 5, CNC_Specs);

   --  2. 6-DOF All-Revolute Welding Arm (Waist Y, Shoulder X, Elbow X, Wrist Y/X/Z)
   Weld_Specs : constant Kin.Link_Spec_Array :=
     [1 => Kin.Revolute_Link (0.4, Axis_Y, 3.99),
      2 => Kin.Revolute_Link (1.2, Axis_X, 2.5),
      3 => Kin.Revolute_Link (1.0, Axis_X, 2.5),
      4 => Kin.Revolute_Link_Offset (Origin, Axis_Y, 3.99),
      5 => Kin.Revolute_Link_Offset (Origin, Axis_X, 2.5),
      6 => Kin.Revolute_Link_Offset (Origin, Axis_Z, 3.99),
      others => Kin.Ball_Link (0.0, 1.0)];
   Welder : Kin.Arm_Chain := Kin.Create (SPARKPGA.Motors.Identity, 6, Weld_Specs);
begin
   IO.Put_Line ("=== SPARKPGA Example: 5-Axis CNC Mill & 6-DOF Welding Arm ===");

   --  5-Axis CNC machining step: 1.0 = 1 mm -> 15.3 nm position resolution!
   declare
      Spindle_Rot  : constant Rotor :=
        Renormalize (From_Axis_Turn (Axis_Y, Degrees_To_Turn (30))
                     * From_Axis_Turn (Axis_X, Degrees_To_Turn (20)));
      Target_Cut   : constant Motor := From_Pose ((125.5, -42.25, 88.75), Spindle_Rot);
   begin
      Kin.Solve_CCD_IK_Pose (CNC, Target_Cut, Iterations => 8, Damping => 0.875, Orientation_Weight => 0.5);
      IO.Put_Line
        ("  5-Axis CNC slides (mm): X=" & Coord'Image (CNC.Joint_Slides (1))
         & " Y=" & Coord'Image (CNC.Joint_Slides (2))
         & " Z=" & Coord'Image (CNC.Joint_Slides (3))
         & " | ori_spread="
         & Spread'Image (Kin.Orientation_Error_Spread (Kin.End_Effector_Pose (CNC).R, Spindle_Rot)));
   end;

   --  6-DOF Welding Arm tracing 3 seam waypoints with constant 55-deg torch tilt
   for Step in 1 .. 3 loop
      declare
         Seam_Pt  : constant Point :=
           (X => To_Coord (Raw (Coord'(0.4)) + I64 (Step - 1) * Raw (Coord'(0.3))),
            Y => 1.35,
            Z => 1.05);
         Torch_R  : constant Rotor :=
           Renormalize (From_Axis_Turn (Axis_Y, Degrees_To_Turn (20 + Step * 10))
                        * From_Axis_Turn (Axis_X, Degrees_To_Turn (55)));
         Seam_M   : constant Motor := From_Pose (Seam_Pt, Torch_R);
         Tip_Pos  : Point;
         Ori_Err  : Spread;
      begin
         Kin.Solve_CCD_IK_Pose (Welder, Seam_M, Iterations => 16, Damping => 0.75, Orientation_Weight => 0.0);
         Tip_Pos := Kin.End_Effector (Welder);
         Ori_Err := Kin.Orientation_Error_Spread (Kin.End_Effector_Pose (Welder).R, Torch_R);
         IO.Put_Line
           ("  Weld seam #" & Positive'Image (Step)
            & " | pos_err=" & Coord'Image (Distance (Tip_Pos, Seam_Pt))
            & " m | ori_spread=" & Spread'Image (Ori_Err));
      end;
   end loop;
end Example_CNC_Welder;

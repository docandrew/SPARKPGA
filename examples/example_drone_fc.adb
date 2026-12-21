------------------------------------------------------------------------------
--  SPARKPGA Example: Bare-Metal-Style 256 Hz Quadcopter Attitude & Geofence
--  Flight Control Loop (Zero FPU, Zero Trig, Zero Heap)
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;          use type Interfaces.Integer_64, Interfaces.Integer_16;
with SPARKPGA;            use SPARKPGA;
with SPARKPGA.Geometry;   use SPARKPGA.Geometry;
with SPARKPGA.Rotors;     use SPARKPGA.Rotors;
with SPARKPGA.Estimators;
with SPARKPGA.Control;

procedure Example_Drone_FC is
   package IO  renames Ada.Text_IO;
   package Est renames SPARKPGA.Estimators;
   package Ctl renames SPARKPGA.Control;

   --  Safe indoor flight arena: X,Z in [-5..5] m, Y in [0.2..3.0] m
   Arena : constant Plane_Array :=
     [Make_Plane ((-5.0, 0.0,  0.0),  Axis_X),
      Make_Plane (( 5.0, 0.0,  0.0), -Axis_X),
      Make_Plane (( 0.0, 0.2,  0.0),  Axis_Y),
      Make_Plane (( 0.0, 3.0,  0.0), -Axis_Y),
      Make_Plane (( 0.0, 0.0, -5.0),  Axis_Z),
      Make_Plane (( 0.0, 0.0,  5.0), -Axis_Z)];

   Filter   : Est.Attitude_Filter := Est.Create;
   Ctrl     : Ctl.Attitude_Controller := Ctl.Create;
   Raw_Goal : constant Point := (8.5, 4.2, -1.0); --  Outside the arena!
   Safe_Pt  : Point;
   Clamped  : Boolean;
   Des_Att  : Rotor;
   Torque   : Ctl.Torque_Command;
   Motors   : Ctl.Quad_DShot;
begin
   IO.Put_Line ("=== SPARKPGA Example: 256 Hz Zero-FPU Quadcopter FC ===");

   --  1. Clamp an out-of-bounds waypoint using exact 64-bit PGA geofencing
   Ctl.Clamp_To_Geofence (Raw_Goal, Arena, Safe_Pt, Clamped);
   IO.Put_Line ("  Goal clamped: " & Boolean'Image (Clamped)
                & " -> (" & Safe_Pt.X'Image & "," & Safe_Pt.Y'Image & "," & Safe_Pt.Z'Image & ")");

   --  2. Fuse 6-DOF raw IMU + compute desired tilt + geometric PID + DShot mixer
   for Tick in 1 .. 64 loop
      Est.Update_IMU
        (Filter,
         Gyro_Raw  => (X => 15, Y => 0, Z => -10),
         Accel_Raw => (X => 120, Y => 2_040, Z => -80),
         Rate_Hz   => 256);

      Des_Att := Ctl.Tilt_For_Accel ((2.0, 9.81, -0.5));
      Ctl.Step_Attitude_PID
        (Ctrl, Est.Attitude (Filter), Des_Att, Est.Body_Rates (Filter), 256, Torque);

      Motors := Ctl.To_DShot
        (Ctl.Mix_X_Quad
           (Collective => 0.45,
            Roll_Cmd   => To_Unit (Clamp_I64 ((Raw (Torque.Roll)  * Unit_Scale) / (64 * Coord_Scale),
                                              -Unit_Scale / 4, Unit_Scale / 4)),
            Pitch_Cmd  => To_Unit (Clamp_I64 ((Raw (Torque.Pitch) * Unit_Scale) / (64 * Coord_Scale),
                                              -Unit_Scale / 4, Unit_Scale / 4)),
            Yaw_Cmd    => To_Unit (Clamp_I64 ((Raw (Torque.Yaw)   * Unit_Scale) / (64 * Coord_Scale),
                                              -Unit_Scale / 4, Unit_Scale / 4))));
   end loop;

   IO.Put_Line ("  Final DShot (48..2047): FL=" & Motors.FL'Image
                & " FR=" & Motors.FR'Image
                & " BL=" & Motors.BL'Image
                & " BR=" & Motors.BR'Image);
end Example_Drone_FC;

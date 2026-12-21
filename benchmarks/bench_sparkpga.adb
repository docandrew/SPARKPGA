------------------------------------------------------------------------------
--  SPARKPGA Micro-Benchmark Suite (ns/op, pure fixed-point / integer math)
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Real_Time;       use Ada.Real_Time;
with Ada.Text_IO;
with Interfaces;          use type Interfaces.Integer_64, Interfaces.Integer_16;
with SPARKPGA;            use SPARKPGA;
with SPARKPGA.Geometry;   use SPARKPGA.Geometry;
with SPARKPGA.Rotors;     use SPARKPGA.Rotors;
with SPARKPGA.Motors;     use SPARKPGA.Motors;
with SPARKPGA.Estimators;
with SPARKPGA.Tracking;
with SPARKPGA.Control;
with SPARKPGA.Sensor_Fusion;

procedure Bench_SPARKPGA is
   package IO  renames Ada.Text_IO;
   package Est renames SPARKPGA.Estimators;
   package Trk renames SPARKPGA.Tracking;
   package Ctl renames SPARKPGA.Control;
   package Fus renames SPARKPGA.Sensor_Fusion;

   Iters : constant := 2_000_000;

   procedure Report (Name : String; N : Positive; Elapsed : Time_Span) is
      Ns_Total : constant Long_Long_Integer :=
        Long_Long_Integer (To_Duration (Elapsed) * 1.0E9);
      Ns_Op    : constant Long_Long_Integer := Ns_Total / Long_Long_Integer (N);
   begin
      IO.Put_Line ("  " & Name & ":" & Long_Long_Integer'Image (Ns_Op) & " ns/op");
   end Report;

   T0   : Time;
   Sink : I64 := 0;
begin
   IO.Put_Line ("SPARKPGA Zero-FPU Fixed-Point Benchmarks (" & Positive'Image (Iters) & " ops each):");

   --  1. Rotor * Rotor + Newton Renormalize
   declare
      R1 : Rotor := From_Axis_Turn (Axis_X, Degrees_To_Turn (17));
      R2 : constant Rotor := From_Axis_Turn (Axis_Y, Degrees_To_Turn (3));
   begin
      T0 := Clock;
      for I in 1 .. Iters loop
         R1 := Renormalize (R1 * R2);
      end loop;
      Report ("Rotor * Rotor + Renorm   ", Iters, Clock - T0);
      Sink := Sink + Raw (R1.S);
   end;

   --  2. Rotor Apply (Point)
   declare
      R : constant Rotor := From_Axis_Turn (Normalize (1.0, 2.0, 3.0), Degrees_To_Turn (42));
      P : Point := (10.0, -5.0, 7.0);
   begin
      T0 := Clock;
      for I in 1 .. Iters loop
         P := Apply (R, P);
      end loop;
      Report ("Rotor.Apply (Point)      ", Iters, Clock - T0);
      Sink := Sink + Raw (P.X);
   end;

   --  3. Motor * Motor
   declare
      M1 : Motor := From_Pose ((1.0, 2.0, 3.0), From_Axis_Turn (Axis_Z, Degrees_To_Turn (1)));
      M2 : constant Motor := From_Pose ((0.01, 0.0, 0.0), From_Axis_Turn (Axis_Y, Degrees_To_Turn (1)));
   begin
      T0 := Clock;
      for I in 1 .. Iters loop
         M1 := M1 * M2;
      end loop;
      Report ("Motor * Motor            ", Iters, Clock - T0);
      Sink := Sink + Raw (M1.T.E23);
   end;

   --  4. Exact 64-bit Plane Eval (P ^ X)
   declare
      Pl : constant Plane := Make_Plane ((0.0, 5.0, 0.0), Normalize (1.0, 2.0, -1.0));
      P  : Point := (12.5, -3.25, 8.75);
      D  : Signed_Dist := 0.0;
   begin
      T0 := Clock;
      for I in 1 .. Iters loop
         P.X := To_Coord (Raw (P.X) + (Raw (D) mod 7) - 3);
         D   := Eval (Pl, P);
      end loop;
      Report ("Plane.Eval (64-bit exact)", Iters, Clock - T0);
      Sink := Sink + Raw (D);
   end;

   --  5. Wildberger Vec_Spread (sin^2 theta, zero trig/sqrt)
   declare
      U : Vec3 := Normalize (3.0, 4.0, 5.0);
      V : constant Vec3 := Normalize (-2.0, 5.0, 1.0);
      S : Spread := 0.0;
   begin
      T0 := Clock;
      for I in 1 .. Iters loop
         U.X := To_Unit (Raw (U.X) + (Raw (S) mod 5) - 2);
         S   := Vec_Spread (U, V);
      end loop;
      Report ("Vec_Spread (RationalTrig)", Iters, Clock - T0);
      Sink := Sink + Raw (S);
   end;

   --  6. Full 6-DOF Spin(3) IMU Attitude Update
   declare
      F   : Est.Attitude_Filter := Est.Create;
      G   : constant Est.Raw_Sample := (X => 30, Y => -12, Z => 15);
      A   : constant Est.Raw_Sample := (X => 100, Y => 2_045, Z => -50);
      N_I : constant := 500_000;
   begin
      T0 := Clock;
      for I in 1 .. N_I loop
         Est.Update_IMU (F, G, A, 256);
      end loop;
      Report ("Estimators.Update_IMU    ", N_I, Clock - T0);
      Sink := Sink + Raw (Est.Attitude (F).S);
   end;

   --  7. 3D Alpha-Beta-Gamma Tracker Update
   declare
      T   : Trk.Tracker_3D := Trk.Create;
      N_T : constant := 500_000;
   begin
      Trk.Reset (T, Origin, (5.0, 0.0, 2.0));
      T0 := Clock;
      for I in 1 .. N_T loop
         Trk.Update (T, (10.0, 1.0, 4.0), 100);
      end loop;
      Report ("Tracking.Update (3D ABG) ", N_T, Clock - T0);
      Sink := Sink + Raw (T.Pos.X);
   end;

   --  8. Spin(3) Geometric Attitude PID + X-Quad Mixer
   declare
      Ctrl : Ctl.Attitude_Controller := Ctl.Create;
      Att  : constant Rotor := From_Axis_Turn (Axis_X, Degrees_To_Turn (12));
      Cmd  : Ctl.Torque_Command;
      DS   : Ctl.Quad_DShot;
      N_C  : constant := 500_000;
   begin
      T0 := Clock;
      for I in 1 .. N_C loop
         Ctl.Step_Attitude_PID (Ctrl, Att, SPARKPGA.Rotors.Identity, (0.2, 0.0, -0.1), 256, Cmd);
         DS := Ctl.To_DShot (Ctl.Mix_X_Quad (0.45, 0.05, -0.02, 0.01));
      end loop;
      Report ("Control.PID + X-Quad Mix ", N_C, Clock - T0);
      Sink := Sink + I64 (DS.FL);
   end;

   --  9. Two-Sensor 3D Bearing Triangulation
   declare
      R1  : constant Ray := (Start => (-10.0, 0.0, 0.0), Dir => Normalize (10.0, 4.0, 12.0));
      R2  : Ray          := (Start => ( 10.0, 0.0, 0.0), Dir => Normalize (-10.0, 4.0, 12.0));
      P   : Point;
      MQ  : Quadrance := 0.0;
      Ok  : Boolean;
      N_F : constant := 500_000;
   begin
      T0 := Clock;
      for I in 1 .. N_F loop
         R2.Start.X := To_Coord (Raw (R2.Start.X) + (Raw (MQ) mod 3) - 1);
         Fus.Triangulate_Rays (R1, R2, P, MQ, Ok);
      end loop;
      Report ("Sensor_Fusion.Triangulate", N_F, Clock - T0);
      Sink := Sink + Raw (P.X);
   end;

   --  10. Exact 64-Bit PGA Keep-Out Airspace Threat Evaluation
   declare
      Zone : constant Fus.Protected_Zone :=
        Fus.Make_Box_Zone ((-5.0, 0.0, -5.0), (5.0, 10.0, 5.0));
      T    : Trk.Tracker_3D := Trk.Create;
      Al   : Fus.Zone_Alert;
      N_Z  : constant := 500_000;
   begin
      Trk.Reset (T, (-12.0, 4.0, 0.0), (8.0, 0.0, 0.5));
      T0 := Clock;
      for I in 1 .. N_Z loop
         T.Pos.X := To_Coord (Raw (T.Pos.X) + (if Al.Ticks_To_Breach > 20 then 1 else -1));
         Fus.Evaluate_Zone_Threat (Zone, T, 50, 20, Al);
      end loop;
      Report ("Sensor_Fusion.Zone_Threat", N_Z, Clock - T0);
      Sink := Sink + Raw (Al.Entry_Point.X);
   end;

   if Sink = 123_456_789_012 then
      IO.Put_Line ("");
   end if;
end Bench_SPARKPGA;

------------------------------------------------------------------------------
--  SPARKPGA Example: Zero-FPU Laser Mosquito Zapper & Eye-Safety Interlock
--
--  Demonstrates an end-to-end "Photonic Fence" pipeline with zero FPU:
--    1. Two stereo IR/optical cameras triangulate a flying mosquito in 3D
--    2. Multi_Tracker smooths the 3D track at 100 Hz & predicts mirror lead
--    3. Tracking.Aim_Rotor computes the 2^-28 galvo pointing rotor
--    4. Sensor_Fusion.Check_Ray_Safety enforces an exact 64-bit PGA human
--       keep-out volume — immediately holding fire when the beam crosses it!
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;             use type Interfaces.Integer_64;
with SPARKPGA;               use SPARKPGA;
with SPARKPGA.Geometry;      use SPARKPGA.Geometry;
with SPARKPGA.Rotors;        use SPARKPGA.Rotors;
with SPARKPGA.Tracking;
with SPARKPGA.Sensor_Fusion;

procedure Example_Mosquito_Zapper is
   package IO  renames Ada.Text_IO;
   package Trk renames SPARKPGA.Tracking;
   package Fus renames SPARKPGA.Sensor_Fusion;
   use type Fus.Track_Status;

   --  Units: 1.0 = 1 metre (15.3 um spatial precision, ~3.7 nrad pointing).
   Cam_L     : constant Point := (-2.5, 0.3, 3.0);
   Cam_R     : constant Point := ( 2.5, 0.3, 3.0);
   Turret    : constant Point := ( 0.0, 0.4, 3.2);
   --  Human eye-safety keep-out zone standing near center of room
   Human_Box : constant Fus.Protected_Zone :=
     Fus.Make_Box_Zone ((-0.6, 0.0, -0.5), (0.6, 1.9, 0.5));
   Empty_Z   : constant Fus.Protected_Zone := Fus.Empty_Zone;

   Hz : constant Sample_Rate_Hz := 100;
   MT : Fus.Multi_Tracker :=
     Fus.Create
       ((Tracker_Cfg      => (Alpha => 0.4375, Beta => 0.125, Gamma => 0.0, Max_Gate_Q => 0.0),
         Assoc_Gate_Q     => 1.0,
         Bearing_Gate_S   => 0.015625,
         Confirm_Hits     => 3,
         Max_Coast_Frames => 8));

   Slot      : Fus.Track_Slot_Count := 0;
   Tri_Ok    : Boolean;
   Safe_Hits : Natural := 0;
   Hold_Hits : Natural := 0;
begin
   IO.Put_Line ("=== SPARKPGA Example: Laser Mosquito Zapper & Eye-Safety Interlock ===");

   --  Mosquito flies from (-2.2, 1.35, -1.6) to (+2.2, 1.35, -1.6) passing behind
   --  the human keep-out zone in the middle of the room!
   for K in 0 .. 110 loop
      declare
         Bug_P : constant Point :=
           (X => To_Coord (Raw (Coord'(-2.2)) + (I64 (K) * Raw (Coord'(4.0))) / I64 (Hz)),
            Y => 1.35,
            Z => -1.6);
         R_L   : constant Ray := (Start => Cam_L, Dir => Normalize (Bug_P - Cam_L));
         R_R   : constant Ray := (Start => Cam_R, Dir => Normalize (Bug_P - Cam_R));
      begin
         Fus.Begin_Frame (MT, Hz);
         Fus.Ingest_Bearing_Pair (MT, R_L, R_R, 0.05, Hz, Slot, Tri_Ok);
         Fus.End_Frame (MT, Empty_Z, Horizon_Ticks => 5, Rate_Hz => Hz);

         if Slot /= 0 and then MT.Tracks (Slot).Status = Fus.Track_Confirmed then
            declare
               Lead_Pt : constant Point :=
                 Trk.Predict_Position (MT.Tracks (Slot).State, Lead_Ticks => 2, Rate_Hz => Hz);
               Beam_D  : constant Vec3  := Normalize (Lead_Pt - Turret);
               Beam    : constant Ray   := (Start => Turret, Dir => Beam_D);
               Aim_R   : constant Rotor := Trk.Aim_Rotor (Turret, Axis_Z, Lead_Pt);
               Safety  : Fus.Beam_Safety_Result;
            begin
               Fus.Check_Ray_Safety (Human_Box, Beam, Max_Range => 8.0, Result => Safety);
               if Safety.Intersects then
                  Hold_Hits := Hold_Hits + 1;
               else
                  Safe_Hits := Safe_Hits + 1;
               end if;

               if K in 15 | 55 | 95 then
                  IO.Put ("  t=" & Natural'Image (K * 10) & " ms | lead=("
                          & Coord'Image (Lead_Pt.X) & "," & Coord'Image (Lead_Pt.Y) & ","
                          & Coord'Image (Lead_Pt.Z) & ") | galvo.s=" & Unit'Image (Aim_R.S)
                          & " | ");
                  if Safety.Intersects then
                     IO.Put_Line ("INTERLOCK TRIPPED (HOLD FIRE! entry_d="
                                  & Coord'Image (Safety.Entry_Dist) & " m)");
                  else
                     IO.Put_Line ("BEAM CLEAR -> SAFE TO FIRE");
                  end if;
               end if;
            end;
         end if;
      end;
   end loop;

   IO.Put_Line ("  Summary: clear_ticks=" & Natural'Image (Safe_Hits)
                & " | interlock_holds=" & Natural'Image (Hold_Hits));
end Example_Mosquito_Zapper;

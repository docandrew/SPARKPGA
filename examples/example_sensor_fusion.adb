------------------------------------------------------------------------------
--  SPARKPGA Example: Multi-Sensor Triangulation, Multi-Target Tracking &
--  Exact 64-Bit PGA Protected Airspace ("Keep-Out" Volume) Alerting
------------------------------------------------------------------------------
pragma Ada_2022;
with Ada.Text_IO;
with Interfaces;             use type Interfaces.Integer_64;
with SPARKPGA;               use SPARKPGA;
with SPARKPGA.Geometry;      use SPARKPGA.Geometry;
with SPARKPGA.Sensor_Fusion;

procedure Example_Sensor_Fusion is
   package IO  renames Ada.Text_IO;
   package Fus renames SPARKPGA.Sensor_Fusion;

   --  Protected airspace box: X,Z in [-4..4] m, Y in [0..6] m
   Keep_Out : constant Fus.Protected_Zone :=
     Fus.Make_Box_Zone ((-4.0, 0.0, -4.0), (4.0, 6.0, 4.0));

   --  Two optical/RF bearing-only ground stations watching the airspace
   Station_W : constant Point := (-12.0, 0.5, 10.0);
   Station_E : constant Point := ( 12.0, 0.5, 10.0);

   Hz     : constant Sample_Rate_Hz := 20;
   MT     : Fus.Multi_Tracker       := Fus.Create;
   Slot   : Fus.Track_Slot_Count;
   Tri_Ok : Boolean;
begin
   IO.Put_Line ("=== SPARKPGA Example: Sensor Fusion & Protected Airspace Alerts ===");

   for Tick in 0 .. 40 loop
      declare
         --  Target 1: safe transit passing south of the keep-out box (radar fix)
         Safe_P : constant Point :=
           (To_Coord (Raw (Coord'(-10.0)) + (I64 (Tick) * Raw (Coord'(4.0))) / I64 (Hz)),
            2.5, -8.5);
         --  Target 2: inbound drone heading straight into the keep-out box (2 bearing rays!)
         Intr_P : constant Point :=
           (To_Coord (Raw (Coord'(-10.0)) + (I64 (Tick) * Raw (Coord'(4.0))) / I64 (Hz)),
            2.5, 0.5);
         Ray_W : constant Ray := (Start => Station_W, Dir => Normalize (Intr_P - Station_W));
         Ray_E : constant Ray := (Start => Station_E, Dir => Normalize (Intr_P - Station_E));
      begin
         Fus.Begin_Frame (MT, Hz);
         Fus.Ingest_Position (MT, Safe_P, Hz, Slot);
         Fus.Ingest_Bearing_Pair (MT, Ray_W, Ray_E, Max_Miss_Q => 0.5,
                                  Rate_Hz => Hz, Assigned_Slot => Slot, Triangulated => Tri_Ok);
         Fus.End_Frame (MT, Keep_Out, Horizon_Ticks => 25, Rate_Hz => Hz);

         if Tick in 10 | 20 | 32 then
            IO.Put_Line
              ("  t=" & Natural'Image ((Tick * 1_000) / Hz) & " ms"
               & " | confirmed=" & Natural'Image (MT.Confirmed_Count)
               & " | warnings=" & Natural'Image (MT.Breach_Warning_Count)
               & " | intrusions=" & Natural'Image (MT.Intrusion_Count));
            if MT.Highest_Threat_Slot /= 0 then
               declare
                  A : Fus.Zone_Alert renames MT.Tracks (MT.Highest_Threat_Slot).Alert;
               begin
                  IO.Put_Line
                    ("    -> Track #" & Natural'Image (MT.Tracks (MT.Highest_Threat_Slot).ID)
                     & ": " & A.Level'Image
                     & " (TTB=" & Natural'Image (A.Ticks_To_Breach) & " ticks,"
                     & " entry=(" & A.Entry_Point.X'Image & "," & A.Entry_Point.Y'Image
                     & "," & A.Entry_Point.Z'Image & "))");
               end;
            end if;
         end if;
      end;
   end loop;
end Example_Sensor_Fusion;

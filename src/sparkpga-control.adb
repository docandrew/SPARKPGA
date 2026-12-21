------------------------------------------------------------------------------
--  SPARKPGA.Control — Geometric Control, Geofencing & Mixer Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Control with SPARK_Mode is

   function Is_Inside_Geofence
     (Pt     : Point;
      Fences : Plane_Array) return Boolean
   is
   begin
      for I in Fences'Range loop
         if Raw (Eval (Fences (I), Pt)) < 0 then
            return False;
         end if;
      end loop;
      return True;
   end Is_Inside_Geofence;

   procedure Clamp_To_Geofence
     (Goal        : Point;
      Fences      : Plane_Array;
      Clamped     : out Point;
      Was_Clamped : out Boolean;
      Passes      : Positive := 2)
   is
      P : Point := Goal;
   begin
      Was_Clamped := False;
      for Pass in 1 .. Passes loop
         declare
            Moved : Boolean := False;
         begin
            for I in Fences'Range loop
               declare
                  Dist_44 : constant I64 := Raw (Eval (Fences (I), P));
               begin
                  if Dist_44 < 0 then
                     Was_Clamped := True;
                     Moved       := True;
                     declare
                        Pen_16 : constant I64 :=
                          Clamp_I64 ((-Dist_44) / Unit_Scale, 0, Coord_Raw_Limit);
                     begin
                        P :=
                          (X => To_Coord (Raw (P.X) + (Pen_16 * Raw (Fences (I).A)) / Unit_Scale),
                           Y => To_Coord (Raw (P.Y) + (Pen_16 * Raw (Fences (I).B)) / Unit_Scale),
                           Z => To_Coord (Raw (P.Z) + (Pen_16 * Raw (Fences (I).C)) / Unit_Scale));
                     end;
                  end if;
               end;
            end loop;
            exit when not Moved;
         end;
      end loop;
      Clamped := P;
   end Clamp_To_Geofence;

   function Tilt_For_Accel
     (Accel_Cmd   : Point;
      Thrust_Axis : Vec3  := Axis_Y;
      Yaw_Heading : Rotor := SPARKPGA.Rotors.Identity) return Rotor
   is
      U_Des  : constant Vec3  := Normalize (Accel_Cmd);
      R_Tilt : constant Rotor := From_To (Thrust_Axis, U_Des);
   begin
      return Renormalize (R_Tilt * Yaw_Heading);
   end Tilt_For_Accel;

   function Create
     (Gains : PID_Gains := Default_PID_Gains) return Attitude_Controller
   is
   begin
      return (Gains => Gains, Int_Err => Origin, Last_Err => Origin);
   end Create;

   procedure Reset (Ctrl : in out Attitude_Controller) is
   begin
      Ctrl.Int_Err  := Origin;
      Ctrl.Last_Err := Origin;
   end Reset;

   procedure Step_Attitude_PID
     (Ctrl       : in out Attitude_Controller;
      Current    : Rotor;
      Desired    : Rotor;
      Body_Rates : Point;
      Rate_Hz    : Sample_Rate_Hz;
      Command    : out Torque_Command)
   is
      G     : PID_Gains renames Ctrl.Gains;
      Hz    : constant I64   := I64 (Rate_Hz);
      Err   : constant Point := Axis_Error (Current, Desired);
      Max_I : constant I64   := Raw (G.Max_Int);
      Max_O : constant I64   := Raw (G.Max_Out);

      Ex : constant I64 := Raw (Err.X);
      Ey : constant I64 := Raw (Err.Y);
      Ez : constant I64 := Raw (Err.Z);

      Ix : constant I64 := Clamp_I64 (Raw (Ctrl.Int_Err.X) + Ex / Hz, -Max_I, Max_I);
      Iy : constant I64 := Clamp_I64 (Raw (Ctrl.Int_Err.Y) + Ey / Hz, -Max_I, Max_I);
      Iz : constant I64 := Clamp_I64 (Raw (Ctrl.Int_Err.Z) + Ez / Hz, -Max_I, Max_I);

      --  Torque = Kp * Err + Ki * Int_Err - Kd * Body_Rates (all in 16.16 Coord):
      Rx : constant I64 :=
        (Raw (G.Kp_Roll) * Ex + Raw (G.Ki_Roll) * Ix - Raw (G.Kd_Roll) * Raw (Body_Rates.X))
        / Coord_Scale;
      Ry : constant I64 :=
        (Raw (G.Kp_Yaw) * Ey + Raw (G.Ki_Yaw) * Iy - Raw (G.Kd_Yaw) * Raw (Body_Rates.Y))
        / Coord_Scale;
      Rz : constant I64 :=
        (Raw (G.Kp_Pitch) * Ez + Raw (G.Ki_Pitch) * Iz - Raw (G.Kd_Pitch) * Raw (Body_Rates.Z))
        / Coord_Scale;
   begin
      Ctrl.Int_Err  := (X => To_Coord (Ix), Y => To_Coord (Iy), Z => To_Coord (Iz));
      Ctrl.Last_Err := Err;

      Command :=
        (Roll  => To_Coord (Clamp_I64 (Rx, -Max_O, Max_O)),
         Yaw   => To_Coord (Clamp_I64 (Ry, -Max_O, Max_O)),
         Pitch => To_Coord (Clamp_I64 (Rz, -Max_O, Max_O)));
   end Step_Attitude_PID;

   function Mix_X_Quad
     (Collective : Throttle_Unit;
      Roll_Cmd   : Unit;
      Pitch_Cmd  : Unit;
      Yaw_Cmd    : Unit) return Quad_Throttle
   is
      C : constant I64 := Raw (Collective);
      R : constant I64 := Raw (Roll_Cmd);
      P : constant I64 := Raw (Pitch_Cmd);
      Y : constant I64 := Raw (Yaw_Cmd);

      function Sat (V : I64) return Throttle_Unit is
      begin
         return Throttle_Unit (To_Unit (Clamp_I64 (V, 0, Unit_Scale)));
      end Sat;
   begin
      return
        (FL => Sat (C + R + P + Y),
         FR => Sat (C - R + P - Y),
         BL => Sat (C + R - P - Y),
         BR => Sat (C - R - P + Y));
   end Mix_X_Quad;

   function To_DShot (Q : Quad_Throttle) return Quad_DShot is
      function Conv (U : Throttle_Unit) return DShot_Cmd is
         V : constant I64 := 48 + (Raw (U) * 1_999) / Unit_Scale;
      begin
         return DShot_Cmd (Clamp_I64 (V, 48, 2_047));
      end Conv;
   begin
      return
        (FL => Conv (Q.FL),
         FR => Conv (Q.FR),
         BL => Conv (Q.BL),
         BR => Conv (Q.BR));
   end To_DShot;

end SPARKPGA.Control;

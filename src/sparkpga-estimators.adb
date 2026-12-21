------------------------------------------------------------------------------
--  SPARKPGA.Estimators — Spin(3) IMU & Heading Filter Implementation
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Estimators with SPARK_Mode is

   function Create
     (Config        : IMU_Config := Default_IMU_Config;
      Initial_Guess : Rotor      := SPARKPGA.Rotors.Identity) return Attitude_Filter
   is
   begin
      return
        (Config          => Config,
         Est_Attitude    => Exact_Normalize (Initial_Guess),
         Gyro_Bias       => Origin,
         Last_Body_Rates => Origin,
         Gravity_Trusted => False);
   end Create;

   procedure Update_IMU
     (Filter    : in out Attitude_Filter;
      Gyro_Raw  : Raw_Sample;
      Accel_Raw : Raw_Sample;
      Rate_Hz   : Sample_Rate_Hz := 256)
   is
      Cfg     : IMU_Config renames Filter.Config;
      G_LSB   : constant I64 := I64 (Cfg.Gyro_LSB_Per_RadS);
      A_LSB   : constant I64 := I64 (Cfg.Accel_LSB_Per_G);
      Max_B   : constant I64 := Raw (Cfg.Max_Bias_RadS);

      --  1. Convert raw gyro counts -> 16.16 rad/s and remove learned bias:
      Wx : constant I64 := (I64 (Gyro_Raw.X) * Coord_Scale) / G_LSB - Raw (Filter.Gyro_Bias.X);
      Wy : constant I64 := (I64 (Gyro_Raw.Y) * Coord_Scale) / G_LSB - Raw (Filter.Gyro_Bias.Y);
      Wz : constant I64 := (I64 (Gyro_Raw.Z) * Coord_Scale) / G_LSB - Raw (Filter.Gyro_Bias.Z);

      Omega : constant Point := (X => To_Coord (Wx), Y => To_Coord (Wy), Z => To_Coord (Wz));

      --  2. Integrate angular velocity directly on Spin(3):
      Delta_R : constant Rotor := From_Angular_Step (Omega, Rate_Hz);
      Est_R   : Rotor          := Renormalize (Filter.Est_Attitude * Delta_R);

      --  3. Accelerometer gravity quadrance trust gate (zero sqrt):
      Ax_Raw : constant I64 := I64 (Accel_Raw.X);
      Ay_Raw : constant I64 := I64 (Accel_Raw.Y);
      Az_Raw : constant I64 := I64 (Accel_Raw.Z);
      Q_Acc  : constant I64 := Ax_Raw * Ax_Raw + Ay_Raw * Ay_Raw + Az_Raw * Az_Raw;
      G_Sq   : constant I64 := A_LSB * A_LSB;
      Lo_Q   : constant I64 := (G_Sq * I64 (Cfg.Min_G_Sq_Pct)) / 100;
      Hi_Q   : constant I64 := (G_Sq * I64 (Cfg.Max_G_Sq_Pct)) / 100;
      Gain_D : constant I64 := 2 ** Cfg.Accel_Gain_Shift;
      Bias_D : constant I64 := 2 ** Cfg.Bias_Gain_Shift;
   begin
      Filter.Last_Body_Rates := Omega;
      Filter.Gravity_Trusted := False;

      if Q_Acc > Lo_Q and then Q_Acc < Hi_Q then
         Filter.Gravity_Trusted := True;
         declare
            --  Measured gravity/proper-accel direction in body frame:
            A_Meas : constant Vec3 :=
              Normalize
                (To_Coord (Ax_Raw * 32),
                 To_Coord (Ay_Raw * 32),
                 To_Coord (Az_Raw * 32));
            --  Predicted World_Up rotated into body frame (~Est_R * Up * Est_R):
            U_Est  : constant Vec3 := Apply (Rev (Est_R), Cfg.World_Up);
            --  Exact GA shortest-arc correction rotor aligning A_Meas -> U_Est:
            R_Corr : constant Rotor       := From_To (A_Meas, U_Est);
            Sign_C : constant Sign_Factor := (if Raw (R_Corr.S) < 0 then -1 else 1);
            B1_C   : constant I64         := (Sign_C * Raw (R_Corr.E23)) / Gain_D;
            B2_C   : constant I64         := (Sign_C * Raw (R_Corr.E31)) / Gain_D;
            B3_C   : constant I64         := (Sign_C * Raw (R_Corr.E12)) / Gain_D;
            R_Tiny : constant Rotor :=
              Renormalize
                ((S   => 1.0,
                  E23 => To_Unit (B1_C),
                  E31 => To_Unit (B2_C),
                  E12 => To_Unit (B3_C)));
         begin
            Est_R := Renormalize (Est_R * R_Tiny);

            --  Integral gyro-bias observer along tilt axes (orthogonal to Up):
            Filter.Gyro_Bias :=
              (X => To_Coord (Clamp_I64 (Raw (Filter.Gyro_Bias.X) + (B1_C / 4_096) / Bias_D,
                                         -Max_B, Max_B)),
               Y => To_Coord (Clamp_I64 (Raw (Filter.Gyro_Bias.Y) + (B2_C / 4_096) / Bias_D,
                                         -Max_B, Max_B)),
               Z => To_Coord (Clamp_I64 (Raw (Filter.Gyro_Bias.Z) + (B3_C / 4_096) / Bias_D,
                                         -Max_B, Max_B)));
         end;
      end if;

      Filter.Est_Attitude := Est_R;
   end Update_IMU;

   procedure Update_Heading
     (Filter    : in out Attitude_Filter;
      Mag_Body  : Vec3;
      Ref_North : Vec3       := Axis_X;
      Mag_Shift : Gain_Shift := 5)
   is
      Up        : constant Vec3 := Filter.Config.World_Up;
      --  Rotate measured magnetometer vector to world frame and remove vertical component:
      Mag_World : constant Vec3 := Apply (Filter.Est_Attitude, Mag_Body);
      M_Dot_Up  : constant Unit := Dot (Mag_World, Up);
      M_Horiz   : constant Vec3 := Mag_World - Scale (Up, M_Dot_Up);
      N_Dot_Up  : constant Unit := Dot (Ref_North, Up);
      N_Horiz   : constant Vec3 := Ref_North - Scale (Up, N_Dot_Up);
      M_Len_Sq  : constant I64  := Raw (Dot (M_Horiz, M_Horiz));
      N_Len_Sq  : constant I64  := Raw (Dot (N_Horiz, N_Horiz));
      Gain_D    : constant I64  := 2 ** Mag_Shift;
   begin
      if M_Len_Sq < Unit_Scale / 64 or else N_Len_Sq < Unit_Scale / 64 then
         return;
      end if;
      declare
         M_U    : constant Vec3  := Normalize (M_Horiz);
         N_U    : constant Vec3  := Normalize (N_Horiz);
         --  World-frame yaw rotor rotating measured horizontal field onto Ref_North:
         R_Yaw  : constant Rotor       := From_To (M_U, N_U);
         Sign_Y : constant Sign_Factor := (if Raw (R_Yaw.S) < 0 then -1 else 1);
         R_Step : constant Rotor       :=
           Renormalize
             ((S   => 1.0,
               E23 => To_Unit ((Sign_Y * Raw (R_Yaw.E23)) / Gain_D),
               E31 => To_Unit ((Sign_Y * Raw (R_Yaw.E31)) / Gain_D),
               E12 => To_Unit ((Sign_Y * Raw (R_Yaw.E12)) / Gain_D)));
      begin
         --  Left-multiply because R_Step is expressed in world frame!
         Filter.Est_Attitude := Renormalize (R_Step * Filter.Est_Attitude);
      end;
   end Update_Heading;

end SPARKPGA.Estimators;

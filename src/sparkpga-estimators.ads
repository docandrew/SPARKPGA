------------------------------------------------------------------------------
--  SPARKPGA.Estimators — Zero-FPU Spin(3) IMU & Heading Attitude Estimation
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Complementary / Mahony-style nonlinear observer directly on Spin(3):
--    * Zero Euler angles, zero atan2/asin, zero gimbal lock, zero FPU
--    * Configurable 16-bit ADC scaling (MPU-6000, ICM-42688, BMI088, etc.)
--    * Exact quadrance gravity gate rejects high-G shocks & freefall
--    * Learns and cancels steady body-frame gyroscope bias automatically
--    * Optional magnetometer/heading horizontal correction
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Rotors;   use SPARKPGA.Rotors;

package SPARKPGA.Estimators with Pure, SPARK_Mode is

   --  Raw 16-bit signed 3-axis sensor sample (SPI/I2C ADC counts).
   type Raw_Sample is record
      X, Y, Z : I16 := 0;
   end record;

   subtype Positive_LSB is Positive range 1 .. 32_768;
   subtype Gain_Shift   is Positive range 1 .. 14;
   subtype Gate_Percent is Positive range 10 .. 400;

   --  Configurable IMU calibration & filter tuning.
   --  Defaults match an MPU-6000 / ICM-42688 / BMI088 configured for
   --  +/-32 rad/s (1024 LSB/(rad/s)) and +/-16 g (2048 LSB/g), +Y up.
   type IMU_Config is record
      Gyro_LSB_Per_RadS : Positive_LSB := 1_024;
      Accel_LSB_Per_G   : Positive_LSB := 2_048;
      --  World "Up" reference direction (e.g. +Y for Y-up, +Z for ENU Z-up).
      World_Up          : Vec3         := Axis_Y;
      --  Accept accel gravity vector only when ||a||^2 is within [Min%, Max%] of 1g^2.
      Min_G_Sq_Pct      : Gate_Percent := 60;
      Max_G_Sq_Pct      : Gate_Percent := 150;
      --  Complementary correction gain = 1 / 2^Accel_Gain_Shift per tick
      --  (5 => 1/32 ~= 3.1% at 256 Hz; increase for quieter/slower fusion).
      Accel_Gain_Shift  : Gain_Shift   := 5;
      --  Gyro bias integral shift (larger = slower bias adaptation).
      Bias_Gain_Shift   : Gain_Shift   := 6;
      --  Maximum learned gyro bias magnitude per axis (rad/s in 16.16 Coord).
      Max_Bias_RadS     : Coord        := 1.0;
   end record;

   Default_IMU_Config : constant IMU_Config := (others => <>);

   type Attitude_Filter is record
      Config          : IMU_Config := Default_IMU_Config;
      Est_Attitude    : Rotor      := SPARKPGA.Rotors.Identity;
      Gyro_Bias       : Point      := Origin;
      Last_Body_Rates : Point      := Origin;
      Gravity_Trusted : Boolean    := False;
   end record;

   function Create
     (Config        : IMU_Config := Default_IMU_Config;
      Initial_Guess : Rotor      := SPARKPGA.Rotors.Identity) return Attitude_Filter;

   --  Fuse one raw 6-DOF IMU tick (gyro + accel) at Rate_Hz.
   procedure Update_IMU
     (Filter    : in out Attitude_Filter;
      Gyro_Raw  : Raw_Sample;
      Accel_Raw : Raw_Sample;
      Rate_Hz   : Sample_Rate_Hz := 256);

   --  Optional horizontal heading/magnetometer correction: projects measured
   --  magnetic field and Ref_North perpendicular to World_Up so magnetic dip
   --  never perturbs roll or pitch!
   procedure Update_Heading
     (Filter     : in out Attitude_Filter;
      Mag_Body   : Vec3;
      Ref_North  : Vec3       := Axis_X;
      Mag_Shift  : Gain_Shift := 5);

   function Attitude        (F : Attitude_Filter) return Rotor   is (F.Est_Attitude);
   function Gyro_Bias       (F : Attitude_Filter) return Point   is (F.Gyro_Bias);
   function Body_Rates      (F : Attitude_Filter) return Point   is (F.Last_Body_Rates);
   function Gravity_Trusted (F : Attitude_Filter) return Boolean is (F.Gravity_Trusted);

end SPARKPGA.Estimators;

------------------------------------------------------------------------------
--  SPARKPGA.Sensor_Fusion — Zero-FPU Multi-Sensor Triangulation,
--  Multi-Target Tracking & Exact 64-Bit PGA Protected Airspace Alerting
--
--  Copyright (C) 2026 Jon Andrew
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
--
--  Unifies 3D PGA solid geometry, Wildberger Rational Trigonometry, and
--  fixed-point kinematic tracking for radar, RF, acoustic & optical fusion:
--    * Exact 3D skew-ray triangulation (Triangulate_Rays) with miss-distance Q
--    * Exact 3-anchor UWB/acoustic range trilateration (Trilaterate_3_Anchors)
--    * Convex 64-bit PGA Keep-Out Airspace (Protected_Zone) with instant
--      intrusion detection AND predictive trajectory breach alerts
--    * Zero-heap fixed-capacity Multi_Tracker fusing 3D fixes & bearing rays
------------------------------------------------------------------------------
pragma Ada_2022;
with SPARKPGA.Geometry; use SPARKPGA.Geometry;
with SPARKPGA.Motors;   use SPARKPGA.Motors;
with SPARKPGA.Tracking; use SPARKPGA.Tracking;

package SPARKPGA.Sensor_Fusion with Pure, SPARK_Mode is

   ---------------------------------------------------------------------------
   --  Multi-Sensor Bearing Triangulation & Range Trilateration
   ---------------------------------------------------------------------------

   --  Transform a local-frame sensor bearing (camera pixel ray, acoustic DoA,
   --  or RF AoA vector) into a world-space 3D Ray via the sensor's PGA Motor.
   function Sensor_Ray_To_World
     (Sensor_Pose   : Motor;
      Local_Bearing : Vec3) return Ray;

   --  Project a 3D point onto the closest forward point along a bearing Ray.
   function Closest_Point_On_Ray (Pt : Point; R : Ray) return Point;

   --  Exact zero-trig 3D triangulation of two skew bearing Rays R1 and R2.
   --  Finds the minimal-distance midpoint Position in front of BOTH sensors
   --  (t1 > 0, t2 > 0) and returns the squared miss distance Miss_Q between
   --  the two rays so callers can reject ghost crossings cleanly.
   --  Rejects nearly parallel rays whose Spread < Min_Spread.
   procedure Triangulate_Rays
     (R1, R2     : Ray;
      Position   : out Point;
      Miss_Q     : out Quadrance;
      Valid      : out Boolean;
      Min_Spread : Spread := 0.00390625); --  1 / 256 (~3.6 deg crossing)

   --  Exact zero-trig 3-anchor range trilateration (UWB / acoustic / radar).
   --  Given 3 non-collinear anchors A1, A2, A3 and measured distances R1, R2, R3,
   --  solves for the 3D Position on the half-space side indicated by Above_Side
   --  and reports Residual_Q = max |d_i^2 - R_i^2| quality metric.
   procedure Trilaterate_3_Anchors
     (A1, A2, A3 : Point;
      R1, R2, R3 : Coord;
      Above_Side : Vec3;
      Position   : out Point;
      Residual_Q : out Quadrance;
      Valid      : out Boolean);

   ---------------------------------------------------------------------------
   --  Exact 64-Bit PGA Protected Airspace ("Keep-Out" Convex Polyhedron)
   ---------------------------------------------------------------------------

   Max_Zone_Planes : constant := 12;
   subtype Zone_Plane_Count is Natural range 0 .. Max_Zone_Planes;
   subtype Zone_Plane_Index is Positive range 1 .. Max_Zone_Planes;
   type Zone_Plane_Array is array (Zone_Plane_Index) of Plane;

   --  Convex keep-out volume defined by inward-pointing PGA planes:
   --  a point Pt is INSIDE the protected volume iff Eval(Pl, Pt) >= 0 for all
   --  planes 1 .. Count (100% exact 64-bit 2^-44 arithmetic!).
   type Protected_Zone is record
      Planes : Zone_Plane_Array := [others => (A => 0.0, B => 1.0, C => 0.0, D => 0.0)];
      Count  : Zone_Plane_Count := 0;
   end record;

   Empty_Zone : constant Protected_Zone := (others => <>);

   --  Convenience constructor for an axis-aligned 6-plane protected box/corridor.
   function Make_Box_Zone (Min_Pt, Max_Pt : Point) return Protected_Zone;

   --  Append an inward-pointing PGA half-space plane to a convex Protected_Zone.
   procedure Add_Plane (Z : in out Protected_Zone; Pl : Plane);

   --  Returns True iff Z is non-empty and Pt is inside/on all faces of Z.
   function Is_Inside_Zone (Z : Protected_Zone; Pt : Point) return Boolean;

   type Zone_Alert_Level is
     (Alert_Clear,
      Alert_Predicted_Breach,
      Alert_Intrusion);

   type Zone_Alert is record
      Level           : Zone_Alert_Level := Alert_Clear;
      Ticks_To_Breach : Natural          := 0;
      Entry_Point     : Point            := Origin;
   end record;

   No_Alert : constant Zone_Alert := (others => <>);

   --  Evaluate a tracked target against a Protected_Zone:
   --    * Alert_Intrusion        if Trk.Pos is already inside Z
   --    * Alert_Predicted_Breach if the predicted path over Horizon_Ticks
   --      crosses any face of Z (using exact PGA Meet_Segment_Plane), with
   --      exact Entry_Point and estimated Ticks_To_Breach
   --    * Alert_Clear            otherwise
   procedure Evaluate_Zone_Threat
     (Z             : Protected_Zone;
      Trk           : Tracker_3D;
      Horizon_Ticks : Positive;
      Rate_Hz       : Sample_Rate_Hz;
      Alert         : out Zone_Alert);

   type Beam_Safety_Result is record
      Intersects  : Boolean := False; --  True = beam enters Protected_Zone (INTERLOCK TRIP!)
      Entry_Dist  : Coord   := 0.0;   --  Distance along ray to first entry (0.0 if origin inside)
      Exit_Dist   : Coord   := 0.0;   --  Distance along ray to exit (capped at Max_Range)
      Entry_Point : Point   := Origin;
   end record;

   Beam_Clear : constant Beam_Safety_Result := (others => <>);

   --  Exact 64-bit PGA ray-vs-Protected_Zone laser / beam safety interlock
   --  (Cyrus-Beck clipping on segment Start -> Advance(Start, Dir, Max_Range)).
   --  Returns Intersects => True if the beam originates inside Z or crosses any
   --  face of Z within Max_Range, along with exact entry/exit distances.
   procedure Check_Ray_Safety
     (Z         : Protected_Zone;
      Beam      : Ray;
      Max_Range : Nonneg_Coord;
      Result    : out Beam_Safety_Result);

   ---------------------------------------------------------------------------
   --  Zero-Heap Fixed-Capacity Multi-Target Tracker & Heterogeneous Fusion
   ---------------------------------------------------------------------------

   Max_Tracks : constant := 16;
   subtype Track_Slot_Count is Natural range 0 .. Max_Tracks;
   subtype Track_Slot_Index is Positive range 1 .. Max_Tracks;

   type Track_Status is
     (Track_Empty,
      Track_Tentative,
      Track_Confirmed,
      Track_Coasting);

   type Track_Entry is record
      ID             : Natural      := 0;
      Status         : Track_Status := Track_Empty;
      State          : Tracker_3D;
      Hit_Count      : Natural      := 0;
      Miss_Streak    : Natural      := 0;
      Updated_Frame  : Boolean      := False;
      Alert          : Zone_Alert   := No_Alert;
   end record;

   type Track_Array is array (Track_Slot_Index) of Track_Entry;

   type Fusion_Config is record
      Tracker_Cfg        : Tracker_Config :=
        (Alpha => 0.34375, Beta => 0.078125, Gamma => 0.0, Max_Gate_Q => 0.0);
      --  Max squared distance to associate a 3D position detection with a track.
      Assoc_Gate_Q       : Quadrance := 9.0;
      --  Max Wildberger Spread (sin^2 angle) to associate a bearing-only ray
      --  with an existing 3D track (0.015625 = 1/64 ~= 7.2 deg half-cone).
      Bearing_Gate_S     : Spread    := 0.015625;
      --  Consecutive hits required to promote Tentative -> Confirmed.
      Confirm_Hits       : Positive  := 3;
      --  Missed frames before a Confirmed/Coasting track is dropped.
      Max_Coast_Frames   : Positive  := 10;
   end record;

   Default_Fusion_Config : constant Fusion_Config := (others => <>);

   type Multi_Tracker is record
      Config               : Fusion_Config    := Default_Fusion_Config;
      Tracks               : Track_Array;
      Next_ID              : Positive         := 1;
      Confirmed_Count      : Track_Slot_Count := 0;
      Intrusion_Count      : Track_Slot_Count := 0;
      Breach_Warning_Count : Track_Slot_Count := 0;
      Highest_Threat_Slot  : Track_Slot_Count := 0;
   end record;

   function Create (Config : Fusion_Config := Default_Fusion_Config) return Multi_Tracker;

   --  Step 1 of each sensor frame: predict all active tracks forward 1 tick.
   procedure Begin_Frame
     (M       : in out Multi_Tracker;
      Rate_Hz : Sample_Rate_Hz);

   --  Step 2a: Fuse a 3D position measurement (radar / LiDAR / UWB / cross-fix).
   --  Associates to the nearest track within Assoc_Gate_Q or births a new
   --  Tentative track. Assigned_Slot = 0 if track table is full.
   procedure Ingest_Position
     (M             : in out Multi_Tracker;
      Meas          : Point;
      Rate_Hz       : Sample_Rate_Hz;
      Assigned_Slot : out Track_Slot_Count);

   --  Step 2b: Fuse a bearing-only ray (optical camera, acoustic array, RF DF)
   --  into the closest active track within Bearing_Gate_S (zero atan2/acos!).
   procedure Ingest_Bearing
     (M            : in out Multi_Tracker;
      Sensor_Ray   : Ray;
      Rate_Hz      : Sample_Rate_Hz;
      Matched_Slot : out Track_Slot_Count);

   --  Step 2c: Triangulate a pair of bearing rays from two sensors; if the
   --  crossing is valid and Miss_Q <= Max_Miss_Q, fuse it via Ingest_Position.
   procedure Ingest_Bearing_Pair
     (M             : in out Multi_Tracker;
      R1, R2        : Ray;
      Max_Miss_Q    : Quadrance;
      Rate_Hz       : Sample_Rate_Hz;
      Assigned_Slot : out Track_Slot_Count;
      Triangulated  : out Boolean);

   --  Step 3: Advance coasting/drop lifecycle and evaluate every confirmed
   --  track against the Protected_Zone keep-out airspace!
   procedure End_Frame
     (M             : in out Multi_Tracker;
      Zone          : Protected_Zone;
      Horizon_Ticks : Positive;
      Rate_Hz       : Sample_Rate_Hz);

end SPARKPGA.Sensor_Fusion;

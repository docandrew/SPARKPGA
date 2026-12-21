------------------------------------------------------------------------------
--  SPARKPGA.Kinematics — Serial-Chain FK & 6-DOF Zero-Trig Rotor CCD IK Body
--  SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
------------------------------------------------------------------------------
pragma Ada_2022;

package body SPARKPGA.Kinematics with SPARK_Mode is

   Min_Q : constant Quadrance := 2#0.0000_0000_0000_01#; --  2^-14

   function Ball_Link
     (Length       : Nonneg_Coord;
      Max_Tan_Half : Nonneg_Slope := 1.5) return Link_Spec
   is
     ((Kind         => Joint_Ball,
       Offset       => (X => 0.0, Y => Length, Z => 0.0),
       Axis         => Axis_X,
       Max_Tan_Half => Max_Tan_Half,
       Min_Slide    => 0.0,
       Max_Slide    => 0.0));

   function Revolute_Link
     (Length       : Nonneg_Coord;
      Axis         : Vec3;
      Max_Tan_Half : Nonneg_Slope := 2.0) return Link_Spec
   is
     ((Kind         => Joint_Revolute,
       Offset       => (X => 0.0, Y => Length, Z => 0.0),
       Axis         => Axis,
       Max_Tan_Half => Max_Tan_Half,
       Min_Slide    => 0.0,
       Max_Slide    => 0.0));

   function Revolute_Link_Offset
     (Offset       : Point;
      Axis         : Vec3;
      Max_Tan_Half : Nonneg_Slope := 2.0) return Link_Spec
   is
     ((Kind         => Joint_Revolute,
       Offset       => Offset,
       Axis         => Axis,
       Max_Tan_Half => Max_Tan_Half,
       Min_Slide    => 0.0,
       Max_Slide    => 0.0));

   function Prismatic_Link
     (Axis        : Vec3;
      Min_Slide   : Coord;
      Max_Slide   : Coord;
      Base_Offset : Point := Origin) return Link_Spec
   is
     ((Kind         => Joint_Prismatic,
       Offset       => Base_Offset,
       Axis         => Axis,
       Max_Tan_Half => 0.0,
       Min_Slide    => Min_Slide,
       Max_Slide    => Max_Slide));

   function Project_Twist (R : Rotor; Axis : Vec3) return Rotor is
      Ax   : constant Vec3        := Normalize (Axis);
      Sign : constant Sign_Factor := (if Raw (R.S) < 0 then -1 else 1);
      S_In : constant I64         := Sign * Raw (R.S);
      B1   : constant I64         := Sign * Raw (R.E23);
      B2   : constant I64         := Sign * Raw (R.E31);
      B3   : constant I64         := Sign * Raw (R.E12);
      --  Project bivector B onto unit hinge Axis: p = B . Ax (at 2^28 scale)
      P28  : constant I64 :=
        Clamp_I64
          ((B1 * Raw (Ax.X) + B2 * Raw (Ax.Y) + B3 * Raw (Ax.Z)) / Unit_Scale,
           -Unit_Raw_Limit, Unit_Raw_Limit);
      T1   : constant I64 := (P28 * Raw (Ax.X)) / Unit_Scale;
      T2   : constant I64 := (P28 * Raw (Ax.Y)) / Unit_Scale;
      T3   : constant I64 := (P28 * Raw (Ax.Z)) / Unit_Scale;
      Raw_Twist : constant Rotor :=
        (S   => To_Unit (S_In),
         E23 => To_Unit (T1),
         E31 => To_Unit (T2),
         E12 => To_Unit (T3));
   begin
      if Raw (Norm_Sq (Raw_Twist)) < 1_024 then
         return Rotors.Identity;
      end if;
      return Exact_Normalize (Raw_Twist);
   end Project_Twist;

   function Orientation_Error_Spread (Current, Target : Rotor) return Spread is
      --  d = Current . Target = cos(err / 2) in [-1..1] at 2^28 scale;
      --  Spread = 1 - d^2 = sin^2(err / 2) in [0..1] at 2^30 scale.
      D28 : constant I64 :=
        Clamp_I64
          ((Raw (Current.S)   * Raw (Target.S)
          + Raw (Current.E23) * Raw (Target.E23)
          + Raw (Current.E31) * Raw (Target.E31)
          + Raw (Current.E12) * Raw (Target.E12)) / Unit_Scale,
           -Unit_Scale, Unit_Scale);
      D15 : constant I64 := D28 / 8_192; --  15 fractional bits (|D15| <= 32768)
      C30 : constant I64 := D15 * D15;   --  in [0 .. 2^30]
   begin
      return To_Spread (Spread_Scale - C30);
   end Orientation_Error_Spread;

   --  Project vector V onto plane perpendicular to unit axis U: V - (V . U) * U
   function Perp_To_Axis (V, Axis : Vec3) return Vec3 is
      D28 : constant I64 :=
        Clamp_I64
          ((Raw (V.X) * Raw (Axis.X)
          + Raw (V.Y) * Raw (Axis.Y)
          + Raw (V.Z) * Raw (Axis.Z)) / Unit_Scale,
           -Unit_Raw_Limit, Unit_Raw_Limit);
      Px  : constant I64 := Raw (V.X) - (D28 * Raw (Axis.X)) / Unit_Scale;
      Py  : constant I64 := Raw (V.Y) - (D28 * Raw (Axis.Y)) / Unit_Scale;
      Pz  : constant I64 := Raw (V.Z) - (D28 * Raw (Axis.Z)) / Unit_Scale;
   begin
      return (X => To_Unit (Px), Y => To_Unit (Py), Z => To_Unit (Pz));
   end Perp_To_Axis;

   function Vec3_Norm_Sq_Tiny (V : Vec3) return Boolean is
      Vx : constant I64 := Raw (V.X) / 8_192;
      Vy : constant I64 := Raw (V.Y) / 8_192;
      Vz : constant I64 := Raw (V.Z) / 8_192;
   begin
      return (Vx * Vx + Vy * Vy + Vz * Vz) < 64;
   end Vec3_Norm_Sq_Tiny;

   procedure Forward_Kinematics (Chain : in out Arm_Chain) is
      Cur_Pos : Point := Extract_Translation (Chain.Base_Pose);
      Cur_R   : Rotor := Chain.Base_Pose.R;
   begin
      Chain.Joint_Pos (1)    := Cur_Pos;
      Chain.Joint_Motors (1) := From_Pose (Cur_Pos, Cur_R);

      for I in 1 .. Chain.Num_Links loop
         declare
            L : Link_Spec renames Chain.Links (I);
         begin
            case L.Kind is
               when Joint_Ball | Joint_Revolute =>
                  declare
                     W_R  : constant Rotor := Renormalize (Cur_R * Chain.Joint_Rotors (I));
                     Step : constant Point := Apply (W_R, L.Offset);
                  begin
                     Cur_Pos := Cur_Pos + Step;
                     Cur_R   := W_R;
                  end;

               when Joint_Prismatic =>
                  declare
                     Lo   : constant Coord :=
                       (if L.Min_Slide <= L.Max_Slide then L.Min_Slide else L.Max_Slide);
                     Hi   : constant Coord :=
                       (if L.Min_Slide <= L.Max_Slide then L.Max_Slide else L.Min_Slide);
                     Sld  : constant Coord := Clamp_Coord (Chain.Joint_Slides (I), Lo, Hi);
                     Loc  : constant Point := Advance (L.Offset, Normalize (L.Axis), Sld);
                     Step : constant Point := Apply (Cur_R, Loc);
                  begin
                     Chain.Joint_Slides (I) := Sld;
                     Cur_Pos := Cur_Pos + Step;
                  end;
            end case;

            Chain.Joint_Pos (I + 1)    := Cur_Pos;
            Chain.Joint_Motors (I + 1) := From_Pose (Cur_Pos, Cur_R);
         end;
      end loop;
   end Forward_Kinematics;

   function Create
     (Base_Pose : Motor;
      Num_Links : Link_Index;
      Links     : Link_Spec_Array) return Arm_Chain
   is
      C : Arm_Chain :=
        (Base_Pose    => Base_Pose,
         Num_Links    => Num_Links,
         Links        => Links,
         Joint_Rotors => [others => Rotors.Identity],
         Joint_Slides => [others => 0.0],
         Joint_Pos    => [others => Origin],
         Joint_Motors => [others => Motors.Identity]);
   begin
      Reset_Pose (C);
      return C;
   end Create;

   procedure Reset_Pose (Chain : in out Arm_Chain) is
   begin
      Chain.Joint_Rotors := [others => Rotors.Identity];
      for I in Link_Index loop
         if Chain.Links (I).Kind = Joint_Prismatic then
            declare
               Lo : constant Coord :=
                 (if Chain.Links (I).Min_Slide <= Chain.Links (I).Max_Slide
                  then Chain.Links (I).Min_Slide else Chain.Links (I).Max_Slide);
               Hi : constant Coord :=
                 (if Chain.Links (I).Min_Slide <= Chain.Links (I).Max_Slide
                  then Chain.Links (I).Max_Slide else Chain.Links (I).Min_Slide);
            begin
               Chain.Joint_Slides (I) := Clamp_Coord (0.0, Lo, Hi);
            end;
         else
            Chain.Joint_Slides (I) := 0.0;
         end if;
      end loop;
      Forward_Kinematics (Chain);
   end Reset_Pose;

   function End_Effector (Chain : Arm_Chain) return Point is
     (Chain.Joint_Pos (Chain.Num_Links + 1));

   function End_Effector_Pose (Chain : Arm_Chain) return Motor is
     (Chain.Joint_Motors (Chain.Num_Links + 1));

   function Max_Reach (Chain : Arm_Chain) return Coord is
      Acc : I64 := 0;
   begin
      for I in 1 .. Chain.Num_Links loop
         pragma Loop_Invariant
           (Acc >= 0 and then Acc <= I64 (I - 1) * 2 * Coord_Raw_Limit);
         declare
            L_Off : constant I64 := abs Raw (Distance (Origin, Chain.Links (I).Offset));
            L_Sld : constant I64 :=
              (if Chain.Links (I).Kind = Joint_Prismatic
               then I64'Max (abs Raw (Chain.Links (I).Min_Slide),
                             abs Raw (Chain.Links (I).Max_Slide))
               else 0);
         begin
            Acc := Acc + L_Off + L_Sld;
         end;
      end loop;
      return To_Coord (Acc);
   end Max_Reach;

   --  Internal single-joint CCD update step shared by Solve_CCD_IK and Solve_CCD_IK_Pose
   procedure Step_Joint_CCD
     (Chain              : in out Arm_Chain;
      Idx                : Link_Index;
      Target_Pos         : Point;
      Use_Orientation    : Boolean;
      Target_Rot         : Rotor;
      Damping            : Gain_Unit;
      Orientation_Weight : Gain_Unit)
   is
      L : Link_Spec renames Chain.Links (Idx);
   begin
      case L.Kind is
         when Joint_Prismatic =>
            --  1-DOF linear slide: project world position error onto world slide axis
            declare
               Tip    : constant Point := Chain.Joint_Pos (Chain.Num_Links + 1);
               Err    : constant Point := Target_Pos - Tip;
               W_Axis : constant Vec3  :=
                 Apply (Chain.Joint_Motors (Idx).R, Normalize (L.Axis));
               Delta_16 : constant I64 :=
                 (Raw (Err.X) * Raw (W_Axis.X)
                + Raw (Err.Y) * Raw (W_Axis.Y)
                + Raw (Err.Z) * Raw (W_Axis.Z)) / Unit_Scale;
               Damped_16 : constant I64 :=
                 (Clamp_I64 (Delta_16, -Coord_Raw_Limit, Coord_Raw_Limit) * Raw (Damping))
                 / Unit_Scale;
               Lo : constant Coord :=
                 (if L.Min_Slide <= L.Max_Slide then L.Min_Slide else L.Max_Slide);
               Hi : constant Coord :=
                 (if L.Min_Slide <= L.Max_Slide then L.Max_Slide else L.Min_Slide);
            begin
               Chain.Joint_Slides (Idx) :=
                 Clamp_Coord (To_Coord (Raw (Chain.Joint_Slides (Idx)) + Damped_16), Lo, Hi);
               Forward_Kinematics (Chain);
            end;

         when Joint_Ball | Joint_Revolute =>
            declare
               Tip        : constant Point := Chain.Joint_Pos (Chain.Num_Links + 1);
               Pivot      : constant Point := Chain.Joint_Pos (Idx);
               Parent_R   : constant Rotor := Chain.Joint_Motors (Idx).R;
               Parent_Rev : constant Rotor := Rev (Parent_R);
               Hinge_Axis : constant Vec3  := Normalize (L.Axis);

               Has_Pos    : Boolean := False;
               Pos_Delta  : Rotor   := Rotors.Identity;
               Ori_Delta  : Rotor   := Rotors.Identity;
               Delta_R    : Rotor;
            begin
               --  1. Position-alignment delta rotor in parent frame
               if Point_Quadrance (Pivot, Tip) > Min_Q
                 and then Point_Quadrance (Pivot, Target_Pos) > Min_Q
               then
                  declare
                     V_Cur : constant Vec3 := Apply (Parent_Rev, Normalize (Tip - Pivot));
                     V_Tgt : constant Vec3 := Apply (Parent_Rev, Normalize (Target_Pos - Pivot));
                  begin
                     if L.Kind = Joint_Revolute then
                        declare
                           P_Cur : constant Vec3 := Perp_To_Axis (V_Cur, Hinge_Axis);
                           P_Tgt : constant Vec3 := Perp_To_Axis (V_Tgt, Hinge_Axis);
                        begin
                           if not Vec3_Norm_Sq_Tiny (P_Cur)
                             and then not Vec3_Norm_Sq_Tiny (P_Tgt)
                           then
                              Pos_Delta :=
                                Project_Twist (From_To (Normalize (P_Cur), Normalize (P_Tgt)),
                                               Hinge_Axis);
                              Has_Pos := True;
                           end if;
                        end;
                     else
                        Pos_Delta := From_To (V_Cur, V_Tgt);
                        Has_Pos   := True;
                     end if;
                  end;
               end if;

               --  2. Optional desired tool/wrist orientation delta rotor in parent frame
               if Use_Orientation then
                  declare
                     Tip_R  : constant Rotor := Chain.Joint_Motors (Chain.Num_Links + 1).R;
                     W_Raw  : constant Rotor := Renormalize (Target_Rot * Rev (Tip_R));
                     Sign_W : constant Sign_Factor := (if Raw (W_Raw.S) < 0 then -1 else 1);
                     W_Err  : constant Rotor :=
                       (S   => To_Unit (Sign_W * Raw (W_Raw.S)),
                        E23 => To_Unit (Sign_W * Raw (W_Raw.E23)),
                        E31 => To_Unit (Sign_W * Raw (W_Raw.E31)),
                        E12 => To_Unit (Sign_W * Raw (W_Raw.E12)));
                     L_Err  : constant Rotor := Renormalize (Parent_Rev * W_Err * Parent_R);
                  begin
                     if L.Kind = Joint_Revolute then
                        Ori_Delta := Project_Twist (L_Err, Hinge_Axis);
                     else
                        Ori_Delta := L_Err;
                     end if;
                  end;
               end if;

               --  3. Combine position & orientation deltas:
               --     * Zero-lever wrist/tool joints (not Has_Pos) devote 100% to orientation
               --     * Distal/arm joints blend Position & Orientation by Orientation_Weight
               if Has_Pos and then Use_Orientation and then Orientation_Weight > 0.0 then
                  Delta_R := Nlerp (Pos_Delta, Ori_Delta, Orientation_Weight);
               elsif Has_Pos then
                  Delta_R := Pos_Delta;
               elsif Use_Orientation then
                  Delta_R := Ori_Delta;
               else
                  return;
               end if;

               declare
                  Step_R : constant Rotor :=
                    (if Damping < 1.0
                     then Nlerp (Rotors.Identity, Delta_R, Damping)
                     else Delta_R);
                  Raw_R  : constant Rotor := Renormalize (Step_R * Chain.Joint_Rotors (Idx));
                  Proj_R : constant Rotor :=
                    (if L.Kind = Joint_Revolute
                     then Project_Twist (Raw_R, Hinge_Axis)
                     else Raw_R);
               begin
                  Chain.Joint_Rotors (Idx) := Clamp_Slope (Proj_R, L.Max_Tan_Half);
                  Forward_Kinematics (Chain);
               end;
            end;
      end case;
   end Step_Joint_CCD;

   procedure Solve_CCD_IK
     (Chain      : in out Arm_Chain;
      Target     : Point;
      Iterations : IK_Iterations := 6;
      Damping    : Gain_Unit     := 0.625)
   is
   begin
      Forward_Kinematics (Chain);

      for Iter in 1 .. Iterations loop
         exit when Point_Quadrance (End_Effector (Chain), Target) <= Min_Q;

         for I in reverse 1 .. Chain.Num_Links loop
            Step_Joint_CCD
              (Chain              => Chain,
               Idx                => I,
               Target_Pos         => Target,
               Use_Orientation    => False,
               Target_Rot         => Rotors.Identity,
               Damping            => Damping,
               Orientation_Weight => 0.0);
         end loop;
      end loop;
   end Solve_CCD_IK;

   procedure Solve_CCD_IK_Pose
     (Chain              : in out Arm_Chain;
      Target_Pose        : Motor;
      Iterations         : IK_Iterations := 10;
      Damping            : Gain_Unit     := 0.625;
      Orientation_Weight : Gain_Unit     := 0.5)
   is
      Target_Pos : constant Point  := Extract_Translation (Target_Pose);
      Target_Rot : constant Rotor  := Target_Pose.R;
      Min_Ori_S  : constant Spread := 2#0.0000_0000_0000_01#; --  2^-14 (~0.9 deg)
   begin
      Forward_Kinematics (Chain);

      for Iter in 1 .. Iterations loop
         exit when Point_Quadrance (End_Effector (Chain), Target_Pos) <= Min_Q
           and then Orientation_Error_Spread (End_Effector_Pose (Chain).R, Target_Rot) <= Min_Ori_S;

         for I in reverse 1 .. Chain.Num_Links loop
            Step_Joint_CCD
              (Chain              => Chain,
               Idx                => I,
               Target_Pos         => Target_Pos,
               Use_Orientation    => True,
               Target_Rot         => Target_Rot,
               Damping            => Damping,
               Orientation_Weight => Orientation_Weight);
         end loop;
      end loop;
   end Solve_CCD_IK_Pose;

end SPARKPGA.Kinematics;

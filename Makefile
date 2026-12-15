.PHONY: module test lint kinematics x2-kinematics clean

module:
	./build.sh

test:
	PYTHONPATH=src python3 -m pytest -q tests

lint:
	ruff check src tests tools
	ruff format --check src tests tools

SRC_URDF := third_party/genie_sim/G2_crsB_omnipicker.urdf
KIN := src/agibot_g2/urdf
G2_EXTRACT := python3 tools/extract_chain.py --geometry tools/g2_geometry.json $(SRC_URDF)

kinematics:
	$(G2_EXTRACT) arm_base_link arm_l_end_link g2_left_arm $(KIN)/g2_left_arm.urdf
	$(G2_EXTRACT) arm_base_link arm_r_end_link g2_right_arm $(KIN)/g2_right_arm.urdf
	$(G2_EXTRACT) base_link arm_base_link g2_body $(KIN)/g2_body.urdf
	$(G2_EXTRACT) body_link5 head_link3 g2_head $(KIN)/g2_head.urdf
	$(MAKE) x2-kinematics

# X2 Ultra (nameplate "X2 Ultra") is description v1.3.0; X2 Ultra -N and X2 EDU are v1.4.0.
# The original X2 Ultra has no head pitch motor, so its head chain fixes that joint.
X2_URDF := third_party/agibot_x2_urdf
X2_KIN := src/agibot_x2/urdf
EXTRACT := python3 tools/extract_chain.py
# The legs get no boxes: they never block the chest lidar, and a foot that swings past the base's
# footprint at each step would make a navigation service that keeps the body clear of obstacles
# (viam-labs:nav-stack's robot_body) see the robot grow and shrink as it walks.
X2_EXTRACT := $(EXTRACT) --geometry tools/x2_geometry.json

# $(call x2_chains,variant,source urdf)
define x2_chains
	$(X2_EXTRACT) $(2) torso_link left_wrist_roll_link x2_$(1)_left_arm $(X2_KIN)/x2_$(1)_left_arm.urdf
	$(X2_EXTRACT) $(2) torso_link right_wrist_roll_link x2_$(1)_right_arm $(X2_KIN)/x2_$(1)_right_arm.urdf
	$(X2_EXTRACT) $(2) pelvis torso_link x2_$(1)_waist $(X2_KIN)/x2_$(1)_waist.urdf
	$(EXTRACT) $(2) pelvis left_ankle_roll_link x2_$(1)_left_leg $(X2_KIN)/x2_$(1)_left_leg.urdf
	$(EXTRACT) $(2) pelvis right_ankle_roll_link x2_$(1)_right_leg $(X2_KIN)/x2_$(1)_right_leg.urdf
endef

x2-kinematics:
	$(call x2_chains,ultra,$(X2_URDF)/v1.3.0/x2_ultra.urdf)
	$(call x2_chains,ultra_n,$(X2_URDF)/v1.4.0/X2-Ultra.urdf)
	$(X2_EXTRACT) $(X2_URDF)/v1.3.0/x2_ultra.urdf torso_link head_pitch_link x2_ultra_head $(X2_KIN)/x2_ultra_head.urdf head_pitch_joint
	$(X2_EXTRACT) $(X2_URDF)/v1.4.0/X2-Ultra.urdf torso_link head_pitch_link x2_ultra_n_head $(X2_KIN)/x2_ultra_n_head.urdf

clean:
	rm -rf dist venv

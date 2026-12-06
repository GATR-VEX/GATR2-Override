# lib.mk
# Libraries from lib/ for a PROS project, built into $(BINDIR)/lib/.
#   locagatr    robot pose. Needs GATR2_BRAIN_LIBS := locagatr
#   navigatr    path following
# Include it on both sides of common.mk:
#
#   GATR2_LIB_ROOT ?= ../lib
#   GATR2_LIBS := locagatr navigatr
#   include $(GATR2_LIB_ROOT)/lib.mk
#   -include ./common.mk
#   include $(GATR2_LIB_ROOT)/lib.mk

ifndef GATR2_LIB_SETUP
GATR2_LIB_SETUP := 1

# lib/ as a path relative to the PROS project. Drive letter paths break the
# include flags in the toolchain shell.
GATR2_LIB_ROOT ?= ../lib

# Libraries to build.
GATR2_LIBS ?= locagatr

# Sources per library.
GATR2_LIB_SRC_locagatr := \
	$(GATR2_LIB_ROOT)/locaGATR/src/pipeline.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/report.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/sources/control_board_source.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/processors/tracking_wheel_processor.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/processors/wheel_pair_processor.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/estimators/odometry_estimator.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/localizer.cpp \
	$(GATR2_LIB_ROOT)/locaGATR/src/sources/vex_imu_source.cpp

GATR2_LIB_INC_locagatr := \
	$(GATR2_LIB_ROOT)/locaGATR/include \
	$(GATR2_LIB_ROOT)/gatr2/include

GATR2_LIB_SRC_navigatr := \
	$(GATR2_LIB_ROOT)/navigatr/src/Follower.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/controller/Controllers.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/controller/HeadingProfile.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/controller/MotionConstraints.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/geometry/LineSegment.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/geometry/Pose2d.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/geometry/Rotation2d.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/geometry/Translation2d.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/geometry/Vector.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/kinematics/ChassisAccelerations.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/kinematics/ChassisVelocities.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/trajectory/Trajectory.cpp \
	$(GATR2_LIB_ROOT)/navigatr/src/trajectory/TrajectoryTracker.cpp

GATR2_LIB_INC_navigatr := \
	$(GATR2_LIB_ROOT)/navigatr/include

GATR2_LIB_SRC := $(foreach lib,$(GATR2_LIBS),$(GATR2_LIB_SRC_$(lib)))
GATR2_LIB_OBJ := $(patsubst $(GATR2_LIB_ROOT)/%,$(BINDIR)/lib/%.o,$(GATR2_LIB_SRC))

EXTRA_INCDIR += $(foreach lib,$(GATR2_LIBS),$(GATR2_LIB_INC_$(lib)))
ELF_DEPS += $(GATR2_LIB_OBJ)

else

GATR2_LIB_WARNFLAGS ?= -Wall -Wextra

# Own compile rule: the common.mk one assumes sources under src/.
define gatr2_lib_src_rule
$(patsubst $(GATR2_LIB_ROOT)/%,$(BINDIR)/lib/%.o,$1): $1
	$(VV)mkdir -p $$(dir $$@)
	$$(call test_output_2,Compiled $$< ,$(CXX) -c $(INCLUDE) $(CXXFLAGS) $(EXTRA_CXXFLAGS) $(GATR2_LIB_WARNFLAGS) -MMD -MP -MF $$(@:.o=.d) -o $$@ $$<,$(OK_STRING))
endef
$(foreach src,$(GATR2_LIB_SRC),$(eval $(call gatr2_lib_src_rule,$(src))))

-include $(GATR2_LIB_OBJ:.o=.d)

endif

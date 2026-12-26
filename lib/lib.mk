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
	$(GATR2_LIB_ROOT)/locaGATR/include

GATR2_LIB_SRC_core := \
	$(GATR2_LIB_ROOT)/core/src/math/geometry/Transform.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/command_ptr.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/commands.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/event_loop.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/scheduler.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/subsystem.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/trigger.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/functional_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/wait_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/command_group.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/sequential_command_group.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/parallel_command_group.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/parallel_race_group.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/parallel_deadline_group.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/select_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/conditional_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/deferred_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/repeat_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/commands/proxy_command.cpp \
	$(GATR2_LIB_ROOT)/core/src/controllers/command_controller.cpp

GATR2_LIB_INC_core := \
	$(GATR2_LIB_ROOT)/core/include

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

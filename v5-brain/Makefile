################################################################################
######################### User configurable parameters #########################
# filename extensions
CEXTS:=c
ASMEXTS:=s S
CXXEXTS:=cpp c++ cc

# probably shouldn't modify these, but you may need them below
ROOT=.
FWDIR:=$(ROOT)/firmware
BINDIR=$(ROOT)/bin
SRCDIR=$(ROOT)/src
INCDIR=$(ROOT)/include
EXTRA_INCDIR+=../shared/include

WARNFLAGS+=
EXTRA_CFLAGS=
EXTRA_CXXFLAGS=-D__v5_brain__

# which robot's constants the build uses (the ROBOT_15IN blocks in shared/include/config/constants/)
# make ROBOT=24 or make ROBOT=15 picks one and saves it in .robot, later builds and pros mu reuse it, 15 if it was never set
# switching robots deletes the old objects first, so a build never mixes the two robots' constants
ROBOT_FILE := $(ROOT)/.robot
SAVED_ROBOT := $(strip $(if $(wildcard $(ROBOT_FILE)),$(file < $(ROBOT_FILE))))
ROBOT ?= $(if $(SAVED_ROBOT),$(SAVED_ROBOT),15)
ifeq ($(filter 15 24,$(ROBOT)),)
$(error ROBOT is $(ROBOT), it has to be 15 or 24)
endif
ifneq ($(ROBOT),$(SAVED_ROBOT))
$(info Building for the $(ROBOT) in bot, the last build was $(if $(SAVED_ROBOT),for the $(SAVED_ROBOT) in bot,not saved), deleting its objects)
$(shell rm -rf $(BINDIR) $(ROOT)/.d)
$(file > $(ROBOT_FILE),$(ROBOT))
endif
EXTRA_CXXFLAGS+=-DROBOT_$(ROBOT)IN

# Set to 1 to enable hot/cold linking
USE_PACKAGE:=1

# Add libraries you do not wish to include in the cold image here
# EXCLUDE_COLD_LIBRARIES:= $(FWDIR)/your_library.a
EXCLUDE_COLD_LIBRARIES:= 

# Set this to 1 to add additional rules to compile your project as a PROS library template
IS_LIBRARY:=0
# TODO: CHANGE THIS! 
# Be sure that your header files are in the include directory inside of a folder with the
# same name as what you set LIBNAME to below.
LIBNAME:=libbest
VERSION:=1.0.0
# EXCLUDE_SRC_FROM_LIB= $(SRCDIR)/unpublishedfile.c
# this line excludes opcontrol.c and similar files
EXCLUDE_SRC_FROM_LIB+=$(foreach file, $(SRCDIR)/main,$(foreach cext,$(CEXTS),$(file).$(cext)) $(foreach cxxext,$(CXXEXTS),$(file).$(cxxext)))

# files that get distributed to every user (beyond your source archive) - add
# whatever files you want here. This line is configured to add all header files
# that are in the directory include/LIBNAME
TEMPLATE_FILES=$(INCDIR)/$(LIBNAME)/*.h $(INCDIR)/$(LIBNAME)/*.hpp

.DEFAULT_GOAL=quick

# Shared protocol framing is compiled once for the Brain alongside its transport.
ELF_DEPS += $(BINDIR)/shared/serialProtocol.cpp.o

################################################################################
################################################################################
########## Nothing below this line should be edited by typical users ###########
-include ./common.mk

$(BINDIR)/shared/serialProtocol.cpp.o: ../shared/src/protocol/serialProtocol.cpp
	@mkdir -p $(dir $@) $(DEPDIR)/shared
	$(CXX) -c $(INCLUDE) $(CXXFLAGS) $(EXTRA_CXXFLAGS) -MMD -MP -MF $(DEPDIR)/shared/serialProtocol.d -o $@ $<

-include $(DEPDIR)/shared/serialProtocol.d

# Stand-alone check of the mipirxphy D-PHY RX model (Accellera SystemC 2.3.x, g++ with C++17).
#
#   make lib                 build the PHY model library once (about 180 files; use -j)
#   make build               build phy_check
#   make run ARGS="..."      run phy_check, log in $(WORK)/phy_check.log
#   make clean
#   bash xrun_check.sh       the same check on Cadence Xcelium (see the script header)
#
# SystemC: installed system-wide (libsystemc-dev) needs nothing; otherwise set SYSTEMC_HOME
# (include/ and lib/ below it) or SYSTEMC_INC and SYSTEMC_LIB.

SHELL        := /bin/bash

# The model is in ../../04_phy_model in the delivery layout, else in ../../mipirxphy_systemc.
PHY_HOME     ?= $(firstword $(wildcard ../../04_phy_model/mipirxphy_systemc) \
                  ../../mipirxphy_systemc)
HARNESS_DIR  ?= ../phy
WORK         ?= work
CXX          ?= g++
OPT          ?= -O1

ifdef SYSTEMC_HOME
SYSTEMC_INC  ?= $(SYSTEMC_HOME)/include
SYSTEMC_LIB  ?= $(SYSTEMC_HOME)/lib
endif

comma        := ,
SC_CFLAGS    := $(if $(SYSTEMC_INC),-I$(SYSTEMC_INC))
SC_LDFLAGS   := $(if $(SYSTEMC_LIB),-L$(SYSTEMC_LIB) -Wl$(comma)-rpath$(comma)$(SYSTEMC_LIB))

PHY_DIRS     := $(PHY_HOME)/include $(PHY_HOME)/src/common $(PHY_HOME)/src/rtl $(PHY_HOME)/src/rx_core \
                $(PHY_HOME)/src/pll $(PHY_HOME)/src/top $(PHY_HOME)/src/manual
CXXFLAGS_ALL := -std=c++17 $(OPT) -DSC_INCLUDE_DYNAMIC_PROCESSES $(SC_CFLAGS)
# model sources build without warnings enabled; testbench sources see the model headers as system headers
PHY_CXXFLAGS := $(CXXFLAGS_ALL) $(addprefix -I,$(PHY_DIRS))
TB_CXXFLAGS  := $(CXXFLAGS_ALL) -Wall -Wextra $(addprefix -isystem ,$(PHY_DIRS)) -I$(HARNESS_DIR)

PHY_REL      := include/vl/vl_rt.cpp \
                $(addprefix src/,$(shell cat $(PHY_HOME)/src/sources.txt)) \
                $(patsubst $(PHY_HOME)/%,%,$(wildcard $(PHY_HOME)/src/manual/*.cpp))
PHY_OBJS     := $(addprefix $(WORK)/obj/phy/,$(PHY_REL:.cpp=.o))
PHY_LIB      := $(WORK)/libmipirxphy.a

TB_SRCS      := $(HARNESS_DIR)/csi2rx_phy_harness.cpp phy_check_main.cpp
TB_OBJS      := $(addprefix $(WORK)/obj/tb/,$(notdir $(TB_SRCS:.cpp=.o)))
EXE          := $(WORK)/phy_check

.PHONY: help lib build run clean

help:
	@sed -n '3,8p' Makefile

lib: $(PHY_LIB)

build: $(EXE)

run: $(EXE)
	@set -o pipefail; $(EXE) $(ARGS) 2>&1 | tee $(WORK)/phy_check.log

clean:
	rm -rf $(WORK)

$(PHY_LIB): $(PHY_OBJS)
	@rm -f $@
	ar rcs $@ $^

$(WORK)/obj/phy/%.o: $(PHY_HOME)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(PHY_CXXFLAGS) -c $< -o $@

$(WORK)/obj/tb/%.o: $(HARNESS_DIR)/%.cpp $(HARNESS_DIR)/csi2rx_phy_harness.h
	@mkdir -p $(dir $@)
	$(CXX) $(TB_CXXFLAGS) -c $< -o $@

$(WORK)/obj/tb/%.o: %.cpp $(HARNESS_DIR)/csi2rx_phy_harness.h
	@mkdir -p $(dir $@)
	$(CXX) $(TB_CXXFLAGS) -c $< -o $@

$(EXE): $(TB_OBJS) $(PHY_LIB)
	$(CXX) -o $@ $(TB_OBJS) $(PHY_LIB) $(SC_LDFLAGS) -lsystemc -lpthread

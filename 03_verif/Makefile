# File        : Makefile
# Description : Build and run the system testbench with Cadence Xcelium (`make help`).

SHELL        := /bin/bash
.SHELLFLAGS  := -o pipefail -c

HERE         := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
XRUN         ?= xrun

# Run selection
MODE         ?= ppi
CONFIG       ?=
TEST         ?= base_test
SEED         ?= 1
WAVES        ?= 0
PLUSARGS     ?=
MODES        ?= ppi phy

# Lists and output locations; relative paths are taken from the directory make runs in.
CONFIGS      ?= $(HERE)/configs.list
REGRESS      ?= $(HERE)/regress.list
RESULTS      ?= $(HERE)/results
WORK         ?= $(HERE)/work

# Sources outside this folder. The RTL filelist gives paths relative to RTL_BASE. With the
# delivery layout the RTL is in ../00_src/rtl and the PHY model in ../04_phy_model; otherwise
# the top level in ../top and the model in ../mipirxphy_systemc.
ifneq ($(wildcard $(HERE)/../00_src/rtl/filelist.f),)
RTL_BASE     ?= $(HERE)/../00_src/rtl
RTL_FILELIST ?= $(RTL_BASE)/filelist.f
else
RTL_BASE     ?= $(HERE)/../top
RTL_FILELIST ?= $(RTL_BASE)/src/rtl/filelist.f
endif
PHY_HOME     ?= $(firstword $(wildcard $(HERE)/../04_phy_model/mipirxphy_systemc) \
                  $(HERE)/../mipirxphy_systemc)
# Register model sources, for "make ral".
PYTHON       ?= python3
CSR_NAME     := FTEL_IP_MIPI_CSI2_RX_CONTROLLER_CSR_V1_5.xlsx
CSR_XLSX     ?= $(firstword $(wildcard $(HERE)/../01_doc/$(CSR_NAME)) \
                  $(HERE)/../docs/specs/$(CSR_NAME))
MAS_DIR      ?= $(HERE)/../docs/specs/MAS_v1.5_md
# Coverage: COV=1 builds with code and functional coverage of the DUT, in a build of its own.
COV          ?= 0
IMC          ?= imc
COV_EXCL     ?= $(HERE)/cov/exclusions.tcl
UVM_HOME     ?= CDNS-1.2
CXX_OPT      ?= -O1

TOP          := tb_top
TB_DIR       := $(HERE)/tb
ERR_REGEX    := \*[EF],

CONFIGS_F    := $(abspath $(CONFIGS))
REGRESS_F    := $(abspath $(REGRESS))
RESULTS_D    := $(abspath $(RESULTS))
WORK_D       := $(abspath $(WORK))

# CONFIG defaults to the first line of the configuration list.
ifeq ($(strip $(CONFIG)),)
CONFIG       := $(shell awk '!/^[[:space:]]*(\#|$$)/ { print $$1; exit }' $(CONFIGS_F) 2>/dev/null)
endif

CFG_TOKENS    = $(shell awk -v c="$(CONFIG)" '$$1 == c { for (i = 2; i <= NF; i++) print $$i }' $(CONFIGS_F))
PARAMS        = $(filter PARA_%,$(CFG_TOKENS))
CFG_PLUSARGS  = $(filter +%,$(CFG_TOKENS))
# ELAB_FAIL=<name>: the configuration holds an illegal value that elaboration must reject with an
# error message naming <name>.
ELAB_FAIL     = $(patsubst ELAB_FAIL=%,%,$(filter ELAB_FAIL=%,$(CFG_TOKENS)))
# The axi4 agent takes its bus widths from defines, set here from the AXI parameters of the build.
AXI_DEFINES   = $(foreach p,$(filter PARA_AXI_DATA_WIDTH=% PARA_AXI_ADDR_WIDTH=% \
                  PARA_AXI_ID_WIDTH=%,$(PARAMS)),+define+$(subst PARA_AXI_,AXI4_,$(p)))

# Builds of different configuration lists are kept apart, so that equal configuration names in two
# lists do not share a snapshot.
BUILD_DIR     = $(WORK_D)/$(basename $(notdir $(CONFIGS_F)))/$(MODE)/$(CONFIG)$(COV_SUFFIX)
LOG_DIR       = $(RESULTS_D)/$(MODE)/$(CONFIG)
SIM_LOG       = $(LOG_DIR)/$(TEST)_s$(SEED).log
SRC_F         = $(BUILD_DIR)/sources.f
PHY_SHELL     = $(BUILD_DIR)/csi2rx_phy_harness_shell.v
SNAPSHOT      = $(if $(filter 1,$(WAVES)),tb_waves,tb)
SUMMARY       = $(RESULTS_D)/regress.txt

XRUN_ARGS     = -64bit -sv -uvm -uvmhome $(UVM_HOME) -licqueue -timescale 1ns/1fs \
                -top $(TOP) -snapshot $(SNAPSHOT) $(foreach p,$(PARAMS),-defparam $(TOP).$(p)) \
                $(AXI_DEFINES) $(if $(filter phy,$(MODE)),-sysc +define+CSI2RX_PHY_MODE) \
                $(if $(filter 1,$(WAVES)),-access +r) $(COV_ARGS) -f $(SRC_F)
RUN_ARGS      = -svseed $(SEED) +UVM_TESTNAME=$(TEST) +UVM_NO_RELNOTES $(CFG_PLUSARGS) $(PLUSARGS) \
                $(COV_RUN)
# Coverage databases: one per run under COV_WORK/<mode>_<configuration>/<test>_s<seed>; reports
# of the merged database in RESULTS/cov.
COV_ON        = $(filter 1,$(COV))
COV_SUFFIX    = $(if $(COV_ON),_cov)
COV_WORK      = $(WORK_D)/$(basename $(notdir $(CONFIGS_F)))/cov
COV_ARGS      = $(if $(COV_ON),-coverage all -covdut m_fpt_csi2rx_wrap -covoverwrite)
COV_RUN       = $(if $(COV_ON),-covworkdir $(COV_WORK) -covscope $(MODE)_$(CONFIG) \
                  -covtest $(TEST)_s$(SEED))
COV_OUT       = $(RESULTS_D)/cov
WAVE_TCL      = $(BUILD_DIR)/waves/$(TEST)_s$(SEED).tcl
WAVE_ARGS     = $(if $(filter 1,$(WAVES)),-input $(WAVE_TCL))

# Elaboration of a configuration with ELAB_FAIL, log $(1): st=PASS when xrun fails and an error
# message names the parameter. Xcelium prints the message of a $error above its *E line. The
# lines go through a file: with pipefail, grep -q closing a pipe early would fail the writer.
elab_check = cd $(BUILD_DIR) && $(XRUN) $(XRUN_ARGS) -elaborate -l $(1) \
  > $(BUILD_DIR)/elab_stdout.txt 2>&1; rc=$$?; \
  grep -B3 -A4 -E '$(ERR_REGEX)' $(1) > $(BUILD_DIR)/elab_err.txt; \
  if [ $$rc -ne 0 ] && grep -q '$(ELAB_FAIL)' $(BUILD_DIR)/elab_err.txt; \
  then st=PASS; else st=FAIL; fi

# Entries of filelist $(1), with relative paths taken from directory $(2).
resolve = tr -d '\r' < $(1) | awk -v r="$(2)" ' \
  /^[[:space:]]*($$|\/\/|\#)/ { next } \
  /^\+incdir\+/ { p = substr($$1, 9); if (p !~ /^\//) p = r "/" p; print "+incdir+" p; next } \
  /^-I/ { p = substr($$1, 3); if (p !~ /^\//) p = r "/" p; print "-I" p; next } \
  /^[-+]/ { print $$1; next } \
  { p = $$1; if (p !~ /^\//) p = r "/" p; print p }'

# PHY model: C++ options and sources, as in the model README.
PHY_INC_DIRS  = include src/common src/rtl src/rx_core src/pll src/top src/manual

.PHONY: help list build sim regress cov-report summary ral clean check check-test FORCE

help:
	@echo "Usage: make <target> [MODE=ppi|phy] [CONFIG=<name>] [TEST=<name>] [SEED=<n>] [WAVES=1]"
	@echo ""
	@echo "  list     configurations and regression entries"
	@echo "  build    compile and elaborate MODE and CONFIG"
	@echo "  sim      build if needed and run TEST (default base_test)"
	@echo "  regress  run every entry of the regression list whose mode is in MODES"
	@echo "  cov-report  merge the coverage of the runs made with COV=1 and write the reports"
	@echo "              to RESULTS/cov"
	@echo "  summary  regression and coverage tables from RESULTS, written to RESULTS/summary.md"
	@echo "  ral      check the CSR workbook against the MAS and rebuild tb/ral/csi2rx_reg_pkg.sv"
	@echo "  clean    remove the builds of the configuration list"
	@echo ""
	@echo "Variables:"
	@echo "  CONFIGS   configuration list (default configs.list)"
	@echo "  REGRESS   regression list (default regress.list)"
	@echo "  RESULTS   logs and regress.txt (default results)"
	@echo "  MODES     modes run by regress (default \"ppi phy\")"
	@echo "  PLUSARGS  extra plusargs of a run"
	@echo "  COV       1: build and run with coverage of the DUT (a build of its own)"
	@echo "  IMC       coverage tool of cov-report (default imc)"
	@echo "  COV_EXCL  exclusions applied by cov-report (default cov/exclusions.tcl, empty for none)"
	@echo "  RTL_BASE, RTL_FILELIST, PHY_HOME, WORK, XRUN, UVM_HOME, CXX_OPT"
	@echo "  CSR_XLSX, MAS_DIR, PYTHON (make ral)"
	@echo ""
	@echo "A configuration with ELAB_FAIL=<name> is only elaborated: build and sim pass when the"
	@echo "elaboration fails with an error naming <name>."
	@echo ""
	@echo "MODE=ppi drives the PPI of the DUT directly and needs no SystemC. MODE=phy adds the D-PHY"
	@echo "model; its first build compiles the model, which takes about 25 minutes."

check:
	@case "$(MODE)" in ppi|phy) ;; *) echo "MODE must be ppi or phy"; exit 2 ;; esac
	@for f in $(CONFIGS_F) $(RTL_FILELIST) $(TB_DIR)/tb.f; do \
	  [ -f "$$f" ] || { echo "Missing file: $$f"; exit 2; }; done
	@[ -n "$(CONFIG)" ] && awk -v c="$(CONFIG)" '$$1 == c { f = 1 } END { exit !f }' $(CONFIGS_F) \
	  || { echo "Configuration '$(CONFIG)' is not in $(CONFIGS_F)"; exit 2; }
	@[ "$(MODE)" = ppi ] || [ -f $(PHY_HOME)/src/sources.txt ] \
	  || { echo "PHY model not found: $(PHY_HOME)"; exit 2; }

check-test:
	@[ -n "$(TEST)" ] || { echo "TEST is not set"; exit 2; }

list:
	@echo "Configurations ($(CONFIGS_F)):"
	@grep -Ev '^[[:space:]]*(#|$$)' $(CONFIGS_F) | sed 's/^/  /'
	@echo "Regression entries ($(REGRESS_F)), mode configuration test seed:"
	@grep -Ev '^[[:space:]]*(#|$$)' $(REGRESS_F) | sed 's/^/  /'

# Source list: the RTL, the PHY model and harness in PHY mode, then the testbench. The Verilog
# shell of the SystemC harness is made from the harness header, as for the stand-alone check.
$(SRC_F): FORCE
	@mkdir -p $(BUILD_DIR)
	@{ $(call resolve,$(RTL_FILELIST),$(RTL_BASE)); \
	   if [ "$(MODE)" = phy ]; then \
	     for d in $(PHY_INC_DIRS); do echo "-I$(PHY_HOME)/$$d"; done; \
	     echo "-DSC_INCLUDE_DYNAMIC_PROCESSES"; echo "-Wcxx,-std=c++17"; echo "-Wcxx,$(CXX_OPT)"; \
	     echo "$(PHY_HOME)/include/vl/vl_rt.cpp"; \
	     tr -d '\r' < $(PHY_HOME)/src/sources.txt | sed -e '/^[[:space:]]*$$/d' -e 's|^|$(PHY_HOME)/src/|'; \
	     ls $(PHY_HOME)/src/manual/*.cpp; \
	     $(call resolve,$(TB_DIR)/tb_phy.f,$(TB_DIR)); \
	     PHY_HOME=$(PHY_HOME) WORK=$(BUILD_DIR)/shell bash $(HERE)/phy_check/xrun_check.sh shell \
	       > $(PHY_SHELL) || exit 1; \
	     echo "$(PHY_SHELL)"; \
	   fi; \
	   $(call resolve,$(TB_DIR)/tb.f,$(TB_DIR)); } > $(SRC_F)
FORCE:

# A configuration with ELAB_FAIL is only elaborated: build and sim report PASS when elab_check
# finds the rejection, and TEST only names the log of sim.
ifneq ($(strip $(ELAB_FAIL)),)
build sim: check $(SRC_F)
	@mkdir -p $(LOG_DIR)
	@$(call elab_check,$(if $(filter build,$@),$(LOG_DIR)/build.log,$(SIM_LOG))); \
	echo "$(MODE) $(CONFIG) $(if $(filter build,$@),build,$(TEST) seed=$(SEED)) $$st rc=$$rc \
	log=$(patsubst $(RESULTS_D)/%,%,$(if $(filter build,$@),$(LOG_DIR)/build.log,$(SIM_LOG)))"; \
	[ $$st = PASS ]
else
build: check $(SRC_F)
	@mkdir -p $(LOG_DIR)
	@echo "$(MODE) $(CONFIG) build: running, log $(patsubst $(RESULTS_D)/%,%,$(LOG_DIR))/build.log$(if \
	  $(filter phy,$(MODE)), (the first PHY-mode build compiles the PHY model, about 25 minutes))"
	@cd $(BUILD_DIR) && $(XRUN) $(XRUN_ARGS) -elaborate -l $(LOG_DIR)/build.log > $(BUILD_DIR)/build_stdout.txt 2>&1; \
	rc=$$?; if [ $$rc -eq 0 ] && [ -f $(LOG_DIR)/build.log ] && ! grep -Eq '$(ERR_REGEX)' $(LOG_DIR)/build.log; \
	then st=PASS; else st=FAIL; fi; \
	echo "$(MODE) $(CONFIG) build $$st rc=$$rc log=$(patsubst $(RESULTS_D)/%,%,$(LOG_DIR))/build.log"; [ $$st = PASS ]

# PASS: xrun exits with 0, the log has "<TEST> PASS", and no error or fatal message.
sim: check check-test $(SRC_F)
	@mkdir -p $(LOG_DIR)
	@$(if $(filter 1,$(WAVES)),mkdir -p $(BUILD_DIR)/waves; \
	  printf 'database -open %s -shm -default\nprobe -create $(TOP) -all -depth all -shm\nrun\nexit\n' \
	  "$(BUILD_DIR)/waves/$(TEST)_s$(SEED).shm" > $(WAVE_TCL);)
	@cd $(BUILD_DIR) && $(XRUN) $(XRUN_ARGS) $(RUN_ARGS) $(WAVE_ARGS) -l $(SIM_LOG) > $(BUILD_DIR)/sim_stdout.txt 2>&1; \
	rc=$$?; if [ $$rc -eq 0 ] && grep -Eq '^$(TEST) PASS' $(SIM_LOG) && ! grep -Eq '$(ERR_REGEX)' $(SIM_LOG); \
	then st=PASS; else st=FAIL; fi; \
	echo "$(MODE) $(CONFIG) $(TEST) seed=$(SEED) $$st rc=$$rc log=$(patsubst $(RESULTS_D)/%,%,$(SIM_LOG))"; [ $$st = PASS ]
endif

regress:
	@mkdir -p $(RESULTS_D)
	@{ echo "# configs=$(notdir $(CONFIGS_F)) modes=$(MODES) date=$$(date '+%Y-%m-%d %H:%M') host=$$(hostname)"; \
	   echo "# $$($(XRUN) -version 2>/dev/null)"; } > $(SUMMARY)
	@fail=0; \
	while read -r m c t s rest; do \
	  case " $(MODES) " in *" $$m "*) ;; *) continue ;; esac; \
	  $(MAKE) --no-print-directory sim MODE=$$m CONFIG=$$c TEST=$$t SEED=$$s PLUSARGS="$$rest" \
	    | tee -a $(SUMMARY) || fail=1; \
	done < <(grep -Ev '^[[:space:]]*(#|$$)' $(REGRESS_F)); \
	echo "# total PASS=$$(grep -c ' PASS ' $(SUMMARY)) FAIL=$$(grep -c ' FAIL ' $(SUMMARY))" | tee -a $(SUMMARY); \
	exit $$fail

# IMC script: merge every run database of the configuration list (the builds differ in their
# parameters, hence the union model), then the summary per instance and the detailed reports.
cov-report:
	@runs=$$(ls -d $(COV_WORK)/*/*/ 2>/dev/null | grep -v '/merged/'); \
	[ -n "$$runs" ] || { echo "No coverage database in $(COV_WORK): run with COV=1 first"; exit 2; }; \
	mkdir -p $(COV_OUT); \
	{ echo "merge $$(echo $$runs) -initial_model union_all -out $(COV_WORK)/merged -overwrite"; \
	  echo "load -run $(COV_WORK)/merged"; \
	  [ -z "$(COV_EXCL)" ] || cat $(COV_EXCL); \
	  echo "report -summary -inst -metrics overall:block:expression:toggle:fsm:covergroup" \
	       "-out $(COV_OUT)/summary.txt"; \
	  echo "report -detail -metrics covergroup -all -out $(COV_OUT)/covergroups.txt"; \
	  echo "report -detail -inst -metrics block:expression:toggle:fsm -uncovered" \
	       "-out $(COV_OUT)/code_uncovered.txt"; \
	  echo "report -detail -inst -metrics block:expression:toggle:fsm -excludes -exclComments" \
	       "-out $(COV_OUT)/code_excluded.txt"; \
	  echo "exit"; } > $(COV_WORK)/report.tcl; \
	$(IMC) -exec $(COV_WORK)/report.tcl -nocopyright > $(COV_OUT)/imc.log 2>&1; rc=$$?; \
	echo "cov-report rc=$$rc: $$(echo $$runs | wc -w) runs, reports in $(COV_OUT)," \
	     "log $(COV_OUT)/imc.log"

summary:
	$(PYTHON) $(HERE)/scripts/cov_summary.py --results $(RESULTS_D) --out $(RESULTS_D)/summary.md

ral:
	$(PYTHON) $(HERE)/scripts/gen_ral.py --xlsx $(CSR_XLSX) --mas $(MAS_DIR) \
	  --delta $(HERE)/scripts/csr_delta.txt --out $(TB_DIR)/ral/csi2rx_reg_pkg.sv

clean:
	rm -rf $(WORK_D)/$(basename $(notdir $(CONFIGS_F)))

# Unit test Makefile for standalone RTL sub-blocks (Icarus Verilog + cocotb 2.x)
# Keeps test/Makefile untouched for Tiny Tapeout top-level and gate-level (GATES=yes) CI.
#
# Usage:
#   make                      # runs default BLOCK (sram_1024x32)
#   make BLOCK=sram_1024x16   # runs a specific sub-block
#   make clean BLOCK=sram_1024x32

SIM ?= icarus
FST ?= -fst
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(abspath $(CURDIR)/../../src)

BLOCK ?= sram_1024x32
SIM_BUILD = sim_build/$(BLOCK)
COMPILE_ARGS += -I$(SRC_DIR)

# Map each unit-test block name to its RTL source dependencies in src/
BLOCK_SOURCES_sram_1024x32     = sram_wrappers.sv
BLOCK_SOURCES_sram_1024x16     = sram_wrappers.sv
BLOCK_SOURCES_barrel_core      = barrel_core.sv
BLOCK_SOURCES_host_spi_ctrl    = host_spi_ctrl.sv
BLOCK_SOURCES_io_crossbar      = io_crossbar.sv
BLOCK_SOURCES_mitm_trigger     = mitm_trigger.sv
BLOCK_SOURCES_phy_lane         = phy_lane.sv
BLOCK_SOURCES_phy_fabric       = phy_lane.sv phy_fabric.sv
BLOCK_SOURCES_rle_trace_engine = rle_trace_engine.sv

ifeq ($(strip $(BLOCK_SOURCES_$(BLOCK))),)
$(error Unknown BLOCK '$(BLOCK)'. Add BLOCK_SOURCES_$(BLOCK) in test/unit/Makefile)
endif

VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(BLOCK_SOURCES_$(BLOCK)))

# Use tb_<block>.v wrapper if present (enables FST dumps); otherwise simulate module directly
TB_WRAPPER := $(wildcard tb_$(BLOCK).v)
ifneq ($(TB_WRAPPER),)
VERILOG_SOURCES += $(CURDIR)/$(TB_WRAPPER)
TOPLEVEL = tb_$(BLOCK)
else
TOPLEVEL = $(BLOCK)
endif

COCOTB_TEST_MODULES = test_$(BLOCK)
COCOTB_RESULTS_FILE ?= results_$(BLOCK).xml

include $(shell cocotb-config --makefiles)/Makefile.sim

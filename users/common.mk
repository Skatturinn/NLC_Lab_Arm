# ============================================================================
# NLC Lab Arm - shared build rules
# ----------------------------------------------------------------------------
# Every user's Makefile is just:   include ../common.mk
# Edit THIS file to change compiler flags / dependencies for the whole lab.
#
# Rules:
#   * Every  src/*.cpp  is its own program  ->  build/<name>
#     (so each file can have its own main(); src/example.cpp -> build/example)
#   * Headers (.hpp/.h) you put in src/ are found automatically.
#   * All headers under shared/ are found automatically
#     (#include "RobotInterface.hpp", "Controllers.hpp", ...).
#
# Commands (run inside users/<you>/):
#   make compile           build every program in src/
#   make run FILE=example  build + run build/example
#   make clean             delete build/
# ============================================================================

LAB_ROOT   := $(abspath $(dir $(lastword $(MAKEFILE_LIST)))/..)
SHARED_DIR := $(LAB_ROOT)/shared

SRC_DIR   := src
BUILD_DIR := build

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra
# shared/ and Eigen use -isystem so their warnings don't bury yours.
# -MD -MP: rebuild automatically when any included header changes.
CPPFLAGS += $(addprefix -isystem ,$(shell find $(SHARED_DIR) -type d)) \
            -isystem /usr/include/eigen3 -I$(SRC_DIR) -MD -MP
LDLIBS   += -pthread

SRCS  := $(wildcard $(SRC_DIR)/*.cpp)
PROGS := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%,$(SRCS))

.PHONY: all compile run clean list

all: compile

compile: $(PROGS)
	@echo "Built $(words $(PROGS)) program(s) in $(BUILD_DIR)/: $(notdir $(PROGS))"

$(BUILD_DIR)/%: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@ $(LDLIBS)

$(BUILD_DIR):
	@mkdir -p $@

run:
	@if [ -z "$(FILE)" ]; then echo "Usage: make run FILE=<name>   (e.g. make run FILE=example)"; exit 1; fi
	@$(MAKE) --no-print-directory $(BUILD_DIR)/$(FILE)
	./$(BUILD_DIR)/$(FILE)

list:
	@echo $(notdir $(PROGS))

clean:
	rm -rf $(BUILD_DIR)

-include $(PROGS:=.d)

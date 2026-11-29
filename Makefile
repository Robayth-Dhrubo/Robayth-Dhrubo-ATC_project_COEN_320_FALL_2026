# ===========================================================================
#  Top-level HOST makefile  --  COEN 320 Simplified En-Route ATC
# ---------------------------------------------------------------------------
#  This makefile builds the three processes with a host compiler (g++/clang)
#  so the system can be run and the terminal visualisation demonstrated on a
#  workstation that is not currently booted into QNX. It compiles the SAME
#  sources that Momentics builds; the only difference is that ATCPlatform.h
#  selects qnx_compat.h instead of the Neutrino headers.
#
#  The graded QNX build is the per-project Momentics build:
#      make -C Lab4_ATC      CPU=aarch64le     (or x86_64)
#      make -C ATC_Computer  CPU=aarch64le
#      make -C Display       CPU=aarch64le
#  ...or simply import the three project folders into Momentics and build.
#
#  Targets
#      make            build all three host binaries into build/
#      make run        low-load scenario, all three processes, live display
#      make demo       collision scenario, accelerated, live display
#      make test       run every scenario headless and check the results
#      make rma        rate-monotonic feasibility analysis
#      make clean
# ===========================================================================

CXX      ?= g++
CXXSTD   ?= -std=c++17
WARN     ?= -Wall -Wextra -Wno-unused-parameter
OPT      ?= -O2
CXXFLAGS ?= $(CXXSTD) $(WARN) $(OPT) -pthread
LDLIBS   ?= -lpthread -lrt

BUILD    := build
COMMON   := common

SHARED_SRC := $(COMMON)/qnx_compat.cpp $(COMMON)/ATCTimer.cpp

RADAR_SRC  := Lab4_ATC/src/main.cpp Lab4_ATC/src/Aircraft.cpp \
              Lab4_ATC/src/Radar.cpp Lab4_ATC/src/AirTrafficControl.cpp
COMP_SRC   := ATC_Computer/src/main.cpp ATC_Computer/src/ComputerSystem.cpp \
              ATC_Computer/src/OperatorConsole.cpp \
              ATC_Computer/src/CommunicationsSystem.cpp
DISP_SRC   := Display/src/main.cpp Display/src/Display.cpp \
              Display/src/Renderer.cpp

BINS := $(BUILD)/Lab4_ATC $(BUILD)/ATC_Computer $(BUILD)/Display $(BUILD)/rma

.PHONY: all clean run demo test rma dirs sync

all: dirs $(BINS)

dirs:
	@mkdir -p $(BUILD)

# Each binary compiles the shared sources directly from common/, so the host
# build can never be fooled by a stale copy inside a project's src/ folder.
$(BUILD)/Lab4_ATC: $(RADAR_SRC) $(SHARED_SRC)
	$(CXX) $(CXXFLAGS) -I$(COMMON) -ILab4_ATC/src $^ -o $@ $(LDLIBS)

$(BUILD)/ATC_Computer: $(COMP_SRC) $(SHARED_SRC)
	$(CXX) $(CXXFLAGS) -I$(COMMON) -IATC_Computer/src $^ -o $@ $(LDLIBS)

$(BUILD)/Display: $(DISP_SRC) $(SHARED_SRC)
	$(CXX) $(CXXFLAGS) -I$(COMMON) -IDisplay/src $^ -o $@ $(LDLIBS)

$(BUILD)/rma: tools/rma.cpp
	$(CXX) $(CXXFLAGS) -I$(COMMON) $< -o $@ $(LDLIBS)

sync:
	@./scripts/sync_common.sh

run: all
	@./scripts/run_all.sh input/planes_low.txt

demo: all
	@./scripts/run_all.sh input/planes_collision.txt

test: all
	@./scripts/run_tests.sh

rma: $(BUILD)/rma
	@$(BUILD)/rma

clean:
	rm -rf $(BUILD) logs
	rm -f /tmp/atc_*.sock

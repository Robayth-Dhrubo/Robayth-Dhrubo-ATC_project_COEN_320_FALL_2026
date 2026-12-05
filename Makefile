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
#      make -C Lab4_ATC      -f Makefile.qcc CPU=aarch64le     (or x86_64)
#      make -C ATC_Computer  -f Makefile.qcc CPU=aarch64le
#      make -C Display       -f Makefile.qcc CPU=aarch64le
#  ...or simply import the three project folders into Momentics and build.
#
#  Targets
#      make            build all three host binaries into build/
#      make run        low-load scenario, all three processes, live display
#      make demo       collision scenario, accelerated, live display
#      make test       run every scenario headless and check the results
#      make rma        rate-monotonic feasibility analysis
#      make qnxcheck   type-check the QNX code paths without a QNX machine
#      make projcheck  validate the Momentics .cproject files
#      make stylecheck check source formatting invariants
#      make clean
# ===========================================================================

CXX      ?= g++
CXXSTD   ?= -std=c++17
WARN     ?= -Wall -Wextra -Wno-unused-parameter
OPT      ?= -O2
CXXFLAGS ?= $(CXXSTD) $(WARN) $(OPT) -pthread
LDLIBS   ?= -lpthread
ifneq ($(shell uname -s),Darwin)
LDLIBS   += -lrt
endif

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

.PHONY: all clean run demo test rma qnxcheck projcheck stylecheck dirs sync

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

# Compile every source as if on QNX, against stub headers carrying the REAL
# Neutrino signatures. Catches the one class of bug the host build cannot: a
# call site that matches our POSIX shim but not the actual QNX API.
# See tools/qnx-stub/README.md.
qnxcheck:
	@echo "type-checking the QNX code paths (no QNX machine required)..."
	@for p in Lab4_ATC ATC_Computer Display; do \
		printf '  %-14s ' "$$p"; \
		$(CXX) -std=gnu++14 $(WARN) -D__QNXNTO__ -D__QNX__ \
			-Itools/qnx-stub -I$(COMMON) -I$$p/src \
			-fsyntax-only $$p/src/*.cpp || exit 1; \
		echo "OK"; \
	done
	@echo "all QNX call sites match the real Neutrino signatures"

# Eclipse CDT never validates .cproject for us: a broken cross-reference gives
# a project that imports but will not build, discovered only on the target.
projcheck:
	@python3 tools/check_cproject.py

# Not a clang-format run; see the note at the top of tools/check_style.sh for
# why a mechanical reformat was rejected.
stylecheck:
	@./tools/check_style.sh

clean:
	rm -rf $(BUILD) logs
	rm -f /tmp/atc_*.sock

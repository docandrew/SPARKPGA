GPRBUILD ?= gprbuild
GNATPROVE ?= gnatprove
OBJDUMP ?= objdump
BUILD_MODE ?= development
ARCH ?= x86_64

.PHONY: all build test bench examples check-no-fpu prove clean

all: build test check-no-fpu

build:
	$(GPRBUILD) -p -j0 -XSPARKPGA_BUILD_MODE=$(BUILD_MODE) -XSPARKPGA_ARCH=$(ARCH) -P sparkpga.gpr

test: build
	$(GPRBUILD) -p -j1 -XSPARKPGA_BUILD_MODE=$(BUILD_MODE) -XSPARKPGA_ARCH=$(ARCH) -P sparkpga_tests.gpr test_sparkpga.adb
	./bin/test_sparkpga

bench:
	$(GPRBUILD) -p -j1 -XSPARKPGA_BUILD_MODE=release -XSPARKPGA_ARCH=$(ARCH) -P sparkpga_tests.gpr bench_sparkpga.adb
	./bin/bench_sparkpga

examples: build
	$(GPRBUILD) -p -j1 -XSPARKPGA_BUILD_MODE=$(BUILD_MODE) -XSPARKPGA_ARCH=$(ARCH) -P sparkpga_tests.gpr example_drone_fc.adb example_target_tracker.adb example_sensor_fusion.adb example_mosquito_zapper.adb example_ball_catcher.adb example_cnc_welder.adb
	./bin/example_drone_fc
	./bin/example_target_tracker
	./bin/example_sensor_fusion
	./bin/example_mosquito_zapper
	./bin/example_ball_catcher
	./bin/example_cnc_welder

check-no-fpu: build
	@echo "Checking obj/$(BUILD_MODE)/*.o for any FPU/SSE/AVX instructions..."
	@if $(OBJDUMP) -d obj/$(BUILD_MODE)/*.o | grep -E '\b(xmm[0-9]|ymm[0-9]|zmm[0-9]|fld|fst|fadd|fmul|fdiv|addss|addsd|mulss|mulsd|divss|divsd|cvtsi|cvtsd)\b'; then \
	  echo "FAIL: floating-point or SIMD instructions found in SPARKPGA library objects!"; \
	  exit 1; \
	else \
	  echo "PASS: zero FPU/x87/SSE/AVX instructions across all SPARKPGA library objects."; \
	fi

prove:
	$(GNATPROVE) -P sparkpga.gpr -XSPARKPGA_BUILD_MODE=prove -XSPARKPGA_ARCH=generic --level=1 --timeout=10 -j0

clean:
	rm -rf obj lib bin gnatprove

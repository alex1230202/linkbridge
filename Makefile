PYTHON ?= python3
CXX ?= g++
IVERILOG ?= iverilog
VVP ?= vvp
AIR := vendor/airlink
DDC := vendor/streamddc
RTL := $(addprefix ../../,$(DDC)/rtl/ddc_mixer.sv $(DDC)/rtl/halfband_decim.sv $(DDC)/rtl/halfband_folded.sv $(DDC)/rtl/stream_ddc.sv)
.PHONY: all test report clean
all: build/airlink build/tx_fixture build/bridge.vvp
build:
	mkdir -p build
build/airlink: $(AIR)/src/airlink.cpp $(AIR)/src/main.cpp $(AIR)/include/airlink.hpp | build
	$(CXX) -O3 -std=c++20 -Wall -Wextra -I$(AIR)/include $(AIR)/src/airlink.cpp $(AIR)/src/main.cpp -o $@
build/tx_fixture: $(AIR)/src/airlink.cpp tools/tx_fixture.cpp $(AIR)/include/airlink.hpp | build
	$(CXX) -O3 -std=c++20 -Wall -Wextra -I$(AIR)/include $(AIR)/src/airlink.cpp tools/tx_fixture.cpp -o $@
build/bridge.vvp: $(DDC)/rtl/stream_ddc.sv $(DDC)/rtl/halfband_folded.sv $(DDC)/rtl/ddc_mixer.sv $(DDC)/rtl/halfband_decim.sv $(DDC)/rtl/round18.svh $(DDC)/rtl/hb_coeff.svh tools/tb_bridge.sv | build
	cd $(DDC) && $(IVERILOG) -g2012 -Irtl -s tb_bridge -o ../../$@ $(RTL) ../../tools/tb_bridge.sv
test: all
	VVP="$(VVP)" $(PYTHON) tools/run.py --verify
report: test
	$(PYTHON) docs/report.py build/results.json build/report.html
clean:
	rm -rf build

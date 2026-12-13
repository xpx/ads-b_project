RTL_DIR   ?= ../../rtl/generated
BUILD_DIR ?= build
VERILATOR ?= verilator

VERILOG_SRCS := \
	$(RTL_DIR)/rom_sdp_hex.v \
	$(RTL_DIR)/rom_tdp_hex.v \
	$(RTL_DIR)/cuckoo_rom_bank.v \
	$(RTL_DIR)/AdsbRxCore.v

COMMON_FLAGS := \
	--cc --exe --build -j 0 \
	--top-module AdsbRxCore \
	--x-initial unique --x-assign unique \
	-Wno-WIDTHTRUNC -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL \
	-I$(RTL_DIR)

.PHONY: all release debug clean

all: release

release: $(BUILD_DIR)/adsb_verilator_sim

$(BUILD_DIR)/adsb_verilator_sim: adsb_verilator_sim.cpp $(VERILOG_SRCS)
	@mkdir -p $(BUILD_DIR)/obj_rel
	$(VERILATOR) $(COMMON_FLAGS) \
		-O3 \
		-CFLAGS "-O3 -march=native -DNDEBUG -std=c++17" \
		-MAKEFLAGS "OPT_FAST=-O3" \
		--Mdir $(BUILD_DIR)/obj_rel \
		-o $(abspath $(BUILD_DIR)/adsb_verilator_sim) \
		$(VERILOG_SRCS) adsb_verilator_sim.cpp

debug: $(BUILD_DIR)/adsb_verilator_sim_fst

$(BUILD_DIR)/adsb_verilator_sim_fst: adsb_verilator_sim.cpp $(VERILOG_SRCS)
	@mkdir -p $(BUILD_DIR)/obj_fst
	$(VERILATOR) $(COMMON_FLAGS) \
		--trace-fst \
		-O2 \
		-CFLAGS "-O2 -DENABLE_FST_TRACE -std=c++17" \
		--Mdir $(BUILD_DIR)/obj_fst \
		-o $(abspath $(BUILD_DIR)/adsb_verilator_sim_fst) \
		$(VERILOG_SRCS) adsb_verilator_sim.cpp

clean:
	rm -rf $(BUILD_DIR)

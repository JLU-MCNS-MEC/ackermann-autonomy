ROOT := $(HOME)/.local/opt/openxc7-20261119
BIN := $(ROOT)/bin
DB := $(ROOT)/share/nextpnr/external/prjxray-db/zynq7
PART := xc7z020clg400-2

.PHONY: all sim clean
all: sim build/lidar_accel.bit

build:
	mkdir -p build

sim: | build
	iverilog -g2012 -s tb_lidar_accel -o build/sim tb_lidar_accel.v lidar_accel.v
	vvp build/sim

build/lidar_accel.json: lidar_accel.v | build
	yosys -ql build/yosys.log -p 'read_verilog lidar_accel.v; synth_xilinx -family xc7 -top lidar_accel_top; write_json $@'

build/lidar_accel.fasm: build/lidar_accel.json lidar_accel.xdc
	$(BIN)/nextpnr-xilinx --device $(PART) --chipdb $(ROOT)/share/nextpnr/himbaechel/xilinx/chipdb-xc7z020.bin --json $< --freq 100 -o xdc=lidar_accel.xdc -o fasm=$@ --log build/pnr.log

build/lidar_accel.frames: build/lidar_accel.fasm
	$(BIN)/fasm2frames --db-root $(DB) --part $(PART) $< $@

build/lidar_accel.bit: build/lidar_accel.frames
	$(BIN)/xc7frames2bit --part_file $(DB)/$(PART)/part.yaml --part_name $(PART) --frm_file $< --output_file $@

clean:
	rm -rf build

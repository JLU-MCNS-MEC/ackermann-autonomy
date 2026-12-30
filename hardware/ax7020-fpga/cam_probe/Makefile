ROOT := $(HOME)/.local/opt/openxc7-20261119
BIN := $(ROOT)/bin
DB := $(ROOT)/share/nextpnr/external/prjxray-db/zynq7
PART := xc7z020clg400-2

.PHONY: all clean
all: build/cam_probe.bit

build:
	mkdir -p build

build/cam_probe.json: cam_probe.v | build
	yosys -ql build/yosys.log -p 'read_verilog cam_probe.v; synth_xilinx -family xc7 -top cam_probe_top; write_json $@'

build/cam_probe.fasm: build/cam_probe.json cam_probe.xdc
	$(BIN)/nextpnr-xilinx --device $(PART) --chipdb $(ROOT)/share/nextpnr/himbaechel/xilinx/chipdb-xc7z020.bin --json $< --freq 50 -o xdc=cam_probe.xdc -o fasm=$@ --log build/pnr.log

build/cam_probe.frames: build/cam_probe.fasm
	$(BIN)/fasm2frames --db-root $(DB) --part $(PART) $< $@

build/cam_probe.bit: build/cam_probe.frames
	$(BIN)/xc7frames2bit --part_file $(DB)/$(PART)/part.yaml --part_name $(PART) --frm_file $< --output_file $@

clean:
	rm -rf build

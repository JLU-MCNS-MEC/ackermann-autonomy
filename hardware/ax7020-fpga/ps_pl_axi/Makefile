ROOT := $(HOME)/.local/opt/openxc7-20261119
BIN := $(ROOT)/bin
DB := $(ROOT)/share/nextpnr/external/prjxray-db/zynq7
PART := xc7z020clg400-2

.PHONY: all sim clean
all: sim build/ps_pl_axi.bit

build:
	mkdir -p build

sim: | build
	iverilog -g2012 -s tb_ps_pl_axi -o build/sim tb_ps_pl_axi.v ps_pl_axi.v
	vvp build/sim

build/ps_pl_axi.json: ps_pl_axi.v | build
	yosys -ql build/yosys.log -p 'read_verilog ps_pl_axi.v; synth_xilinx -family xc7 -top ps_pl_axi_top; write_json $@'

build/ps_pl_axi.fasm: build/ps_pl_axi.json ps_pl_axi.xdc
	$(BIN)/nextpnr-xilinx --device $(PART) --chipdb $(ROOT)/share/nextpnr/himbaechel/xilinx/chipdb-xc7z020.bin --json $< --freq 50 -o xdc=ps_pl_axi.xdc -o fasm=$@ --log build/pnr.log

build/ps_pl_axi.frames: build/ps_pl_axi.fasm
	$(BIN)/fasm2frames --db-root $(DB) --part $(PART) $< $@

build/ps_pl_axi.bit: build/ps_pl_axi.frames
	$(BIN)/xc7frames2bit --part_file $(DB)/$(PART)/part.yaml --part_name $(PART) --frm_file $< --output_file $@

clean:
	rm -rf build

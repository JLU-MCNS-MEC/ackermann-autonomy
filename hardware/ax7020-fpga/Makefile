ROOT := $(HOME)/.local/opt/openxc7-20261119
BIN := $(ROOT)/bin
DB := $(ROOT)/share/nextpnr/external/prjxray-db/zynq7
PART := xc7z020clg400-2
.PHONY: all test probe
all: test build/blink.bit
build:
	mkdir -p build
test: | build
	iverilog -g2012 -o build/sim blink.v tb.v
	vvp build/sim
build/blink.json: blink.v | build
	yosys -ql build/yosys.log -p 'read_verilog blink.v; synth_xilinx -family xc7 -top blink; write_json $@'
build/blink.fasm: build/blink.json blink.xdc
	$(BIN)/nextpnr-xilinx --device $(PART) --chipdb $(ROOT)/share/nextpnr/himbaechel/xilinx/chipdb-xc7z020.bin --json $< --freq 50 -o xdc=blink.xdc -o fasm=$@ --log build/pnr.log
build/blink.frames: build/blink.fasm
	$(BIN)/fasm2frames --db-root $(DB) --part $(PART) $< $@
build/blink.bit: build/blink.frames
	$(BIN)/xc7frames2bit --part_file $(DB)/$(PART)/part.yaml --part_name $(PART) --frm_file $< --output_file $@
probe:
	python3 probe.py

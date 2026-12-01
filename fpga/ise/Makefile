# Command-line ISE 14.7 flow for the Mojo V3 (no GUI needed).
#
#   bash                                        # ISE's settings script needs bash
#   source /opt/Xilinx/14.7/ISE_DS/settings64.sh
#   make MODE=mixer         -> build_mixer/ultranet_top.bin, copied to ../bitstreams/ultranet_mixer.bin
#   make MODE=tdm           -> build_tdm/ultranet_top.bin,   copied to ../bitstreams/ultranet_tdm.bin
#   make MODE=mixer flash   -> write the bitstream to the Mojo's flash (PORT=/dev/ttyACM2)
#   make MODE=mixer load    -> load into RAM only (gone at power off)
#   make clean
#
# MODE=mixer: the FPGA mixes the 16 channels itself and drives a DAC over I2S (PROTOCOL.md).
# MODE=tdm:   two TDM8 lanes for the ADAU1466 DSP chain. DIAG=1 (default) maps lane-0
#             internals to the LEDs, DIAG=0 the plain two-lane LED map (see ../README.md).
MODE ?= mixer
DIAG ?= 1
PORT ?= /dev/ttyACM2
PART  = xc6slx9-2-tqg144
TOP   = ultranet_top

ifneq ($(IN_BUILD),1)
# ---------------------------------------------------------------- driver: one build dir per mode
BUILD = build_$(MODE)

.PHONY: all load flash clean
all load flash:
	@mkdir -p $(BUILD)
	@$(MAKE) --no-print-directory -C $(BUILD) -f ../Makefile IN_BUILD=1 MODE=$(MODE) DIAG=$(DIAG) PORT=$(PORT) $@
clean:
	rm -rf build_mixer build_tdm
else
# ---------------------------------------------------------------- inside build_$(MODE)/
S     = ../../src
SRC   = $(S)/aes3_rx.v $(S)/ultranet_demux.v $(S)/tdm_tx.v $(S)/clk_gen.v $(S)/diag_uart.v \
        $(S)/mojo_avr_interface.v $(S)/mojo_serial_tx.v $(S)/mojo_serial_rx.v $(S)/mojo_spi_slave.v \
        $(S)/mojo_cclk_detector.v $(S)/mixer_engine.v $(S)/ctrl_rx.v $(S)/status_uart.v \
        $(S)/fast_status.v $(S)/ultranet_top.v
GEN   = $(S)/mixer_ucode.vh $(S)/coef_defaults.vh
UCF   = $(S)/ultranet.ucf
OUT   = ../../bitstreams/ultranet_$(MODE).bin

ifeq ($(MODE),mixer)
DEFS = MIXER
else ifeq ($(DIAG),1)
DEFS = DIAG_LEDS
else
DEFS =
endif

all: $(OUT)

$(TOP).prj: $(SRC)
	@for f in $(SRC); do echo "verilog work \"$$f\""; done > $@

$(TOP).xst: $(TOP).prj ../Makefile
	@printf 'run\n-ifn $(TOP).prj\n-ifmt mixed\n-top $(TOP)\n-ofn $(TOP).ngc\n-ofmt NGC\n-p $(PART)\n-opt_mode Speed\n-opt_level 1\n-vlgincdir {$(S)}\n-define {$(DEFS)}\n' > $@

$(GEN): ../../tools/gen_ucode.py
	python3 ../../tools/gen_ucode.py --out $(S)

$(TOP).ngc: $(TOP).xst $(SRC) $(GEN)
	mkdir -p xst/projnav.tmp
	xst -intstyle ise -ifn $(TOP).xst -ofn $(TOP).syr

$(TOP).ngd: $(TOP).ngc $(UCF)
	ngdbuild -intstyle ise -dd _ngo -nt timestamp -uc $(UCF) -p $(PART) $(TOP).ngc $(TOP).ngd

$(TOP)_map.ncd: $(TOP).ngd
	map -intstyle ise -p $(PART) -w -logic_opt off -ol high -t 1 -xt 0 -register_duplication off \
	    -r 4 -global_opt off -mt off -ir off -pr off -lc off -power off \
	    -o $(TOP)_map.ncd $(TOP).ngd $(TOP).pcf

$(TOP).ncd: $(TOP)_map.ncd
	par -w -intstyle ise -ol high -mt off $(TOP)_map.ncd $(TOP).ncd $(TOP).pcf

$(TOP).twr: $(TOP).ncd
	trce -intstyle ise -v 3 -s 2 -n 3 -fastpaths -xml $(TOP).twx $(TOP).ncd -o $(TOP).twr $(TOP).pcf

$(TOP).bin: $(TOP).ncd $(TOP).twr
	bitgen -intstyle ise -w -g Binary:Yes -g Compress -g UnusedPin:PullDown $(TOP).ncd $(TOP).bit $(TOP).pcf
	@grep -E "All constraints were met|constraints? (were|was) NOT met" $(TOP).twr || true
	@grep -E "Number of occupied Slices|Number of RAMB16BWERs|Number of DSP48A1s" $(TOP)_map.mrp | sed 's/^ *//'

$(OUT): $(TOP).bin
	@mkdir -p $(dir $@) && cp $< $@ && echo "-> $@"

load: $(OUT)
	python3 ../../tools/mojo_load.py --port $(PORT) $(OUT)

flash: $(OUT)
	python3 ../../tools/mojo_load.py --port $(PORT) --flash --verify $(OUT)

.PHONY: all load flash
endif

# SVPWM inverter + PMSM drive — MATLAB/Octave models and Verilog RTL
#
#   make test     run the whole verification suite (pytest)
#   make sim      compile and run the self-checking Verilog testbench
#   make matlab   run the Octave models, write assets/data/*.csv
#   make assets   rebuild every PNG in assets/ from the simulated data
#   make synth    generic + Xilinx 7-series resource report (needs yosys)
#   make clean    remove simulators and build artefacts

PY       ?= python3
OCTAVE   ?= octave
IVERILOG ?= iverilog
VVP      ?= vvp
YOSYS    ?= yosys

RTL  := fpga_verilog/svpwm_generator.v fpga_verilog/deadtime_inserter.v fpga_verilog/svpwm_top.v
TB   := fpga_verilog/tb_svpwm_top.v
SIM  := fpga_verilog/sim/tb_svpwm_top.vvp

.PHONY: all test sim matlab assets synth clean

all: test

sim: $(SIM)
	$(VVP) $(SIM)

$(SIM): $(RTL) $(TB)
	@mkdir -p fpga_verilog/sim assets/data
	$(IVERILOG) -g2012 -Wall -o $@ $(RTL) $(TB)

matlab:
	@mkdir -p assets/data
	$(OCTAVE) --no-gui matlab/svpwm_inverter_sim.m
	$(OCTAVE) --no-gui matlab/foc_current_controller.m
	$(OCTAVE) --no-gui --eval "addpath('matlab'); generate_simulink_model"

assets: sim matlab
	$(PY) scripts/generate_assets.py

test:
	$(PY) -m pytest -q tests

STATFILTER = awk '/Printing statistics/{buf=""} {buf=buf $$0 "\n"} END{printf "%s", buf}'

synth:
	@mkdir -p docs
	$(YOSYS) -p "read_verilog -sv $(RTL); synth -top svpwm_top -flatten; stat" \
	        | $(STATFILTER) > docs/synthesis_generic.txt
	$(YOSYS) -p "read_verilog -sv $(RTL); synth_xilinx -flatten -top svpwm_top -family xc7; stat" \
	        | $(STATFILTER) > docs/synthesis_xc7.txt
	@grep -E "Number of cells|LUT|FD|CARRY" docs/synthesis_xc7.txt | sed -n '1,16p'

clean:
	rm -f $(SIM) fpga_verilog/sim/*.vcd
	find . -name __pycache__ -type d -prune -exec rm -rf {} +

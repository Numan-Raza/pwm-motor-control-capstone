#!/bin/bash
# run from project root
mkdir -p sim
iverilog -g2012 -o sim/tb.vvp rtl/pwm_slice.v tb/tb_pwm_slice.v && vvp sim/tb.vvp | tee sim/sim_log.txt

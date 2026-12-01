#!/usr/bin/env bash
# Simulate with Icarus Verilog.
#   ./run.sh            TDM build testbench (tb_ultranet) and MIXER testbench (tb_mixer)
#   ./run.sh tdm|mixer  one of them
#   ./run.sh mixer dump also write a .vcd for gtkwave
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
which=${1:-all}
DEFS="-DSIM"
[ "${2:-}" = "dump" ] && DEFS="$DEFS -DDUMP"
SRC="../src/aes3_rx.v ../src/ultranet_demux.v ../src/tdm_tx.v ../src/clk_gen.v ../src/diag_uart.v
     ../src/mojo_avr_interface.v ../src/mojo_serial_tx.v ../src/mojo_serial_rx.v ../src/mojo_spi_slave.v
     ../src/mojo_cclk_detector.v ../src/mixer_engine.v ../src/ctrl_rx.v ../src/status_uart.v
     ../src/fast_status.v ../src/ultranet_top.v"
python3 ../tools/gen_ucode.py --out ../src > /dev/null
rc=0
if [ "$which" = all ] || [ "$which" = tdm ]; then
    iverilog -g2005 $DEFS -DDIAG_LEDS -I ../src -o build/tb_ultranet $SRC aes3_gen.v tdm_mon.v tb_ultranet.v
    (cd build && vvp -n tb_ultranet | tee sim_tdm.log | tail -20)
    grep -q "^PASS" build/sim_tdm.log || rc=1
fi
if [ "$which" = all ] || [ "$which" = mixer ]; then
    iverilog -g2005 $DEFS -DMIXER -I ../src -o build/tb_mixer $SRC aes3_gen.v i2s_mon.v tb_mixer.v
    (cd build && vvp -n tb_mixer | tee sim_mixer.log | tail -40)
    grep -q "^PASS" build/sim_mixer.log || rc=1
fi
exit $rc

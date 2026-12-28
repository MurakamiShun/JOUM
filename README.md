# JOUM
JTAG Over UART Multiplexer

Multiplexes OpenOCD remote_bitbang JTAG traffic and a UART console over a single serial line.

### server command line help
```
Usage: ./joum SERIAL_DEVICE [options]
  SERIAL_DEVICE               Required serial device (e.g. /dev/ttyUSB1)
  -b, --baud RATE             Baud rate (default: 115200)
  -p, --tcp-port PORT         OpenOCD TCP port (default: 9824)
      --rtscts                Enable hardware RTS/CTS flow control
      --jtag-flush-size SIZE  JTAG write/drain chunk size (default: 64)
  -h, --help                  Show this help
```

### System Verilog instance template
```
JtagOverUARTMux#(
    .SYS_CLK(50_000_000),
    .BAUD_RATE(921_600),
    .BAUD_RATE_CH0(115_200)
)jtag_over_uart(
    .i_sys_clk(),
    .i_rst_n(),

    .o_uart_tx(),
    .i_uart_rx(),
    .o_uart_cts(),
    .i_uart_rts(1'b0),

    .o_uart_tx_ch0(),
    .i_uart_rx_ch0(),
    .o_uart_cts_ch0(),
    .i_uart_rts_ch0(1'b0),

    .o_tms(),
    .o_tck(),
    .o_tdi(),
    .o_trst(),
    .o_srst(),
    .i_tdo()
);
```

# LICENSE

This is licensed under the [BSD 3-Clause License](LICENSE).

## AI Assistance

- `Makefile`, `joum.c` and `joum.py` were generated with AI assistance.

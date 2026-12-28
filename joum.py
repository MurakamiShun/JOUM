#!/usr/bin/env python3
import argparse
import os
import pty
import select
import socket
import tty
import serial

ESC = 0x1B
CH_UART = 0x01  # RTL: ch0 (0x01 -> cur_ch = 0)
CH_JTAG = 0x02  # RTL: ch1 (0x02 -> cur_ch = 1)


def escape_uart_tx(data: bytes) -> bytes:
    """Double up 0x1B as 0x1B 0x1B when transmitting on UART (ch0)."""
    return data.replace(bytes([ESC]), bytes([ESC, ESC]))


def main():
    parser = argparse.ArgumentParser(
        prog="joum",
        usage="%(prog)s SERIAL_DEVICE [options]",
        description="JTAG Over UART Multiplexer (JOUM) host daemon",
    )
    parser.add_argument(
        "serial_device", metavar="SERIAL_DEVICE",
        help="Required serial device (e.g. /dev/ttyUSB1)"
    )
    parser.add_argument(
        "-b", "--baud", type=int, default=115200, metavar="RATE",
        help="Baud rate (default: 115200)"
    )
    parser.add_argument(
        "-p", "--tcp-port", type=int, default=9824, metavar="PORT",
        help="OpenOCD TCP port (default: 9824)"
    )
    parser.add_argument(
        "--rtscts", action="store_true",
        help="Enable hardware RTS/CTS flow control"
    )
    parser.add_argument(
        "--jtag-flush-size", type=int, default=64, metavar="SIZE",
        help="JTAG write/drain chunk size (default: 64)"
    )
    args = parser.parse_args()

    # 1. Open the physical serial port
    ser = serial.Serial(args.serial_device, args.baud, timeout=0, rtscts=args.rtscts)

    # 2. Create the TCP listening socket for OpenOCD
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", args.tcp_port))
    srv.listen(1)
    srv.setblocking(False)

    # 3. Create the PTY for a console terminal (picocom, etc.) to attach to
    master_fd, slave_fd = pty.openpty()
    tty.setraw(master_fd)
    slave_name = os.ttyname(slave_fd)

    print(f"[*] JOUM (JTAG Over UART Multiplexer)")
    print(f"[*] Serial port      : {args.serial_device} @ {args.baud} bps (RTS/CTS: {args.rtscts})")
    print(f"[*] OpenOCD TCP port : 127.0.0.1:{args.tcp_port}")
    print(f"[*] Console PTY      : {slave_name}  (e.g. picocom {slave_name})")

    ocd_conn = None
    tx_ch = None       # Current host -> FPGA channel (always resynced on first send)
    rx_esc = False     # Whether the previous FPGA -> host byte was 0x1B

    def send_to_fpga(ch: int, payload: bytes):
        nonlocal tx_ch
        if not payload:
            return
        out = bytearray()
        if tx_ch != ch:
            out.extend([ESC, ch])
            tx_ch = ch

        if ch == CH_UART:
            out.extend(escape_uart_tx(payload))
        else:
            # JTAG bitbang commands ('0'-'7', 'R', 'Q', 'r'-'u') never contain 0x1B
            out.extend(payload)

        if ch == CH_JTAG:
            chunk_size = args.jtag_flush_size
            for i in range(0, len(out), chunk_size):
                ser.write(out[i:i + chunk_size])
                ser.flush()
        else:
            ser.write(out)

    # Force the FPGA side's channel state to UART(ch0) right after startup
    send_to_fpga(CH_UART, b"")
    ser.write(bytes([ESC, CH_UART]))
    tx_ch = CH_UART

    try:
        while True:
            rlist = [ser.fileno(), srv.fileno(), master_fd]
            if ocd_conn:
                rlist.append(ocd_conn.fileno())

            readable, _, _ = select.select(rlist, [], [])

            # A. New connection from OpenOCD
            if srv.fileno() in readable:
                conn, addr = srv.accept()
                if ocd_conn:
                    ocd_conn.close()
                conn.setblocking(False)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                ocd_conn = conn
                print(f"[+] OpenOCD connected from {addr}")

            # B. OpenOCD -> FPGA (ch1: JTAG)
            if ocd_conn and ocd_conn.fileno() in readable:
                try:
                    data = ocd_conn.recv(4096)
                    if not data:
                        print("[-] OpenOCD disconnected")
                        ocd_conn.close()
                        ocd_conn = None
                    else:
                        send_to_fpga(CH_JTAG, data)
                except ConnectionResetError:
                    ocd_conn.close()
                    ocd_conn = None

            # C. Console terminal -> FPGA (ch0: UART)
            if master_fd in readable:
                try:
                    data = os.read(master_fd, 4096)
                    if data:
                        send_to_fpga(CH_UART, data)
                except OSError:
                    pass

            # D. FPGA -> host (split 0x1B + '0'/'1' out as a TDO response)
            if ser.fileno() in readable:
                raw = ser.read(4096)
                jtag_buf = bytearray()
                uart_buf = bytearray()

                for b in raw:
                    if rx_esc:
                        rx_esc = False
                        if b in (ord("0"), ord("1")):
                            # JTAG TDO response
                            jtag_buf.append(b)
                        elif b == ESC:
                            # Literal 0x1B for UART
                            uart_buf.append(ESC)
                        else:
                            # Unexpected sequence: fall back to UART
                            uart_buf.append(b)
                    else:
                        if b == ESC:
                            rx_esc = True
                        else:
                            uart_buf.append(b)

                if jtag_buf and ocd_conn:
                    try:
                        ocd_conn.sendall(jtag_buf)
                    except BrokenPipeError:
                        ocd_conn.close()
                        ocd_conn = None

                if uart_buf:
                    os.write(master_fd, uart_buf)

    except KeyboardInterrupt:
        print("\n[*] Shutting down JOUM...")
    finally:
        if ocd_conn:
            ocd_conn.close()
        srv.close()
        os.close(master_fd)
        os.close(slave_fd)
        ser.close()


if __name__ == "__main__":
    main()
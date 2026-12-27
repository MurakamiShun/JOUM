#!/usr/bin/env python3
import argparse
import os
import pty
import select
import socket
import tty
import serial
import time

ESC = 0x1B
CH_UART = 0x01  # RTL: ch0 (0x01 -> cur_ch = 0)
CH_JTAG = 0x02  # RTL: ch1 (0x02 -> cur_ch = 1)


def escape_uart_tx(data: bytes) -> bytes:
    """UART(ch0)送信時の 0x1B を 0x1B 0x1B に二重化"""
    return data.replace(bytes([ESC]), bytes([ESC, ESC]))


def main():
    parser = argparse.ArgumentParser(
        prog="joum",
        description="JTAG Over UART Multiplexer (JOUM) host daemon",
    )
    parser.add_argument(
        "-p", "--port", default="/dev/ttyUSB0", help="Serial port path (default: /dev/ttyUSB0)"
    )
    parser.add_argument(
        "-b", "--baud", type=int, default=115200, help="Baud rate (default: 115200)"
    )
    parser.add_argument(
        "--tcp-port", type=int, default=9824, help="OpenOCD remote_bitbang TCP port (default: 9824)"
    )
    parser.add_argument(
        "--rtscts", action="store_true", help="Enable hardware RTS/CTS flow control"
    )
    parser.add_argument(
        "--jtag-flush-size",
        type=int,
        default=64,
        metavar="SIZE",
        help="Flush chunk size for JTAG channel (default: 64)"
    )
    args = parser.parse_args()

    # 1. 物理シリアルポートを開く
    ser = serial.Serial(args.port, args.baud, timeout=0, rtscts=args.rtscts)

    # 2. OpenOCD 用の TCP 待ち受けソケットを作成
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", args.tcp_port))
    srv.listen(1)
    srv.setblocking(False)

    # 3. コンソール端末（picocom 等）接続用の PTY を作成
    master_fd, slave_fd = pty.openpty()
    tty.setraw(master_fd)
    slave_name = os.ttyname(slave_fd)

    print(f"[*] JOUM (JTAG Over UART Multiplexer)")
    print(f"[*] Serial port      : {args.port} @ {args.baud} bps (RTS/CTS: {args.rtscts})")
    print(f"[*] OpenOCD TCP port : 127.0.0.1:{args.tcp_port}")
    print(f"[*] Console PTY      : {slave_name}  (例: picocom {slave_name})")

    ocd_conn = None
    tx_ch = None       # ホスト -> FPGA の現在のチャネル（初回送信時に必ず同期）
    rx_esc = False     # FPGA -> ホスト で直前に 0x1B を受信したか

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
            # JTAG bitbang コマンド ('0'-'7', 'R', 'Q', 'r'-'u') には 0x1B が含まれない
            out.extend(payload)

        if ch == CH_JTAG:
            chunk_size = args.jtag_flush_size
            for i in range(0, len(out), chunk_size):
                ser.write(out[i:i + chunk_size])
                ser.flush()
        else:
            ser.write(out)

    # 起動直後に FPGA 側のチャネル状態を UART(ch0) に強制同期
    send_to_fpga(CH_UART, b"")
    ser.write(bytes([ESC, CH_UART]))
    tx_ch = CH_UART

    try:
        while True:
            rlist = [ser.fileno(), srv.fileno(), master_fd]
            if ocd_conn:
                rlist.append(ocd_conn.fileno())

            readable, _, _ = select.select(rlist, [], [])

            # A. OpenOCD からの新規接続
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

            # C. コンソール端末 -> FPGA (ch0: UART)
            if master_fd in readable:
                try:
                    data = os.read(master_fd, 4096)
                    if data:
                        send_to_fpga(CH_UART, data)
                except OSError:
                    pass

            # D. FPGA -> ホスト (0x1B + '0'/'1' を TDO 応答として分離)
            if ser.fileno() in readable:
                # DEBUG: バルク read(4096) ではなく1バイトずつ読み、
                # select()が一度に複数バイトを返した場合の挙動差を切り分ける。
                raw = bytearray()
                while True:
                    one = ser.read(1)
                    if not one:
                        break
                    raw.extend(one)
                raw = bytes(raw)
                jtag_buf = bytearray()
                uart_buf = bytearray()

                for b in raw:
                    if rx_esc:
                        rx_esc = False
                        if b in (ord("0"), ord("1")):
                            # JTAG TDO 応答
                            jtag_buf.append(b)
                        elif b == ESC:
                            # UART のリテラル 0x1B
                            uart_buf.append(ESC)
                        else:
                            # 想定外のシーケンスは UART 側へフォールバック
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
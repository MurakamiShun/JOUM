module JtagOverUARTMux#(
    parameter SYS_CLK = 50_000_000,
    parameter BAUD_RATE = 115_200,
    parameter BAUD_RATE_CH0 = BAUD_RATE
)(
    input logic i_sys_clk,
    input logic i_rst_n,

    output logic o_uart_tx,
    input  logic i_uart_rx,
    output logic o_uart_cts,
    input  logic i_uart_rts,

    output logic o_uart_tx_ch0,
    input  logic i_uart_rx_ch0,
    output logic o_uart_cts_ch0,
    input  logic i_uart_rts_ch0,

    output logic o_tms,
    output logic o_tck,
    output logic o_tdi,
    output logic o_trst,
    output logic o_srst,
    input  logic i_tdo
);
    // ch0 : UART0
    // ch1 : JTAG (openocd bitbang)


    // metastable synchronizer
    logic uart_rx_sync;
    logic uart_rx_sync_ch0;
    logic uart_rts_sync;
    logic uart_rts_sync_ch0;
    logic uart_rx;
    logic uart_rx_ch0;
    logic uart_rts;
    logic uart_rts_ch0;
    logic tdo_sync;
    logic tdo;
    always_ff @(posedge i_sys_clk) begin
        uart_rx_sync     <= i_uart_rx;
        uart_rx_sync_ch0 <= i_uart_rx_ch0;
        uart_rx     <= uart_rx_sync;
        uart_rx_ch0 <= uart_rx_sync_ch0;
        uart_rts_sync     <= i_uart_rts;
        uart_rts_sync_ch0 <= i_uart_rts_ch0;
        uart_rts     <= uart_rts_sync;
        uart_rts_ch0 <= uart_rts_sync_ch0;
        tdo_sync <= i_tdo;
        tdo      <= tdo_sync;
    end

    // Host UART TX Variables
    logic[7:0] tx_byte_ch0;
    logic tx_valid_ch0;
    logic tx_full;

    // Host UART RX
    localparam BAUD_DIV = SYS_CLK/BAUD_RATE;
    logic rx_valid;
    logic [7:0] rx_byte;
    logic [3:0] rx_bit_cntr;
    logic [$clog2(BAUD_DIV+1)-1:0] rx_baud_cntr;
    logic uart_rx_prev;
    always_ff @(posedge i_sys_clk) begin
        if(!i_rst_n)begin
            o_uart_cts <= 1'b0;
            uart_rx_prev <= 1'b1;
            rx_bit_cntr  <= 4'd0;
            rx_baud_cntr <= '0;
            rx_valid <= 0;
        end else begin
            uart_rx_prev <= uart_rx;
            o_uart_cts   <= uart_rts_ch0;
            rx_valid     <= rx_baud_cntr == BAUD_DIV/2 && rx_bit_cntr == 4'd7;
            if(rx_baud_cntr == BAUD_DIV)begin
                if(rx_bit_cntr == 4'd8)begin
                    rx_bit_cntr <= 4'd0;
                    rx_baud_cntr <= '0;
                end else begin
                    rx_baud_cntr <= 1;
                end
            end else if(rx_baud_cntr != '0) begin
                rx_baud_cntr <= rx_baud_cntr + 1;
                if(rx_baud_cntr == BAUD_DIV/2)begin
                    rx_bit_cntr  <= rx_bit_cntr + 4'd1;
                    rx_byte <= {uart_rx, rx_byte[7:1]};
                end
            end else if(uart_rx_prev == 1'b1 && uart_rx == 1'b0) begin
                rx_bit_cntr  <= 4'd0;
                rx_baud_cntr <= BAUD_DIV/2 + 1;
            end
        end
    end

    // UART channel RX
    localparam BAUD_DIV_CH0 = SYS_CLK/BAUD_RATE_CH0;
    logic rx_valid_ch0;
    logic [7:0] rx_byte_ch0;
    logic [3:0] rx_bit_cntr_ch0;
    logic [$clog2(BAUD_DIV_CH0+1)-1:0] rx_baud_cntr_ch0;
    logic uart_rx_prev_ch0;
    always_ff @(posedge i_sys_clk) begin
        if(!i_rst_n)begin
            o_uart_cts_ch0 <= 1'b0;
            uart_rx_prev_ch0 <= 1'b1;
            rx_bit_cntr_ch0  <= 4'd0;
            rx_baud_cntr_ch0 <= '0;
            rx_valid_ch0 <= 0;
        end else begin
            o_uart_cts_ch0 <= tx_full;
            uart_rx_prev_ch0 <= uart_rx_ch0;
            rx_valid_ch0     <= rx_baud_cntr_ch0 == BAUD_DIV_CH0/2 && rx_bit_cntr_ch0 == 4'd7;
            if(rx_baud_cntr_ch0 == BAUD_DIV_CH0)begin
                if(rx_bit_cntr_ch0 == 4'd8)begin
                    rx_bit_cntr_ch0 <= 4'd0;
                    rx_baud_cntr_ch0 <= '0;
                end else begin
                    rx_baud_cntr_ch0 <= 1;
                end
            end else if(rx_baud_cntr_ch0 != '0) begin
                rx_baud_cntr_ch0 <= rx_baud_cntr_ch0 + 1;
                if(rx_baud_cntr_ch0 == BAUD_DIV_CH0/2)begin
                    rx_bit_cntr_ch0  <= rx_bit_cntr_ch0 + 4'd1;
                    rx_byte_ch0 <= {uart_rx_ch0, rx_byte_ch0[7:1]};
                end
            end else if(uart_rx_prev_ch0 == 1'b1 && uart_rx_ch0 == 1'b0) begin
                rx_bit_cntr_ch0  <= 4'd0;
                rx_baud_cntr_ch0 <= BAUD_DIV_CH0/2 + 1;
            end
        end
    end



    // JTAG channel
    logic[7:0] jtag_tck_tms_tdi;
    logic[7:0] jtag_trst_srst;
    logic jtag_write;
    logic jtag_read;
    logic jtag_quit;
    logic jtag_reset;

    localparam logic[7:0] CMD_CHAR = 8'h1b; // ESC
    logic cmd_sel;
    logic cur_ch;
    always_ff @(posedge i_sys_clk) begin
        if(!i_rst_n)begin
            cmd_sel <= 1'b0;
            cur_ch  <= 1'b0;
            tx_valid_ch0 <= 1'b0;
            jtag_write <= 1'b0;
            jtag_read  <= 1'b0;
            jtag_quit  <= 1'b0;
            jtag_reset <= 1'b0;
        end else if(rx_valid)begin
            if(cmd_sel) begin
                if(rx_byte == CMD_CHAR)begin
                    // bypass CMD_CHAR
                    tx_valid_ch0 <= 1'b1;
                    tx_byte_ch0  <= CMD_CHAR;
                end else begin
                    // ch0 : 0x01
                    // ch1 : 0x02
                    cur_ch <= rx_byte == 8'h02;
                end
                cmd_sel <= 1'b0;
            end else if(rx_byte == CMD_CHAR)begin
                cmd_sel <= 1'b1;
            end else begin
                if(cur_ch == 1'b0)begin
                    // ch0 (UART ch0)
                    tx_valid_ch0 <= 1'b1;
                    tx_byte_ch0  <= rx_byte;
                end else begin
                    // ch1 (JTAG bitbang)
                    // write
                    jtag_write <= rx_byte >= "0" && rx_byte <= "7";
                    jtag_tck_tms_tdi <= rx_byte - "0";
                    // quiet
                    jtag_quit <= rx_byte == "Q";
                    // read
                    jtag_read <= rx_byte == "R";
                    // reset
                    jtag_reset <= rx_byte >= "r" && rx_byte <= "u";
                    jtag_trst_srst <= rx_byte - "r";
                end
            end
        end else begin
            tx_valid_ch0 <= 1'b0;
            jtag_write <= 1'b0;
            jtag_read  <= 1'b0;
            jtag_quit  <= 1'b0;
            jtag_reset <= 1'b0;
        end
    end

    logic tdo_captupred;

    always_ff @(posedge i_sys_clk) begin
        if(!i_rst_n)begin
            o_tck  <= 1'b0;
            o_tms  <= 1'b0;
            o_tdi  <= 1'b0;
            o_trst <= 1'b0;
            o_srst <= 1'b0;
            tdo_captupred <= 1'b0;
        end else begin
            if(jtag_write) begin
                o_tdi <= jtag_tck_tms_tdi[0];
                o_tms <= jtag_tck_tms_tdi[1];
                o_tck <= jtag_tck_tms_tdi[2];
            end
            if(jtag_reset)begin
                o_srst <= jtag_trst_srst[0];
                o_trst <= jtag_trst_srst[1];
            end
            if(jtag_read)begin
                tdo_captupred <= tdo;
            end
        end
    end

    // Host UART TX FIFO (8 depth)
    logic[3:0] tx_fifo_wr_ptr;
    logic[3:0] tx_fifo_rd_ptr;
    logic[7:0] tx_fifo_byte[7:0];
    logic tx_empty;
    
    always_ff @(posedge i_sys_clk)begin
        if(!i_rst_n)begin
            tx_fifo_wr_ptr <= 4'h0;
            tx_full <= 1'b0;
            tx_empty <= 1'b1;
        end else begin
            tx_full <= tx_fifo_wr_ptr == {~tx_fifo_rd_ptr[3], tx_fifo_rd_ptr[2:0]};
            tx_empty <= tx_fifo_wr_ptr == tx_fifo_rd_ptr;
            if(rx_valid_ch0)begin
                tx_fifo_byte[tx_fifo_wr_ptr[2:0]] <= rx_byte_ch0;
                tx_fifo_wr_ptr <= tx_fifo_wr_ptr + 4'h1;
            end
        end
    end


    // Host UART TX
    logic jtag_read_emmiting;
    logic jtag_read_current;
    logic jtag_read_pending;
    logic tx_cmd_escape;
    logic tx_cmd_emmiting;
    logic [7:0] tx_byte;
    logic [3:0] tx_bit_cntr;
    logic [$clog2(BAUD_DIV+1)-1:0] tx_baud_cntr;
    always_ff @(posedge i_sys_clk)begin
        if(!i_rst_n)begin
            tx_bit_cntr <= '0;
            tx_baud_cntr <= '0;
            o_uart_tx <= 1'b1;
            jtag_read_emmiting <= 1'b0;
            jtag_read_current <= 1'b0;
            jtag_read_pending <= 1'b0;
            tx_cmd_emmiting <= 1'b0;
            tx_fifo_rd_ptr <= 4'h0;
            tx_cmd_escape <= 1'b0;
        end else begin
            if(jtag_read) jtag_read_pending <= ~jtag_read_pending;
            if(tx_baud_cntr != '0)begin
                if(tx_baud_cntr == BAUD_DIV)begin
                    tx_baud_cntr <= 1;
                    o_uart_tx <= tx_byte[0];
                    tx_byte <= {1'b1, tx_byte[7:1]};
                    if(tx_bit_cntr == 4'd9)begin
                        tx_bit_cntr <= 4'h0;
                        tx_baud_cntr <= '0;
                    end else begin
                        tx_bit_cntr <= tx_bit_cntr + 4'h1;
                    end
                end else begin
                    tx_baud_cntr <= tx_baud_cntr + 1;
                end
            end else if((!tx_empty || jtag_read_current != jtag_read_pending || jtag_read_emmiting) && !uart_rts)begin
                o_uart_tx <= 1'b0;
                if(jtag_read_emmiting) begin
                    tx_byte <= tdo_captupred ? "1" : "0";
                    jtag_read_emmiting <= 1'b0;
                end else if(jtag_read_current != jtag_read_pending)begin
                    jtag_read_current <= ~jtag_read_current;
                    tx_byte <= CMD_CHAR;
                    jtag_read_emmiting <= 1'b1;
                end else begin
                    tx_byte <= tx_fifo_byte[tx_fifo_rd_ptr[2:0]];
                    if(tx_cmd_escape)begin
                        tx_cmd_escape <= 1'b0;
                        tx_fifo_rd_ptr <= tx_fifo_rd_ptr + 4'h1;
                    end else begin
                        tx_cmd_escape <= tx_fifo_byte[tx_fifo_rd_ptr[2:0]] == CMD_CHAR;
                        if(tx_fifo_byte[tx_fifo_rd_ptr[2:0]] != CMD_CHAR)begin
                            tx_fifo_rd_ptr <= tx_fifo_rd_ptr + 4'h1;
                        end
                    end
                end
                tx_bit_cntr <= 4'h0;
                tx_baud_cntr <= 1;
            end else begin
                o_uart_tx <= 1'b1;
            end
        end
    end

    // UART channel TX
    logic[7:0] cur_tx_byte_ch0;
    logic tx_emmiting_ch0;
    logic tx_current_ch0;
    logic tx_pending_ch0;

    logic [3:0] tx_bit_cntr_ch0;
    logic [$clog2(BAUD_DIV_CH0+1)-1:0] tx_baud_cntr_ch0;
    always_ff @(posedge i_sys_clk)begin
        if(!i_rst_n)begin
            tx_bit_cntr_ch0 <= '0;
            tx_baud_cntr_ch0 <= '0;
            o_uart_tx_ch0 <= 1'b1;
            tx_emmiting_ch0 <= 1'b0;
            tx_current_ch0 <= 1'b0;
            tx_pending_ch0 <= 1'b0;
        end else begin
            if(tx_valid_ch0) tx_pending_ch0 <= ~tx_pending_ch0;
            if(tx_baud_cntr_ch0 != '0)begin
                if(tx_baud_cntr_ch0 == BAUD_DIV_CH0)begin
                    o_uart_tx_ch0 <= cur_tx_byte_ch0[0];
                    cur_tx_byte_ch0 <= {1'b1, cur_tx_byte_ch0[7:1]};
                    if(tx_bit_cntr_ch0 == 4'd9)begin
                        tx_baud_cntr_ch0 <= '0;
                        tx_bit_cntr_ch0 <= 4'h1;
                    end else begin
                        tx_baud_cntr_ch0 <= 1;
                        tx_bit_cntr_ch0 <= tx_bit_cntr_ch0 + 4'h1;
                    end
                end else begin
                    tx_baud_cntr_ch0 <= tx_baud_cntr_ch0 + 1;
                end
            end else if(tx_current_ch0 != tx_pending_ch0 && !uart_rts_ch0)begin
                o_uart_tx_ch0 <= 1'b0;
                tx_current_ch0 <= ~tx_current_ch0;
                cur_tx_byte_ch0 <= tx_byte_ch0;
                tx_bit_cntr_ch0 <= 4'h0;
                tx_baud_cntr_ch0 <= 1;
            end else begin
                o_uart_tx_ch0 <= 1'b1;
            end
        end
    end
endmodule

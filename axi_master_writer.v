`timescale 1ns / 1ps

module axi_master_writer_fixed_ratio (
    // APB Slave Interface
    input  wire                            PCLK,
    input  wire                            PRESETN,
    input  wire [31:0]                     PADDR,
    input  wire                            PSEL,
    input  wire                            PENABLE,
    input  wire                            PWRITE,
    input  wire [31:0]                     PWDATA,
    output reg  [31:0]                     PRDATA,
    output wire                            PREADY,
    output wire                            PSLVERR,

    // Ortak Saat ve Reset
    input  wire                            ACLK,
    input  wire                            ARESETN,

    // AXI-Stream Slave Girişi (16-bit Video)
    input  wire [15:0]                     TDATA,
    input  wire                            TVALID,
    input  wire                            TLAST,  
    output wire                            TREADY, 

    // AXI4 Master Yazma Kanalı (64-bit DDR)
    output reg  [31:0]                     AWADDR,
    output wire [7:0]                      AWLEN,
    output wire [2:0]                      AWSIZE,
    output wire [1:0]                      AWBURST,
    output reg                             AWVALID,
    input  wire                            AWREADY,
    output wire [63:0]                     WDATA,
    output wire [7:0]                      WSTRB,
    output reg                             WLAST,
    output reg                             WVALID,
    input  wire                            WREADY,
    input  wire [1:0]                      BRESP,
    input  wire                            BVALID,
    output reg                             BREADY,

    // Durum Sinyalleri ve Kesme
    output wire                            busy,
    output wire                            done,
    output wire                            interrupt
);

    localparam AXI_DATA_WIDTH    = 64;
    localparam FIFO_DEPTH        = 512;
    localparam FIFO_ADDR_WIDTH   = 9;
    localparam ST_IDLE = 3'd0, ST_WAIT = 3'd1, ST_AW = 3'd2, ST_W = 3'd3, ST_B = 3'd4, ST_DONE = 3'd5;

    reg [2:0]  state;
    reg [7:0]  current_awlen;
    reg [7:0]  beat_cnt;
    reg [31:0] beats_remaining;
    reg        busy_r, done_r, bresp_err_r;
    reg        ctrl_clear_status, start_toggle_pclk;
    reg [31:0] base_address_reg, xfer_beats_reg;
    reg [7:0]  burst_len_reg;
    reg        interrupt_r;

    assign PREADY    = 1'b1;
    assign PSLVERR   = 1'b0;
    assign busy      = busy_r;
    assign done      = done_r;
    assign interrupt = interrupt_r;

    // APB Yazmaç Kontrolü
    always @(posedge PCLK or negedge PRESETN) begin
        if (!PRESETN) begin
            ctrl_clear_status <= 0;
            base_address_reg <= 0;
            xfer_beats_reg <= 32'd0; 
            burst_len_reg <= 8'd15; 
            start_toggle_pclk <= 0;
        end else if (PSEL && PENABLE && PWRITE) begin
            case (PADDR[7:0])
                8'h00: begin ctrl_clear_status <= PWDATA[1];
                        if (PWDATA[0]) start_toggle_pclk <= ~start_toggle_pclk; end
                8'h08: base_address_reg <= PWDATA;
                8'h0C: xfer_beats_reg   <= PWDATA;
                8'h10: burst_len_reg    <= PWDATA[7:0];
            endcase
        end
    end

    // Eşzamanlama (Sync)
    reg [2:0] start_sync;
    always @(posedge ACLK) start_sync <= {start_sync[1:0], start_toggle_pclk};
    wire start_pulse_axi = start_sync[2] ^ start_sync[1];
    reg [1:0] clr_sync;
    always @(posedge ACLK) clr_sync <= {clr_sync[0], ctrl_clear_status};
    wire clear_status_axi = clr_sync[1];

    // ====================================================================
    // SÜNGER MANTIĞI: GEARBOX VE FIFO
    // ====================================================================
    reg [AXI_DATA_WIDTH-1:0] fifo_ram [0:FIFO_DEPTH-1];
    reg [FIFO_ADDR_WIDTH:0] wr_ptr, rd_ptr;
    wire [FIFO_ADDR_WIDTH:0] fifo_count = wr_ptr - rd_ptr;
    wire fifo_full = (fifo_count == FIFO_DEPTH);

    reg [31:0] stream_in_cnt;
    reg [63:0] pack_reg;
    reg [1:0]  pack_cnt;

    // SÜNGER: FIFO dolu olmadığı sürece daima hazırız!
    assign TREADY = !fifo_full;

    // Sadece işlem aktifken ve hedeflenen piksel sayısına ulaşılmamışken veriyi kabul et
    wire is_active_transfer = (state != ST_IDLE && state != ST_DONE) && (stream_in_cnt < xfer_beats_reg);

    always @(posedge ACLK) begin
        if (TVALID && TREADY && is_active_transfer) begin
            case(pack_cnt)
                2'd0: pack_reg[15:0]  <= TDATA;
                2'd1: pack_reg[31:16] <= TDATA;
                2'd2: pack_reg[47:32] <= TDATA;
                2'd3: fifo_ram[wr_ptr[FIFO_ADDR_WIDTH-1:0]] <= {TDATA, pack_reg[47:0]};
            endcase
        end
    end

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            wr_ptr <= 0; rd_ptr <= 0; stream_in_cnt <= 0; pack_cnt <= 0;
        end else if (start_pulse_axi) begin
            wr_ptr <= 0; rd_ptr <= 0; stream_in_cnt <= 0; pack_cnt <= 0;
        end else begin
            if (TVALID && TREADY && is_active_transfer) begin
                stream_in_cnt <= stream_in_cnt + 1;
                pack_cnt <= pack_cnt + 1;
                if (pack_cnt == 2'd3) wr_ptr <= wr_ptr + 1;
            end
            if ((state == ST_W) && WVALID && WREADY) rd_ptr <= rd_ptr + 1;
        end
    end

    assign WDATA = fifo_ram[rd_ptr[FIFO_ADDR_WIDTH-1:0]];

    // ====================================================================
    // AXI MASTER YAZMA STATE MACHINE (Burst Lojiği)
    // ====================================================================
    wire [31:0] axi_xfer_beats = xfer_beats_reg >> 2; // 64-bit beat sayısı
    assign AWSIZE  = 3'b011; // 8 Byte
    assign AWLEN   = current_awlen;
    assign AWBURST = 2'b01;
    assign WSTRB   = 8'hFF;

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            state <= ST_IDLE; AWADDR <= 0; AWVALID <= 0; WVALID <= 0; WLAST <= 0;
            beat_cnt <= 0; beats_remaining <= 0; BREADY <= 0;
            busy_r <= 0; done_r <= 0; bresp_err_r <= 0; interrupt_r <= 0;
        end else begin
            if (clear_status_axi) begin done_r <= 0; bresp_err_r <= 0; end
            interrupt_r <= 1'b0;

            case (state)
                ST_IDLE: begin
                    busy_r <= 0; AWVALID <= 0; WVALID <= 0;
                    if (start_pulse_axi) begin
                        AWADDR <= base_address_reg;
                        beats_remaining <= axi_xfer_beats;
                        busy_r <= 1; done_r <= 0; state <= ST_WAIT;
                    end
                end
                ST_WAIT: begin
                    if (beats_remaining == 0) state <= ST_DONE;
                    else begin
                        // AWLEN Hesaplama
                        if (beats_remaining > {24'd0, burst_len_reg} + 1) current_awlen <= burst_len_reg;
                        else                                            current_awlen <= beats_remaining[7:0] - 8'd1;
                        
                        // FIFO'da yeterli veri birikince bas
                        if (fifo_count >= ({23'd0, current_awlen} + 1)) begin
                            AWVALID <= 1; state <= ST_AW;
                        end
                    end
                end
                ST_AW: if (AWREADY) begin AWVALID <= 0; WVALID <= 1; beat_cnt <= 0; 
                        WLAST <= (current_awlen == 0); state <= ST_W; end
                ST_W: if (WREADY) begin
                        if (beat_cnt == current_awlen) begin WVALID <= 0; WLAST <= 0; BREADY <= 1; state <= ST_B; end
                        else begin beat_cnt <= beat_cnt + 1; WLAST <= (beat_cnt + 1 == current_awlen); end
                end
                ST_B: if (BVALID) begin BREADY <= 0; if (BRESP[1]) bresp_err_r <= 1;
                        beats_remaining <= beats_remaining - (current_awlen + 1);
                        AWADDR <= AWADDR + ((current_awlen + 1) * 8); state <= ST_WAIT; end
                ST_DONE: begin busy_r <= 0; done_r <= 1; interrupt_r <= 1'b1; state <= ST_IDLE; end
            endcase
        end
    end

    // APB Okuma
    always @(*) begin
        case (PADDR[7:0])
            8'h04: PRDATA = {29'd0, bresp_err_r, done_r, busy_r};
            8'h08: PRDATA = base_address_reg;
            8'h0C: PRDATA = xfer_beats_reg; // Bu sizin statik hedefiniz
            8'h10: PRDATA = {24'd0, burst_len_reg};
            8'h14: PRDATA = stream_in_cnt;  // YENİ: FIFO'ya giren GERÇEK piksel sayısı
            8'h18: PRDATA = {29'd0, state}; // YENİ: State Machine durumu (Kilitlendiyse nerede?)
            default: PRDATA = 32'd0;
        endcase
    end
endmodule
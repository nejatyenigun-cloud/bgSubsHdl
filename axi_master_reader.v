`timescale 1ns / 1ps

module axi_master_reader_fixed_ratio (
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

    // AXI4 Master Okuma Kanalı (Pure Names)
    output reg  [31:0]                     ARADDR,
    output wire [7:0]                      ARLEN,
    output wire [2:0]                      ARSIZE,
    output wire [1:0]                      ARBURST,
    output reg                             ARVALID,
    input  wire                            ARREADY,
    input  wire [63:0]                     RDATA,
    input  wire [1:0]                      RRESP,
    input  wire                            RLAST,
    input  wire                            RVALID,
    output wire                            RREADY,

    // AXI-Stream Master Çıkışı (Pure Names)
    output wire [15:0]                     TDATA,
    output wire                            TVALID,
    output wire                            TLAST,
    input  wire                            TREADY,

    // Durum Sinyalleri ve Kesme (Interrupt)
    output wire                            busy,
    output wire                            done,
    output wire                            interrupt  // YENİ: Edge-Sensitive Pulse Interrupt
);

    localparam AXI_DATA_WIDTH    = 64;
    localparam STREAM_DATA_WIDTH = 16;
    localparam FIFO_DEPTH        = 512;
    localparam FIFO_ADDR_WIDTH   = 9;

    localparam ST_IDLE       = 3'd0;
    localparam ST_WAIT_SPACE = 3'd1;
    localparam ST_AR         = 3'd2;
    localparam ST_R          = 3'd3;
    localparam ST_DONE       = 3'd4;

    reg [2:0]  state;
    reg        ctrl_clear_status, start_toggle_pclk;
    reg [31:0] base_address_reg, xfer_beats_reg;
    reg [7:0]  burst_len_reg;
    reg        busy_r, done_r, rresp_err_r;
    reg [7:0]  beat_cnt, current_arlen;
    reg [31:0] beats_remaining;
    
    reg        interrupt_r; // YENİ: Pulse register'ı

    assign PREADY    = 1'b1;
    assign PSLVERR   = 1'b0;
    assign busy      = busy_r;
    assign done      = done_r;
    assign interrupt = interrupt_r; 

    // APB Lojiği
    always @(posedge PCLK or negedge PRESETN) begin
        if (!PRESETN) begin
            ctrl_clear_status <= 0; base_address_reg <= 0;
            xfer_beats_reg <= 32'd100; burst_len_reg <= 8'd15; start_toggle_pclk <= 0;
        end else if (PSEL && PENABLE && PWRITE) begin
            case (PADDR[7:0])
                8'h00: begin ctrl_clear_status <= PWDATA[1]; if (PWDATA[0]) start_toggle_pclk <= ~start_toggle_pclk; end
                8'h08: base_address_reg <= PWDATA;
                8'h0C: xfer_beats_reg   <= PWDATA;
                8'h10: burst_len_reg    <= PWDATA[7:0];
            endcase
        end
    end

    reg [2:0] start_sync; always @(posedge ACLK) start_sync <= {start_sync[1:0], start_toggle_pclk};
    wire start_pulse_axi = start_sync[2] ^ start_sync[1];
    reg [1:0] clr_sync; always @(posedge ACLK) clr_sync <= {clr_sync[0], ctrl_clear_status};
    wire clear_status_axi = clr_sync[1];

    // ====================================================================
    // FWFT FIFO MİMARİSİ
    // ====================================================================
    reg [AXI_DATA_WIDTH-1:0] fifo_ram [0:FIFO_DEPTH-1];
    reg [FIFO_ADDR_WIDTH:0]  wr_ptr, rd_ptr;
    
    wire [FIFO_ADDR_WIDTH:0] fifo_space = FIFO_DEPTH - (wr_ptr - rd_ptr);
    wire fifo_full = (wr_ptr[FIFO_ADDR_WIDTH] != rd_ptr[FIFO_ADDR_WIDTH]) && 
                     (wr_ptr[FIFO_ADDR_WIDTH-1:0] == rd_ptr[FIFO_ADDR_WIDTH-1:0]);
    wire ram_empty = (wr_ptr == rd_ptr);

    assign RREADY = (state == ST_R) && ~fifo_full;
    
    always @(posedge ACLK) begin
        if ((state == ST_R) && RVALID && RREADY) begin
            fifo_ram[wr_ptr[FIFO_ADDR_WIDTH-1:0]] <= RDATA;
            wr_ptr <= wr_ptr + 1;
        end else if (start_pulse_axi || state == ST_IDLE) begin
            wr_ptr <= 0;
        end
    end

    reg [63:0] middle_data; reg middle_valid;
    reg [63:0] out_data;    reg out_valid;
    reg [1:0]  rd_ptr_sub;
    
    wire pop_gearbox = (TVALID && TREADY && (rd_ptr_sub == 2'd3));
    wire will_update_out = middle_valid && (!out_valid || pop_gearbox);
    wire fetch_en = !ram_empty && (!middle_valid || will_update_out);

    always @(posedge ACLK) begin
        if (fetch_en) middle_data <= fifo_ram[rd_ptr[FIFO_ADDR_WIDTH-1:0]];
    end

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            rd_ptr <= 0; middle_valid <= 0; out_valid <= 0;
        end else if (start_pulse_axi || state == ST_IDLE) begin
            rd_ptr <= 0; middle_valid <= 0; out_valid <= 0;
        end else begin
            if (fetch_en) begin
                rd_ptr <= rd_ptr + 1; middle_valid <= 1;
            end else if (will_update_out) middle_valid <= 0;

            if (will_update_out) begin
                out_data <= middle_data; out_valid <= 1;
            end else if (pop_gearbox) out_valid <= 0;
        end
    end

    // STREAM ÇIKIŞI (GEARBOX)
    assign TVALID = out_valid;
    reg [15:0] mux_data;
    always @(*) begin
        case(rd_ptr_sub)
            2'd0: mux_data = out_data[15:0];
            2'd1: mux_data = out_data[31:16];
            2'd2: mux_data = out_data[47:32];
            2'd3: mux_data = out_data[63:48];
        endcase
    end
    assign TDATA = mux_data;

    reg [31:0] stream_out_cnt;
    assign TLAST = (TVALID && (stream_out_cnt == xfer_beats_reg - 1));

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            rd_ptr_sub <= 0; stream_out_cnt <= 0;
        end else if (start_pulse_axi || state == ST_IDLE) begin
            rd_ptr_sub <= 0; stream_out_cnt <= 0;
        end else begin
            if (TVALID && TREADY) begin
                rd_ptr_sub <= rd_ptr_sub + 1;
                if (stream_out_cnt < xfer_beats_reg) stream_out_cnt <= stream_out_cnt + 1;
            end
        end
    end

    // ====================================================================
    // AXI MASTER OKUMA STATE MACHINE
    // ====================================================================
    wire [31:0] axi_xfer_beats = xfer_beats_reg >> 2;
    assign ARSIZE  = 3'b011; 
    assign ARLEN   = current_arlen;
    assign ARBURST = 2'b01;

    wire [31:0] next_burst_full = {24'd0, burst_len_reg} + 32'd1;
    wire [31:0] dynamic_beats_done = {24'd0, beat_cnt} + 32'd1;
    wire [31:0] dynamic_beats_left = (beats_remaining > dynamic_beats_done) ? (beats_remaining - dynamic_beats_done) : 32'd0;

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            state <= ST_IDLE; ARADDR <= 0; ARVALID <= 0;
            beat_cnt <= 0; beats_remaining <= 0; current_arlen <= 0;
            busy_r <= 0; done_r <= 0; rresp_err_r <= 0;
            interrupt_r <= 0; // Reset
        end else begin
            if (clear_status_axi) begin done_r <= 0; rresp_err_r <= 0; end
            
            interrupt_r <= 1'b0; // Varsayılan olarak 0 (Pulse davranışı için)

            case (state)
                ST_IDLE: begin
                    busy_r <= 0; ARVALID <= 0;
                    if (start_pulse_axi) begin
                        ARADDR <= base_address_reg;
                        beats_remaining <= axi_xfer_beats;
                        if (axi_xfer_beats > next_burst_full) current_arlen <= burst_len_reg;
                        else if (axi_xfer_beats > 0)          current_arlen <= axi_xfer_beats[7:0] - 8'd1;
                        else                                  current_arlen <= 0;
                        busy_r <= 1; done_r <= 0; beat_cnt <= 0; state <= ST_WAIT_SPACE;
                    end
                end
                ST_WAIT_SPACE: if (fifo_space >= ({23'd0, current_arlen} + 10'd1)) begin ARVALID <= 1; state <= ST_AR; end
                ST_AR: if (ARVALID && ARREADY) begin ARVALID <= 0; beat_cnt <= 0; state <= ST_R; end
                ST_R: if (RVALID && RREADY) begin
                        if (RRESP[1]) rresp_err_r <= 1;
                        
                        if (RLAST || (beat_cnt == current_arlen)) begin
                            beats_remaining <= dynamic_beats_left;
                            ARADDR <= ARADDR + (dynamic_beats_done * 8); 
                            
                            if (beats_remaining <= dynamic_beats_done) begin
                                state <= ST_DONE;
                            end else begin
                                if (dynamic_beats_left > next_burst_full) current_arlen <= burst_len_reg;
                                else                                      current_arlen <= dynamic_beats_left[7:0] - 8'd1;
                                state <= ST_WAIT_SPACE;
                            end
                        end else begin
                            beat_cnt <= beat_cnt + 1;
                        end
                end
                ST_DONE: if (stream_out_cnt == xfer_beats_reg) begin 
                    busy_r <= 0; 
                    done_r <= 1; // Yazılım poll etmek isterse hala High kalır.
                    interrupt_r <= 1'b1; // SADECE 1 CLOCK CYCLE HIGH OLACAK (Edge-Sensitive Interrupt)
                    state <= ST_IDLE; 
                end
                default: state <= ST_IDLE;
            endcase
        end
    end

    reg [1:0] busy_sync, done_sync, err_sync;
    always @(posedge PCLK) begin
        busy_sync <= {busy_sync[0], busy_r}; done_sync <= {done_sync[0], done_r}; err_sync <= {err_sync[0], rresp_err_r};
    end
    always @(*) begin
        case (PADDR[7:0])
            8'h04: PRDATA = {29'd0, err_sync[1], done_sync[1], busy_sync[1]};
            8'h08: PRDATA = base_address_reg;
            8'h0C: PRDATA = xfer_beats_reg; // Bu sizin statik hedefiniz
            8'h10: PRDATA = {24'd0, burst_len_reg};
            8'h14: PRDATA = stream_out_cnt;  // YENİ: FIFO'ya giren GERÇEK piksel sayısı
            8'h18: PRDATA = {29'd0, state}; // YENİ: State Machine durumu (Kilitlendiyse nerede?)
            default: PRDATA = 32'd0;
        endcase
    end
endmodule
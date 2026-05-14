`timescale 1ns / 1ps

module box_filter_axis #(
    parameter IMG_WIDTH = 2048,
    parameter BOX_SIZE  = 33
)(
    input  wire        clk,
    input  wire        rst_n,

    // GİRİŞ ARAYÜZÜ
    input  wire [15:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    output wire        s_axis_tready,

    // ÇIKIŞ ARAYÜZÜ
    output wire [15:0] m_axis_tdata,
    output wire [15:0] m_axis_orig_tdata, // Gecikmiş Orijinal Piksel
    output wire        m_axis_is_real,    // Gerçek Piksel Bayrağı
    output wire        m_axis_tlast,      // Gecikmiş TLAST
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready
);
    localparam [15:0] RECIPROCAL_MULT = 16'd61625;
    localparam [25:0] ROUNDING_VAL    = 26'd33554432;

    wire stall = !m_axis_tready;
    assign s_axis_tready = !stall; 
    
    // =========================================================
    // PIPELINE KONTROLLERİ (Baloncuklara Duyarlı)
    // =========================================================
    wire pipe_en = !stall; 
    wire en_s0 = s_axis_tvalid && pipe_en;

    reg v_d1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) v_d1 <= 0;
        else if (pipe_en) v_d1 <= s_axis_tvalid;
    end

    wire en_s1 = v_d1 && pipe_en;

    reg v_d2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) v_d2 <= 0;
        else if (pipe_en) v_d2 <= v_d1;
    end

    assign m_axis_tvalid = v_d2;

    // =========================================================
    // STAGE 0: YATAY TOPLAM VE GÖLGE SENKRONİZASYONU
    // =========================================================
    wire [15:0] delayed_pixel_h;
    delay_fifo #(.WIDTH(16), .DEPTH(BOX_SIZE)) fifo_h (
        .clk(clk), .rst_n(rst_n), .ce(en_s0), .din(s_axis_tdata), .dout(delayed_pixel_h)
    );

    reg [21:0] sum_h;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sum_h <= 22'd0;
        else if (en_s0) sum_h <= sum_h + s_axis_tdata - delayed_pixel_h;
    end

    // --- GÖLGE SENKRONİZASYONU (Matematiğin Merkezine Gidiş) ---
    // Merkez Matematiksel Gecikmesi = (BOX_SIZE/2)*WIDTH + BOX_SIZE/2
    localparam CENTER_DELAY = (BOX_SIZE / 2) * IMG_WIDTH + (BOX_SIZE / 2);
    
    wire [17:0] sync_din = {1'b1, s_axis_tlast, s_axis_tdata}; // 1'b1 = is_real_input
    wire [17:0] sync_dout_s0;

    // Orijinal veriyi matematiksel verilerle AYNI ANDA (en_s0 ile) kaydır!
    delay_fifo #(.WIDTH(18), .DEPTH(CENTER_DELAY)) fifo_sync (
        .clk(clk), .rst_n(rst_n), .ce(en_s0), 
        .din(sync_din), .dout(sync_dout_s0)
    );

    // =========================================================
    // STAGE 1: DİKEY TOPLAM VE PİPELINE KAYDIRMA
    // =========================================================
    wire [21:0] delayed_sum_h_rows;
    wire [26:0] prev_sum_v_1row;
    reg [26:0] sum_v_reg;

    delay_fifo #(.WIDTH(22), .DEPTH(BOX_SIZE * IMG_WIDTH)) fifo_v_rows (
        .clk(clk), .rst_n(rst_n), .ce(en_s1), .din(sum_h), .dout(delayed_sum_h_rows)
    );

    delay_fifo #(.WIDTH(27), .DEPTH(IMG_WIDTH - 1)) fifo_v_acc (
        .clk(clk), .rst_n(rst_n), .ce(en_s1), .din(sum_v_reg), .dout(prev_sum_v_1row)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sum_v_reg <= 27'd0;
        else if (en_s1) sum_v_reg <= prev_sum_v_1row + sum_h - delayed_sum_h_rows;
    end

    // Senkronizasyon Verisini Stage 1 ile aynı anda kaydet!
    reg [17:0] sync_reg_s1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sync_reg_s1 <= 18'd0;
        else if (en_s1) sync_reg_s1 <= sync_dout_s0;
    end

    // =========================================================
    // STAGE 2: ÇIKIŞ
    // =========================================================
    wire [42:0] product = sum_v_reg * RECIPROCAL_MULT;
    wire [42:0] rounded = product + ROUNDING_VAL;
    assign m_axis_tdata = rounded[41:26];

    // Senkronizasyon çıkışları
    assign m_axis_is_real    = sync_reg_s1[17];
    assign m_axis_tlast      = sync_reg_s1[16];
    assign m_axis_orig_tdata = sync_reg_s1[15:0];

endmodule
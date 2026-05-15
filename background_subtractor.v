`timescale 1ns / 1ps

module background_subtractor #(
    parameter IMG_WIDTH = 2048,
    parameter BOX_SIZE  = 33,
    parameter SHIFT     = 10
)(
    input  wire        clk,
    input  wire        rst_n,

    // ... (APB Portları aynı kalacak) ...
    input  wire        PCLK,
    input  wire        PRESETn,
    input  wire [31:0] PADDR,
    input  wire        PSEL,
    input  wire        PENABLE,
    input  wire        PWRITE,
    input  wire [31:0] PWDATA,
    output wire [31:0] PRDATA,
    output wire        PREADY,
    output wire        PSLVERR,

    input  wire [15:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    output wire        s_axis_tready,

    output wire [15:0] m_axis_video_tdata,
    output wire        m_axis_video_tvalid,
    output wire        m_axis_video_tlast,
    input  wire        m_axis_video_tready,

    output wire [31:0] m_axis_coords_tdata, 
    output wire        m_axis_coords_tvalid,
    output wire        m_axis_coords_tlast,
    input  wire        m_axis_coords_tready
);

// =========================================================
    // AŞAMA 3: OTOMATİK SÜPÜRMELİ (AUTO-FLUSH) BAYRAK TESTİ
    // =========================================================
    localparam LATENCY = 32784;
    localparam FRAME_SIZE = 2048 * 2048; // 4.194.304

    // Gelen Pikselleri Sayarak "Süpürme Çöplerini" Tespit Etme
    reg [23:0] pixel_counter;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pixel_counter <= 24'd0;
        end else if (s_axis_tvalid && s_axis_tready) begin
            // Reader transferi bitirdiğinde TLAST yollar, sayacı sıfırlarız!
            if (s_axis_tlast) begin 
                pixel_counter <= 24'd0;
            end else begin
                pixel_counter <= pixel_counter + 24'd1;
            end
        end
    end

    // KİLİT NOKTA: İlk 4.194.304 piksel GERÇEKTİR. Sonrasındaki flush pikselleri ÇÖPTÜR (0).
    wire is_real_input = (pixel_counter < FRAME_SIZE);

    // 17 bit: is_real_input + 16 bit data
    wire [16:0] sync_din = {is_real_input, s_axis_tdata}; 
    wire [16:0] sync_dout;

    wire m_axis_is_real = sync_dout[16];

    // ÇÖP ÖĞÜTÜCÜ MANTIĞI
    // Çıkan veri çöp ise (is_real=0), Writer'ı bekleme, hızla yut (1'b1)!
    wire stage2_ready = m_axis_is_real ? m_axis_video_tready : 1'b1;
    
    wire ce = s_axis_tvalid && stage2_ready;
    assign s_axis_tready = stage2_ready;

    delay_fifo #(.WIDTH(17), .DEPTH(LATENCY)) test_gecikmesi_ve_bayrak (
        .clk(clk), .rst_n(rst_n), .ce(ce),
        .din(sync_din), .dout(sync_dout)
    );

    // ÇIKIŞ ATAMALARI
    assign m_axis_video_tdata  = sync_dout[15:0];
    assign m_axis_video_tlast  = s_axis_tlast; 
    
    assign m_axis_video_tvalid = s_axis_tvalid && m_axis_is_real;
    
endmodule
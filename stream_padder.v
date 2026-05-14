`timescale 1ns / 1ps

module stream_padder #(
    parameter IMG_WIDTH = 2048,  // Orijinal Görüntü Genişliği/Yüksekliği
    parameter PAD       = 32     // Her yönden eklenecek dolgu miktarı
)(
    input  wire        clk,
    input  wire        rst_n,

    // AXI-Stream Slave (Giriş: Orijinal 2048x2048)
    input  wire [15:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    output wire        s_axis_tready,

    // AXI-Stream Master (Çıkış: Genişletilmiş 2112x2112)
    output wire [15:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    output wire        m_axis_tlast,
    input  wire        m_axis_tready
);

    localparam OUT_WIDTH = IMG_WIDTH + (2 * PAD); // 2112

    // =========================================================
    // KONTROL SAYAÇLARI VE DURUM BELİRLEYİCİLER
    // =========================================================
    reg [$clog2(OUT_WIDTH)-1:0] col_cnt; // 0 to 2111
    reg [$clog2(OUT_WIDTH)-1:0] row_cnt; // 0 to 2111

    // Satırın neresindeyiz? (Top Pad, Center, Bottom Pad)
    wire is_top_pad    = (row_cnt < PAD);
    wire is_bottom_pad = (row_cnt >= PAD + IMG_WIDTH);
    
    // BRAM'den mi okuyacağız, yoksa girişten (Kamera/Reader) mi?
    // Row 0'ı okuyup kaydederiz, Row 1..31'i BRAM'den kopyalarız.
    // Row 2079'u okuyup kaydederiz, Row 2080..2111'i BRAM'den kopyalarız.
    wire is_bram_replay = (row_cnt > 0 && row_cnt <= PAD) || (row_cnt >= PAD + IMG_WIDTH);
    wire is_input_phase = !is_bram_replay;
    wire save_to_bram   = (row_cnt == 0) || (row_cnt == PAD + IMG_WIDTH - 1);

    // =========================================================
    // KENAR (EDGE) PİKSELİ KİLİTLEME
    // =========================================================
    reg [15:0] edge_pixel;
    wire fire = m_axis_tvalid && m_axis_tready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            edge_pixel <= 16'd0;
        end else if (fire && is_input_phase) begin
            // İlk pikseli kilitleriz (Sol Dolgu için)
            if (col_cnt == 0) 
                edge_pixel <= s_axis_tdata;
            // Son pikseli kilitleriz (Sağ Dolgu için) -> 32 + 2048 - 1 = 2079
            else if (col_cnt == PAD + IMG_WIDTH - 1) 
                edge_pixel <= s_axis_tdata;
        end
    end

    // =========================================================
    // AKIŞ VE KOPYALAMA (PADDING) KONTROLÜ
    // =========================================================
    // Hangi sütunlarda yeni piksel okumalıyız?
    // - col_cnt == 0'da ilk pikseli okuruz.
    // - col_cnt == 1..32 arasında okumayız (edge_pixel basarız).
    // - col_cnt == 33..2079 arasında okuruz.
    // - col_cnt == 2080..2111 arasında okumayız.
    wire need_s_axis = is_input_phase && (col_cnt == 0 || (col_cnt > PAD && col_cnt < PAD + IMG_WIDTH));

    // Çıkış Verisi: BRAM'den mi, Girişten mi, Kilitli Pikselden mi?
    wire [15:0] current_input_data = need_s_axis ? s_axis_tdata : edge_pixel;

    // Dağıtık (Distributed) RAM: 0-Cycle gecikme ile çalışır. Sensör backpressure için harikadır.
    (* ram_style = "distributed" *) reg [15:0] line_buf [0:OUT_WIDTH-1];

    assign m_axis_tdata  = is_bram_replay ? line_buf[col_cnt] : current_input_data;
    
    // Geçerlilik Sinyali
    assign m_axis_tvalid = is_bram_replay ? 1'b1 :
                           need_s_axis    ? s_axis_tvalid : 1'b1;

    // Reader/Kamera'yı Sadece İhtiyacımız Olduğunda İlerlet
    assign s_axis_tready = need_s_axis ? m_axis_tready : 1'b0;

    // YENİ TLAST: Sadece genişletilmiş çerçevenin EN SON pikselinde üretilir
    assign m_axis_tlast  = (row_cnt == OUT_WIDTH - 1) && (col_cnt == OUT_WIDTH - 1);

    // =========================================================
    // SAYAÇLAR VE BRAM YAZMA İŞLEMİ
    // =========================================================
    always @(posedge clk) begin
        if (fire && is_input_phase && save_to_bram) begin
            line_buf[col_cnt] <= m_axis_tdata;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            col_cnt <= 0;
            row_cnt <= 0;
        end else if (fire) begin
            if (col_cnt == OUT_WIDTH - 1) begin
                col_cnt <= 0;
                if (row_cnt == OUT_WIDTH - 1) row_cnt <= 0;
                else row_cnt <= row_cnt + 1;
            end else begin
                col_cnt <= col_cnt + 1;
            end
        end
    end

endmodule
`timescale 1ns / 1ps

module stream_cropper #(
    parameter IN_WIDTH  = 2112, // Filtreden çıkan şişirilmiş boyut
    parameter OUT_WIDTH = 2048, // İstenen gerçek boyut
    parameter PAD       = 32    // Kesilecek kenar payı
)(
    input  wire        clk,
    input  wire        rst_n,

    // AXI-Stream Slave (Filtreden Gelen: 2112x2112)
    input  wire [15:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    input  wire        s_axis_tlast,
    output wire        s_axis_tready,

    // AXI-Stream Master (DDR'a/Writer'a Giden: 2048x2048)
    output wire [15:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    output wire        m_axis_tlast,
    input  wire        m_axis_tready
);

    // =========================================================
    // X VE Y SAYAÇLARI
    // =========================================================
    reg [$clog2(IN_WIDTH)-1:0] x_cnt; // 0 to 2111
    reg [$clog2(IN_WIDTH)-1:0] y_cnt; // 0 to 2111

    wire fire = s_axis_tvalid && s_axis_tready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x_cnt <= 0;
            y_cnt <= 0;
        end else if (fire) begin
            if (x_cnt == IN_WIDTH - 1) begin
                x_cnt <= 0;
                // Sensörden TLAST gelirse Y'yi güvenle sıfırla (Senkronizasyon kaybını önler)
                if (s_axis_tlast) y_cnt <= 0; 
                else              y_cnt <= y_cnt + 1;
            end else begin
                x_cnt <= x_cnt + 1;
            end
        end
    end

    // =========================================================
    // KIRPMA VE MASKELEME MANTIKLARI
    // =========================================================
    // Geçerli (Altın) Alan: 32 ile 2079 arası
    wire in_valid_zone = (x_cnt >= PAD) && (x_cnt < PAD + OUT_WIDTH) &&
                         (y_cnt >= PAD) && (y_cnt < PAD + OUT_WIDTH);

    // Veriyi doğrudan bağla (Sadece valid sinyali ile maskeleyeceğiz)
    assign m_axis_tdata = s_axis_tdata;

    // Sadece geçerli alandaysak TVALID'i dışarı aktar
    assign m_axis_tvalid = s_axis_tvalid && in_valid_zone;

    // TLAST ÜRETİMİ: Orijinal TLAST çöpe gideceği için, geçerli alanın (2048x2048)
    // tam son pikseline (X=2079, Y=2079) kendi yeni TLAST bayrağımızı takıyoruz!
    assign m_axis_tlast = (x_cnt == PAD + OUT_WIDTH - 1) && (y_cnt == PAD + OUT_WIDTH - 1);

    // AKILLI TREADY (BACKPRESSURE YÖNETİMİ):
    // Eğer çöpe atacağımız bir alandaysak, alıcının TREADY'sini beklemeye gerek yok!
    // Gelen çöpü anında yutmak için TREADY'yi zorla "1" (High) yap.
    assign s_axis_tready = in_valid_zone ? m_axis_tready : 1'b1;

endmodule
`timescale 1ns / 1ps

// =========================================================================
// MODÜL: AXI-STREAM PIXEL CORRECTOR (Flat-Field & Dark Subtraction)
// FORMÜL: Y = (X - B) * A
// -------------------------------------------------------------------------
// X (Ham_Piksel): AXISS_X üzerinden gelen 12/16-bit piksel[cite: 354].
// B (Active_Dark): AXISS_B üzerinden gelen Dinamik Karanlık Akım DN'i.
// A (Gain - g(x,y)): AXISS_A üzerinden gelen Q4.12 Çarpan.
// Y (Temiz_Piksel): Çıkışa basılan 12-bit (0-4095 kilitli) temiz veri[cite: 356, 357].
// -------------------------------------------------------------------------
// APB REGISTER:
//   0x00  CTRL  [0]=ENABLE (Stream akışına izin verir)
// =========================================================================

module axis_pixel_corrector_q4_12 (
    // =======================================================
    // APB SLAVE ARAYÜZÜ (Control Plane)
    // =======================================================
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

    // =======================================================
    // AXI-STREAM ARAYÜZLERİ (Data Plane)
    // =======================================================
    input  wire                            ACLK,
    input  wire                            ARESETN,

    // Giriş 1: X (Ham Piksel)
    input  wire [15:0]                     AXISS_X_TDATA,
    input  wire                            AXISS_X_TVALID,
    input  wire                            AXISS_X_TLAST,
    output wire                            AXISS_X_TREADY,

    // Giriş 2: A (Kazanç Çarpanı / g(x,y) - Q4.12 Format)
    input  wire [15:0]                     AXISS_A_TDATA,
    input  wire                            AXISS_A_TVALID,
    input  wire                            AXISS_A_TLAST,
    output wire                            AXISS_A_TREADY,

    // Giriş 3: B (Active Dark / Karanlık Akım - Tam Sayı DN)
    input  wire [15:0]                     AXISS_B_TDATA,
    input  wire                            AXISS_B_TVALID,
    input  wire                            AXISS_B_TLAST,
    output wire                            AXISS_B_TREADY,

    // Çıkış: Y (Temizlenmiş Piksel)
    output reg  [15:0]                     AXISM_Y_TDATA,
    output reg                             AXISM_Y_TVALID,
    output reg                             AXISM_Y_TLAST,
    input  wire                            AXISM_Y_TREADY
);

    assign PREADY  = 1'b1;
    assign PSLVERR = 1'b0;

    // -------------------------------------------------------
    // 1. APB KONTROL REGISTERI
    // -------------------------------------------------------
    reg enable_reg_pclk;

    always @(posedge PCLK or negedge PRESETN) begin
        if (!PRESETN) begin
            enable_reg_pclk <= 1'b0;
        end else if (PSEL && PENABLE && PWRITE) begin
            if (PADDR[7:0] == 8'h00) enable_reg_pclk <= PWDATA[0];
        end
    end

    always @(*) begin
        if (PADDR[7:0] == 8'h00) PRDATA = {31'd0, enable_reg_pclk};
        else                     PRDATA = 32'd0;
    end

    // CDC: ENABLE bitini ACLK domainine aktar
    reg enable_sync1, enable_sync2;
    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            enable_sync1 <= 1'b0;
            enable_sync2 <= 1'b0;
        end else begin
            enable_sync1 <= enable_reg_pclk;
            enable_sync2 <= enable_sync1;
        end
    end

    // -------------------------------------------------------
    // 2. AXI-STREAM JOIN (SENKRONİZASYON)
    // -------------------------------------------------------
    // 3 portun da verisi aynı anda hazır olmalı
    wire valid_all = AXISS_X_TVALID & AXISS_A_TVALID & AXISS_B_TVALID;
    
    wire ready_all = AXISM_Y_TREADY || !AXISM_Y_TVALID;
    wire fire      = valid_all && ready_all && enable_sync2;

    assign AXISS_X_TREADY = fire;
    assign AXISS_A_TREADY = fire;
    assign AXISS_B_TREADY = fire;

    // -------------------------------------------------------
    // 3. DSP HESAPLAMA: Temiz_Piksel = (Ham_Piksel - Active_Dark) * g(x,y)
    // -------------------------------------------------------
    // Ham piksel (Unsigned) ve Active Dark verilerini 17-bit Signed'a genişlet (Taşmayı önlemek için)
    wire signed [16:0] signed_X = {1'b0, AXISS_X_TDATA};
    wire signed [16:0] signed_B = $signed({AXISS_B_TDATA[15], AXISS_B_TDATA});
    
    // Adım 1: Offset Çıkarımı (17-Bit Signed Sonuç)
    wire signed [16:0] diff = signed_X - signed_B;

    // Adım 2: Çarpma İşlemi (17-bit * 16-bit Q4.12 = 33-bit Sonuç)
    wire signed [15:0] A = $signed(AXISS_A_TDATA);
    wire signed [32:0] mult_res = diff * A;
    
    // Adım 3: Sağa Kaydır (>>>) -> Q.12 noktasını atarak tam sayıya dön
    wire signed [32:0] shifted_mult = mult_res >>> 12;

    // Adım 4: 12-Bit Unsigned Kırpma (Saturation) 
    reg [15:0] final_y;
    always @(*) begin
        if (shifted_mult < 0)
            final_y = 16'd0;             // Alt sınır kilitlenmesi 
        else if (shifted_mult > 33'sd4095)
            final_y = 16'd4095;          // Üst sınır kilitlenmesi 
        else
            final_y = shifted_mult[15:0]; // Güvenli aralık 
    end

    // -------------------------------------------------------
    // 4. AXI-STREAM ÇIKIŞ (PIPELINE REGISTER)
    // -------------------------------------------------------
    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            AXISM_Y_TVALID <= 1'b0;
            AXISM_Y_TDATA  <= 16'd0;
            AXISM_Y_TLAST  <= 1'b0;
        end else begin
            if (ready_all) begin
                AXISM_Y_TVALID <= (valid_all && enable_sync2);
                
                if (valid_all && enable_sync2) begin
                    AXISM_Y_TDATA <= final_y;
                    // Sadece Piksel (X) hattından gelen TLAST sinyalini referans alıyoruz
                    AXISM_Y_TLAST <= AXISS_X_TLAST; 
                end
            end
        end
    end

endmodule
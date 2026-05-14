`timescale 1ns / 1ps

module noise_threshold_lut_apb #(
    parameter DATA_WIDTH = 16, // LUT verisi 16-bit
    parameter ADDR_WIDTH = 16  // Piksel ortalaması 16-bit (65536 kayıt)
)(
    // =========================================================
    // PORT A: AMBA APB SLAVE ARAYÜZÜ (İşlemci Portu)
    // =========================================================
    input  wire                   PCLK,      // APB Saat Vuruşu
    input  wire                   PRESETn,   // APB Reset (Aktif Düşük)
    input  wire [31:0]            PADDR,     // APB Adres Yolu
    input  wire                   PSEL,      // APB Slave Seçim
    input  wire                   PENABLE,   // APB Aktifleştirme
    input  wire                   PWRITE,    // 1: Yazma, 0: Okuma
    input  wire [31:0]            PWDATA,    // APB Yazılacak Veri
    output wire [31:0]            PRDATA,    // APB Okunan Veri
    output wire                   PREADY,    // APB Hazır
    output wire                   PSLVERR,   // APB Hata

    // =========================================================
    // PORT B: PİKSEL BORU HATTI ARAYÜZÜ (Donanım Portu)
    // =========================================================
    input  wire                   clk_pixel,    // Görüntü işleme saati
    input  wire [ADDR_WIDTH-1:0]  addr_pixel,   // 32x32 Yerel Ortalama (RAM Adresi)
    input  wire                   valid_in,     // Piksel verisi geçerli mi?
    output reg  [DATA_WIDTH-1:0]  data_out,     // Çıkan Eşik Değeri
    output reg                    valid_out     // Çıkış geçerli mi?
);

    // Çift Portlu BRAM Tanımlaması (65536 x 16-bit)
    (* rom_style = "block" *) 
    reg [DATA_WIDTH-1:0] dual_port_ram [0:(1<<ADDR_WIDTH)-1];

    // =========================================================
    // PORT A: APB KONTROL MANTIĞI
    // =========================================================
    // APB'de işlem PSEL ve PENABLE aynı anda yüksekken gerçekleşir.
    wire apb_write_en = PSEL & PENABLE & PWRITE;
    wire apb_read_en  = PSEL & PENABLE & ~PWRITE;
    
    // RAM Adres Dönüşümü: 
    // PADDR byte-adresidir (0, 4, 8, 12...). Bizim RAM'imiz kelime (word) tabanlıdır.
    // Bu yüzden son iki biti (0 ve 1) atıp, [17:2] arasını alıyoruz.
    wire [ADDR_WIDTH-1:0] ram_index = PADDR[ADDR_WIDTH+1 : 2];
    
    reg [DATA_WIDTH-1:0] apb_read_data;

    always @(posedge PCLK) begin
        if (apb_write_en) begin
            // İşlemci 32-bit yollar, biz alt 16-bit'i (PWDATA[15:0]) RAM'e yazarız.
            dual_port_ram[ram_index] <= PWDATA[DATA_WIDTH-1:0];
        end
        
        if (apb_read_en) begin
            // İşlemci okumak isterse veriyi BRAM'den al
            apb_read_data <= dual_port_ram[ram_index];
        end
    end

    // APB Sinyal Atamaları (Sıfır Bekleme Durumu)
    assign PREADY  = 1'b1;
    assign PSLVERR = 1'b0;
    assign PRDATA  = { {(32-DATA_WIDTH){1'b0}}, apb_read_data }; // 16-biti 32-bite tamamla

    // =========================================================
    // PORT B: PİKSEL BORU HATTI KONTROL MANTIĞI
    // =========================================================
    always @(posedge clk_pixel) begin
        if (valid_in) begin
            data_out <= dual_port_ram[addr_pixel];
        end else begin
            data_out <= {DATA_WIDTH{1'b0}}; 
        end
        valid_out <= valid_in;
    end

endmodule
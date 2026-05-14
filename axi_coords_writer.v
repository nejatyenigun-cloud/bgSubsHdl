`timescale 1ns / 1ps

module axi_coords_writer (
    // =========================================================
    // APB Slave Arayüzü (Konfigürasyon ve Durum Okuma)
    // =========================================================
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

    // =========================================================
    // Ortak Saat ve Reset (AXI ve Stream İçin)
    // =========================================================
    input  wire                            ACLK,
    input  wire                            ARESETN,

    // =========================================================
    // AXI-Stream Slave Girişi (32-Bit Koordinatlar)
    // =========================================================
    input  wire [31:0]                     TDATA,
    input  wire                            TVALID,
    input  wire                            TLAST,  
    output wire                            TREADY, 

    // =========================================================
    // AXI4 Master Yazma Kanalı (64-Bit DDR)
    // =========================================================
    output reg  [31:0]                     AWADDR,
    output reg  [7:0]                      AWLEN,
    output wire [2:0]                      AWSIZE,
    output wire [1:0]                      AWBURST,
    output reg                             AWVALID,
    input  wire                            AWREADY,
    
    output wire [63:0]                     WDATA,
    output wire [7:0]                      WSTRB,
    output wire                            WLAST,
    output wire                            WVALID,
    input  wire                            WREADY,
    
    input  wire [1:0]                      BRESP,
    input  wire                            BVALID,
    output reg                             BREADY,

    // =========================================================
    // Durum Sinyalleri ve Kesme
    // =========================================================
    output wire                            busy,
    output wire                            done,
    output reg                             interrupt
);

    localparam FIFO_DEPTH      = 512;
    localparam FIFO_ADDR_WIDTH = 9;

    localparam ST_IDLE = 3'd0, ST_WAIT = 3'd1, ST_AW = 3'd2, ST_W = 3'd3, ST_B = 3'd4, ST_DONE = 3'd5;

    reg [2:0]  state;
    reg [7:0]  beat_cnt;
    reg        busy_r, done_r, bresp_err_r;
    
    // APB Yazmaçları
    reg        ctrl_clear_status, start_toggle_pclk;
    reg [31:0] base_address_reg;
    reg [7:0]  burst_len_reg;
    
    // YENİ: Donanımsal Yıldız Sayacı (İşlemci Burayı Okuyacak)
    reg [31:0] star_count_reg; 

    assign PREADY  = 1'b1;
    assign PSLVERR = 1'b0;
    assign busy    = busy_r;
    assign done    = done_r;

    // =========================================================
    // APB KONTROL VE EŞZAMANLAMA (SYNCHRONIZATION)
    // =========================================================
    always @(posedge PCLK or negedge PRESETN) begin
        if (!PRESETN) begin
            ctrl_clear_status <= 0;
            base_address_reg <= 0;
            burst_len_reg <= 8'd15; // AXI-4 varsayılan 16 beat burst
            start_toggle_pclk <= 0;
        end else if (PSEL && PENABLE && PWRITE) begin
            case (PADDR[7:0])
                8'h00: begin 
                    ctrl_clear_status <= PWDATA[1];
                    if (PWDATA[0]) start_toggle_pclk <= ~start_toggle_pclk; 
                end
                8'h08: base_address_reg <= PWDATA;
                8'h10: burst_len_reg    <= PWDATA[7:0];
                // 0x0C Read-Only (Star Count) olduğu için yazmaya kapalıdır!
            endcase
        end
    end

    reg [2:0] start_sync;
    always @(posedge ACLK) start_sync <= {start_sync[1:0], start_toggle_pclk};
    wire start_pulse_axi = start_sync[2] ^ start_sync[1];
    
    reg [1:0] clr_sync;
    always @(posedge ACLK) clr_sync <= {clr_sync[0], ctrl_clear_status};
    wire clear_status_axi = clr_sync[1];

    // =========================================================
    // 32-BİT'TEN 64-BİT'E GEARBOX (VİTES KUTUSU) VE FIFO
    // =========================================================
    reg [63:0] fifo_ram [0:FIFO_DEPTH-1];
    reg [FIFO_ADDR_WIDTH:0] wr_ptr, rd_ptr;
    wire [FIFO_ADDR_WIDTH:0] fifo_count = wr_ptr - rd_ptr;
    wire fifo_full = (fifo_count == FIFO_DEPTH);

    reg [31:0] pack_reg;
    reg        pack_half;  // Kutunun yarısı dolu mu?
    reg        eof_pushed; // Çerçeve sonu FIFO'ya atıldı mı?

    // FIFO'da yer varsa ve daha çerçeve bitmediyse veri alabiliriz
    assign TREADY = !fifo_full && !eof_pushed && (state != ST_IDLE) && (state != ST_DONE);

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            wr_ptr <= 0;
            pack_half <= 0;
            eof_pushed <= 0;
            star_count_reg <= 0;
        end else if (start_pulse_axi) begin
            wr_ptr <= 0;
            pack_half <= 0;
            eof_pushed <= 0;
            star_count_reg <= 0;
        end else if (TVALID && TREADY) begin
            star_count_reg <= star_count_reg + 1; // İşlemci için sayaç artır

            if (!pack_half) begin
                if (TLAST) begin
                    // KUTU YARIM KALDI VE TLAST GELDİ!
                    // Kalan 32-bit'i sıfırlarla doldur (Padding) ve FIFO'ya zorla it.
                    fifo_ram[wr_ptr[FIFO_ADDR_WIDTH-1:0]] <= {32'h00000000, TDATA};
                    wr_ptr <= wr_ptr + 1;
                    eof_pushed <= 1;
                end else begin
                    // Kutuya ilk 32-bit'i at, bekle
                    pack_reg <= TDATA;
                    pack_half <= 1;
                end
            end else begin
                // KUTU TAMAMLANDI!
                fifo_ram[wr_ptr[FIFO_ADDR_WIDTH-1:0]] <= {TDATA, pack_reg};
                wr_ptr <= wr_ptr + 1;
                pack_half <= 0;
                
                if (TLAST) eof_pushed <= 1; // TLAST bu kelimenin içindeyse işlemi mühürle
            end
        end
    end

    // =========================================================
    // DİNAMİK AXI MASTER YAZMA DURUM MAKİNESİ (Store-and-Forward)
    // =========================================================
    assign AWSIZE  = 3'b011; // 8 Byte (64-bit) transfer
    assign AWBURST = 2'b01;  // INCR mode
    assign WSTRB   = 8'hFF;  // Tüm byte'lar geçerli

    assign WDATA  = fifo_ram[rd_ptr[FIFO_ADDR_WIDTH-1:0]];
    assign WVALID = (state == ST_W);
    assign WLAST  = (state == ST_W) && (beat_cnt == AWLEN);

    always @(posedge ACLK or negedge ARESETN) begin
        if (!ARESETN) begin
            state <= ST_IDLE;
            AWADDR <= 0; AWVALID <= 0; AWLEN <= 0;
            BREADY <= 0; rd_ptr <= 0; beat_cnt <= 0;
            busy_r <= 0; done_r <= 0; bresp_err_r <= 0; interrupt <= 0;
        end else begin
            if (clear_status_axi) begin done_r <= 0; bresp_err_r <= 0; end
            interrupt <= 0; // Pulse

            case (state)
                ST_IDLE: begin
                    busy_r <= 0;
                    if (start_pulse_axi) begin
                        AWADDR <= base_address_reg;
                        busy_r <= 1;
                        done_r <= 0;
                        state  <= ST_WAIT;
                    end
                end
                
                ST_WAIT: begin
                    // ŞART 1: FIFO'da yeterince veri birikti, normal burst yap!
                    if (fifo_count > burst_len_reg) begin
                        AWLEN <= burst_len_reg;
                        AWVALID <= 1;
                        state <= ST_AW;
                    end 
                    // ŞART 2: TLAST Geldi (Çerçeve bitti)! FIFO'nun dibinde ne kaldıysa süpür!
                    else if (eof_pushed && fifo_count > 0) begin
                        AWLEN <= fifo_count - 1; // Tam içindeki miktar kadar AWLEN hesapla!
                        AWVALID <= 1;
                        state <= ST_AW;
                    end 
                    // ŞART 3: TLAST Geldi ve FIFO tertemiz boşaldı. Görev bitti!
                    else if (eof_pushed && fifo_count == 0) begin
                        state <= ST_DONE;
                    end
                end

                ST_AW: begin
                    if (AWVALID && AWREADY) begin 
                        AWVALID <= 0;
                        beat_cnt <= 0; 
                        state <= ST_W;
                    end
                end

                ST_W: begin
                    if (WVALID && WREADY) begin
                        rd_ptr <= rd_ptr + 1; // FIFO'dan oku
                        if (beat_cnt == AWLEN) begin 
                            BREADY <= 1; 
                            state <= ST_B; 
                        end else begin 
                            beat_cnt <= beat_cnt + 1; 
                        end
                    end
                end

                ST_B: begin
                    if (BVALID && BREADY) begin
                        BREADY <= 0;
                        if (BRESP[1]) bresp_err_r <= 1;
                        AWADDR <= AWADDR + ((AWLEN + 1) * 8); // Pointer'ı ilerlet
                        state <= ST_WAIT; // Kalan veri var mı diye geri dön
                    end
                end

                ST_DONE: begin
                    busy_r <= 0;
                    done_r <= 1;
                    interrupt <= 1; // İŞLEMCİYİ UYANDIR!
                    state <= ST_IDLE;
                end
                
                default: state <= ST_IDLE;
            endcase
        end
    end

    // =========================================================
    // APB OKUMA EŞZAMANLAMASI
    // =========================================================
    reg [1:0] busy_sync, done_sync, err_sync;
    reg [31:0] star_count_sync;

    always @(posedge PCLK) begin
        busy_sync <= {busy_sync[0], busy_r}; 
        done_sync <= {done_sync[0], done_r};
        err_sync  <= {err_sync[0], bresp_err_r};
        // Sayaç asenkron olduğu için güvenli okunmalı (İşlem bittikten sonra zaten sabitlenir)
        star_count_sync <= star_count_reg; 
    end

    always @(*) begin
        case (PADDR[7:0])
            8'h04: PRDATA = {29'd0, err_sync[1], done_sync[1], busy_sync[1]};
            8'h08: PRDATA = base_address_reg;
            8'h0C: PRDATA = star_count_sync; 
            8'h10: PRDATA = {24'd0, burst_len_reg};
            8'h14: PRDATA = {29'd0, state}; // YENİ: Coords Writer AXI durumu
            default: PRDATA = 32'd0;
        endcase
    end
endmodule
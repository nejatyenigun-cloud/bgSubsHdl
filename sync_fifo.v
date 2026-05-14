`timescale 1ns / 1ps

// Baloncuklara Karşı Bağışık, Ön Dolgulu (Pre-Filled) Elastik FIFO
module sync_fifo #(
    parameter WIDTH = 18,
    parameter ADDR_BITS = 16,
    parameter PRE_FILL = 32786 // Gecikme miktarımız!
)(
    input  wire clk,
    input  wire rst_n,
    input  wire wr_en,
    input  wire [WIDTH-1:0] din,
    input  wire rd_en,
    output wire [WIDTH-1:0] dout
);

    reg [WIDTH-1:0] ram [0:(1<<ADDR_BITS)-1];
    reg [ADDR_BITS-1:0] wr_ptr;
    reg [ADDR_BITS-1:0] rd_ptr;
    reg [WIDTH-1:0] dout_reg;

    integer i;
    initial begin
        for(i=0; i<(1<<ADDR_BITS); i=i+1) ram[i] = 0;
        dout_reg = 0;
    end

    wire [ADDR_BITS-1:0] next_rd_ptr = rd_ptr + (rd_en ? 1 : 0);

    always @(posedge clk) begin
        if (wr_en) ram[wr_ptr] <= din;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // KİLİT NOKTA: Yazma işaretçisi sıfırdan değil, Gecikme kadar ileriden başlar!
            // Böylece okuyucu ilk başta 32.786 adet sıfır (çöp) okumaya zorlanır.
            wr_ptr <= PRE_FILL; 
            rd_ptr <= 0;
            dout_reg <= 0;
        end else begin
            if (wr_en) wr_ptr <= wr_ptr + 1;
            if (rd_en) rd_ptr <= rd_ptr + 1;
            dout_reg <= ram[next_rd_ptr];
        end
    end

    assign dout = dout_reg;

endmodule
`timescale 1ns / 1ps

// Kusursuz BRAM Gecikme Hattı (Tam olarak DEPTH gecikmesi yaratır, 1 saykıl bile şaşmaz)
module delay_fifo #(
    parameter WIDTH = 18,
    parameter DEPTH = 33
)(
    input  wire clk,
    input  wire rst_n,
    input  wire ce,
    input  wire [WIDTH-1:0] din,
    output wire [WIDTH-1:0] dout
);

    // FPGA BRAM Kaynakları
    reg [WIDTH-1:0] ram [0:DEPTH-1];
    reg [$clog2(DEPTH)-1:0] ptr;
    reg [WIDTH-1:0] dout_reg;

    // Simülasyonda BRAM "X" (Unknown) hatası almamak için sıfırlama
    integer i;
    initial begin
    // synthesis loop_limit 80000
        for (i=0; i<DEPTH; i=i+1) ram[i] = 0;
        dout_reg = 0;
    end

    // KİLİT NOKTA: Okuma adresi her zaman yazma adresinden 1 adım öndedir.
    // Bu sayede register'a yazılma gecikmesi (1 cycle) telafi edilir!
    wire [$clog2(DEPTH)-1:0] next_ptr = (ptr == DEPTH - 1) ? 0 : ptr + 1;

    always @(posedge clk) begin
        if (ce) begin
            ram[ptr] <= din;               // O anki adrese YAZ
            dout_reg <= ram[next_ptr];     // Bir sonraki adresi OKU
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptr <= 0;
        end else if (ce) begin
            ptr <= next_ptr;
        end
    end

    assign dout = dout_reg;

endmodule
`timescale 1ns / 1ps

module top_video_processor #(
    parameter IMG_WIDTH = 2048,
    parameter PAD       = 32,
    parameter BOX_SIZE  = 33
)(
    input  wire          ACLK, ARESETN, PCLK, PRESETN,
    // APB Slave
    input  wire [31:0]   PADDR,
    input  wire          PSEL, PENABLE, PWRITE,
    input  wire [31:0]   PWDATA,
    output wire [31:0]   PRDATA,
    output wire          PREADY, PSLVERR,

    // AXI4 Master - Reader (Giriş Video)
    output wire [31:0]   ARADDR_R, output wire [7:0] ARLEN_R, output wire [2:0] ARSIZE_R,
    output wire [1:0]    ARBURST_R, output wire ARVALID_R, input wire ARREADY_R,
    input  wire [63:0]   RDATA_R, input wire [1:0] RRESP_R, input wire RLAST_R, input wire RVALID_R, output wire RREADY_R,

    // AXI4 Master - Video Writer (Çıkış Video)
    output wire [31:0]   AWADDR_V, output wire [7:0] AWLEN_V, output wire [2:0] AWSIZE_V,
    output wire [1:0]    AWBURST_V, output wire AWVALID_V, input wire AWREADY_V,
    output wire [63:0]   WDATA_V, output wire [7:0] WSTRB_V, output wire WLAST_V, output wire WVALID_V, input wire WREADY_V,
    input  wire [1:0]    BRESP_V, input wire BVALID_V, output wire BREADY_V,

    // AXI4 Master - Coords Writer (Koordinatlar)
    output wire [31:0]   AWADDR_C, output wire [7:0] AWLEN_C, output wire [2:0] AWSIZE_C,
    output wire [1:0]    AWBURST_C, output wire AWVALID_C, input wire AWREADY_C,
    output wire [63:0]   WDATA_C, output wire [7:0] WSTRB_C, output wire WLAST_C, output wire WVALID_C, input wire WREADY_C,
    input  wire [1:0]    BRESP_C, input wire BVALID_C, output wire BREADY_C,

    // Kesmeler
    output wire          reader_int, video_writer_int, coords_writer_int
);

    // APB Decoder
    wire sel_reader = PSEL && (PADDR[17:16] == 2'b00); // 0x00000
    wire sel_lut    = PSEL && (PADDR[17:16] == 2'b01); // 0x10000
    wire sel_coords = PSEL && (PADDR[17:16] == 2'b10); // 0x20000
    wire sel_video  = PSEL && (PADDR[17:16] == 2'b11); // 0x30000

    wire [31:0] rdata_r, rdata_l, rdata_c, rdata_v;
    assign PRDATA = sel_reader ? rdata_r : sel_lut ? rdata_l : sel_coords ? rdata_c : rdata_v;
    assign PREADY = 1'b1; assign PSLVERR = 1'b0;

    // Dahili Akışlar
    wire [15:0] s1_data, s2_data, s3_data, s4_data;
    wire s1_v, s1_r, s1_l, s2_v, s2_r, s2_l, s3_v, s3_r, s3_l, s4_v, s4_r, s4_l;
    wire [31:0] c_data; wire c_v, c_r, c_l;

    // 1. READER
    axi_master_reader_fixed_ratio reader_i (
        .PCLK(PCLK), .PRESETN(PRESETN), .PADDR(PADDR), .PSEL(sel_reader), .PENABLE(PENABLE), .PWRITE(PWRITE), .PWDATA(PWDATA), .PRDATA(rdata_r),
        .ACLK(ACLK), .ARESETN(ARESETN), .ARADDR(ARADDR_R), .ARLEN(ARLEN_R), .ARSIZE(ARSIZE_R), .ARBURST(ARBURST_R), .ARVALID(ARVALID_R), .ARREADY(ARREADY_R),
        .RDATA(RDATA_R), .RRESP(RRESP_R), .RLAST(RLAST_R), .RVALID(RVALID_R), .RREADY(RREADY_R),
        .TDATA(s1_data), .TVALID(s1_v), .TLAST(s1_l), .TREADY(s1_r), .interrupt(reader_int)
    );

    // 2. PADDER
    stream_padder #(.IMG_WIDTH(IMG_WIDTH), .PAD(PAD)) padder_i (
        .clk(ACLK), .rst_n(ARESETN), .s_axis_tdata(s1_data), .s_axis_tvalid(s1_v), .s_axis_tlast(s1_l), .s_axis_tready(s1_r),
        .m_axis_tdata(s2_data), .m_axis_tvalid(s2_v), .m_axis_tlast(s2_l), .m_axis_tready(s2_r)
    );

    // 3. SUBTRACTOR (2112px için)
    background_subtractor #(.IMG_WIDTH(IMG_WIDTH+2*PAD), .BOX_SIZE(BOX_SIZE)) sub_i (
        .clk(ACLK), .rst_n(ARESETN), .PCLK(PCLK), .PRESETn(PRESETN), .PADDR(PADDR), .PSEL(sel_lut), .PENABLE(PENABLE), .PWRITE(PWRITE), .PWDATA(PWDATA), .PRDATA(rdata_l),
        .s_axis_tdata(s2_data), .s_axis_tvalid(s2_v), .s_axis_tlast(s2_l), .s_axis_tready(s2_r),
        .m_axis_video_tdata(s3_data), .m_axis_video_tvalid(s3_v), .m_axis_video_tlast(s3_l), .m_axis_video_tready(s3_r),
        .m_axis_coords_tdata(c_data), .m_axis_coords_tvalid(c_v), .m_axis_coords_tlast(c_l), .m_axis_coords_tready(c_r)
    );

    // 4. CROPPER
    stream_cropper #(.IN_WIDTH(IMG_WIDTH+2*PAD), .OUT_WIDTH(IMG_WIDTH), .PAD(PAD)) crop_i (
        .clk(ACLK), .rst_n(ARESETN), .s_axis_tdata(s3_data), .s_axis_tvalid(s3_v), .s_axis_tlast(s3_l), .s_axis_tready(s3_r),
        .m_axis_tdata(s4_data), .m_axis_tvalid(s4_v), .m_axis_tlast(s4_l), .m_axis_tready(s4_r)
    );

    // 5. VIDEO WRITER
    axi_master_writer_fixed_ratio video_writer_i (
        .PCLK(PCLK), .PRESETN(PRESETN), .PADDR(PADDR), .PSEL(sel_video), .PENABLE(PENABLE), .PWRITE(PWRITE), .PWDATA(PWDATA), .PRDATA(rdata_v),
        .ACLK(ACLK), .ARESETN(ARESETN), .TDATA(s4_data), .TVALID(s4_v), .TLAST(s4_l), .TREADY(s4_r),
        .AWADDR(AWADDR_V), .AWLEN(AWLEN_V), .AWSIZE(AWSIZE_V), .AWBURST(AWBURST_V), .AWVALID(AWVALID_V), .AWREADY(AWREADY_V),
        .WDATA(WDATA_V), .WSTRB(WSTRB_V), .WLAST(WLAST_V), .WVALID(WVALID_V), .WREADY(WREADY_V), .BVALID(BVALID_V), .BREADY(BREADY_V), .interrupt(video_writer_int)
    );

    // 6. COORDS WRITER
    axi_coords_writer coords_writer_i (
        .PCLK(PCLK), .PRESETN(PRESETN), .PADDR(PADDR), .PSEL(sel_coords), .PENABLE(PENABLE), .PWRITE(PWRITE), .PWDATA(PWDATA), .PRDATA(rdata_c),
        .ACLK(ACLK), .ARESETN(ARESETN), .TDATA(c_data), .TVALID(c_v), .TLAST(c_l), .TREADY(c_r),
        .AWADDR(AWADDR_C), .AWLEN(AWLEN_C), .AWSIZE(AWSIZE_C), .AWBURST(AWBURST_C), .AWVALID(AWVALID_C), .AWREADY(AWREADY_C),
        .WDATA(WDATA_C), .WSTRB(WSTRB_C), .WLAST(WLAST_C), .WVALID(WVALID_C), .WREADY(WREADY_C), .BVALID(BVALID_C), .BREADY(BREADY_C), .interrupt(coords_writer_int)
    );

endmodule
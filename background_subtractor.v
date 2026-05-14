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

assign s_axis_tready = m_axis_video_tready;
assign m_axis_video_tvalid = s_axis_tvalid;
assign m_axis_video_tdata = s_axis_tdata;
assign m_axis_video_tlast = s_axis_tlast;

    
endmodule
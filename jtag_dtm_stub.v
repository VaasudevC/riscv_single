// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * jtag_dtm_stub — placeholder JTAG Debug Transport Module.
 *
 * Occupies the s02 slave port of the AXI crossbar without initiating any
 * transactions.  Replace this module with a real RISC-V JTAG DTM (e.g. from
 * the PULP or CVA6 repositories) when debug support is needed.
 *
 * All master outputs are tied to 0; the incoming ready/valid/data signals
 * from the crossbar are left unconnected.
 */
module jtag_dtm_stub (
    input  wire        clk,
    input  wire        rst,

    // AXI4-Lite master — all outputs passive (never initiates a transaction)
    output wire [31:0] m_axil_awaddr,
    output wire [2:0]  m_axil_awprot,
    output wire        m_axil_awvalid,
    input  wire        m_axil_awready,

    output wire [31:0] m_axil_wdata,
    output wire [3:0]  m_axil_wstrb,
    output wire        m_axil_wvalid,
    input  wire        m_axil_wready,

    input  wire [1:0]  m_axil_bresp,
    input  wire        m_axil_bvalid,
    output wire        m_axil_bready,

    output wire [31:0] m_axil_araddr,
    output wire [2:0]  m_axil_arprot,
    output wire        m_axil_arvalid,
    input  wire        m_axil_arready,

    input  wire [31:0] m_axil_rdata,
    input  wire [1:0]  m_axil_rresp,
    input  wire        m_axil_rvalid,
    output wire        m_axil_rready
);

    assign m_axil_awaddr  = 32'b0;
    assign m_axil_awprot  = 3'b0;
    assign m_axil_awvalid = 1'b0;
    assign m_axil_wdata   = 32'b0;
    assign m_axil_wstrb   = 4'b0;
    assign m_axil_wvalid  = 1'b0;
    assign m_axil_bready  = 1'b0;
    assign m_axil_araddr  = 32'b0;
    assign m_axil_arprot  = 3'b0;
    assign m_axil_arvalid = 1'b0;
    assign m_axil_rready  = 1'b0;

endmodule

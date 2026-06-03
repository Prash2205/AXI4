// =============================================================================
// AXI4 Top-Level Wrapper
// =============================================================================

`timescale 1ns / 1ps

module axi4_top #(
    parameter integer DATA_WIDTH = 64,
    parameter integer ADDR_WIDTH = 13,
    parameter integer ID_WIDTH   = 8
) (
    input  logic                    ACLK,
    input  logic                    ARESETn,
    // User control
    input  logic                    start,
    input  logic                    rw,
    input  logic [ADDR_WIDTH-1:0]   addr_in,
    input  logic [7:0]              burst_len,
    input  logic [ID_WIDTH-1:0]     id_in,
    input  logic [DATA_WIDTH-1:0]   wr_data_in,
    output logic                    done,
    output logic [DATA_WIDTH-1:0]   rd_data_out,
    output logic [1:0]              resp_out,
    output logic                    err_out
);

    localparam integer STRB_WIDTH = DATA_WIDTH / 8;

    // AXI4 interconnect
    logic [ID_WIDTH-1:0]     AWID, BID, ARID, RID;
    logic [ADDR_WIDTH-1:0]   AWADDR, ARADDR;
    logic [7:0]              AWLEN, ARLEN;
    logic [2:0]              AWSIZE, ARSIZE;
    logic [1:0]              AWBURST, ARBURST;
    logic                    AWVALID, AWREADY;
    logic [DATA_WIDTH-1:0]   WDATA, RDATA;
    logic [STRB_WIDTH-1:0]   WSTRB;
    logic                    WLAST, WVALID, WREADY;
    logic [1:0]              BRESP, RRESP;
    logic                    BVALID, BREADY;
    logic                    ARVALID, ARREADY;
    logic                    RLAST, RVALID, RREADY;

    axi4_master #(
        .DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH), .ID_WIDTH(ID_WIDTH)
    ) u_master (
        .ACLK(ACLK), .ARESETn(ARESETn),
        .AWID(AWID), .AWADDR(AWADDR), .AWLEN(AWLEN), .AWSIZE(AWSIZE),
        .AWBURST(AWBURST), .AWVALID(AWVALID), .AWREADY(AWREADY),
        .WDATA(WDATA), .WSTRB(WSTRB), .WLAST(WLAST), .WVALID(WVALID), .WREADY(WREADY),
        .BID(BID), .BRESP(BRESP), .BVALID(BVALID), .BREADY(BREADY),
        .ARID(ARID), .ARADDR(ARADDR), .ARLEN(ARLEN), .ARSIZE(ARSIZE),
        .ARBURST(ARBURST), .ARVALID(ARVALID), .ARREADY(ARREADY),
        .RID(RID), .RDATA(RDATA), .RRESP(RRESP), .RLAST(RLAST), .RVALID(RVALID), .RREADY(RREADY),
        .start(start), .rw(rw), .addr_in(addr_in), .burst_len(burst_len),
        .id_in(id_in), .wr_data_in(wr_data_in),
        .done(done), .rd_data_out(rd_data_out), .resp_out(resp_out), .err_out(err_out)
    );

    axi4_slave #(
        .DATA_WIDTH(DATA_WIDTH), .ADDR_WIDTH(ADDR_WIDTH), .ID_WIDTH(ID_WIDTH)
    ) u_slave (
        .ACLK(ACLK), .ARESETn(ARESETn),
        .AWID(AWID), .AWADDR(AWADDR), .AWLEN(AWLEN), .AWSIZE(AWSIZE),
        .AWBURST(AWBURST), .AWVALID(AWVALID), .AWREADY(AWREADY),
        .WDATA(WDATA), .WSTRB(WSTRB), .WLAST(WLAST), .WVALID(WVALID), .WREADY(WREADY),
        .BID(BID), .BRESP(BRESP), .BVALID(BVALID), .BREADY(BREADY),
        .ARID(ARID), .ARADDR(ARADDR), .ARLEN(ARLEN), .ARSIZE(ARSIZE),
        .ARBURST(ARBURST), .ARVALID(ARVALID), .ARREADY(ARREADY),
        .RID(RID), .RDATA(RDATA), .RRESP(RRESP), .RLAST(RLAST), .RVALID(RVALID), .RREADY(RREADY)
    );

endmodule : axi4_top

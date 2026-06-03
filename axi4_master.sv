// =============================================================================
// AXI4 Burst Master — Verification / Prototype Use
// =============================================================================

`timescale 1ns / 1ps

module axi4_master #(
    parameter integer DATA_WIDTH = 64,
    parameter integer ADDR_WIDTH = 13,
    parameter integer ID_WIDTH   = 8
) (
    input  logic                    ACLK,
    input  logic                    ARESETn,

    // AXI4 Master outputs
    output logic [ID_WIDTH-1:0]     AWID,
    output logic [ADDR_WIDTH-1:0]   AWADDR,
    output logic [7:0]              AWLEN,
    output logic [2:0]              AWSIZE,
    output logic [1:0]              AWBURST,
    output logic                    AWVALID,
    input  logic                    AWREADY,

    output logic [DATA_WIDTH-1:0]   WDATA,
    output logic [DATA_WIDTH/8-1:0] WSTRB,
    output logic                    WLAST,
    output logic                    WVALID,
    input  logic                    WREADY,

    input  logic [ID_WIDTH-1:0]     BID,
    input  logic [1:0]              BRESP,
    input  logic                    BVALID,
    output logic                    BREADY,

    output logic [ID_WIDTH-1:0]     ARID,
    output logic [ADDR_WIDTH-1:0]   ARADDR,
    output logic [7:0]              ARLEN,
    output logic [2:0]              ARSIZE,
    output logic [1:0]              ARBURST,
    output logic                    ARVALID,
    input  logic                    ARREADY,

    input  logic [ID_WIDTH-1:0]     RID,
    input  logic [DATA_WIDTH-1:0]   RDATA,
    input  logic [1:0]              RRESP,
    input  logic                    RLAST,
    input  logic                    RVALID,
    output logic                    RREADY,

    // User control interface
    input  logic                    start,
    input  logic                    rw,              // 0=write, 1=read
    input  logic [ADDR_WIDTH-1:0]   addr_in,
    input  logic [7:0]              burst_len,       // AWLEN/ARLEN: 0-255
    input  logic [ID_WIDTH-1:0]     id_in,
    input  logic [DATA_WIDTH-1:0]   wr_data_in,      // First beat data

    output logic                    done,
    output logic [DATA_WIDTH-1:0]   rd_data_out,     // Last read beat captured
    output logic [1:0]              resp_out,
    output logic                    err_out          // DECERR seen
);

    localparam logic [1:0] BURST_INCR = 2'b01;
    localparam integer STRB_WIDTH = DATA_WIDTH / 8;

    typedef enum logic [2:0] {
        M_IDLE,
        M_WR_ADDR,
        M_WR_DATA,
        M_WR_WAIT_B,
        M_RD_ADDR,
        M_RD_DATA,
        M_DONE
    } m_state_t;

    m_state_t state;

    logic [ADDR_WIDTH-1:0] addr_r;
    logic [7:0]            len_r;
    logic [7:0]            beat_r;
    logic [ID_WIDTH-1:0]   id_r;
    logic [DATA_WIDTH-1:0] wdata_r;
    logic [DATA_WIDTH-1:0] rdata_r;
    logic [1:0]            resp_r;
    logic                  err_r;

    always_ff @(posedge ACLK) begin
        if (!ARESETn) begin
            state  <= M_IDLE;
            addr_r <= '0;
            len_r  <= '0;
            beat_r <= '0;
            id_r   <= '0;
            wdata_r <= '0;
            rdata_r <= '0;
            resp_r  <= '0;
            err_r   <= 1'b0;
        end else begin
            case (state)
                M_IDLE: begin
                    done <= 1'b0;
                    if (start) begin
                        addr_r  <= addr_in;
                        len_r   <= burst_len;
                        beat_r  <= '0;
                        id_r    <= id_in;
                        wdata_r <= wr_data_in;
                        err_r   <= 1'b0;
                        state   <= rw ? M_RD_ADDR : M_WR_ADDR;
                    end
                end

                M_WR_ADDR: begin
                    if (AWVALID && AWREADY) begin
                        state <= M_WR_DATA;
                    end
                end

                M_WR_DATA: begin
                    if (WVALID && WREADY) begin
                        beat_r  <= beat_r + 1;
                        wdata_r <= wdata_r + 1;  // Incrementing data pattern
                        if (WLAST) state <= M_WR_WAIT_B;
                    end
                end

                M_WR_WAIT_B: begin
                    if (BVALID && BREADY) begin
                        resp_r <= BRESP;
                        if (BRESP == 2'b11) err_r <= 1'b1;  // DECERR
                        state  <= M_DONE;
                    end
                end

                M_RD_ADDR: begin
                    if (ARVALID && ARREADY) state <= M_RD_DATA;
                end

                M_RD_DATA: begin
                    if (RVALID && RREADY) begin
                        rdata_r <= RDATA;
                        if (RRESP == 2'b11) err_r <= 1'b1;
                        beat_r  <= beat_r + 1;
                        if (RLAST) state <= M_DONE;
                    end
                end

                M_DONE: begin
                    done   <= 1'b1;
                    state  <= M_IDLE;
                end

                default: state <= M_IDLE;
            endcase
        end
    end

    // Write address channel
    assign AWID    = id_r;
    assign AWADDR  = addr_r;
    assign AWLEN   = len_r;
    assign AWSIZE  = $clog2(STRB_WIDTH);   // Full bus width
    assign AWBURST = BURST_INCR;
    assign AWVALID = (state == M_WR_ADDR);

    // Write data channel
    assign WDATA   = wdata_r;
    assign WSTRB   = '1;
    assign WLAST   = (beat_r == len_r);
    assign WVALID  = (state == M_WR_DATA);

    // Write response
    assign BREADY  = (state == M_WR_WAIT_B);

    // Read address channel
    assign ARID    = id_r;
    assign ARADDR  = addr_r;
    assign ARLEN   = len_r;
    assign ARSIZE  = $clog2(STRB_WIDTH);
    assign ARBURST = BURST_INCR;
    assign ARVALID = (state == M_RD_ADDR);

    // Read data channel
    assign RREADY  = (state == M_RD_DATA);

    // User outputs
    assign rd_data_out = rdata_r;
    assign resp_out    = resp_r;
    assign err_out     = err_r;

endmodule : axi4_master

// =============================================================================
// AXI4 Slave Controller
// =============================================================================

`timescale 1ns / 1ps

module axi4_slave #(
    parameter integer DATA_WIDTH = 64,           // Implements DS_REQ_015 
    parameter integer ADDR_WIDTH = 13,           // 8 KB = 13-bit byte address
    parameter integer ID_WIDTH   = 8,
    parameter integer MEM_DEPTH  = 8192,         // Bytes
    parameter integer MAX_OUTST  = 8             // Implements DS_REQ_010
												 // Implements DS_REQ_011
) (
    // Global
    input  logic                    ACLK,
    input  logic                    ARESETn,        // Active-low synchronous reset

    // Write Address Channel
    input  logic [ID_WIDTH-1:0]     AWID,
    input  logic [ADDR_WIDTH-1:0]   AWADDR,
    input  logic [7:0]              AWLEN,			// Implements DS_REQ_006
    input  logic [2:0]              AWSIZE,
    input  logic [1:0]              AWBURST,
    input  logic                    AWVALID,
    output logic                    AWREADY,        // Implements DS_REQ_012

    // Write Data Channel
    input  logic [DATA_WIDTH-1:0]   WDATA,          // Implements DS_REQ_014
    input  logic [DATA_WIDTH/8-1:0] WSTRB,
    input  logic                    WLAST,
    input  logic                    WVALID,
    output logic                    WREADY,         // Implements DS_REQ_013

    // Write Response Channel
    output logic [ID_WIDTH-1:0]     BID,
    output logic [1:0]              BRESP,
    output logic                    BVALID,
    input  logic                    BREADY,

    // Read Address Channel
    input  logic [ID_WIDTH-1:0]     ARID,
    input  logic [ADDR_WIDTH-1:0]   ARADDR,
    input  logic [7:0]              ARLEN,			// Implements DS_REQ_007
    input  logic [2:0]              ARSIZE,
    input  logic [1:0]              ARBURST,
    input  logic                    ARVALID,
    output logic                    ARREADY,

    // Read Data Channel
    output logic [ID_WIDTH-1:0]     RID,
    output logic [DATA_WIDTH-1:0]   RDATA,          // Implements DS_REQ_015
    output logic [1:0]              RRESP,
    output logic                    RLAST,
    output logic                    RVALID,
    input  logic                    RREADY
);

    // =========================================================================
    // Derived parameters
    // =========================================================================
    localparam integer STRB_WIDTH  = DATA_WIDTH / 8;
    localparam integer WORD_BITS   = $clog2(STRB_WIDTH);
    localparam integer WORD_DEPTH  = MEM_DEPTH / STRB_WIDTH;
    localparam integer WDEPTH_BITS = $clog2(WORD_DEPTH);
    localparam integer FIFO_DEPTH  = MAX_OUTST;
    localparam integer FIFO_BITS   = $clog2(FIFO_DEPTH) + 1; // extra bit for full/empty

    // Response codes
    localparam logic [1:0] RESP_OKAY   = 2'b00;
    localparam logic [1:0] RESP_DECERR = 2'b11;  // Implements DS_REQ_017

    // Burst types
    localparam logic [1:0] BURST_FIXED = 2'b00;
    localparam logic [1:0] BURST_INCR  = 2'b01;
    localparam logic [1:0] BURST_WRAP  = 2'b10;

    // =========================================================================
    // BRAM — 8KB, 64-bit, byte enables
    // Registered read output for 250 MHz timing
	// Implements DS_REQ_018
    // =========================================================================
    logic [DATA_WIDTH-1:0] mem [0:WORD_DEPTH-1];

    // Port A: write
    logic                   mem_wen;
    logic [STRB_WIDTH-1:0]  mem_wstrb;
    logic [WDEPTH_BITS-1:0] mem_waddr;
    logic [DATA_WIDTH-1:0]  mem_wdata;

    always_ff @(posedge ACLK) begin
        if (mem_wen)
            for (int b = 0; b < STRB_WIDTH; b++)
                if (mem_wstrb[b])
                    mem[mem_waddr][b*8 +: 8] <= mem_wdata[b*8 +: 8];
    end

    // Port B: read (registered output)
    logic                   mem_ren;
    logic [WDEPTH_BITS-1:0] mem_raddr;
    logic [DATA_WIDTH-1:0]  mem_rdata;

    always_ff @(posedge ACLK) begin
        if (mem_ren)
            mem_rdata <= mem[mem_raddr];
    end

    // =========================================================================
    // FIFO helper macro (implemented as structs + pointer pairs)
    // =========================================================================

    // =========================================================================
    // WRITE PATH
    // =========================================================================

    // Implements DS_REQ_011
	// Implements DS_REQ_012
    typedef struct packed {
        logic [ID_WIDTH-1:0]   id;
        logic [ADDR_WIDTH-1:0] addr;
        logic [7:0]            len;
        logic [2:0]            size;
        logic [1:0]            burst;
    } aw_t;

    aw_t aw_fifo [0:FIFO_DEPTH-1];
    logic [FIFO_BITS-1:0] aw_wptr, aw_rptr;

    wire aw_full  = ({~aw_wptr[FIFO_BITS-1], aw_wptr[FIFO_BITS-2:0]} == aw_rptr);
    wire aw_empty = (aw_wptr == aw_rptr);
	// Implements DS_REQ_001
    wire aw_push  = AWVALID && AWREADY; 
    wire aw_pop;    // driven by WR FSM

    assign AWREADY = ~aw_full;   // Implements DS_REQ_012

    always_ff @(posedge ACLK) begin
        if (!ARESETn) aw_wptr <= '0;
        else if (aw_push) begin
            aw_fifo[aw_wptr[FIFO_BITS-2:0]] <= '{AWID, AWADDR, AWLEN, AWSIZE, AWBURST};
            aw_wptr <= aw_wptr + 1;
        end
    end

    always_ff @(posedge ACLK) begin
        if (!ARESETn) aw_rptr <= '0;
        else if (aw_pop) aw_rptr <= aw_rptr + 1;
    end

    // Implements DS_REQ_003
	// Implements DS_REQ_011
    typedef struct packed {
        logic [ID_WIDTH-1:0] id;
        logic [1:0]          resp;
    } b_t;

    b_t b_fifo [0:FIFO_DEPTH-1];
    logic [FIFO_BITS-1:0] b_wptr, b_rptr;

    wire b_full  = ({~b_wptr[FIFO_BITS-1], b_wptr[FIFO_BITS-2:0]} == b_rptr);
    wire b_empty = (b_wptr == b_rptr);
    wire b_push;    // driven by WR FSM
    wire b_pop   = BVALID && BREADY;

    assign BVALID = ~b_empty;
    assign BID    = b_fifo[b_rptr[FIFO_BITS-2:0]].id;		// Implements DS_REQ_009
    assign BRESP  = b_fifo[b_rptr[FIFO_BITS-2:0]].resp;

    always_ff @(posedge ACLK) begin
        if (!ARESETn) b_wptr <= '0;
        else if (b_push) begin
            // Data written in WR FSM always_ff below
            b_wptr <= b_wptr + 1;
        end
    end

    always_ff @(posedge ACLK) begin
        if (!ARESETn) b_rptr <= '0;
        else if (b_pop) b_rptr <= b_rptr + 1;
    end

    // --- Write FSM ---
	// Implements DS_REQ_008
    typedef enum logic [1:0] {
        WR_IDLE,
        WR_DATA,
        WR_RESP
    } wr_state_t;

    wr_state_t wr_state;

    logic [ID_WIDTH-1:0]   wr_id;
    logic [ADDR_WIDTH-1:0] wr_addr, wr_base;
    logic [7:0]            wr_len, wr_beat;
    logic [2:0]            wr_size;
    logic [1:0]            wr_burst;
    logic                  wr_err;
    logic [ADDR_WIDTH-1:0] wr_wrap_mask;
    logic [WDEPTH_BITS-1:0] wr_word_addr;
    logic                  wr_addr_ok;

    assign wr_word_addr = wr_addr[WORD_BITS +: WDEPTH_BITS];
    assign wr_addr_ok   = ({{(32-WDEPTH_BITS){1'b0}}, wr_word_addr} < WORD_DEPTH);

    // WREADY: only accept data when FSM is in WR_DATA AND B FIFO has room
    assign WREADY = (wr_state == WR_DATA) && ~b_full;  // Implements DS_REQ_013

    assign aw_pop = (wr_state == WR_IDLE) && ~aw_empty;
    assign b_push = (wr_state == WR_RESP) && ~b_full;

    always_ff @(posedge ACLK) begin
        if (!ARESETn) begin					// Implements DS_REQ_019
            wr_state     <= WR_IDLE;
            wr_id        <= '0;
            wr_addr      <= '0;
            wr_base      <= '0;
            wr_len       <= '0;
            wr_beat      <= '0;
            wr_size      <= '0;
            wr_burst     <= BURST_INCR;
            wr_err       <= 1'b0;
            wr_wrap_mask <= '0;
        end else begin
            case (wr_state)

                WR_IDLE: begin
                    if (~aw_empty) begin
                        wr_id        <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].id;
                        wr_addr      <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].addr;
                        wr_base      <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].addr;
                        wr_len       <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].len;
                        wr_size      <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].size;
                        wr_burst     <= aw_fifo[aw_rptr[FIFO_BITS-2:0]].burst;
                        wr_beat      <= '0;
                        wr_err       <= 1'b0;
                        wr_wrap_mask <= ((ADDR_WIDTH'(aw_fifo[aw_rptr[FIFO_BITS-2:0]].len) + 1)
                                         << aw_fifo[aw_rptr[FIFO_BITS-2:0]].size) - 1;
                        wr_state     <= WR_DATA;
                    end
                end

                WR_DATA: begin
                    if (WVALID && WREADY) begin
						// Implements DS_REQ_002
                        if (~wr_addr_ok) wr_err <= 1'b1;
                        wr_beat <= wr_beat + 1;
                        // Address advance
                        case (wr_burst)
                            BURST_INCR: wr_addr <= wr_addr + (ADDR_WIDTH'(1) << wr_size);
                            BURST_WRAP: begin
                                logic [ADDR_WIDTH-1:0] nxt_wr;
                                nxt_wr = wr_addr + (ADDR_WIDTH'(1) << wr_size);
                                wr_addr <= ((nxt_wr & wr_wrap_mask) == '0) ? wr_base : nxt_wr;
                            end
                            default: ; // FIXED
                        endcase
                        if (WLAST) wr_state <= WR_RESP;
                    end
                end

                WR_RESP: begin
                    if (~b_full) wr_state <= WR_IDLE;
                end

                default: wr_state <= WR_IDLE;
            endcase
        end
    end

    // BRAM port A drive
    assign mem_wen   = (wr_state == WR_DATA) && WVALID && WREADY && wr_addr_ok;
    assign mem_wstrb = WSTRB;
    assign mem_waddr = wr_word_addr;
    assign mem_wdata = WDATA;

    // B FIFO data write on push
    always_ff @(posedge ACLK) begin
        if (b_push)
            b_fifo[b_wptr[FIFO_BITS-2:0]] <= '{wr_id, wr_err ? RESP_DECERR : RESP_OKAY};
    end

    // =========================================================================
    // READ PATH
    // =========================================================================

    // --- AR Command FIFO ---
	// Implements DS_REQ_010
    typedef struct packed {
        logic [ID_WIDTH-1:0]   id;
        logic [ADDR_WIDTH-1:0] addr;
        logic [7:0]            len;
        logic [2:0]            size;
        logic [1:0]            burst;
    } ar_t;

    ar_t ar_fifo [0:FIFO_DEPTH-1];
    logic [FIFO_BITS-1:0] ar_wptr, ar_rptr;

    wire ar_full  = ({~ar_wptr[FIFO_BITS-1], ar_wptr[FIFO_BITS-2:0]} == ar_rptr);
    wire ar_empty = (ar_wptr == ar_rptr);
    wire ar_push  = ARVALID && ARREADY;		// Implements DS_REQ_004
    wire ar_pop;

    assign ARREADY = ~ar_full;

    always_ff @(posedge ACLK) begin
        if (!ARESETn) ar_wptr <= '0;
        else if (ar_push) begin
            ar_fifo[ar_wptr[FIFO_BITS-2:0]] <= '{ARID, ARADDR, ARLEN, ARSIZE, ARBURST};
            ar_wptr <= ar_wptr + 1;
        end
    end

    always_ff @(posedge ACLK) begin
        if (!ARESETn) ar_rptr <= '0;
        else if (ar_pop) ar_rptr <= ar_rptr + 1;
    end

    // --- Read FSM ---
    // States:
    //   RD_IDLE  : Wait for AR FIFO entry, issue BRAM read for beat 0, pop AR FIFO
    //   RD_FETCH : Wait one cycle for BRAM registered output, latch into R output regs
    //   RD_DATA  : Drive RVALID; on each RREADY, advance address and re-enter RD_FETCH
    typedef enum logic [1:0] {
        RD_IDLE,
        RD_FETCH,
        RD_DATA
    } rd_state_t;

    rd_state_t rd_state;

    logic [ID_WIDTH-1:0]    rd_id;
    logic [ADDR_WIDTH-1:0]  rd_addr, rd_base;
    logic [7:0]             rd_len, rd_beat;
    logic [2:0]             rd_size;
    logic [1:0]             rd_burst;
    logic                   rd_err;
    logic [ADDR_WIDTH-1:0]  rd_wrap_mask;
    logic [WDEPTH_BITS-1:0] rd_word_addr;
    logic                   rd_addr_ok;
    logic                   rd_is_last;

    assign rd_word_addr = rd_addr[WORD_BITS +: WDEPTH_BITS];
    assign rd_addr_ok   = ({{(32-WDEPTH_BITS){1'b0}}, rd_word_addr} < WORD_DEPTH);
    assign rd_is_last   = (rd_beat == rd_len);

    assign ar_pop = (rd_state == RD_IDLE) && ~ar_empty;

    // Registered R outputs for timing
	// Implements DS_REQ_018
    always_ff @(posedge ACLK) begin
        if (!ARESETn) begin
            rd_state   <= RD_IDLE;
            rd_id      <= '0;
            rd_addr    <= '0;
            rd_base    <= '0;
            rd_len     <= '0;
            rd_beat    <= '0;
            rd_size    <= '0;
            rd_burst   <= BURST_INCR;
            rd_err     <= 1'b0;
            rd_wrap_mask <= '0;
            RID        <= '0;
            RDATA      <= '0; 	// Implements DS_REQ_005
            RRESP      <= RESP_OKAY;
            RLAST      <= 1'b0;
            RVALID     <= 1'b0;
        end else begin
            case (rd_state)

                RD_IDLE: begin
                    RVALID <= 1'b0;
                    if (~ar_empty) begin
                        rd_id    <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].id;
                        rd_addr  <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].addr;
                        rd_base  <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].addr;
                        rd_len   <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].len;
                        rd_size  <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].size;
                        rd_burst <= ar_fifo[ar_rptr[FIFO_BITS-2:0]].burst;
                        rd_beat  <= '0;
                        rd_err   <= 1'b0;
                        rd_wrap_mask <= ((ADDR_WIDTH'(ar_fifo[ar_rptr[FIFO_BITS-2:0]].len) + 1)
                                         << ar_fifo[ar_rptr[FIFO_BITS-2:0]].size) - 1;
                        rd_state <= RD_FETCH;
                        // BRAM read issued via mem_ren/mem_raddr combinatorially
                    end
                end

                RD_FETCH: begin
                    // BRAM result now in mem_rdata
                    RID    <= rd_id;
                    RDATA  <= rd_addr_ok ? mem_rdata : '0;
                    RRESP  <= rd_addr_ok ? RESP_OKAY : RESP_DECERR;  
					// Implements DS_REQ_016
					// Implements DS_REQ_017
                    RLAST  <= rd_is_last;
                    RVALID <= 1'b1;
                    rd_state <= RD_DATA;
                end

                RD_DATA: begin
                    if (RVALID && RREADY) begin
                        if (RLAST) begin
                            RVALID   <= 1'b0;
                            rd_state <= RD_IDLE;
                        end else begin
                            // Advance beat address
                            rd_beat <= rd_beat + 1;
                            case (rd_burst)
                                BURST_INCR: rd_addr <= rd_addr + (ADDR_WIDTH'(1) << rd_size);
                                BURST_WRAP: begin
                                    logic [ADDR_WIDTH-1:0] nxt_rd;
                                    nxt_rd = rd_addr + (ADDR_WIDTH'(1) << rd_size);
                                    rd_addr <= ((nxt_rd & rd_wrap_mask) == '0) ? rd_base : nxt_rd;
                                end
                                default: ;
                            endcase
                            // Fetch next beat; pipeline bubble for one cycle
                            RVALID   <= 1'b0;
                            rd_state <= RD_FETCH;
                        end
                    end
                end

                default: rd_state <= RD_IDLE;
            endcase
        end
    end

    // BRAM port B drive
    // Issue read when entering RD_IDLE->RD_FETCH, or each beat advance
    assign mem_ren   = ((rd_state == RD_IDLE) && ~ar_empty) ||
                       ((rd_state == RD_DATA) && RVALID && RREADY && ~RLAST);
    assign mem_raddr = rd_word_addr;

endmodule : axi4_slave

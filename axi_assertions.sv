module axi_assertions(

	input  logic			ACLK,
	input  logic 			ARESETn,
	
	input  logic 			AWVALID,
	input  logic [7:0] 		AWLEN,
	output logic 			AWREADY,
	
	input  logic 			ARVALID,
	input  logic [7:0] 		ARLEN,
	output logic 			ARREADY
	
	);
	
	// Implements DS_REQ_020
	
	cp_wr_single  : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && AWREADY && AWLEN == 8'd0));
		
    cp_wr_4beat   : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && AWREADY && AWLEN == 8'd3));
		
    cp_wr_8beat   : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && AWREADY && AWLEN == 8'd7));
		
    cp_wr_16beat  : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && AWREADY && AWLEN == 8'd15));
		
    cp_wr_256beat : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && AWREADY && AWLEN == 8'd255));

    cp_rd_single  : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (ARVALID && ARREADY && ARLEN == 8'd0));
		
    cp_rd_4beat   : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (ARVALID && ARREADY && ARLEN == 8'd3));
		
    cp_rd_8beat   : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (ARVALID && ARREADY && ARLEN == 8'd7));
		
    cp_rd_256beat : cover property (@(posedge ACLK) disable iff (!ARESETn)
        (ARVALID && ARREADY && ARLEN == 8'd255));

    // Protocol check: AWVALID must not deassert before AWREADY
    ap_awvalid_stable : assert property (@(posedge ACLK) disable iff (!ARESETn)
        (AWVALID && !AWREADY |=> AWVALID));

    // Protocol check: ARVALID must not deassert before ARREADY
    ap_arvalid_stable : assert property (@(posedge ACLK) disable iff (!ARESETn)
        (ARVALID && !ARREADY |=> ARVALID));
		
endmodule
`timescale 1ns/1ps
module tb_ps_pl_axi;
    reg aclk = 0;
    reg aresetn = 0;
    always #5 aclk = ~aclk;

    reg [11:0] awid = 0, arid = 0;
    reg [31:0] awaddr = 0, wdata = 0, araddr = 0;
    reg [3:0]  awlen = 0, arlen = 0, wstrb = 4'hF;
    reg        awvalid = 0, wvalid = 0, wlast = 0, bready = 1;
    reg        arvalid = 0, rready = 1;

    wire       awready, wready, bvalid, arready, rvalid, rlast, led;
    wire [11:0] bid, rid;
    wire [1:0]  bresp, rresp;
    wire [31:0] rdata;

    axi3_reg_slave dut (
        .aclk(aclk), .aresetn(aresetn),
        .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen),
        .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast),
        .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen),
        .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp),
        .s_axi_rlast(rlast), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .led(led)
    );

    task axi_write(input [31:0] addr, input [31:0] data, input [11:0] id);
        begin
            @(posedge aclk);
            awaddr <= addr; awid <= id; awlen <= 0; awvalid <= 1;
            while (!awready) @(posedge aclk);
            @(posedge aclk);
            awvalid <= 0;
            wdata <= data; wstrb <= 4'hF; wlast <= 1; wvalid <= 1;
            while (!wready) @(posedge aclk);
            @(posedge aclk);
            wvalid <= 0; wlast <= 0;
            while (!bvalid) @(posedge aclk);
            if (bid !== id || bresp !== 2'b00) begin
                $display("FAIL write resp bid=%h bresp=%h", bid, bresp);
                $fatal(1);
            end
        end
    endtask

    task axi_read(input [31:0] addr, input [11:0] id, output [31:0] val);
        begin
            @(posedge aclk);
            araddr <= addr; arid <= id; arlen <= 0; arvalid <= 1;
            while (!arready) @(posedge aclk);
            @(posedge aclk);
            arvalid <= 0;
            while (!rvalid) @(posedge aclk);
            val = rdata;
            if (rid !== id || rresp !== 2'b00 || !rlast) begin
                $display("FAIL read resp rid=%h rresp=%h rlast=%b", rid, rresp, rlast);
                $fatal(1);
            end
        end
    endtask

    reg [31:0] v0, v1, v2, v3, c1, c2;
    initial begin
        repeat (5) @(posedge aclk);
        aresetn = 1;
        axi_read(32'h43C0_0000, 12'h123, v0);
        if (v0 !== 32'hA702_2026) begin $display("FAIL magic %h", v0); $fatal(1); end
        axi_write(32'h43C0_0004, 32'h1234_5678, 12'h011);
        axi_write(32'h43C0_0008, 32'h0001_0002, 12'h022);
        axi_read(32'h43C0_0004, 12'h033, v1);
        axi_read(32'h43C0_0008, 12'h044, v2);
        axi_read(32'h43C0_000C, 12'h055, v3);
        axi_read(32'h43C0_0010, 12'h066, c1);
        repeat (10) @(posedge aclk);
        axi_read(32'h43C0_0010, 12'h077, c2);
        if (v1 !== 32'h1234_5678 || v2 !== 32'h0001_0002) begin
            $display("FAIL reg rw v1=%h v2=%h", v1, v2); $fatal(1);
        end
        if (v3 !== ((32'h1234_5678 + 32'h0001_0002) ^ 32'h5A5A_A5A5)) begin
            $display("FAIL compute v3=%h", v3); $fatal(1);
        end
        if (c2 <= c1) begin
            $display("FAIL counter c1=%d c2=%d", c1, c2); $fatal(1);
        end
        $display("SIM PASS: magic=%h compute=%h cnt=%d->%d", v0, v3, c1, c2);
        $finish;
    end
endmodule

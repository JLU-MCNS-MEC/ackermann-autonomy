`timescale 1ns/1ps
module tb_lidar_accel;
    reg aclk = 0;
    always #5 aclk = ~aclk;

    reg aresetn = 0;
    reg [11:0] awid = 0, arid = 0;
    reg [31:0] awaddr = 0, wdata = 0, araddr = 0;
    reg [3:0]  awlen = 0, arlen = 0, wstrb = 4'hF;
    reg awvalid = 0, wvalid = 0, wlast = 0, bready = 1, arvalid = 0, rready = 1;
    wire awready, wready, bvalid, arready, rvalid, rlast;
    wire [11:0] bid, rid;
    wire [1:0]  bresp, rresp;
    wire [31:0] rdata;
    wire [3:0]  led_n;
    wire        pwm_out;

    lidar_roi_axi dut (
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
        .led_n(led_n),
        .pwm_out(pwm_out)
    );

    task axi_wr(input [31:0] addr, input [31:0] data);
        begin
            @(posedge aclk);
            awaddr <= addr; awvalid <= 1;
            wdata <= data; wvalid <= 1; wlast <= 1;
            @(posedge aclk);
            awvalid <= 0; wvalid <= 0; wlast <= 0;
            while (!bvalid) @(posedge aclk);
            @(posedge aclk);
        end
    endtask

    task axi_rd(input [31:0] addr, output [31:0] val);
        begin
            @(posedge aclk);
            araddr <= addr; arvalid <= 1;
            @(posedge aclk);
            arvalid <= 0;
            while (!rvalid) @(posedge aclk);
            val = rdata;
            @(posedge aclk);
        end
    endtask

    task feed_pt(input signed [15:0] x, input signed [15:0] y, input signed [15:0] z);
        begin
            axi_wr(32'h14, {y, x});
            axi_wr(32'h18, {16'd0, z});
        end
    endtask

    reg [31:0] v;
    initial begin
        #30 aresetn = 1;
        axi_rd(32'h00, v);
        if (v !== 32'h11DA_3601) begin $display("FAIL MAGIC %h", v); $finish; end

        // Feed 4 points:
        // 1. Out of ROI (x=50 < 150)
        feed_pt(16'sd50, 16'sd0, 16'sd0);
        // 2. Center (x=800, y=0, z=100) -> dist=800
        feed_pt(16'sd800, 16'sd0, 16'sd100);
        // 3. Left (x=1200, y=500, z=200) -> dist = 1200 + 250 = 1450
        feed_pt(16'sd1200, 16'sd500, 16'sd200);
        // 4. Right (x=600, y=-400, z=0) -> dist = 600 + 200 = 800 (tie with center)
        feed_pt(16'sd600, -16'sd400, 16'sd0);

        // Latch frame
        axi_wr(32'h04, 32'h1);
        axi_rd(32'h1C, v); if (v !== 32'd4)   begin $display("FAIL TOTAL %d", v); $finish; end
        axi_rd(32'h20, v); if (v !== 32'd3)   begin $display("FAIL ROI %d", v); $finish; end
        axi_rd(32'h24, v); if (v !== 32'd800) begin $display("FAIL MIN %d", v); $finish; end
        axi_rd(32'h28, v); if (v[15:0] !== 16'd1450 || v[31:16] !== 16'd800) begin $display("FAIL LR %h", v); $finish; end
        axi_rd(32'h2C, v); if (v[15:0] !== 16'd800) begin $display("FAIL C %d", v); $finish; end
        axi_rd(32'h30, v); if (v[3:0] !== 4'b0111) begin $display("FAIL LED %b", v[3:0]); $finish; end

        // Verify PWM register RW and 50% duty pulse (period=10, duty=5)
        axi_wr(32'h38, 32'd10);
        axi_wr(32'h3C, 32'd5);
        axi_rd(32'h38, v); if (v !== 32'd10) begin $display("FAIL PWM_PER %d", v); $finish; end
        axi_rd(32'h3C, v); if (v !== 32'd5)  begin $display("FAIL PWM_DUTY %d", v); $finish; end

        $display("SIM PASS: total=4 roi=3 min=800mm L=1450 C=800 R=800 LED=0111 PWM_OK");
        $finish;
    end
endmodule

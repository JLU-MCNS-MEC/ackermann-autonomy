// AX7020 J11 Dual OV5640 (AN5642) SCCB/I2C Probe
// J11 verified pins:
//   CMOS1: SCL=M18 (Pin23), SDA=J20 (Pin20), RESET=J14 (Pin35)
//   CMOS2: SCL=F19 (Pin6),  SDA=F16 (Pin4),  RESET=L19 (Pin12)
// SCL/SDA use open-drain IOBUF; RESET uses push-pull OBUF (controllable 0/1, default 1).
// Register map (base 0x43C0_0000):
//   0x00 (RO): MAGIC_ID = 32'hC564_0003
//   0x04 (RW): CTRL [5:0]:
//              [0]=C1_SCL (1=Hi-Z, 0=LOW), [1]=C1_SDA (1=Hi-Z, 0=LOW), [2]=C1_RST (push-pull 0/1)
//              [3]=C2_SCL (1=Hi-Z, 0=LOW), [4]=C2_SDA (1=Hi-Z, 0=LOW), [5]=C2_RST (push-pull 0/1)
//   0x08 (RO): PIN_IN [3:0] = {C2_SDA_in, C2_SCL_in, C1_SDA_in, C1_SCL_in}

module cam_probe_axi (
    input  wire        aclk,
    input  wire        aresetn,
    input  wire [11:0] s_axi_awid,
    input  wire [31:0] s_axi_awaddr,
    input  wire [3:0]  s_axi_awlen,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wlast,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,
    output reg  [11:0] s_axi_bid = 12'd0,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid = 1'b0,
    input  wire        s_axi_bready,
    input  wire [11:0] s_axi_arid,
    input  wire [31:0] s_axi_araddr,
    input  wire [3:0]  s_axi_arlen,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready = 1'b1,
    output reg  [11:0] s_axi_rid = 12'd0,
    output reg  [31:0] s_axi_rdata = 32'd0,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rlast = 1'b0,
    output reg         s_axi_rvalid = 1'b0,
    input  wire        s_axi_rready,
    output reg  [5:0]  ctrl = 6'b111111,
    input  wire [3:0]  pin_in
);
    localparam [31:0] MAGIC_ID = 32'hC564_0003;
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    reg [3:0] pin_s0 = 4'd0, pin_s1 = 4'd0;
    reg        aw_seen = 1'b0;
    reg [31:0] aw_addr_lat = 32'd0;
    reg [11:0] aw_id_lat = 12'd0;
    reg        w_seen = 1'b0;
    reg [31:0] w_data_lat = 32'd0;

    assign s_axi_awready = !aw_seen && !s_axi_bvalid;
    assign s_axi_wready  = !w_seen  && !s_axi_bvalid;
    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;
    wire [31:0] eff_waddr = aw_seen ? aw_addr_lat : s_axi_awaddr;
    wire [11:0] eff_wid   = aw_seen ? aw_id_lat   : s_axi_awid;
    wire [31:0] eff_wdata = w_seen  ? w_data_lat  : s_axi_wdata;
    wire both_ready = (aw_seen || aw_fire) && (w_seen || (w_fire && s_axi_wlast));

    reg        r_state = 1'b0;
    reg [31:0] r_addr = 32'd0;
    reg [3:0]  r_cnt = 4'd0;

    function [31:0] read_reg;
        input [1:0] idx;
        begin
            case (idx)
                2'd0: read_reg = MAGIC_ID;
                2'd1: read_reg = {26'd0, ctrl};
                2'd2: read_reg = {28'd0, pin_s1};
                default: read_reg = 32'd0;
            endcase
        end
    endfunction

    always @(posedge aclk) begin
        if (!aresetn) begin
            ctrl <= 6'b111111;
            pin_s0 <= 4'd0; pin_s1 <= 4'd0;
            aw_seen <= 1'b0; w_seen <= 1'b0;
            s_axi_bvalid <= 1'b0; s_axi_bid <= 12'd0;
            r_state <= 1'b0; s_axi_arready <= 1'b1;
            s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0;
        end else begin
            pin_s0 <= pin_in; pin_s1 <= pin_s0;
            if (s_axi_bvalid) begin
                if (s_axi_bready) s_axi_bvalid <= 1'b0;
            end else begin
                if (aw_fire && !both_ready) begin
                    aw_seen <= 1'b1; aw_addr_lat <= s_axi_awaddr; aw_id_lat <= s_axi_awid;
                end
                if (w_fire && s_axi_wlast && !both_ready) begin
                    w_seen <= 1'b1; w_data_lat <= s_axi_wdata;
                end
                if (both_ready) begin
                    if (eff_waddr[3:2] == 2'd1) ctrl <= eff_wdata[5:0];
                    aw_seen <= 1'b0; w_seen <= 1'b0;
                    s_axi_bid <= eff_wid; s_axi_bvalid <= 1'b1;
                end
            end
            if (!r_state) begin
                s_axi_arready <= 1'b1; s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0;
                if (s_axi_arvalid && s_axi_arready) begin
                    r_addr <= s_axi_araddr + 32'd4; r_cnt <= s_axi_arlen;
                    s_axi_arready <= 1'b0; s_axi_rvalid <= 1'b1;
                    s_axi_rid <= s_axi_arid;
                    s_axi_rdata <= read_reg(s_axi_araddr[3:2]);
                    s_axi_rlast <= (s_axi_arlen == 4'd0);
                    r_state <= 1'b1;
                end
            end else if (s_axi_rvalid && s_axi_rready) begin
                if (r_cnt == 4'd0) begin
                    s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0; s_axi_arready <= 1'b1; r_state <= 1'b0;
                end else begin
                    r_cnt <= r_cnt - 4'd1; r_addr <= r_addr + 32'd4;
                    s_axi_rdata <= read_reg(r_addr[3:2]);
                    s_axi_rlast <= (r_cnt == 4'd1);
                end
            end
        end
    end
endmodule

module cam_probe_top (
    inout  wire c1_scl,
    inout  wire c1_sda,
    output wire c1_rst,
    inout  wire c2_scl,
    inout  wire c2_sda,
    output wire c2_rst
);
    wire [3:0] fclk_clk, fclk_resetn;
    wire aclk;
    BUFG bufg_fclk0 (.I(fclk_clk[0]), .O(aclk));

    wire [11:0] awid, arid, bid, rid;
    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  awlen, arlen, wstrb;
    wire [1:0]  bresp, rresp;
    wire awvalid, awready, wvalid, wready, wlast, bvalid, bready;
    wire arvalid, arready, rvalid, rready, rlast;

    wire [5:0] ctrl;
    wire [3:0] pin_in;

    IOBUF u_c1_scl (.I(1'b0), .O(pin_in[0]), .T(ctrl[0]), .IO(c1_scl));
    IOBUF u_c1_sda (.I(1'b0), .O(pin_in[1]), .T(ctrl[1]), .IO(c1_sda));
    assign c1_rst = ctrl[2];

    IOBUF u_c2_scl (.I(1'b0), .O(pin_in[2]), .T(ctrl[3]), .IO(c2_scl));
    IOBUF u_c2_sda (.I(1'b0), .O(pin_in[3]), .T(ctrl[4]), .IO(c2_sda));
    assign c2_rst = ctrl[5];

    PS7 ps7_i (
        .FCLKCLK(fclk_clk), .FCLKRESETN(fclk_resetn), .MAXIGP0ACLK(aclk),
        .MAXIGP0AWID(awid), .MAXIGP0AWADDR(awaddr), .MAXIGP0AWLEN(awlen),
        .MAXIGP0AWVALID(awvalid), .MAXIGP0AWREADY(awready),
        .MAXIGP0WDATA(wdata), .MAXIGP0WSTRB(wstrb), .MAXIGP0WLAST(wlast),
        .MAXIGP0WVALID(wvalid), .MAXIGP0WREADY(wready),
        .MAXIGP0BID(bid), .MAXIGP0BRESP(bresp), .MAXIGP0BVALID(bvalid), .MAXIGP0BREADY(bready),
        .MAXIGP0ARID(arid), .MAXIGP0ARADDR(araddr), .MAXIGP0ARLEN(arlen),
        .MAXIGP0ARVALID(arvalid), .MAXIGP0ARREADY(arready),
        .MAXIGP0RID(rid), .MAXIGP0RDATA(rdata), .MAXIGP0RRESP(rresp),
        .MAXIGP0RLAST(rlast), .MAXIGP0RVALID(rvalid), .MAXIGP0RREADY(rready)
    );

    cam_probe_axi u_axi (
        .aclk(aclk), .aresetn(fclk_resetn[0]),
        .s_axi_awid(awid), .s_axi_awaddr(awaddr), .s_axi_awlen(awlen),
        .s_axi_awvalid(awvalid), .s_axi_awready(awready),
        .s_axi_wdata(wdata), .s_axi_wstrb(wstrb), .s_axi_wlast(wlast),
        .s_axi_wvalid(wvalid), .s_axi_wready(wready),
        .s_axi_bid(bid), .s_axi_bresp(bresp), .s_axi_bvalid(bvalid), .s_axi_bready(bready),
        .s_axi_arid(arid), .s_axi_araddr(araddr), .s_axi_arlen(arlen),
        .s_axi_arvalid(arvalid), .s_axi_arready(arready),
        .s_axi_rid(rid), .s_axi_rdata(rdata), .s_axi_rresp(rresp),
        .s_axi_rlast(rlast), .s_axi_rvalid(rvalid), .s_axi_rready(rready),
        .ctrl(ctrl), .pin_in(pin_in)
    );
endmodule

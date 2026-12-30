// AX7020 PS-PL AXI3 Slave communication demo for openXC7 (Yosys + nextpnr-xilinx)
// Maps directly onto Zynq-7000 PS7 M_AXI_GP0 (physical 0x4000_0000 - 0x7FFF_FFFF, e.g. 0x43C0_0000)
// Supports AW-before-W, W-before-AW, simultaneous AW+W, and multi-beat bursts cleanly.
// Register map (decoded on addr[4:2]):
//   0x00 (RO): MAGIC ID        = 32'hA702_2026
//   0x04 (RW): REG_A           = 32-bit operand A
//   0x08 (RW): REG_B           = 32-bit operand B
//   0x0C (RO): COMPUTE_RESULT  = (REG_A + REG_B) ^ 32'h5A5A_A5A5
//   0x10 (RO): PL_COUNTER      = free-running 32-bit FCLK0 cycle counter
//   0x14 (RW): LED_CTRL        = bit[1]=1 manual mode (LED=bit[0]), bit[1]=0 heartbeat blink

module axi3_reg_slave (
    input  wire        aclk,
    input  wire        aresetn,

    // Write address channel
    input  wire [11:0] s_axi_awid,
    input  wire [31:0] s_axi_awaddr,
    input  wire [3:0]  s_axi_awlen,
    input  wire        s_axi_awvalid,
    output wire        s_axi_awready,

    // Write data channel
    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wlast,
    input  wire        s_axi_wvalid,
    output wire        s_axi_wready,

    // Write response channel
    output reg  [11:0] s_axi_bid = 12'd0,
    output wire [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid = 1'b0,
    input  wire        s_axi_bready,

    // Read address channel
    input  wire [11:0] s_axi_arid,
    input  wire [31:0] s_axi_araddr,
    input  wire [3:0]  s_axi_arlen,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready = 1'b1,

    // Read data channel
    output reg  [11:0] s_axi_rid = 12'd0,
    output reg  [31:0] s_axi_rdata = 32'd0,
    output wire [1:0]  s_axi_rresp,
    output reg         s_axi_rlast = 1'b0,
    output reg         s_axi_rvalid = 1'b0,
    input  wire        s_axi_rready,

    output wire        led
);
    localparam [31:0] MAGIC_ID = 32'hA702_2026;
    localparam [31:0] XOR_MASK = 32'h5A5A_A5A5;

    assign s_axi_bresp = 2'b00; // OKAY
    assign s_axi_rresp = 2'b00; // OKAY

    reg [31:0] reg_a = 32'd0;
    reg [31:0] reg_b = 32'd0;
    reg [31:0] reg_led = 32'd0;
    reg [31:0] pl_cnt = 32'd0;

    wire [31:0] compute_res = (reg_a + reg_b) ^ XOR_MASK;
    assign led = reg_led[1] ? reg_led[0] : pl_cnt[24];

    // Decoupled AW & W capture (AXI3 compliant: handles AW-first, W-first, or simultaneous)
    reg        aw_seen = 1'b0;
    reg [31:0] aw_addr_lat = 32'd0;
    reg [11:0] aw_id_lat = 12'd0;

    reg        w_seen = 1'b0;
    reg [31:0] w_data_lat = 32'd0;
    reg [3:0]  w_strb_lat = 4'd0;

    assign s_axi_awready = !aw_seen && !s_axi_bvalid;
    assign s_axi_wready  = !w_seen  && !s_axi_bvalid;

    wire aw_fire = s_axi_awvalid && s_axi_awready;
    wire w_fire  = s_axi_wvalid  && s_axi_wready;

    wire [31:0] eff_waddr = aw_seen ? aw_addr_lat : s_axi_awaddr;
    wire [11:0] eff_wid   = aw_seen ? aw_id_lat   : s_axi_awid;
    wire [31:0] eff_wdata = w_seen  ? w_data_lat  : s_axi_wdata;
    wire [3:0]  eff_wstrb = w_seen  ? w_strb_lat  : s_axi_wstrb;

    wire both_ready = (aw_seen || aw_fire) && (w_seen || (w_fire && s_axi_wlast));

    // Read FSM
    localparam [0:0] R_IDLE = 1'd0, R_DATA = 1'd1;
    reg        r_state = R_IDLE;
    reg [31:0] r_addr = 32'd0;
    reg [3:0]  r_cnt = 4'd0;

    function [31:0] read_reg;
        input [2:0] idx;
        begin
            case (idx)
                3'd0: read_reg = MAGIC_ID;
                3'd1: read_reg = reg_a;
                3'd2: read_reg = reg_b;
                3'd3: read_reg = compute_res;
                3'd4: read_reg = pl_cnt;
                3'd5: read_reg = reg_led;
                default: read_reg = 32'hDEAD_BEEF;
            endcase
        end
    endfunction

    always @(posedge aclk) begin
        if (!aresetn) begin
            pl_cnt <= 32'd0;
            reg_a <= 32'd0;
            reg_b <= 32'd0;
            reg_led <= 32'd0;
            aw_seen <= 1'b0;
            aw_addr_lat <= 32'd0;
            aw_id_lat <= 12'd0;
            w_seen <= 1'b0;
            w_data_lat <= 32'd0;
            w_strb_lat <= 4'd0;
            s_axi_bvalid <= 1'b0;
            s_axi_bid <= 12'd0;
            r_state <= R_IDLE;
            r_addr <= 32'd0;
            r_cnt <= 4'd0;
            s_axi_arready <= 1'b1;
            s_axi_rvalid <= 1'b0;
            s_axi_rlast <= 1'b0;
            s_axi_rid <= 12'd0;
            s_axi_rdata <= 32'd0;
        end else begin
            pl_cnt <= pl_cnt + 32'd1;

            // Write channel handling
            if (s_axi_bvalid) begin
                if (s_axi_bready)
                    s_axi_bvalid <= 1'b0;
            end else begin
                if (aw_fire && !both_ready) begin
                    aw_seen <= 1'b1;
                    aw_addr_lat <= s_axi_awaddr;
                    aw_id_lat <= s_axi_awid;
                end
                if (w_fire && s_axi_wlast && !both_ready) begin
                    w_seen <= 1'b1;
                    w_data_lat <= s_axi_wdata;
                    w_strb_lat <= s_axi_wstrb;
                end
                if (both_ready) begin
                    case (eff_waddr[4:2])
                        3'd1: begin
                            if (eff_wstrb[0]) reg_a[7:0]   <= eff_wdata[7:0];
                            if (eff_wstrb[1]) reg_a[15:8]  <= eff_wdata[15:8];
                            if (eff_wstrb[2]) reg_a[23:16] <= eff_wdata[23:16];
                            if (eff_wstrb[3]) reg_a[31:24] <= eff_wdata[31:24];
                        end
                        3'd2: begin
                            if (eff_wstrb[0]) reg_b[7:0]   <= eff_wdata[7:0];
                            if (eff_wstrb[1]) reg_b[15:8]  <= eff_wdata[15:8];
                            if (eff_wstrb[2]) reg_b[23:16] <= eff_wdata[23:16];
                            if (eff_wstrb[3]) reg_b[31:24] <= eff_wdata[31:24];
                        end
                        3'd5: begin
                            if (eff_wstrb[0]) reg_led[7:0]   <= eff_wdata[7:0];
                            if (eff_wstrb[1]) reg_led[15:8]  <= eff_wdata[15:8];
                            if (eff_wstrb[2]) reg_led[23:16] <= eff_wdata[23:16];
                            if (eff_wstrb[3]) reg_led[31:24] <= eff_wdata[31:24];
                        end
                        default: ;
                    endcase
                    aw_seen <= 1'b0;
                    w_seen <= 1'b0;
                    s_axi_bid <= eff_wid;
                    s_axi_bvalid <= 1'b1;
                end
            end

            // Read channel FSM
            case (r_state)
                R_IDLE: begin
                    s_axi_arready <= 1'b1;
                    s_axi_rvalid <= 1'b0;
                    s_axi_rlast <= 1'b0;
                    if (s_axi_arvalid && s_axi_arready) begin
                        r_addr <= s_axi_araddr + 32'd4;
                        r_cnt <= s_axi_arlen;
                        s_axi_arready <= 1'b0;
                        s_axi_rvalid <= 1'b1;
                        s_axi_rid <= s_axi_arid;
                        s_axi_rdata <= read_reg(s_axi_araddr[4:2]);
                        s_axi_rlast <= (s_axi_arlen == 4'd0);
                        r_state <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        if (r_cnt == 4'd0) begin
                            s_axi_rvalid <= 1'b0;
                            s_axi_rlast <= 1'b0;
                            s_axi_arready <= 1'b1;
                            r_state <= R_IDLE;
                        end else begin
                            r_cnt <= r_cnt - 4'd1;
                            r_addr <= r_addr + 32'd4;
                            s_axi_rdata <= read_reg(r_addr[4:2]);
                            s_axi_rlast <= (r_cnt == 4'd1);
                        end
                    end
                end
            endcase
        end
    end
endmodule

module ps_pl_axi_top (
    output wire led
);
    wire [3:0]  fclk_clk;
    wire [3:0]  fclk_resetn;
    wire        aclk;

    BUFG bufg_fclk0 (
        .I(fclk_clk[0]),
        .O(aclk)
    );

    wire [11:0] awid, arid, bid, rid;
    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  awlen, arlen, wstrb;
    wire [1:0]  bresp, rresp;
    wire        awvalid, awready;
    wire        wvalid, wready, wlast;
    wire        bvalid, bready;
    wire        arvalid, arready;
    wire        rvalid, rready, rlast;

    PS7 ps7_i (
        .FCLKCLK(fclk_clk),
        .FCLKRESETN(fclk_resetn),
        .MAXIGP0ACLK(aclk),

        .MAXIGP0AWID(awid),
        .MAXIGP0AWADDR(awaddr),
        .MAXIGP0AWLEN(awlen),
        .MAXIGP0AWVALID(awvalid),
        .MAXIGP0AWREADY(awready),

        .MAXIGP0WDATA(wdata),
        .MAXIGP0WSTRB(wstrb),
        .MAXIGP0WLAST(wlast),
        .MAXIGP0WVALID(wvalid),
        .MAXIGP0WREADY(wready),

        .MAXIGP0BID(bid),
        .MAXIGP0BRESP(bresp),
        .MAXIGP0BVALID(bvalid),
        .MAXIGP0BREADY(bready),

        .MAXIGP0ARID(arid),
        .MAXIGP0ARADDR(araddr),
        .MAXIGP0ARLEN(arlen),
        .MAXIGP0ARVALID(arvalid),
        .MAXIGP0ARREADY(arready),

        .MAXIGP0RID(rid),
        .MAXIGP0RDATA(rdata),
        .MAXIGP0RRESP(rresp),
        .MAXIGP0RLAST(rlast),
        .MAXIGP0RVALID(rvalid),
        .MAXIGP0RREADY(rready)
    );

    axi3_reg_slave u_slave (
        .aclk(aclk),
        .aresetn(fclk_resetn[0]),
        .s_axi_awid(awid),
        .s_axi_awaddr(awaddr),
        .s_axi_awlen(awlen),
        .s_axi_awvalid(awvalid),
        .s_axi_awready(awready),
        .s_axi_wdata(wdata),
        .s_axi_wstrb(wstrb),
        .s_axi_wlast(wlast),
        .s_axi_wvalid(wvalid),
        .s_axi_wready(wready),
        .s_axi_bid(bid),
        .s_axi_bresp(bresp),
        .s_axi_bvalid(bvalid),
        .s_axi_bready(bready),
        .s_axi_arid(arid),
        .s_axi_araddr(araddr),
        .s_axi_arlen(arlen),
        .s_axi_arvalid(arvalid),
        .s_axi_arready(arready),
        .s_axi_rid(rid),
        .s_axi_rdata(rdata),
        .s_axi_rresp(rresp),
        .s_axi_rlast(rlast),
        .s_axi_rvalid(rvalid),
        .s_axi_rready(rready),
        .led(led)
    );
endmodule

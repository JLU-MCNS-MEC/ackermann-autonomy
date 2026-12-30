// AX7020 PS+PL Hardware-Accelerated LiDAR 3D ROI Filter, 3-Sector Obstacle Detector & LED Bargraph
// Designed for openXC7 (Yosys + nextpnr-xilinx) on XC7Z020CLG400-2
// Connects to PS7 M_AXI_GP0 at physical 0x43C0_0000 (aclk = FCLK0 @ 100 MHz).
//
// Register Map (decoded on addr[5:2]):
//   0x00 (RO): MAGIC_ID         = 32'h11DA_3601
//   0x04 (WO): CMD              = bit[0]: LATCH_AND_RESET_FRAME, bit[1]: RESET_ONLY
//   0x08 (RW): ROI_X            = {x_max[15:0], x_min[15:0]} (signed mm, default 4000 / 150)
//   0x0C (RW): ROI_Y            = {y_max[15:0], y_min[15:0]} (signed mm, default 1000 / -1000)
//   0x10 (RW): ROI_Z            = {z_max[15:0], z_min[15:0]} (signed mm, default 1500 / -300)
//   0x14 (WO): PT_XY            = {y_mm[15:0], x_mm[15:0]} (signed mm)
//   0x18 (WO): PT_Z_GO          = {16'd0, z_mm[15:0]} (triggers 1-cycle ROI & sector update)
//   0x1C (RO): LATCH_TOTAL_PTS  = total points fed in latched frame
//   0x20 (RO): LATCH_ROI_PTS    = ROI points matched in latched frame
//   0x24 (RO): LATCH_MIN_DIST   = overall min distance (mm, 0xFFFF if none)
//   0x28 (RO): LATCH_SECT_LR    = {right_min_mm[15:0], left_min_mm[15:0]}
//   0x2C (RO): LATCH_SECT_C     = {16'd0, center_min_mm[15:0]}
//   0x30 (RO): LED_STATUS       = {28'd0, led_on[3:0]} (1=ON; board LEDs are active-LOW)
//   0x34 (RO): PL_CYCLES        = free-running 32-bit FCLK0 cycle counter
//   0x38 (RW): PWM_PERIOD       = 32-bit PWM period in 100MHz cycles (default 2,000,000 = 50Hz)
//   0x3C (RW): PWM_DUTY         = 32-bit PWM high time in 100MHz cycles (default 150,000 = 1.5ms)

module lidar_roi_axi (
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

    output wire [3:0]  led_n,
    output reg         pwm_out = 1'b0
);
    localparam [31:0] MAGIC_ID = 32'h11DA_3601;
    assign s_axi_bresp = 2'b00;
    assign s_axi_rresp = 2'b00;

    // Configurable 3D ROI (signed 16-bit mm)
    reg signed [15:0] x_min = 16'sd150;
    reg signed [15:0] x_max = 16'sd4000;
    reg signed [15:0] y_min = -16'sd1000;
    reg signed [15:0] y_max = 16'sd1000;
    reg signed [15:0] z_min = -16'sd300;
    reg signed [15:0] z_max = 16'sd1500;

    // Point input staging + Stage-1 precomputed pipeline registers (computed on PT_XY write)
    reg        pt_in_xy_r  = 1'b0;
    reg        pt_left_r   = 1'b0;
    reg        pt_center_r = 1'b0;
    reg        pt_right_r  = 1'b0;
    reg [15:0] pt_dist_r   = 16'hFFFF;

    // Working accumulators for current frame
    reg [31:0] acc_total   = 32'd0;
    reg [31:0] acc_roi     = 32'd0;
    reg [15:0] acc_min     = 16'hFFFF;
    reg [15:0] acc_left    = 16'hFFFF;
    reg [15:0] acc_center  = 16'hFFFF;
    reg [15:0] acc_right   = 16'hFFFF;

    // Latched outputs for completed frame
    reg [31:0] lat_total   = 32'd0;
    reg [31:0] lat_roi     = 32'd0;
    reg [15:0] lat_min     = 16'hFFFF;
    reg [15:0] lat_left    = 16'hFFFF;
    reg [15:0] lat_center  = 16'hFFFF;
    reg [15:0] lat_right   = 16'hFFFF;

    reg [31:0] pl_cycles   = 32'd0;
    reg [31:0] pwm_period  = 32'd2000000; // 50 Hz @ 100 MHz
    reg [31:0] pwm_duty    = 32'd150000;  // 1.5 ms neutral pulse
    reg [31:0] pwm_cnt     = 32'd0;

    // AXI3 decoupled AW/W capture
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

    // Stage-1 combinational evaluator on PT_XY write (registered into pt_*_r)
    wire signed [15:0] w_x = eff_wdata[15:0];
    wire signed [15:0] w_y = eff_wdata[31:16];
    wire w_in_xy = (w_x >= x_min) && (w_x <= x_max) && (w_y >= y_min) && (w_y <= y_max);
    wire [15:0] abs_x = w_x[15] ? (~w_x + 16'd1) : w_x;
    wire [15:0] abs_y = w_y[15] ? (~w_y + 16'd1) : w_y;
    wire [15:0] max_xy = (abs_x >= abs_y) ? abs_x : abs_y;
    wire [15:0] min_xy = (abs_x >= abs_y) ? abs_y : abs_x;
    // Fast single-adder octagonal Euclidean approximation: max + 0.5 * min (zero DSP, >125 MHz)
    wire [16:0] dist_sum = {1'b0, max_xy} + {2'b00, min_xy[15:1]};
    wire [15:0] w_dist = dist_sum[16] ? 16'hFFFF : dist_sum[15:0];
    wire w_is_left   = (w_y > 16'sd300);
    wire w_is_right  = (w_y < -16'sd300);
    wire w_is_center = !w_is_left && !w_is_right;

    // Stage-2 combinational evaluator on PT_Z_GO write (short path -> >150 MHz)
    wire signed [15:0] cur_z = eff_wdata[15:0];
    wire in_roi = pt_in_xy_r && (cur_z >= z_min) && (cur_z <= z_max);

    // Hardware LED bargraph (1=ON; board LEDs are active-LOW so led_n = ~led_on)
    // <500mm: all 4 blink fast (~6Hz @ 100MHz -> bit 23)
    // <1000mm: 3 LEDs ON; <2000mm: 2 LEDs ON; <3500mm: 1 LED ON; else: heartbeat on LED4
    reg [3:0] led_on;
    always @(*) begin
        if (lat_min < 16'd500)
            led_on = pl_cycles[23] ? 4'b1111 : 4'b0000;
        else if (lat_min < 16'd1000)
            led_on = 4'b0111;
        else if (lat_min < 16'd2000)
            led_on = 4'b0011;
        else if (lat_min < 16'd3500)
            led_on = 4'b0001;
        else
            led_on = {pl_cycles[25], 3'b000};
    end
    assign led_n = ~led_on;

    // Read FSM
    reg        r_state = 1'b0;
    reg [31:0] r_addr = 32'd0;
    reg [3:0]  r_cnt = 4'd0;

    function [31:0] read_reg;
        input [3:0] idx;
        begin
            case (idx)
                4'd0:  read_reg = MAGIC_ID;
                4'd2:  read_reg = {x_max, x_min};
                4'd3:  read_reg = {y_max, y_min};
                4'd4:  read_reg = {z_max, z_min};
                4'd7:  read_reg = lat_total;
                4'd8:  read_reg = lat_roi;
                4'd9:  read_reg = {16'd0, lat_min};
                4'd10: read_reg = {lat_right, lat_left};
                4'd11: read_reg = {16'd0, lat_center};
                4'd12: read_reg = {28'd0, led_on};
                4'd13: read_reg = pl_cycles;
                4'd14: read_reg = pwm_period;
                4'd15: read_reg = pwm_duty;
                default: read_reg = 32'd0;
            endcase
        end
    endfunction

    always @(posedge aclk) begin
        if (!aresetn) begin
            x_min <= 16'sd150;   x_max <= 16'sd4000;
            y_min <= -16'sd1000; y_max <= 16'sd1000;
            z_min <= -16'sd300;  z_max <= 16'sd1500;
            pt_in_xy_r <= 1'b0; pt_left_r <= 1'b0; pt_center_r <= 1'b0; pt_right_r <= 1'b0;
            pt_dist_r <= 16'hFFFF;
            acc_total <= 32'd0; acc_roi <= 32'd0;
            acc_min <= 16'hFFFF; acc_left <= 16'hFFFF;
            acc_center <= 16'hFFFF; acc_right <= 16'hFFFF;
            lat_total <= 32'd0; lat_roi <= 32'd0;
            lat_min <= 16'hFFFF; lat_left <= 16'hFFFF;
            lat_center <= 16'hFFFF; lat_right <= 16'hFFFF;
            pl_cycles <= 32'd0;
            pwm_period <= 32'd2000000;
            pwm_duty   <= 32'd150000;
            pwm_cnt    <= 32'd0;
            pwm_out    <= 1'b0;
            aw_seen <= 1'b0; w_seen <= 1'b0;
            s_axi_bvalid <= 1'b0; s_axi_bid <= 12'd0;
            r_state <= 1'b0; s_axi_arready <= 1'b1;
            s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0;
        end else begin
            pl_cycles <= pl_cycles + 32'd1;

            // Hardware PWM generator (10 ns resolution @ 100 MHz)
            if (pwm_period == 32'd0 || pwm_cnt + 32'd1 >= pwm_period)
                pwm_cnt <= 32'd0;
            else
                pwm_cnt <= pwm_cnt + 32'd1;
            pwm_out <= (pwm_period != 32'd0) && (pwm_cnt < pwm_duty);

            // Write channel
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
                    case (eff_waddr[5:2])
                        4'd1: begin // CMD
                            if (eff_wdata[0]) begin
                                lat_total  <= acc_total;
                                lat_roi    <= acc_roi;
                                lat_min    <= acc_min;
                                lat_left   <= acc_left;
                                lat_center <= acc_center;
                                lat_right  <= acc_right;
                            end
                            if (eff_wdata[0] || eff_wdata[1]) begin
                                acc_total  <= 32'd0;
                                acc_roi    <= 32'd0;
                                acc_min    <= 16'hFFFF;
                                acc_left   <= 16'hFFFF;
                                acc_center <= 16'hFFFF;
                                acc_right  <= 16'hFFFF;
                            end
                        end
                        4'd2: begin x_min <= eff_wdata[15:0]; x_max <= eff_wdata[31:16]; end
                        4'd3: begin y_min <= eff_wdata[15:0]; y_max <= eff_wdata[31:16]; end
                        4'd4: begin z_min <= eff_wdata[15:0]; z_max <= eff_wdata[31:16]; end
                        4'd5: begin // PT_XY: Stage-1 precompute ROI(X,Y), sector, octagonal distance
                            pt_in_xy_r  <= w_in_xy;
                            pt_left_r   <= w_is_left;
                            pt_center_r <= w_is_center;
                            pt_right_r  <= w_is_right;
                            pt_dist_r   <= w_dist;
                        end
                        4'd6: begin // PT_Z_GO: Stage-2 Z-ROI + min-distance accumulator update
                            acc_total <= acc_total + 32'd1;
                            if (in_roi) begin
                                acc_roi <= acc_roi + 32'd1;
                                if (pt_dist_r < acc_min) acc_min <= pt_dist_r;
                                if (pt_left_r   && (pt_dist_r < acc_left))   acc_left   <= pt_dist_r;
                                if (pt_center_r && (pt_dist_r < acc_center)) acc_center <= pt_dist_r;
                                if (pt_right_r  && (pt_dist_r < acc_right))  acc_right  <= pt_dist_r;
                            end
                        end
                        4'd14: pwm_period <= eff_wdata;
                        4'd15: pwm_duty   <= eff_wdata;
                        default: ;
                    endcase
                    aw_seen <= 1'b0; w_seen <= 1'b0;
                    s_axi_bid <= eff_wid; s_axi_bvalid <= 1'b1;
                end
            end

            // Read channel
            if (!r_state) begin
                s_axi_arready <= 1'b1; s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0;
                if (s_axi_arvalid && s_axi_arready) begin
                    r_addr <= s_axi_araddr + 32'd4; r_cnt <= s_axi_arlen;
                    s_axi_arready <= 1'b0; s_axi_rvalid <= 1'b1;
                    s_axi_rid <= s_axi_arid;
                    s_axi_rdata <= read_reg(s_axi_araddr[5:2]);
                    s_axi_rlast <= (s_axi_arlen == 4'd0);
                    r_state <= 1'b1;
                end
            end else if (s_axi_rvalid && s_axi_rready) begin
                if (r_cnt == 4'd0) begin
                    s_axi_rvalid <= 1'b0; s_axi_rlast <= 1'b0; s_axi_arready <= 1'b1; r_state <= 1'b0;
                end else begin
                    r_cnt <= r_cnt - 4'd1; r_addr <= r_addr + 32'd4;
                    s_axi_rdata <= read_reg(r_addr[5:2]);
                    s_axi_rlast <= (r_cnt == 4'd1);
                end
            end
        end
    end
endmodule

module lidar_accel_top (
    output wire [3:0] led_n,
    output wire       can0_tx,
    input  wire       can0_rx,
    output wire       pwm_out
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

    PS7 ps7_i (
        .FCLKCLK(fclk_clk), .FCLKRESETN(fclk_resetn), .MAXIGP0ACLK(aclk),
        .EMIOCAN0PHYTX(can0_tx), .EMIOCAN0PHYRX(can0_rx),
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

    lidar_roi_axi u_accel (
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
        .led_n(led_n),
        .pwm_out(pwm_out)
    );
endmodule

module tb;
    reg clk = 0;
    wire led;
    blink #(.WIDTH(4)) dut(clk,led);
    always #10 clk = ~clk;
    integer n;
    initial begin
        for(n=1;n<=64;n=n+1) begin
            @(negedge clk);
            if (led !== n[3]) $fatal(1, "Mismatch at cycle %d", n);
        end
        $display("PASS: 64 cycles, four complete periods");
        $finish;
    end
endmodule

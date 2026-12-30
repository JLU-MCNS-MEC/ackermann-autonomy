module blink #(parameter WIDTH = 25) (input wire clk, output wire led);
    reg [WIDTH-1:0] count = 0;
    always @(posedge clk) count <= count + 1'b1;
    assign led = count[WIDTH-1];
endmodule

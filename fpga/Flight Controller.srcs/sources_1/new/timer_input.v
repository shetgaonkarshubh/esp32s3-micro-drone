`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 10/18/2026 12:05:16 PM
// Design Name: 
// Module Name: timer_input
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module timer_input #(
    parameter BITS = 4                      // Bus width for the counter and comparator
)(
    input                  clk,
    input                  reset_n,
    input                  enable,
    input       [BITS-1:0] FINAL_VALUE,     // Run-time configurable terminal count
    output                 done             // 1-cycle terminal count tick
);
    reg [BITS-1:0] Q_reg, Q_next;
    // 1. Sequential State Register
    always @(posedge clk, negedge reset_n) begin
        if (~reset_n)
            Q_reg <= {BITS{1'b0}};
        else if (enable)
            Q_reg <= Q_next;
    end
    // 2. Terminal Count Comparator
    assign done = (Q_reg == FINAL_VALUE);
    // 3. Combinational Next-State Logic
    always @(*) begin
        if (done)
            Q_next = {BITS{1'b0}};          // Rollover to 0 on reaching target
        else
            Q_next = Q_reg + 1'b1;          // Increment count
    end

endmodule

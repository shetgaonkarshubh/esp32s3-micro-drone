`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 12/02/2026 10:02:39 PM
// Design Name: 
// Module Name: FIFO_Buffer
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


module FIFO_Buffer
#(parameter ADDR_WIDTH=4 , DATA_WIDTH=8)(
input clk,
input reset_n,
input rd_en,
input wr_en,
output full,
output empty,
input [DATA_WIDTH-1:0]d_in,
output reg [DATA_WIDTH-1:0]d_out
    );
    
   localparam DEPTH = 1 << ADDR_WIDTH;
    reg [DATA_WIDTH-1:0] memory [0:DEPTH-1];
    reg [ADDR_WIDTH-1:0] wr_ptr, rd_ptr;
    reg [ADDR_WIDTH:0]count;
    wire wr_ok;
    wire rd_ok;
    
    
    // Keep RAM write logic clocked separately from the resettable pointers.
    // The memory contents are invalidated by resetting count and pointers.
    always @(posedge clk) begin
        if (reset_n && wr_ok)
            memory[wr_ptr] <= d_in;
    end

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            wr_ptr <= 0;
        else if (wr_ok)
            wr_ptr <= wr_ptr + 1'b1;
    end

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n)
            count <= 0;
        else if (rd_ok && !wr_ok)
            count <= count - 1'b1;
        else if (wr_ok && !rd_ok)
            count <= count + 1'b1;
    end

    assign wr_ok = wr_en && !full;
    assign rd_ok = rd_en && !empty;

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            rd_ptr <= 0;
            d_out <= 0;
        end else if (rd_ok) begin
            d_out <= memory[rd_ptr];
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

    assign empty = (count==0);
    assign full  = (count==DEPTH);
  
endmodule


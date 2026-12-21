`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 11/06/2026 07:23:00 PM
// Design Name: 
// Module Name: UART_Receiver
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


module UART_Receiver
#(parameter DBITS=8, SB_TICK=16, PARITY_ENABLE=1)(
input rx,
input clk, reset_n,
input s_tick,
output reg parityBitR,
output reg rx_done_tick,
output [DBITS-1:0]rx_dout,
output ParityError
    );
    
    localparam idle=0,start=1,
               data=2,stop=3,
               parity=4;
    reg [2:0] state_reg, state_next;          // to handle the states
    reg [3:0] s_reg, s_next;                  // to handle the Baud Rate(16 per bit duraton)
    reg [$clog2(DBITS)-1:0]n_reg, n_next;      // to keep track of the incoming bits  (no. of bits)
    reg [DBITS-1:0] b_reg, b_next;             // to handle recieved bits
    reg p_reg,p_next;
    
    always@(posedge clk, negedge reset_n)
    begin
    if(~reset_n)
    begin
    state_reg<=idle;
    s_reg<=0;
    n_reg<=0;   
    b_reg<=0;
    p_reg<=0;
    end
    else begin
    state_reg<=state_next;
    s_reg<=s_next;  
    n_reg<=n_next; 
    b_reg<=b_next;
    p_reg<=p_next;
    end
    end
    
    always @(*)
    begin
        state_next = state_reg;
        s_next = s_reg;  
        n_next = n_reg; 
        b_next = b_reg;
        rx_done_tick = 1'b0;
        p_next=p_reg;
        parityBitR = p_reg;
        
        case(state_reg)
            idle: begin
                if(rx == 0) begin 
                    state_next = start;
                    s_next = 0;
                end 
            end
            
            start: begin
            if(s_tick == 1) begin
            if(s_reg == 7) begin
            s_next = 0;
             n_next = 0;
             state_next = rx ? idle : data;
             end else begin
             s_next = s_reg + 1;
                    end
                end
            end
            
            data: begin
    if(s_tick == 1) begin
        if(s_reg == 15) begin
    s_next = 0;
    b_next = {rx, b_reg[DBITS-1:1]};  //shift right
    if (n_reg == (DBITS-1)) begin
        state_next = PARITY_ENABLE ? parity : stop;
   end else begin
       n_next = n_reg + 1;
         end 
     end else begin
         s_next = s_reg + 1;
     end
       end
   end
   parity: begin
   if(s_tick==1) begin
   if(s_reg==15) begin
   state_next=stop;
   s_next=0;
   p_next=rx;
   end else begin
   s_next=s_reg+1;
   end
           end
            end
            stop: begin
    if(s_tick == 1) begin
    if(s_reg == (SB_TICK-1)) begin 
    rx_done_tick = rx && (!PARITY_ENABLE || (p_reg == ^b_reg));
    state_next = idle; 
    end else begin
            s_next = s_reg + 1;
        end
                end
            end
        endcase
    end
    assign ParityError=PARITY_ENABLE && (p_reg != ^b_reg);
    assign rx_dout = b_reg;

endmodule

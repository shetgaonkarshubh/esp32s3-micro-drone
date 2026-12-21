`timescale 1ns / 1ps

module CRC_Checker (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       crc_init,   // 1-cycle pulse to reset CRC to 0x00
    input  wire       crc_en,     // 1-cycle pulse when data_in is valid
    input  wire [7:0] data_in,
    output reg  [7:0] crc_out
);

    function [7:0] next_crc8;
        input [7:0] crc_cur;
        input [7:0] data_byte;
        integer i;
        reg [7:0] tmp;
        begin
            tmp = crc_cur ^ data_byte;
            for (i = 0; i < 8; i = i + 1) begin
                if (tmp[7])
                    tmp = {tmp[6:0], 1'b0} ^ 8'h07;
                else
                    tmp = {tmp[6:0], 1'b0};
            end
            next_crc8 = tmp;
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            crc_out <= 8'h00;
        end else if (crc_init) begin
            crc_out <= 8'h00;
        end else if (crc_en) begin
            crc_out <= next_crc8(crc_out, data_in);
        end
    end

endmodule

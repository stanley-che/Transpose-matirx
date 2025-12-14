`timescale 1ns/1ps
`default_nettype none

// ============================================================
// 1) APB registers + 64-bit TX write port (2x32b -> 64b)
//    addr map:
//      0x00 CONTROL  [0]=EN, [15:8]=DIV, [17:16]=WL_SEL
//      0x04 TXDATA   (write-only) left then right -> one 64b
//      0x08 INT_EN   [0]=empty,[1]=full,[2]=underrun
//      0x0C STATUS   [0]=empty,[1]=full,[2]=underrun (sticky)
//      0x10 INT_CLR  W1C: [2]=underrun
// ============================================================
module I2S_REG_APB
(
	input  wire p_clk,
	input  wire p_rst_n,
	input  wire p_sel,
	input  wire p_en,
	input  wire p_write,
	input  wire [7:0]p_addr,
	input  wire [31:0]p_wData,
	output wire [31:0]p_rData,
	output wire p_ready,
	//crtl
	output reg en,
	output reg [7:0]div,//divider frequency
	output reg [1:0]wl_sel,//00=16,01=24,02=32
	output reg [2:0]int_en,//[0]=empty,[1]=full,[2]=underrun
	input  wire FIFO_empty,
	input  wire FIFO_full,
	input  wire underrun_sticky,
	output reg irq,
	//64 bits write push(left,push)
	output wire tx_valid,
	output wire [63:0]tx_data,
	input wire tx_ready 
);
	//control reg
	reg [2:0]status_sticky;//[2]=underrun sticky
	reg [31:0]     rdata_q;
	reg           pready_r;
	assign p_rData=rdata;
	assign p_ready=pready_r;
	wire apb_access=p_sel & p_en;
	wire apb_wr =apb_access & p_write;
	wire apb_rd =apb_access & ~p_write;
	//words bits
	reg[5:0]word_bit;	
	always @(*)begin
		case(wl_sel)
			2'b00:  word_bit=6'd16;
			2'b01:  word_bit=6'd24;
			2'b10:  word_bit=6'd32;
			default:word_bit=6'd16;
		endcase
	end
	// compose two 32b writes into one 64b
	reg 		half_valid;
	reg [31:0]	 half_data;	
	//APB
	always @(posedge clk or negedge p_rst_n)begin
		if(!prst_n)begin
			//reset to 0 to every parameter
			en<=1'b0;div<=8'd10;wl_sel<=2'b00;int_en<=3'b000;
		end else begin
			
		end
	end	
endmodule


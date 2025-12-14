`timescale 1ns/1ps
`default_nettype none
//-------------------------------------
//APB REG
//READ TILL 0X04 TRIGGER POP
//64 BITS  DIVIDE TO 32 BITS TO CPU
//-------------------------------------
module i2s_regs_apb_rx#(
	parameter integer 		  ADDR_W=8,
	parameter integer 	Half_Data_W=32,
	parameter integer 	 time_divide=8,
	parameter integer     	ws_sel_W=2,
	parameter integer	  	int_en_W=3,
	parameter integer      	 Data_W=64,
	parameter integer 		status_W=3
)(
	input wire 					   pclk,
	input wire 					 prst_n,
	input wire 					   psel,
	input wire 					penable,
	input wire 					 pwrite,
	input wire  	  [ADDR_W-1:0]paddr,
	input wire  [Half_Data_W-1:0]pwdata,
	output wire [Half_Data_W-1:0]prdata,
	output wire 				 pready,
	//status from ring
	input wire 				 fifo_empty,
	input wire 				  fifo_full,
	input wire 			 overrun_sticky,
	//control out
	output reg 						 en,
	output reg 	   [time_divide-1:0]div,
	output reg 	   [ws_sel_W-1:0]wl_sel,
	output reg 	   [int_en_W-1:0]int_en,
	output reg 						irq,
	//POP into in ring
	output reg 					pop_req,
	input wire 				  pop_valid,
	input wire 	   [Data_W-1:0]pop_data
);

	wire apb_acc=  psel & penable;
	wire apb_wr =  apb_acc&pwrite;
	wire apb_rd =apb_acc &~pwrite;
	reg [Half_Data_W-1:0] rdata_q;
	reg 				 pready_r;
	assign prdata=		  rdata_q;
	assign pready=		 pready_r;
	//read back twice to keep the 64b of pop   
	reg hold_valid;
	reg [Data_W-1:0]hold_data;
	reg next_is_H;//READ ORDER LOW32 HIGH 32 SWITCH EVERYTIMES
	//STICKY MIRROR
	reg [status_W-1:0]status_sticky;
	//main stage
	always @(posedge pclk or negedge prst_n)begin
		if(!prst_n)begin
			en			 <=	 1'b0;
			div			 <=	 8'd0;
			wl_sel		 <=	2'b00;
			int_en		 <=3'b000;
			irq			 <=	 1'b0;
			pop_req		 <=	 1'b0;
			rdata_q		 <=	32'd0;
			pready_r	 <=	 1'b0;
			hold_valid	 <=	 1'b0;
			hold_data	 <=	64'd0;
			next_is_H	 <=	 1'b0;
			status_sticky<=3'b000;
		end else begin
			pready_r<=1'b1;
			pop_req<=1'b0;
			if(overrun_sticky)status_sticky[2]<=1'b1;//mirror sticky
			if(pop_valid)begin
				//if pop is valid handle pop
				hold_data <=	pop_data;
				hold_valid<=		1'b1;
				next_is_H <=		1'b0;
			end
			//write
			if(apb_wr)begin
				//if the apb detect judge the case by the address
				//addr=0:
				//addr=8:
				//addr=16
				case(paddr)
					8'h00:begin
						en	  <=	pwdata[0];
						div	  <= pwdata[15:8];
						wl_sel<=pwdata[17:16];
					end
					8'h08:int_en<=pwdata[2:0];
					8'h10:if(pwdata[2])status_sticky[2] <= 1'b0;
					default:;
				endcase
			end
			//reads
			if(apb_rd)begin
				case(paddr)
					8'h00:rdata_q<={14'd0,wl_sel,div,7'd0,en};
					8'h04:begin
						if(!hold_valid)begin
							//no buffer =>trigger to pop,pull the pready=0 and wait the data return  back
							pop_req <= 1'b1;
							pready_r<= 1'b0;
							rdata_q <=32'd0; 
						end else begin
							//with data: turn low before turn high 
							if(!next_is_H)begin
								rdata_q  <=hold_data[31:0];
								next_is_H<=			  1'b1;
							end else begin
								rdata_q   <=hold_data[63:32];
								next_is_H <=	   	    1'b0;
								hold_valid<=			1'b0;//pop finished
							end
						end
					end
					
					8'h08:  rdata_q<=								  {29'd0,int_en};
					8'h0c:  rdata_q<=  {29'd0,status_sticky[2],fifo_full,fifo_empty};
					8'h10:  rdata_q<=										   32'd0;
					default:rdata_q<=										   32'd0;
				endcase
			end
			//IRQ(level)
			irq<=(int_en[0]&fifo_empty)|(int_en[1]&fifo_full)|(int_en[2]&status_sticky[2]);
		end
	end
endmodule
`default_nettype wire

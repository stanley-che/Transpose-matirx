`timescale 1ns/1ps
`default_nettype none
module I2S_TOP#(
	parameter integer 		  ADDR_W=8,
	parameter integer 	 time_divide=8,
	parameter integer     	ws_sel_W=2,
	parameter integer	  	int_en_W=3,
	parameter integer 		status_W=3,	
	parameter integer   Half_Data_W=32,//half wd data width
	parameter integer     bits_cnt_W=6,
	parameter integer 		   	  NB=4,//bank of sram
	parameter integer 			   M=8,
	parameter integer        Data_W=64
)(
	//APB3-LITE
	input  wire 				   pclk,
	input  wire 				 prst_n,
	input  wire 				   psel,
	input  wire 				penable,
	input  wire 				 pwrite,
	input  wire 	  [ADDR_W-1:0]paddr,
	input  wire [Half_Data_W-1:0]pwdata,
	output wire [Half_Data_W-1:0]prdata,
	output wire 				 pready,
	//I2S pin (inputs for RX)
	input  wire 				 sck_in,
	input  wire 				  ws_in,
	input  wire 				  sd_in,
	//IRQ
	output wire 					irq
);
	//wires
	wire 							 en;
	wire [time_divide-1:0]			div;
	wire [ws_sel_W-1:0]			 wl_sel;
	wire [int_en_W-1:0]			 int_en;//unuse at top
	//rings status
	wire fifo_empty,fifo_full,overrun_sticky;
	//pop handshake between regs and ring
	wire 			  pop_req,pop_valid;
	wire [Data_W-1:0]		   pop_data;
	//64b frame from RX core into rings
	wire 					 rx64_valid;
	wire[Data_W-1:0]		  rx64_data;
	//RX CORE
	i2s_rx_core#(
		.ws_sel_W(ws_sel_W),.Data_W(Data_W),
		.Half_Data_W(Half_Data_W),.bits_cnt_W(bits_cnt_W)	
	)u_core(
		.pclk(pclk),.prst_n(prst_n),.en(en),.ws_sel(wl_sel),
		.sck_in(sck_in),.ws_in(ws_in),.sd_in(sd_in),
		.rx64_valid(rx64_valid),.rx64_data(rx64_data)
		
	);
	//RING+BANK SRAM
	wire req_v,req_we;
	wire [ADDR_W-1:0]Req_addr;
	wire [Data_W-1:0]Req_wData;
	wire [Data_W-1:0]Rsp_rData;
	wire req_ready;
	wire rsp_v;

	i2s_ringbuf_sram_rx#(
		.NB(NB),.ADDR_W(ADDR_W),.M(M),.Data_W(Data_W)	
	)u_ringbuf_sram_rx(
		.pclk(pclk),.prst_n(prst_n),.rx64_valid(rx64_valid),
		.rx64_data(rx64_data),.pop_req(pop_req),.pop_data(pop_data),
		.pop_valid(pop_valid),.fifo_empty(fifo_empty),.fifo_full(fifo_full),
		.overrun_sticky(overrun_sticky),.req_v(req_v),.req_we(req_we),
		.Req_addr(Req_addr),.Req_wData(Req_wData),.req_ready(req_ready),
		.Rsp_rData(Rsp_rData),.rsp_v(rsp_v)
	);

	//bank sram
	bank_sram #(
		.NB(NB),.ADDR_W(ADDR_W),.Data_W(Data_W),.M(M)
	)u_sram(
		.clk(pclk), .rst_n(prst_n),
    	.req_v(req_v), .req_we(req_we),
    	.Req_addr(Req_addr), .Req_wData(Req_wData),
    	.req_ready(req_ready), .Rsp_rData(Rsp_rData), 
		.rsp_v(rsp_v)
	);
	
	//APB regs
	i2s_regs_apb_rx#(
		.ADDR_W(ADDR_W),.Half_Data_W(Half_Data_W),.time_divide(time_divide),
		.ws_sel_W(ws_sel_W),.int_en_W(int_en_W),.Data_W(Data_W),.status_W(status_W)
	)
	u_APB(
		.pclk(pclk),.prst_n(prst_n),.psel(psel),.penable(penable),.pwrite(pwrite),
		.paddr(paddr),.pwdata(pwdata),.prdata(prdata),.pready(pready),
		.fifo_empty(fifo_empty),.fifo_full(fifo_full),.overrun_sticky(overrun_sticky),
		.en(en),.div(div),.wl_sel(wl_sel),.int_en(int_en),.irq(irq),
		.pop_req(pop_req),.pop_valid(pop_valid),.pop_data(pop_data)
	);
	
endmodule
`default_nettype wire

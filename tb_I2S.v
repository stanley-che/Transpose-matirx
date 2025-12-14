`timescale 1ns/1ps
`default_nettype none

// -----------------------------------------------------------------------------
// Testbench for I2S_TOP
// -----------------------------------------------------------------------------
module tb_I2S_TOP;
  // Parameters
  localparam ADDR_W       = 8;
  localparam time_divide  = 8;
  localparam ws_sel_W     = 2;
  localparam int_en_W     = 3;
  localparam status_W     = 3;
  localparam Half_Data_W  = 32;
  localparam bits_cnt_W   = 6;
  localparam NB           = 4;
  localparam M            = 2;
  localparam Data_W       = 64;

  // DUT I/O
  reg                      pclk;
  reg                      prst_n;

  // APB3-Lite
  reg                      psel;
  reg                      penable;
  reg                      pwrite;
  reg  [ADDR_W-1:0]        paddr;
  reg  [Half_Data_W-1:0]   pwdata;
  wire [Half_Data_W-1:0]   prdata;
  wire                     pready;

  // I2S pins
  reg                      sck_in;
  reg                      ws_in;
  reg                      sd_in;

  // IRQ
  wire                     irq;

  // Instantiate DUT
  I2S_TOP #(
    .ADDR_W(ADDR_W), .time_divide(time_divide), .ws_sel_W(ws_sel_W),
    .int_en_W(int_en_W), .status_W(status_W), .Half_Data_W(Half_Data_W),
    .bits_cnt_W(bits_cnt_W), .NB(NB), .M(M), .Data_W(Data_W)
  ) dut (
    .pclk(pclk), .prst_n(prst_n),
    .psel(psel), .penable(penable), .pwrite(pwrite),
    .paddr(paddr), .pwdata(pwdata), .prdata(prdata), .pready(pready),
    .sck_in(sck_in), .ws_in(ws_in), .sd_in(sd_in),
    .irq(irq)
  );

  // Clock: 10ns period (=100 MHz)
  initial pclk = 0;
  always #5 pclk = ~pclk;

  // I2S sck helper: make sck_in slower than pclk, but aligned to pclk edges
  // We'll toggle sck_in every N pclk cycles
  integer sck_div = 8; // sck = 100MHz / (2*sck_div) = 12.5 MHz (example)
  integer sck_cnt;

  always @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      sck_cnt <= 0;
      sck_in  <= 0;
    end else begin
      if (sck_cnt == sck_div-1) begin
        sck_cnt <= 0;
        sck_in  <= ~sck_in;
      end else begin
        sck_cnt <= sck_cnt + 1;
      end
    end
  end

  // ---------------- APB Tasks ----------------
  task apb_idle;
    begin
      psel   = 1'b0;
      penable= 1'b0;
      pwrite = 1'b0;
      paddr  = '0;
      pwdata = '0;
      @(posedge pclk);
    end
  endtask

  task apb_write(input [ADDR_W-1:0] addr, input [Half_Data_W-1:0] data);
    begin
      @(posedge pclk);
      psel   <= 1'b1; pwrite <= 1'b1; penable <= 1'b0;
      paddr  <= addr; pwdata <= data;
      @(posedge pclk);
      penable <= 1'b1;
      @(posedge pclk);
      // In this design pready is level-high most of time; one cycle is enough
      psel   <= 1'b0; penable <= 1'b0; pwrite <= 1'b0;
    end
  endtask

  // Blocking read: waits until pready=1 then samples prdata
  task apb_read(input [ADDR_W-1:0] addr, output [Half_Data_W-1:0] data_o);
    begin
      @(posedge pclk);
      psel   <= 1'b1; pwrite <= 1'b0; penable <= 1'b0;
      paddr  <= addr;
      @(posedge pclk);
      penable <= 1'b1;
      // Wait until pready becomes 1 (regs may drop pready when pop_req triggers)
      while (pready !== 1'b1) @(posedge pclk);
      data_o = prdata;
      @(posedge pclk);
      psel   <= 1'b0; penable <= 1'b0;
    end
  endtask

  // Read 64-bit pop window at 0x04 (two 32b reads, L then H)
  task apb_pop64(output [63:0] data64);
    reg [31:0] lo, hi;
    begin
      apb_read(8'h04, lo);
      apb_read(8'h04, hi);
      data64 = {hi, lo};
    end
  endtask

  // ------------- I2S Stimulus Helpers -------------
  // Pack function that mimics DUT shifter behavior (MSB-first, shift-left, inject bit into LSB)
  function [31:0] i2s_pack_shiftleft_msbfirst(input integer word_bits, input [31:0] sample);
    integer i;
    reg [31:0] acc;
    begin
      acc = 32'd0;
      for (i = word_bits-1; i >= 0; i = i - 1) begin
        acc = {acc[30:0], sample[i]}; // push MSB-first bit into LSB
      end
      i2s_pack_shiftleft_msbfirst = acc;
    end
  endfunction

  // Drive one stereo frame (Left then Right), honoring I2S rule:
  // WS edge -> wait 1 sck edge -> start outputting MSB-first
  task drive_i2s_frame(
    input integer word_bits,        // 16/24/32
    input [31:0] left_in,
    input [31:0] right_in
  );
    integer i;
    begin
      // Enter Left channel: WS = 0
      ws_in <= 1'b0;
      // I2S alignment: edge occurred -> wait one sck rising edge before first bit
      @(negedge sck_in); @(negedge pclk); // ensure sampled
		
      // Send LEFT MSB-first for word_bits clocks
      for (i = word_bits-1; i >= 0; i = i - 1) begin
        sd_in <= left_in[i];
        @(negedge sck_in); @(negedge pclk);
      end

      // Switch to Right channel: WS = 1
      ws_in <= 1'b1;
      @(negedge sck_in); @(negedge pclk);
      for (i = word_bits-1; i >= 0; i = i - 1) begin
        sd_in <= right_in[i];
        @(negedge sck_in); @(negedge pclk);
      end

      // Prepare for next frame: toggle WS back to 0 between frames
      ws_in <= 1'b0;
      sd_in <= 1'b0;
      // small gap
      repeat (8) @(posedge pclk);
    end
  endtask

  // ---------------- Test Sequence ----------------
  reg [31:0] rdata32;
  reg [63:0] popped;
  integer    i;
	reg [31:0] L16, R16;
	reg [31:0] L16_packed, R16_packed;
	reg [31:0] L24, R24;
	reg [31:0] L24_packed, R24_packed;
	reg [31:0] L32, R32;
	reg [31:0] L32_packed, R32_packed;
  // Convenience to set CTRL at 0x00: {14'd0, wl_sel[1:0], div[7:0], 7'd0, en}
  function [31:0] pack_ctrl(input bit en, input [7:0] div, input [1:0] wl_sel);
    pack_ctrl = {14'd0, wl_sel, div, 7'd0, en};
  endfunction

  initial begin
    // Init
    psel   = 0; penable = 0; pwrite = 0; paddr = '0; pwdata = '0;
    sck_in = 0; ws_in = 0; sd_in = 0;
	$dumpfile("i2s_top_tb.vcd");      // VCD 檔名
  $dumpvars(0, tb_I2S_TOP);         // 0=全展開；可改成 1/2 控制深度
    prst_n = 0;
    repeat (10) @(posedge pclk);
    prst_n = 1;
    repeat (5) @(posedge pclk);

    // Enable IRQ bits for demo (empty/full/overrun)
    apb_write(8'h08, 32'h0000_0007); // int_en[2:0] = 3'b111

    // ---------------- Case A: 16-bit words ----------------
    // Set en=1, div=8'h04 (don't care here), wl_sel=2'b00 => 16-bit
    apb_write(8'h00, pack_ctrl(1'b1, 8'h04, 2'b00));

    // Prepare stimulus samples
    // Note: only low word_bits are meaningful; we pass them in MSB-first on the I2S line.
    
    L16 = 32'h0000_1234;
    R16 = 32'h0000_ABCD;

    // Send 2 frames
    drive_i2s_frame(16, L16, R16);
    drive_i2s_frame(16, L16+1, R16+1);

    // Pop first 64b
    apb_pop64(popped);
    $display("[16b] Popped = 0x%016h", popped);
	
    // Compute expected according to DUT shifter behavior
    
    L16_packed = i2s_pack_shiftleft_msbfirst(16, L16);
    R16_packed = i2s_pack_shiftleft_msbfirst(16, R16);
    if (popped !== {L16_packed, R16_packed}) begin
      $error("[16b] Mismatch! got=0x%016h exp=0x%08h_%08h",
             popped, L16_packed, R16_packed);
    end else begin
      $display("[16b] Match OK: {L,R} = {0x%08h, 0x%08h}", L16_packed, R16_packed);
    end

    // Pop second 64b
    apb_pop64(popped);
    L16_packed = i2s_pack_shiftleft_msbfirst(16, L16+1);
    R16_packed = i2s_pack_shiftleft_msbfirst(16, R16+1);
    if (popped !== {L16_packed, R16_packed}) begin
      $error("[16b-2] Mismatch! got=0x%016h exp=0x%08h_%08h",
             popped, L16_packed, R16_packed);
    end else begin
      $display("[16b-2] Match OK.");
    end

    // ---------------- Case B: 24-bit words ----------------
    apb_write(8'h00, pack_ctrl(1'b1, 8'h04, 2'b01)); // wl_sel=2'b01 => 24-bit
    
    L24 = 32'h00_56_78_9A; // only low 24 bits used
    R24 = 32'h00_DE_AD_BE;

    drive_i2s_frame(24, L24, R24);
    apb_pop64(popped);
    
    L24_packed = i2s_pack_shiftleft_msbfirst(24, L24);
    R24_packed = i2s_pack_shiftleft_msbfirst(24, R24);
    if (popped !== {L24_packed, R24_packed}) begin
      $error("[24b] Mismatch! got=0x%016h exp=0x%08h_%08h",
             popped, L24_packed, R24_packed);
    end else $display("[24b] Match OK.");

    // ---------------- Case C: 32-bit words ----------------
    apb_write(8'h00, pack_ctrl(1'b1, 8'h04, 2'b10)); // wl_sel=2'b10 => 32-bit
    
    L32 = 32'h1357_9BDF;
    R32 = 32'h2468_ACF0;

    drive_i2s_frame(32, L32, R32);
    apb_pop64(popped);
    
    L32_packed = i2s_pack_shiftleft_msbfirst(32, L32);
    R32_packed = i2s_pack_shiftleft_msbfirst(32, R32);
    if (popped !== {L32_packed, R32_packed}) begin
      $error("[32b] Mismatch! got=0x%016h exp=0x%08h_%08h",
             popped, L32_packed, R32_packed);
    end else $display("[32b] Match OK.");

    // ---------------- Status reads (optional) ----------------
    apb_read(8'h0C, rdata32); // {29'd0, overrun_sticky, fifo_full, fifo_empty}
    $display("[Status] 0x0C = 0x%08h (E=%0d F=%0d O=%0d)",
      rdata32, rdata32[0], rdata32[1], rdata32[2]);

    // Try overrun: push many frames without popping
    apb_write(8'h00, pack_ctrl(1'b1, 8'h04, 2'b00)); // back to 16-bit
    for (i=0; i<300; i=i+1) begin
      drive_i2s_frame(16, 32'(i), 32'(~i));
    end
    // Mirror sticky will latch if ring overflowed
    apb_read(8'h0C, rdata32);
    $display("[Status after spam] 0x0C = 0x%08h (E=%0d F=%0d O=%0d)",
      rdata32, rdata32[0], rdata32[1], rdata32[2]);

    // Clear overrun sticky via 0x10 bit2
    apb_write(8'h10, 32'h0000_0004);
    apb_read(8'h0C, rdata32);
    $display("[Status after clear] 0x0C = 0x%08h", rdata32);

    $display("TB done.");
    #100;
    $finish;
  end
endmodule
`default_nettype wire


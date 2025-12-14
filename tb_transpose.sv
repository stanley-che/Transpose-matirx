`timescale 1ns/1ps
`default_nettype none

module tb_top_transpose;

  // ====== Parameters (small, easy to read) ======
  localparam integer NRows   = 3;
  localparam integer NCols   = 4;
  localparam integer NB      = 2;     // power of two; low bits = bank id
  localparam integer ADDR_W  = 8;
  localparam integer Data_W  = 16;

  // ====== DUT I/O ======
  reg  clk;
  reg  rst_n;
  reg  start;
  wire done;

  // ====== Clock / Reset ======
  initial begin
    clk = 1'b0;
    forever #5 clk = ~clk;   // 100 MHz
  end

  initial begin
    rst_n = 1'b0;
    start = 1'b0;
    repeat (5) @(posedge clk);
    rst_n = 1'b1;
  end

  // ====== DUT ======
  top_transpose #(
    .NRows(NRows), .NCols(NCols),
    .STRIDE(NCols),   // A 的 stride（DUT 內部要用 B 的 stride = NRows）
    .NB(NB), .ADDR_W(ADDR_W), .Data_W(Data_W)
  ) dut (
    .clk(clk), .rst_n(rst_n),
    .start(start), .done(done)
  );

  // ====== Utils ======
  function integer clog2;
    input integer value; integer i;
    begin
      clog2 = 0;
      for (i = value-1; i > 0; i = i >> 1) clog2 = clog2 + 1;
    end
  endfunction

  localparam integer BANK_W       = clog2(NB);
  localparam integer INBANK_AW    = ADDR_W - BANK_W;
  localparam integer INBANK_DEPTH = (1 << INBANK_AW);

  // A/B 各自 stride 的線性位址
  localparam integer STRIDE_A = NCols;
  localparam integer STRIDE_B = NRows;

  function [ADDR_W-1:0] lin_addr_A;
    input integer row, col; reg [ADDR_W-1:0] t;
    begin t = row * STRIDE_A; lin_addr_A = t + col; end
  endfunction

  function [ADDR_W-1:0] lin_addr_B;
    input integer row, col; reg [ADDR_W-1:0] t;
    begin t = row * STRIDE_B; lin_addr_B = t + col; end
  endfunction

  // 測試資料：A[row][col] = {row,col}（低 8-bit）
  function [Data_W-1:0] make_val;
    input integer row, col;
    begin
      make_val = { {(Data_W-8){1'b0}}, row[3:0], col[3:0] };
    end
  endfunction

  // ====== Waveform ======
  initial begin
    $dumpfile("wave.vcd");
    $dumpvars(0, tb_top_transpose);
  end

  // ====== Pretty print helpers (NB=2 fixed case) ======
  function [Data_W-1:0] peek_A;
    input [ADDR_W-1:0] addr;
    reg [ADDR_W-1:0] abin; reg [BANK_W-1:0] bid;
    begin
      bid  = addr[BANK_W-1:0];
      abin = addr >> BANK_W;
      case (bid)
        0: peek_A = dut.u_mem_A.G_BANK[0].u_sram_single.Mem[abin];
        1: peek_A = dut.u_mem_A.G_BANK[1].u_sram_single.Mem[abin];
        default:  peek_A = {Data_W{1'bx}};
      endcase
    end
  endfunction

  function [Data_W-1:0] peek_B;
    input [ADDR_W-1:0] addr;
    reg [ADDR_W-1:0] abin; reg [BANK_W-1:0] bid;
    begin
      bid  = addr[BANK_W-1:0];
      abin = addr >> BANK_W;
      case (bid)
        0: peek_B = dut.u_mem_B.G_BANK[0].u_sram_single.Mem[abin];
        1: peek_B = dut.u_mem_B.G_BANK[1].u_sram_single.Mem[abin];
        default:  peek_B = {Data_W{1'bx}};
      endcase
    end
  endfunction

  task print_matrix_A;
    integer r,c; reg [Data_W-1:0] v;
    begin
      $display("\n[TB] ------ A (row-major) ------");
      for (r=0; r<NRows; r=r+1) begin
        $write("A[%0d]: ", r);
        for (c=0; c<NCols; c=c+1) begin
          v = peek_A(lin_addr_A(r,c));
          $write("%0d%s", v[7:0], (c==NCols-1) ? "" : " ");
        end
        $write("\n");
      end
    end
  endtask

  task print_matrix_B;
    integer r,c; reg [Data_W-1:0] v;
    begin
      $display("\n[TB] ------ B (after transpose) ------");
      for (r=0; r<NCols; r=r+1) begin
        $write("B[%0d]: ", r);
        for (c=0; c<NRows; c=c+1) begin
          v = peek_B(lin_addr_B(r,c));
          $write("%0d%s", v[7:0], (c==NRows-1) ? "" : " ");
        end
        $write("\n");
      end
    end
  endtask

  // ====== 初始化：預載 A、清空 B（per-bank，索引常數） ======
  integer init_done_cnt = 0;

  genvar gb;
  generate
    for (gb=0; gb<NB; gb=gb+1) begin : TB_BANK_INIT
      integer r, c, addr, addr_in_bank;
      initial begin
        @(posedge rst_n);
        @(posedge clk);

        // preload A
        for (r=0; r<NRows; r=r+1) begin
          for (c=0; c<NCols; c=c+1) begin
            addr = lin_addr_A(r,c);
            if ((addr & ((1<<BANK_W)-1)) == gb) begin
              addr_in_bank = addr >> BANK_W;
              if (addr_in_bank < INBANK_DEPTH) begin
                dut.u_mem_A.G_BANK[gb].u_sram_single.Mem[addr_in_bank] = make_val(r,c);
                // $display("[TB][INIT] A(%0d,%0d)=%0d @bank=%0d addr_in=%0d", r,c, make_val(r,c), gb, addr_in_bank);
              end
            end
          end
        end

        // clear B
        for (addr_in_bank=0; addr_in_bank<INBANK_DEPTH; addr_in_bank=addr_in_bank+1)
          dut.u_mem_B.G_BANK[gb].u_sram_single.Mem[addr_in_bank] = {Data_W{1'b0}};

        init_done_cnt = init_done_cnt + 1;  // barrier tick
      end
    end
  endgenerate

  // ====== 啟動：等全部 bank 初始化完成 ======
  initial begin
    @(posedge rst_n);
    @(posedge clk);
    wait (init_done_cnt == NB);
    repeat (5) @(posedge clk);

    // show A before starting
    print_matrix_A();

    // start transpose
    start <= 1'b1; @(posedge clk); start <= 1'b0;

    // wait for finish
    wait (done === 1'b1);
    @(posedge clk);

    // show B after transpose
    print_matrix_B();

    // verification runs in parallel, but still call finish here as a guard
    #50 $finish;
  end

  // ====== 可選：追蹤 B 的寫入（打開巨集即可） ======
`ifdef TRACE_WRITES
  genvar gbw;
  generate
    for (gbw=0; gbw<NB; gbw=gbw+1) begin: TRACE_B_WR
      wire                 we_b   = tb_top_transpose.dut.u_mem_B.G_BANK[gbw].we_bank;
      wire                 cs_b   = tb_top_transpose.dut.u_mem_B.G_BANK[gbw].any_gnt_bank;
      wire [ADDR_W-1:0]    addr_b = tb_top_transpose.dut.u_mem_B.G_BANK[gbw].addr_bank;
      wire [Data_W-1:0]    wdat_b = tb_top_transpose.dut.u_mem_B.G_BANK[gbw].wData_bank;
      always @(posedge clk) if (rst_n && cs_b && we_b)
        $display("%0t [TB][B-WRITE][bank%0d] addr_in=%0d data=0x%0h",
                 $time, gbw, addr_b[ADDR_W-BANK_W-1:0], wdat_b);
    end
  endgenerate
`endif

  // ====== 驗證 B == A^T（累計錯誤、最後 PASS/FAIL） ======
  integer error_cnt = 0;

  genvar gbc;
  generate
    for (gbc=0; gbc<NB; gbc=gbc+1) begin : TB_BANK_CHECK
      integer r, c, addr, addr_in_bank;
      reg [Data_W-1:0] expect_v, got_v;
      initial begin
        wait (done === 1'b1);
        @(posedge clk);

        for (r=0; r<NRows; r=r+1) begin
          for (c=0; c<NCols; c=c+1) begin
            // A(r,c) should appear at B(c,r)
            expect_v = make_val(r,c);
            addr     = lin_addr_B(c,r); // B uses NRows stride
            if ((addr & ((1<<BANK_W)-1)) == gbc) begin
              addr_in_bank = addr >> BANK_W;
              if (addr_in_bank < INBANK_DEPTH) begin
                got_v = dut.u_mem_B.G_BANK[gbc].u_sram_single.Mem[addr_in_bank];
                if (got_v !== expect_v) begin
                  $display("[TB][ERROR][bank%0d] B(%0d,%0d) mismatch: got=0x%0h expect=0x%0h  @addr=%0d in_bank=%0d",
                           gbc, c, r, got_v, expect_v, addr, addr_in_bank);
                  error_cnt = error_cnt + 1;
                end
              end
            end
          end
        end

        if (gbc == NB-1) begin
          if (error_cnt==0) $display("\n[TB] PASS! All elements match A^T.\n");
          else              $display("\n[TB] FAIL: %0d mismatches.\n", error_cnt);
        end
      end
    end
  endgenerate

endmodule

`default_nettype wire


`timescale 1ns/1ps
`default_nettype none

module i2s_apb_tx_bank #(
  // 外部多 bank SRAM 參數
  parameter integer NB        = 4,     // banks (power of 2)
  parameter integer ADDR_W    = 8,     // ring buffer 深度 = 2^ADDR_W
  // bank_sram 的 master 數
  parameter integer M         = 1
)(
  // APB3-lite
  input  wire         pclk,
  input  wire         presetn,
  input  wire         psel,
  input  wire         penable,
  input  wire         pwrite,
  input  wire [7:0]   paddr,
  input  wire [31:0]  pwdata,
  output wire [31:0]  prdata,
  output wire         pready,

  // I2S pins (TX)
  output wire         sck,      // bit clock toggle
  output reg          ws,       // LRCLK
  output reg          sd,       // serial data MSB first

  // IRQ
  output reg          irq
);

  // -----------------------------
  // ==== 控制暫存器 ====
  // -----------------------------
  reg        en;
  reg [7:0]  div;
  reg [1:0]  wl_sel;            // 00=16, 01=24, 10=32
  reg [2:0]  int_en;            // [0]empty,[1]full,[2]underrun
  reg [2:0]  status_sticky;     // [2]=underrun sticky
  reg [31:0] rdata_q;
  assign prdata = rdata_q;

  // word bits
  reg [5:0]  word_bits;
  always @(*) begin
    case (wl_sel)
      2'b00: word_bits = 6'd16;
      2'b01: word_bits = 6'd24;
      2'b10: word_bits = 6'd32;
      default: word_bits = 6'd16;
    endcase
  end

  // APB strobes
  wire apb_access = psel & penable;
  wire apb_wr     = apb_access &  pwrite;
  wire apb_rd     = apb_access & ~pwrite;

  // -----------------------------
  // ==== SCK 產生（單時脈 + enable）====
  // -----------------------------
  reg  [7:0] clk_count;
  reg        bck_en;
  reg        bck;
  assign sck = bck;

  always @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      clk_count <= 8'd0; bck_en <= 1'b0; bck <= 1'b0;
    end else if (en) begin
      if (clk_count == div) begin
        clk_count <= 8'd0; bck_en <= 1'b1; bck <= ~bck;
      end else begin
        clk_count <= clk_count + 1'b1; bck_en <= 1'b0;
      end
    end else begin
      clk_count <= 8'd0; bck_en <= 1'b0; bck <= 1'b0;
    end
  end

  // -----------------------------
  // ==== bank_sram 介面（M=1, Data_W=64）====
  // -----------------------------
  localparam integer Data_W = 64;

  // M=1 打平成一組
  reg                 req_v;
  reg                 req_we;
  reg  [ADDR_W-1:0]   req_addr;
  reg  [Data_W-1:0]   req_wdata;
  wire                req_ready;
  wire [Data_W-1:0]   rsp_rdata;
  wire                rsp_v;

  // 打包到 bank_sram 之總線（M=1 → flatten）
  wire [M-1:0]              bus_req_v     = {req_v};
  wire [M-1:0]              bus_req_we    = {req_we};
  wire [M*ADDR_W-1:0]       bus_req_addr  = {{(M-1){ {ADDR_W{1'b0}} }}, req_addr};
  wire [M*Data_W-1:0]       bus_req_wdata = {{(M-1){ {Data_W{1'b0}} }}, req_wdata};
  wire [M-1:0]              bus_req_ready;
  wire [M*Data_W-1:0]       bus_rsp_rdata;
  wire [M-1:0]              bus_rsp_v;

  bank_sram #(
    .NB(NB),
    .ADDR_W(ADDR_W),
    .Data_W(Data_W),
    .M(M)
  ) u_sram (
    .clk       (pclk),
    .rst_n     (presetn),
    .req_v     (bus_req_v),
    .req_we    (bus_req_we),
    .Req_addr  (bus_req_addr),
    .Req_wData (bus_req_wdata),
    .req_ready (bus_req_ready),
    .Rsp_rData (bus_rsp_rdata),
    .rsp_v     (bus_rsp_v)
  );

  assign req_ready = bus_req_ready[0];
  assign rsp_v     = bus_rsp_v[0];
  assign rsp_rdata = bus_rsp_rdata[Data_W-1:0];

  // -----------------------------
  // ==== 環形緩衝（以外部 SRAM 儲存 64-bit 音框）====
  // - APB 0x04 連續兩次寫入：先 Left，再 Right → push 1 筆
  // - I2S 左聲道起點：pop 1 筆
  // -----------------------------
  reg [ADDR_W-1:0] wr_ptr, rd_ptr;
  reg [ADDR_W:0]   level;            // 使用中深度
  wire fifo_empty = (level == 0);
  wire fifo_full  = (level == (1<<ADDR_W));

  // 半包緩存（兩次 32-bit 組成 64-bit）
  reg        tx_half_valid;
  reg [31:0] tx_half_data;

  // APB PREADY（當要寫第二半包且滿/忙時 back-pressure）
  reg pready_r;
  assign pready = pready_r;

  // 對 SRAM 的簡單操作 FSM（一次只做一個動作）
  localparam [2:0] S_IDLE=3'd0, S_WREQ=3'd1, S_WDONE=3'd2, S_RREQ=3'd3, S_RWAIT=3'd4;
  reg [2:0] s_state, s_state_n;

  // 本拍要排程的操作
  reg        want_write;     // 有一筆 64b 待寫入 SRAM
  reg [63:0] wdata64;
  reg        want_read;      // I2S 要一筆新的 {L,R}
  reg [63:0] rdata64;        // latch 讀回資料

  // I2S 邊界：左聲道起點需要資料
  reg [5:0]  bck_cnt;
  reg        msb_delay;
  reg [31:0] shifter;
  wire       at_ch_start = (bck_cnt==0) && (msb_delay==1'b0);
  wire       is_left_ch  = (ws==1'b0);
  wire       need_pop    = (en && bck_en && at_ch_start && is_left_ch);

  // APB 寫 TXDATA（0x04）與 PREADY/back-pressure
  wire is_txdata = (paddr==8'h04);

  always @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      pready_r      <= 1'b1;
      tx_half_valid <= 1'b0;
      tx_half_data  <= 32'd0;
      wr_ptr        <= {ADDR_W{1'b0}};
      rd_ptr        <= {ADDR_W{1'b0}};
      level         <= {(ADDR_W+1){1'b0}};
      s_state       <= S_IDLE;
      req_v         <= 1'b0;
      req_we        <= 1'b0;
      req_addr      <= {ADDR_W{1'b0}};
      req_wdata     <= {Data_W{1'b0}};
      rdata64       <= 64'd0;
    end else begin
      pready_r <= 1'b1;
      want_write <= 1'b0;
      want_read  <= 1'b0;

      // 兩拍組成一筆 64-bit
      if (apb_wr && is_txdata && en) begin
        if (!tx_half_valid) begin
          tx_half_data  <= pwdata;
          tx_half_valid <= 1'b1;
        end else begin
          // 第二半包到：準備寫入
          if (!fifo_full) begin
            wdata64       <= {tx_half_data, pwdata}; // {L,R}
            want_write    <= 1'b1;
            tx_half_valid <= 1'b0;
          end else begin
            pready_r      <= 1'b0; // 滿 → back-pressure
          end
        end
      end

      // I2S 需要新資料時（左聲道起點）
      if (need_pop) begin
        if (!fifo_empty) begin
          want_read <= 1'b1;
        end
      end

      // ====== SRAM 操作 FSM ======
      case (s_state)
        S_IDLE: begin
          req_v <= 1'b0;
          if (want_read) begin
            // 發出讀請求
            req_v    <= 1'b1;
            req_we   <= 1'b0;
            req_addr <= rd_ptr;
            s_state  <= S_RREQ;
          end else if (want_write) begin
            // 發出寫請求
            req_v     <= 1'b1;
            req_we    <= 1'b1;
            req_addr  <= wr_ptr;
            req_wdata <= wdata64;
            s_state   <= S_WREQ;
          end
        end

        S_WREQ: begin
          // 等同拍被仲裁 (req_ready) → 完成寫入
          if (req_ready) begin
            req_v  <= 1'b0;
            // 更新 level/ptr
            wr_ptr <= wr_ptr + 1'b1;
            level  <= level + 1'b1;
            s_state<= S_WDONE;
          end
        end
        S_WDONE: begin
          // 回到 idle
          s_state <= S_IDLE;
        end

        S_RREQ: begin
          // 送出讀請求，下一拍 rsp_v 會回
          if (req_ready) begin
            req_v   <= 1'b0;
            s_state <= S_RWAIT;
          end
        end
        S_RWAIT: begin
          if (rsp_v) begin
            rdata64 <= rsp_rdata;
            // 更新 level/ptr
            rd_ptr  <= rd_ptr + 1'b1;
            level   <= level - 1'b1;
            s_state <= S_IDLE;
          end
        end

        default: s_state <= S_IDLE;
      endcase
    end
  end

  // -----------------------------
  // ==== I2S 對齊 & 移位 ====
  // -----------------------------
  wire [31:0] left_samp  = rdata64[63:32];
  wire [31:0] right_samp = rdata64[31:0];

  function [31:0] align_left;
    input [31:0] samp; input [5:0] bits;
    align_left = samp << (32 - bits); // 有效位數左對齊到 bit31
  endfunction

  reg underrun;

  always @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      ws <= 1'b0; bck_cnt <= 6'd0; msb_delay <= 1'b1; sd <= 1'b0; shifter <= 32'd0; underrun <= 1'b0;
    end else if (en && bck_en) begin
      if (msb_delay) begin
        msb_delay <= 1'b0;
        bck_cnt   <= 6'd0;
        // 聲道起點載入
        if (ws==1'b0) shifter <= align_left(left_samp , word_bits);
        else          shifter <= align_left(right_samp, word_bits);
        // 若上面 need_pop 時 fifo_empty，rdata64 會是上次值或 0；同時在 SRAM FSM 那邊會標記 underrun
        if (need_pop && fifo_empty) underrun <= 1'b1;
      end else begin
        sd      <= shifter[31];
        shifter <= {shifter[30:0], 1'b0};

        if (bck_cnt == (word_bits-1)) begin
          ws        <= ~ws;
          msb_delay <= 1'b1;
          bck_cnt   <= 6'd0;
        end else begin
          bck_cnt   <= bck_cnt + 1'b1;
        end
      end
    end
    // 有成功讀回一筆就清 underrun
    if (rsp_v) underrun <= 1'b0;
  end

  // -----------------------------
  // ==== APB reg + IRQ ====
  // -----------------------------
  always @(posedge pclk or negedge presetn) begin
    if (!presetn) begin
      en<=1'b0; div<=8'd10; wl_sel<=2'b00; int_en<=3'b000; status_sticky<=3'b000; rdata_q<=32'd0; irq<=1'b0;
    end else begin
      if (underrun) status_sticky[2] <= 1'b1;

      if (apb_wr) begin
        case (paddr)
          8'h00: begin
            en     <= pwdata[0];
            div    <= pwdata[15:8];
            wl_sel <= pwdata[17:16];
          end
          8'h08: int_en <= pwdata[2:0];
          8'h10: if (pwdata[2]) status_sticky[2] <= 1'b0;
          default: ;
        endcase
      end

      if (apb_rd) begin
        case (paddr)
          8'h00: rdata_q <= {14'd0, wl_sel, div, 7'd0, en};
          8'h04: rdata_q <= 32'd0; // write-only（兩拍寫一筆）
          8'h08: rdata_q <= {29'd0, int_en};
          8'h0C: rdata_q <= {29'd0, status_sticky[2], fifo_full, fifo_empty};
          8'h10: rdata_q <= 32'd0;
          default: rdata_q <= 32'd0;
        endcase
      end

      irq <= (int_en[0] & fifo_empty)
          | (int_en[1] & fifo_full)
          | (int_en[2] & status_sticky[2]);
    end
  end

endmodule

`default_nettype wire 這個可以分成三個模組最後像是bank sram這樣用在i2s上嗎

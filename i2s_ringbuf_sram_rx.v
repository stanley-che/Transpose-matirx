`timescale 1ns/1ps
`default_nettype none

module i2s_ringbuf_sram_rx #(
  parameter integer NB      = 4,
  parameter integer ADDR_W  = 8,      // 深度 = 2^ADDR_W (以 64b 為一筆)
  parameter integer M       = 8,
  parameter integer Data_W  = 64
)(
  input  wire                  pclk,
  input  wire                  prst_n,

  // 從 RX core 寫入 64b 一筆
  input  wire                  rx64_valid,
  input  wire [Data_W-1:0]     rx64_data,

  // APB 端讀出(pop)
  input  wire                  pop_req,
  output reg                   pop_valid,
  output reg  [Data_W-1:0]     pop_data,

  // 狀態
  output wire                  fifo_empty,
  output wire                  fifo_full,
  output reg                   overrun_sticky,

  // ---- 對 bank_sram 的 M masters (flatten) ----
  output wire           req_v,
  output wire           req_we,
  output wire [ADDR_W-1:0]   Req_addr,
  output wire [Data_W-1:0]   Req_wData,
  input  wire          req_ready,
  input  wire [Data_W-1:0]   Rsp_rData,
  input  wire           rsp_v
);

  // ========= ring 指標與水位 =========
  reg  [ADDR_W-1:0] wr_ptr, rd_ptr;
  reg  [ADDR_W  :0] level;

  assign fifo_empty = (level == 0);
  assign fifo_full  = (level == (1<<ADDR_W));

  // ========= 對 bank_sram 只用 master[0] =========
  reg                 req_v_0, req_we_0;
  reg  [ADDR_W-1:0]   addr_0;
  reg  [Data_W-1:0]   wdata_0;

  // 打包到 flatten bus：master[0] 用有效值，其餘清 0
  assign req_v                      =  req_v_0;
  assign req_we                     =  req_we_0;
  assign Req_addr                   =  addr_0 ;
  assign Req_wData                  = wdata_0;

  wire               req_ready_0    = req_ready;
  wire               rsp_v_0        = rsp_v;
  wire [Data_W-1:0]  rdata_0        = Rsp_rData;

  // ========= 一次一個命令的 FSM =========
  localparam [2:0] S_IDLE=3'd0, S_WREQ=3'd1, S_WDONE=3'd2, S_RREQ=3'd3, S_RWAIT=3'd4;
  reg [2:0] st;

  always @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      wr_ptr         <= {ADDR_W{1'b0}};
      rd_ptr         <= {ADDR_W{1'b0}};
      level          <= {(ADDR_W+1){1'b0}};
      st             <= S_IDLE;

      req_v_0        <= 1'b0;
      req_we_0       <= 1'b0;
      addr_0         <= {ADDR_W{1'b0}};
      wdata_0        <= {Data_W{1'b0}};

      pop_valid      <= 1'b0;
      pop_data       <= {Data_W{1'b0}};
      overrun_sticky <= 1'b0;
    end else begin
      pop_valid <= 1'b0;               // 預設拉低

      case (st)
        S_IDLE: begin
          req_v_0 <= 1'b0;

          // 寫入優先（避免 drop）
          if (rx64_valid) begin
            if (!fifo_full) begin
              req_v_0  <= 1'b1;
              req_we_0 <= 1'b1;
              addr_0   <= wr_ptr;
              wdata_0  <= rx64_data;
              st       <= S_WREQ;
            end else begin
              overrun_sticky <= 1'b1;  // 滿又來資料 → overrun
            end

          end else if (pop_req && !fifo_empty) begin
            req_v_0  <= 1'b1;
            req_we_0 <= 1'b0;
            addr_0   <= rd_ptr;
            st       <= S_RREQ;
          end
        end

        // write req
        S_WREQ: begin
          if (req_ready_0) begin
            req_v_0 <= 1'b0;
            wr_ptr  <= wr_ptr + 1'b1;
            level   <= level  + 1'b1;
            st      <= S_WDONE;
          end
        end

        S_WDONE: begin
          st <= S_IDLE;
        end

        // read req
        S_RREQ: begin
          if (req_ready_0) begin
            req_v_0 <= 1'b0;
            st      <= S_RWAIT;
          end
        end

        // read wait
        S_RWAIT: begin
          if (rsp_v_0) begin
            pop_data  <= rdata_0;
            pop_valid <= 1'b1;
            rd_ptr    <= rd_ptr - 1'b1 + 1'b1; // 等價於 +1，寫成一行避免 lint 抱怨
            rd_ptr    <= rd_ptr + 1'b1;
            level     <= level  - 1'b1;
            st        <= S_IDLE;
          end
        end

        default: st <= S_IDLE;
      endcase
    end
  end

endmodule
`default_nettype wire


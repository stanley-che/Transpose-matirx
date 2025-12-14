`timescale 1ns/1ps

module top_transpose #(
  parameter integer NRows  = 64,
  parameter integer NCols  = 64,
  parameter integer STRIDE = 64, 
  parameter integer NB     = 8,
  parameter integer ADDR_W = 16,
  parameter integer Data_W = 16
)(
  input  wire clk,
  input  wire rst_n,
  input  wire start,
  output reg  done
);

  // ===== Local =====
  function integer clog2; input integer v; integer i; begin
    clog2=0; for (i=v-1;i>0;i=i>>1) clog2=clog2+1;
  end endfunction

  localparam integer ROW_W   = (NRows<=1)?1:clog2(NRows);
  localparam integer COL_W   = (NCols<=1)?1:clog2(NCols);

  
  localparam integer M = 6;

  // ===== A memory master port (READ only here) =====
  reg                  mem_A_req_v;
  reg                  mem_A_req_we;
  reg  [ADDR_W-1:0]    mem_A_req_addr;
  reg  [Data_W-1:0]    mem_A_req_wData;
  wire                 mem_A_req_ready;
  wire [Data_W-1:0]    mem_A_rsp_rData;
  wire                 mem_A_rsp_v;

  // ===== B memory master port (WRITE only here) =====
  reg                  mem_B_req_v;
  reg                  mem_B_req_we;
  reg  [ADDR_W-1:0]    mem_B_req_addr;
  reg  [Data_W-1:0]    mem_B_req_wData;
  wire                 mem_B_req_ready;
  wire [Data_W-1:0]    mem_B_rsp_rData; 
  wire                 mem_B_rsp_v;     
  // ===== bank_sram instances =====
  bank_sram #(
    .NB(NB), .ADDR_W(ADDR_W), .Data_W(Data_W), .M(M)
  ) u_mem_A (
    .clk(clk), .rst_n(rst_n),
    .req_v     (mem_A_req_v),
    .req_we    (mem_A_req_we),
    .Req_addr  (mem_A_req_addr),
    .Req_wData (mem_A_req_wData),
    .req_ready (mem_A_req_ready),
    .Rsp_rData (mem_A_rsp_rData),
    .rsp_v     (mem_A_rsp_v)
  );

  bank_sram #(
    .NB(NB), .ADDR_W(ADDR_W), .Data_W(Data_W), .M(M)
  ) u_mem_B (
    .clk(clk), .rst_n(rst_n),
    .req_v     (mem_B_req_v),
    .req_we    (mem_B_req_we),
    .Req_addr  (mem_B_req_addr),
    .Req_wData (mem_B_req_wData),
    .req_ready (mem_B_req_ready),
    .Rsp_rData (mem_B_rsp_rData),
    .rsp_v     (mem_B_rsp_v)
  );

  // ===== address helpers =====
  // A: row-major, stride = NCols
  function [ADDR_W-1:0] lin_addr_A;
    input [31:0] row, col; reg [ADDR_W-1:0] t;
    begin t = $unsigned(row) * NCols[ADDR_W-1:0]; lin_addr_A = t + $unsigned(col); end
  endfunction
  // B: row-major after transpose → stride = NRows
  function [ADDR_W-1:0] lin_addr_B;
    input [31:0] rowp, colp; reg [ADDR_W-1:0] t;
    begin t = $unsigned(rowp) * NRows[ADDR_W-1:0]; lin_addr_B = t + $unsigned(colp); end
  endfunction

  // ===== state / cursors / data latch / counter =====
  localparam [2:0] S_IDLE=3'd0, S_ISSUE_RD=3'd1, S_WAIT_RD=3'd2,
                   S_ISSUE_WR=3'd3, S_NEXT=3'd4, S_DONE=3'd5;

  reg [2:0] state_now, state_next;
  reg [ROW_W-1:0] row_now, row_next;
  reg [COL_W-1:0] col_now, col_next;

  reg [Data_W-1:0] data_now;

  localparam integer TOTAL_PIX = NRows * NCols;
  localparam integer CNT_W     = (TOTAL_PIX<=1)?1:clog2(TOTAL_PIX)+1;
  reg [CNT_W-1:0] pix_cnt, pix_cnt_next;

  // ===== default combinational =====
  always @* begin
    // default outputs (one master)
    mem_A_req_v     = 1'b0;
    mem_A_req_we    = 1'b0;
    mem_A_req_addr  = {ADDR_W{1'b0}};
    mem_A_req_wData = {Data_W{1'b0}};

    mem_B_req_v     = 1'b0;
    mem_B_req_we    = 1'b0;
    mem_B_req_addr  = {ADDR_W{1'b0}};
    mem_B_req_wData = {Data_W{1'b0}};

    done            = 1'b0;

    state_next      = state_now;
    row_next        = row_now;
    col_next        = col_now;
    pix_cnt_next    = pix_cnt;

    case (state_now)
      S_IDLE: begin
        if (start) begin
          row_next     = {ROW_W{1'b0}};
          col_next     = {COL_W{1'b0}};
          pix_cnt_next = {CNT_W{1'b0}};
          state_next   = S_ISSUE_RD;
        end
      end

      // ---- issue read to A ----
      S_ISSUE_RD: begin
        mem_A_req_v    = 1'b1;
        mem_A_req_we   = 1'b0;
        mem_A_req_addr = lin_addr_A(row_now, col_now);
        if (mem_A_req_ready) begin
          state_next = S_WAIT_RD;
        end
      end

      // ---- wait for A response (1-cycle sync) ----
      S_WAIT_RD: begin
        if (mem_A_rsp_v) begin
          state_next = S_ISSUE_WR;
        end
      end

      // ---- write to B (transpose) ----
      S_ISSUE_WR: begin
        mem_B_req_v     = 1'b1;
        mem_B_req_we    = 1'b1;
        mem_B_req_addr  = lin_addr_B(col_now, row_now); 
        mem_B_req_wData = data_now;
        if (mem_B_req_ready) begin
          pix_cnt_next = pix_cnt + 1'b1;
          state_next   = S_NEXT;
        end
      end

      // ---- advance cursor ----
      S_NEXT: begin
        if (pix_cnt_next < TOTAL_PIX) begin
          if ($unsigned(col_now) + 1 < NCols) begin
            col_next   = col_now + 1'b1;
            state_next = S_ISSUE_RD;
          end else begin
            col_next   = {COL_W{1'b0}};
            if ($unsigned(row_now) + 1 < NRows) begin
              row_next   = row_now + 1'b1;
              state_next = S_ISSUE_RD;
            end else begin
              state_next = S_DONE;
            end
          end
        end else begin
          state_next = S_DONE;
        end
      end

      S_DONE: begin
        done       = 1'b1;
        state_next = S_IDLE; 
      end

      default: state_next = S_IDLE;
    endcase
  end

  // ===== sequential =====
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state_now <= S_IDLE;
      row_now   <= {ROW_W{1'b0}};
      col_now   <= {COL_W{1'b0}};
      pix_cnt   <= {CNT_W{1'b0}};
      data_now  <= {Data_W{1'b0}};
    end else begin
      state_now <= state_next;
      row_now   <= row_next;
      col_now   <= col_next;
      pix_cnt   <= pix_cnt_next;

      
      if (mem_A_rsp_v) begin
        data_now <= mem_A_rsp_rData;
      end
    end
  end

endmodule


`timescale 1ns/1ps
`default_nettype none
//-------------------------------------------------------------------------------
// i2s_rx_core
// - 接 I2S (sck/ws/sd)；在「右聲道」結束時輸出一筆 64-bit {Left,Right}
// - I2S 對齊：WS 邊緣後，延遲 1 個 sck 邊緣才開始收 MSB
//-------------------------------------------------------------------------------
module i2s_rx_core #(
  parameter integer ws_sel_W    = 2,
  parameter integer Data_W      = 64,
  parameter integer Half_Data_W = 32, // 每聲道最多 32bit
  parameter integer bits_cnt_W  = 6   // 16/24/32 -> 6 bits counter
)(
  input  wire                  pclk,
  input  wire                  prst_n,
  // control
  input  wire                  en,
  input  wire [ws_sel_W-1:0]   ws_sel,
  // I2S inputs (同步到 pclk；此處用邊緣偵測)
  input  wire                  sck_in,
  input  wire                  ws_in,
  input  wire                  sd_in,
  // 輸出一筆 64-bit 立體聲框（單拍 valid）
  output reg                   rx64_valid,
  output reg  [Data_W-1:0]     rx64_data
);

  // ---- 選擇 word 長度 ----
  reg [bits_cnt_W-1:0] word_bits;
  always @(*) begin
    case (ws_sel)
      2'b00: word_bits = 6'd16;
      2'b01: word_bits = 6'd24;
      2'b10: word_bits = 6'd32;
      default: word_bits = 6'd16;
    endcase
  end

  // ---- 在 pclk 網域做 sck / ws 的邊緣偵測 ----
  reg sck_q, ws_q;
  always @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      sck_q <= 1'b0;
      ws_q  <= 1'b0;
    end else begin
      sck_q <= sck_in;
      ws_q  <= ws_in;
    end
  end

  wire sck_rise =  sck_in & ~sck_q;
  wire sck_fall = ~sck_in &  sck_q;   // 需要可改
  wire sck_en   = sck_rise;           // 本例選用上升緣取樣
  wire ws_edge  = ws_in ^ ws_q;

  // ---- I2S 對齊：WS 邊緣後延遲 1 個 sck 才收 MSB ----
  reg                     msb_delay;               // 1 = 還在對齊那一拍
  reg [bits_cnt_W-1:0]    bcnt;                    // 位計數
  reg [Half_Data_W-1:0]   left_shift, right_shift; // 左/右 shifter

  // 注意：用「現在的 ws_in」判斷當前聲道：0=left、1=right
  // 在 ws 邊緣時重置對應 shifter + 設 msb_delay
  always @(posedge pclk or negedge prst_n) begin
    if (!prst_n) begin
      msb_delay   <= 1'b1;
      bcnt        <= {bits_cnt_W{1'b0}};
      left_shift  <= {Half_Data_W{1'b0}};
      right_shift <= {Half_Data_W{1'b0}};
      rx64_valid  <= 1'b0;
      rx64_data   <= {Data_W{1'b0}};
    end else begin
      // 預設：rx64_valid 只打一拍
      rx64_valid <= 1'b0;

      if (en) begin
        // WS 邊緣：下一個 sck 才收 MSB；重置位計數
        if (ws_edge) begin
          msb_delay <= 1'b1;
          bcnt      <= {bits_cnt_W{1'b0}};
          // 也可在這裡清 shifter，避免殘值
          if (ws_in==1'b0) begin
            left_shift  <= {Half_Data_W{1'b0}};  // 進入左聲道
          end else begin
            right_shift <= {Half_Data_W{1'b0}};  // 進入右聲道
          end
        end

        if (sck_en) begin
          if (msb_delay) begin
            // 對齊拍：不收資料，只把 msb_delay 清掉，從 0 開始計
            msb_delay <= 1'b0;
            bcnt      <= {bits_cnt_W{1'b0}};
          end else begin
            // 正式收 bit（MSB-first → 左移，從 LSB 灌入）
            if (ws_in==1'b0) begin
              // 左聲道
              left_shift <= {left_shift[Half_Data_W-2:0], sd_in};
            end else begin
              // 右聲道
			  
              right_shift <= {right_shift[Half_Data_W-2:0], sd_in};
			  repeat (5) @(posedge pclk);
            end

            // 位計數
            if (bcnt == (word_bits-1)) begin
              bcnt <= {bits_cnt_W{1'b0}};

              // 一個聲道收完；若「現在是右聲道」收完 → 左右皆齊，吐出 64-bit
              if (ws_in==1'b1) begin
                rx64_data  <= {left_shift, right_shift};
                rx64_valid <= 1'b1;          // 單拍 pulse
              end
              // 等下一個 ws 邊緣會再重新 msb_delay 對齊
            end else begin
              bcnt <= bcnt + 1'b1;
            end
          end
        end
      end
    end
  end
endmodule
`default_nettype wire


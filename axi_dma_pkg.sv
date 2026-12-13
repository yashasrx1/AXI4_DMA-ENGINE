`timescale 1ns/1ps

package axi_dma_pkg;

  // Global Bus & Register Width Parameters
  parameter int ADDR_WIDTH      = 32;
  parameter int DATA_WIDTH      = 32;
  parameter int KEEP_WIDTH      = 4;
  parameter int STRB_WIDTH      = 4;
  parameter int ID_WIDTH        = 4;
  parameter int LEN_WIDTH       = 16;

  // Store-and-Forward Buffer & AXI4 Burst Parameters
  parameter int FIFO_DEPTH      = 256; // 256 x 32-bit words = 1024 Bytes
  parameter int MAX_BURST_BEATS = 16;  // Max 16 beats per AXI4 write burst
  parameter int MAX_BURST_LEN   = 16;

  // AXI4-Lite CSR Register Address Map
  localparam logic [7:0] ADDR_CTRL           = 8'h00; // [0]=EN, [1]=FILTER_EN, [2]=SOFT_RST
  localparam logic [7:0] ADDR_STATUS         = 8'h04; // [0]=BUSY, [1]=FIFO_FULL, [2]=FIFO_EMPTY, [3]=OVF
  localparam logic [7:0] ADDR_FILTER_ID      = 8'h08; // [15:0]=Target Packet ID
  localparam logic [7:0] ADDR_DST_BASE_ADDR  = 8'h0C; // [31:0]=Destination Memory Base Address
  localparam logic [7:0] ADDR_MAX_PKT_LEN    = 8'h10; // [15:0]=Maximum Allowed Packet Bytes
  localparam logic [7:0] ADDR_PKT_PASS_CNT   = 8'h14; // [31:0]=Accepted Packet Counter (RO)
  localparam logic [7:0] ADDR_PKT_DROP_CNT   = 8'h18; // [31:0]=Dropped Packet Counter (RO)
  localparam logic [7:0] ADDR_BYTES_XFER_CNT = 8'h1C; // [31:0]=Total Valid Bytes Written (RO)

  // AXI4 Burst & Response Encodings
  localparam logic [1:0] AXI_BURST_FIXED = 2'b00;
  localparam logic [1:0] AXI_BURST_INCR  = 2'b01;
  localparam logic [1:0] AXI_BURST_WRAP  = 2'b10;

  localparam logic [1:0] AXI_RESP_OKAY   = 2'b00;
  localparam logic [1:0] AXI_RESP_EXOKAY = 2'b01;
  localparam logic [1:0] AXI_RESP_SLVERR = 2'b10;
  localparam logic [1:0] AXI_RESP_DECERR = 2'b11;

  // Count active byte lanes in TKEEP / WSTRB
  function automatic int unsigned count_strobe_bytes(input logic [3:0] keep);
    return int'(keep[0]) + int'(keep[1]) + int'(keep[2]) + int'(keep[3]);
  endfunction

endpackage : axi_dma_pkg
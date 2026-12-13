`timescale 1ns/1ps

module axi4_dma_write_engine
  import axi_dma_pkg::*;
#(
  parameter int ADDR_W = ADDR_WIDTH,
  parameter int DATA_W = DATA_WIDTH,
  parameter int KEEP_W = KEEP_WIDTH,
  parameter int STRB_W = STRB_WIDTH,
  parameter int ID_W   = ID_WIDTH,
  parameter int LEN_W  = LEN_WIDTH
) (
  input  logic                   clk,
  input  logic                   rst_n,

  // Control & Destination Address Configuration
  input  logic                   soft_rst,
  input  logic [ADDR_W-1:0]      dst_base_addr,
  input  logic                   base_addr_updated,

  // Store-and-Forward Data FIFO Interface
  output logic                   fifo_rd_en,
  input  logic [DATA_W+KEEP_W:0] fifo_rdata,
  input  logic                   fifo_empty,

  // Committed Packet Word-Count FIFO Interface
  output logic                   len_rd_en,
  input  logic [LEN_W-1:0]       len_fifo_dout,
  input  logic                   len_fifo_empty,

  // Status, Statistics & Interrupt Outputs
  output logic [31:0]            bytes_xfer_cnt,
  output logic                   engine_busy,
  output logic                   irq_pkt_done,

  // AXI4 Memory-Mapped Master Write Interface
  output logic [ID_W-1:0]        m_axi_awid,
  output logic [ADDR_W-1:0]      m_axi_awaddr,
  output logic [7:0]             m_axi_awlen,
  output logic [2:0]             m_axi_awsize,
  output logic [1:0]             m_axi_awburst,
  output logic                   m_axi_awlock,
  output logic [3:0]             m_axi_awcache,
  output logic [2:0]             m_axi_awprot,
  output logic                   m_axi_awvalid,
  input  logic                   m_axi_awready,

  output logic [DATA_W-1:0]      m_axi_wdata,
  output logic [STRB_W-1:0]      m_axi_wstrb,
  output logic                   m_axi_wlast,
  output logic                   m_axi_wvalid,
  input  logic                   m_axi_wready,

  input  logic [ID_W-1:0]        m_axi_bid,
  input  logic [1:0]             m_axi_bresp,
  input  logic                   m_axi_bvalid,
  output logic                   m_axi_bready
);

  typedef enum logic [2:0] {
    ST_IDLE         = 3'b000,
    ST_CALC_BURST   = 3'b001,
    ST_AW_HANDSHAKE = 3'b010,
    ST_W_DATA       = 3'b011,
    ST_B_RESP       = 3'b100
  } state_t;

  state_t state;

  logic [ADDR_W-1:0] cur_addr;
  logic [LEN_W-1:0]  words_rem;
  logic [7:0]        beats_left;

  // 4 KB Boundary & Maximum Burst Length Arithmetic
  logic [12:0]       bytes_to_4kb;
  logic [10:0]       words_to_4kb;
  logic [LEN_W-1:0]  burst_beats;

  assign bytes_to_4kb = 13'd4096 - {1'b0, cur_addr[11:0]};
  assign words_to_4kb = bytes_to_4kb[12:2]; // Always 1..1024 for 4-byte aligned addresses

  always_comb begin
    burst_beats = (words_rem > LEN_W'(MAX_BURST_BEATS)) ? LEN_W'(MAX_BURST_BEATS) : words_rem;
    if (burst_beats > LEN_W'(words_to_4kb)) begin
      burst_beats = LEN_W'(words_to_4kb);
    end
    if (burst_beats == LEN_W'(0)) begin
      burst_beats = LEN_W'(1);
    end
  end

  // Combinatorial FIFO Pop Signals (Same-Cycle Latch in ST_IDLE, Zero-Bubble FWFT in ST_W_DATA)
  assign len_rd_en   = (state == ST_IDLE) && !soft_rst && !base_addr_updated &&
                       !len_fifo_empty && !fifo_empty;
  assign fifo_rd_en  = (state == ST_W_DATA) && !soft_rst && !fifo_empty && m_axi_wready;

  // AXI4 Write Data Channel Signals
  assign m_axi_wvalid = (state == ST_W_DATA) && !soft_rst && !fifo_empty;
  assign m_axi_wdata  = fifo_rdata[DATA_W-1:0];
  assign m_axi_wstrb  = fifo_rdata[DATA_W+KEEP_W-1:DATA_W];
  assign m_axi_wlast  = (state == ST_W_DATA) && (beats_left == 8'd1);

  assign engine_busy  = (state != ST_IDLE);

  // DMA Write Engine FSM
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state          <= ST_IDLE;
      cur_addr       <= 32'h0000_0000;
      words_rem      <= '0;
      beats_left     <= 8'd0;
      bytes_xfer_cnt <= 32'd0;
      irq_pkt_done   <= 1'b0;
      m_axi_awid     <= '0;
      m_axi_awaddr   <= '0;
      m_axi_awlen    <= 8'd0;
      m_axi_awsize   <= 3'b010;
      m_axi_awburst  <= AXI_BURST_INCR;
      m_axi_awlock   <= 1'b0;
      m_axi_awcache  <= 4'b0011;
      m_axi_awprot   <= 3'b000;
      m_axi_awvalid  <= 1'b0;
      m_axi_bready   <= 1'b0;
    end else if (soft_rst) begin
      state          <= ST_IDLE;
      cur_addr       <= dst_base_addr;
      words_rem      <= '0;
      beats_left     <= 8'd0;
      bytes_xfer_cnt <= 32'd0;
      irq_pkt_done   <= 1'b0;
      m_axi_awvalid  <= 1'b0;
      m_axi_bready   <= 1'b0;
    end else begin
      irq_pkt_done <= 1'b0;

      if (base_addr_updated) begin
        cur_addr <= dst_base_addr;
      end

      case (state)
        ST_IDLE: begin
          m_axi_awvalid <= 1'b0;
          m_axi_bready  <= 1'b0;
          if (!base_addr_updated && !len_fifo_empty && !fifo_empty) begin
            // Latch packet word count on the exact cycle len_rd_en pops it
            words_rem <= (len_fifo_dout == LEN_W'(0)) ? LEN_W'(1) : len_fifo_dout;
            state     <= ST_CALC_BURST;
          end
        end

        ST_CALC_BURST: begin
          m_axi_awid    <= '0;
          m_axi_awaddr  <= cur_addr;
          m_axi_awlen   <= burst_beats[7:0] - 8'd1;
          m_axi_awsize  <= 3'b010; // 4 bytes per beat
          m_axi_awburst <= AXI_BURST_INCR;
          m_axi_awlock  <= 1'b0;
          m_axi_awcache <= 4'b0011;
          m_axi_awprot  <= 3'b000;
          m_axi_awvalid <= 1'b1;
          beats_left    <= burst_beats[7:0];
          words_rem     <= words_rem - burst_beats;
          state         <= ST_AW_HANDSHAKE;
        end

        ST_AW_HANDSHAKE: begin
          if (m_axi_awvalid && m_axi_awready) begin
            m_axi_awvalid <= 1'b0;
            state         <= ST_W_DATA;
          end
        end

        ST_W_DATA: begin
          if (m_axi_wvalid && m_axi_wready) begin
            bytes_xfer_cnt <= bytes_xfer_cnt + 32'(count_strobe_bytes(m_axi_wstrb));
            cur_addr       <= cur_addr + 32'd4;
            if (beats_left == 8'd1) begin
              m_axi_bready <= 1'b1;
              state        <= ST_B_RESP;
            end else begin
              beats_left <= beats_left - 8'd1;
            end
          end
        end

        ST_B_RESP: begin
          if (m_axi_bvalid && m_axi_bready) begin
            m_axi_bready <= 1'b0;
            if (words_rem != LEN_W'(0)) begin
              state <= ST_CALC_BURST;
            end else begin
              irq_pkt_done <= 1'b1;
              state        <= ST_IDLE;
            end
          end
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule : axi4_dma_write_engine
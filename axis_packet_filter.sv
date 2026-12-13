`timescale 1ns/1ps

module axis_packet_filter
  import axi_dma_pkg::*;
#(
  parameter int DATA_W = DATA_WIDTH,
  parameter int KEEP_W = KEEP_WIDTH,
  parameter int LEN_W  = LEN_WIDTH,
  parameter int DEPTH  = FIFO_DEPTH
) (
  input  logic                   clk,
  input  logic                   rst_n,

  // CSR Control & Filter Configuration
  input  logic                   ctrl_enable,
  input  logic                   filter_en,
  input  logic                   soft_rst,
  input  logic [15:0]            filter_id,
  input  logic [LEN_W-1:0]       max_pkt_len,

  // AXI4-Stream Ingress Slave Interface
  input  logic [DATA_W-1:0]      s_axis_tdata,
  input  logic [KEEP_W-1:0]      s_axis_tkeep,
  input  logic                   s_axis_tvalid,
  output logic                   s_axis_tready,
  input  logic                   s_axis_tlast,

  // Store-and-Forward Data FIFO Interface
  input  logic                   fifo_rd_en,
  output logic [DATA_W+KEEP_W:0] fifo_rdata,
  output logic                   fifo_empty,
  output logic                   fifo_full,

  // Committed Packet Word-Count FIFO Interface
  input  logic                   len_rd_en,
  output logic [LEN_W-1:0]       len_fifo_dout,
  output logic                   len_fifo_empty,

  // Statistics Counters & Status
  output logic [31:0]            pkt_pass_cnt,
  output logic [31:0]            pkt_drop_cnt,
  output logic                   err_overflow,
  output logic                   filter_busy
);

  localparam int PTR_W = $clog2(DEPTH);
  localparam int MEM_W = DATA_W + KEEP_W + 1;

  typedef enum logic [1:0] {
    ST_IDLE   = 2'b00,
    ST_ACCEPT = 2'b01,
    ST_DROP   = 2'b10
  } state_t;

  state_t state;

  // Dual-Pointer Store-and-Forward Data Circular Buffer (extra MSB wrap bit)
  logic [MEM_W-1:0] data_mem [0:DEPTH-1];
  logic [PTR_W:0]   rd_ptr;
  logic [PTR_W:0]   rd_ptr_next;
  logic [PTR_W:0]   wr_ptr_commit;
  logic [PTR_W:0]   wr_ptr_spec;
  logic [MEM_W-1:0] fifo_rdata_q;

  // Committed Packet Beat-Count Circular Buffer
  logic [LEN_W-1:0] len_mem [0:DEPTH-1];
  logic [PTR_W:0]   len_rd_ptr;
  logic [PTR_W:0]   len_wr_ptr;

  logic [LEN_W-1:0] pkt_byte_cnt;
  logic [LEN_W-1:0] pkt_word_cnt;

  // Registered Occupancy & Packet-Boundary Backpressure (breaks long comparator path)
  logic [PTR_W:0]   spec_used;
  logic [PTR_W:0]   free_words;
  logic [PTR_W:0]   len_used;
  logic [LEN_W-1:0] req_words;
  logic             has_pkt_space_comb;
  logic             has_pkt_space_q;

  assign spec_used          = wr_ptr_spec - rd_ptr;
  assign free_words         = (PTR_W+1)'(DEPTH) - spec_used;
  assign len_used           = len_wr_ptr - len_rd_ptr;
  assign req_words          = (max_pkt_len >> 2) + LEN_W'(3); // +3 includes 1-word margin for registered flag
  assign has_pkt_space_comb = ({16'd0, free_words} >= {16'd0, req_words}) &&
                              (len_used < (PTR_W+1)'(DEPTH - 2));

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n)        has_pkt_space_q <= 1'b0;
    else if (soft_rst) has_pkt_space_q <= 1'b0;
    else               has_pkt_space_q <= has_pkt_space_comb;
  end

  // Handshake & Beat Byte / Word Calculation
  logic             axis_hs;
  logic [LEN_W-1:0] beat_bytes;
  logic [LEN_W-1:0] next_byte_cnt;
  logic [LEN_W-1:0] next_word_cnt;
  logic             sop_id_ok;
  logic             beat_len_ok;

  assign axis_hs       = s_axis_tvalid && s_axis_tready;
  assign beat_bytes    = LEN_W'(count_strobe_bytes(s_axis_tkeep));
  assign next_byte_cnt = (state == ST_IDLE) ? beat_bytes : (pkt_byte_cnt + beat_bytes);
  assign next_word_cnt = (state == ST_IDLE) ? LEN_W'(1)  : (pkt_word_cnt + LEN_W'(1));
  assign sop_id_ok     = (!filter_en) || (s_axis_tdata[15:0] == filter_id);
  assign beat_len_ok   = (next_byte_cnt > LEN_W'(0)) && (next_byte_cnt <= max_pkt_len);

  // Ready Gating: Driven cleanly by registered has_pkt_space_q
  always_comb begin
    case (state)
      ST_IDLE:   s_axis_tready = ctrl_enable && !soft_rst && has_pkt_space_q;
      ST_ACCEPT: s_axis_tready = !soft_rst;
      ST_DROP:   s_axis_tready = !soft_rst;
      default:   s_axis_tready = 1'b0;
    endcase
  end

  // Registered First-Word Fall-Through (FWFT) Data Output & FIFO Flags
  assign fifo_rdata     = fifo_rdata_q;
  assign fifo_empty     = (wr_ptr_commit == rd_ptr);
  assign fifo_full      = (spec_used >= (PTR_W+1)'(DEPTH));
  assign len_fifo_empty = (len_wr_ptr == len_rd_ptr);
  assign len_fifo_dout  = len_mem[len_rd_ptr[PTR_W-1:0]];
  assign filter_busy    = (state != ST_IDLE) || !fifo_empty || !len_fifo_empty;

  assign rd_ptr_next    = (fifo_rd_en && !fifo_empty) ? (rd_ptr + {{PTR_W{1'b0}}, 1'b1}) : rd_ptr;

  // Data & Length FIFO Read Pointer + Registered Output Prefetch
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rd_ptr       <= '0;
      len_rd_ptr   <= '0;
      fifo_rdata_q <= '0;
    end else if (soft_rst) begin
      rd_ptr       <= '0;
      len_rd_ptr   <= '0;
      fifo_rdata_q <= '0;
    end else begin
      rd_ptr <= rd_ptr_next;

      // Keep fifo_rdata_q aligned with data_mem[rd_ptr_next] on every clock edge
      if (axis_hs && (wr_ptr_spec == rd_ptr_next)) begin
        fifo_rdata_q <= {s_axis_tlast, s_axis_tkeep, s_axis_tdata};
      end else begin
        fifo_rdata_q <= data_mem[rd_ptr_next[PTR_W-1:0]];
      end

      if (len_rd_en && !len_fifo_empty) begin
        len_rd_ptr <= len_rd_ptr + {{PTR_W{1'b0}}, 1'b1};
      end
    end
  end

  // Store-and-Forward Packet Filter, Speculative Write/Rollback & Counters
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      state         <= ST_IDLE;
      wr_ptr_commit <= '0;
      wr_ptr_spec   <= '0;
      len_wr_ptr    <= '0;
      pkt_byte_cnt  <= '0;
      pkt_word_cnt  <= '0;
      pkt_pass_cnt  <= 32'd0;
      pkt_drop_cnt  <= 32'd0;
      err_overflow  <= 1'b0;
    end else if (soft_rst) begin
      state         <= ST_IDLE;
      wr_ptr_commit <= '0;
      wr_ptr_spec   <= '0;
      len_wr_ptr    <= '0;
      pkt_byte_cnt  <= '0;
      pkt_word_cnt  <= '0;
      pkt_pass_cnt  <= 32'd0;
      pkt_drop_cnt  <= 32'd0;
      err_overflow  <= 1'b0;
    end else begin
      case (state)
        ST_IDLE: begin
          if (axis_hs) begin
            if (sop_id_ok && beat_len_ok) begin
              data_mem[wr_ptr_spec[PTR_W-1:0]] <= {s_axis_tlast, s_axis_tkeep, s_axis_tdata};
              if (s_axis_tlast) begin
                wr_ptr_commit                  <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                wr_ptr_spec                    <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                len_mem[len_wr_ptr[PTR_W-1:0]] <= next_word_cnt;
                len_wr_ptr                     <= len_wr_ptr + {{PTR_W{1'b0}}, 1'b1};
                pkt_byte_cnt                   <= '0;
                pkt_word_cnt                   <= '0;
                pkt_pass_cnt                   <= pkt_pass_cnt + 32'd1;
                state                          <= ST_IDLE;
              end else begin
                wr_ptr_spec  <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                pkt_byte_cnt <= next_byte_cnt;
                pkt_word_cnt <= next_word_cnt;
                state        <= ST_ACCEPT;
              end
            end else begin
              if (s_axis_tlast) begin
                pkt_drop_cnt <= pkt_drop_cnt + 32'd1;
                pkt_byte_cnt <= '0;
                pkt_word_cnt <= '0;
                state        <= ST_IDLE;
              end else begin
                state <= ST_DROP;
              end
            end
          end
        end

        ST_ACCEPT: begin
          if (axis_hs) begin
            if (beat_len_ok && !fifo_full) begin
              data_mem[wr_ptr_spec[PTR_W-1:0]] <= {s_axis_tlast, s_axis_tkeep, s_axis_tdata};
              if (s_axis_tlast) begin
                wr_ptr_commit                  <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                wr_ptr_spec                    <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                len_mem[len_wr_ptr[PTR_W-1:0]] <= next_word_cnt;
                len_wr_ptr                     <= len_wr_ptr + {{PTR_W{1'b0}}, 1'b1};
                pkt_byte_cnt                   <= '0;
                pkt_word_cnt                   <= '0;
                pkt_pass_cnt                   <= pkt_pass_cnt + 32'd1;
                state                          <= ST_IDLE;
              end else begin
                wr_ptr_spec  <= wr_ptr_spec + {{PTR_W{1'b0}}, 1'b1};
                pkt_byte_cnt <= next_byte_cnt;
                pkt_word_cnt <= next_word_cnt;
              end
            end else begin
              if (fifo_full) err_overflow <= 1'b1;
              wr_ptr_spec  <= wr_ptr_commit;
              pkt_byte_cnt <= '0;
              pkt_word_cnt <= '0;
              if (s_axis_tlast) begin
                pkt_drop_cnt <= pkt_drop_cnt + 32'd1;
                state        <= ST_IDLE;
              end else begin
                state <= ST_DROP;
              end
            end
          end
        end

        ST_DROP: begin
          wr_ptr_spec <= wr_ptr_commit;
          if (axis_hs && s_axis_tlast) begin
            pkt_drop_cnt <= pkt_drop_cnt + 32'd1;
            pkt_byte_cnt <= '0;
            pkt_word_cnt <= '0;
            state        <= ST_IDLE;
          end
        end

        default: state <= ST_IDLE;
      endcase
    end
  end

endmodule : axis_packet_filter
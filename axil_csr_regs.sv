`timescale 1ns/1ps

module axil_csr_regs
  import axi_dma_pkg::*;
#(
  parameter int ADDR_W = ADDR_WIDTH,
  parameter int DATA_W = DATA_WIDTH,
  parameter int STRB_W = STRB_WIDTH,
  parameter int LEN_W  = LEN_WIDTH
) (
  input  logic              clk,
  input  logic              rst_n,

  // AXI4-Lite Slave Interface
  input  logic [ADDR_W-1:0] s_axil_awaddr,
  input  logic [2:0]        s_axil_awprot,
  input  logic              s_axil_awvalid,
  output logic              s_axil_awready,

  input  logic [DATA_W-1:0] s_axil_wdata,
  input  logic [STRB_W-1:0] s_axil_wstrb,
  input  logic              s_axil_wvalid,
  output logic              s_axil_wready,

  output logic [1:0]        s_axil_bresp,
  output logic              s_axil_bvalid,
  input  logic              s_axil_bready,

  input  logic [ADDR_W-1:0] s_axil_araddr,
  input  logic [2:0]        s_axil_arprot,
  input  logic              s_axil_arvalid,
  output logic              s_axil_arready,

  output logic [DATA_W-1:0] s_axil_rdata,
  output logic [1:0]        s_axil_rresp,
  output logic              s_axil_rvalid,
  input  logic              s_axil_rready,

  // Control & Configuration Outputs
  output logic              ctrl_enable,
  output logic              filter_en,
  output logic              soft_rst,
  output logic [15:0]       filter_id,
  output logic [ADDR_W-1:0] dst_base_addr,
  output logic              base_addr_updated,
  output logic [LEN_W-1:0]  max_pkt_len,

  // Live Hardware Status & Counter Inputs
  input  logic              dma_busy,
  input  logic              fifo_full,
  input  logic              fifo_empty,
  input  logic              err_overflow,
  input  logic [31:0]       pkt_pass_cnt,
  input  logic [31:0]       pkt_drop_cnt,
  input  logic [31:0]       bytes_xfer_cnt
);

  logic              aw_done;
  logic              w_done;
  logic [ADDR_W-1:0] awaddr_lat;
  logic [DATA_W-1:0] wdata_lat;
  logic [STRB_W-1:0] wstrb_lat;

  logic              aw_fire;
  logic              w_fire;
  logic              wr_commit;
  logic [ADDR_W-1:0] eff_awaddr;
  logic [DATA_W-1:0] eff_wdata;
  logic [STRB_W-1:0] eff_wstrb;

  assign s_axil_awready = !aw_done && !s_axil_bvalid;
  assign s_axil_wready  = !w_done  && !s_axil_bvalid;

  assign aw_fire    = s_axil_awvalid && s_axil_awready;
  assign w_fire     = s_axil_wvalid  && s_axil_wready;
  assign wr_commit  = (aw_done || aw_fire) && (w_done || w_fire);
  assign eff_awaddr = aw_done ? awaddr_lat : s_axil_awaddr;
  assign eff_wdata  = w_done  ? wdata_lat  : s_axil_wdata;
  assign eff_wstrb  = w_done  ? wstrb_lat  : s_axil_wstrb;

  // AXI4-Lite Write Channel & Configuration Registers
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      aw_done           <= 1'b0;
      w_done            <= 1'b0;
      awaddr_lat        <= '0;
      wdata_lat         <= '0;
      wstrb_lat         <= '0;
      s_axil_bvalid     <= 1'b0;
      s_axil_bresp      <= AXI_RESP_OKAY;
      ctrl_enable       <= 1'b0;
      filter_en         <= 1'b0;
      soft_rst          <= 1'b0;
      filter_id         <= 16'h0000;
      dst_base_addr     <= 32'h0000_0000;
      base_addr_updated <= 1'b0;
      max_pkt_len       <= LEN_W'(256);
    end else begin
      soft_rst          <= 1'b0;
      base_addr_updated <= 1'b0;

      if (aw_fire && !wr_commit) begin
        aw_done    <= 1'b1;
        awaddr_lat <= s_axil_awaddr;
      end
      if (w_fire && !wr_commit) begin
        w_done    <= 1'b1;
        wdata_lat <= s_axil_wdata;
        wstrb_lat <= s_axil_wstrb;
      end

      if (wr_commit) begin
        aw_done       <= 1'b0;
        w_done        <= 1'b0;
        s_axil_bvalid <= 1'b1;
        s_axil_bresp  <= AXI_RESP_OKAY;

        case (eff_awaddr[7:0])
          ADDR_CTRL: begin
            if (eff_wstrb[0]) begin
              ctrl_enable <= eff_wdata[0];
              filter_en   <= eff_wdata[1];
              soft_rst    <= eff_wdata[2];
            end
          end

          ADDR_FILTER_ID: begin
            if (eff_wstrb[0]) filter_id[7:0]  <= eff_wdata[7:0];
            if (eff_wstrb[1]) filter_id[15:8] <= eff_wdata[15:8];
          end

          ADDR_DST_BASE_ADDR: begin
            if (eff_wstrb[0]) dst_base_addr[7:0]   <= {eff_wdata[7:2], 2'b00};
            if (eff_wstrb[1]) dst_base_addr[15:8]  <= eff_wdata[15:8];
            if (eff_wstrb[2]) dst_base_addr[23:16] <= eff_wdata[23:16];
            if (eff_wstrb[3]) dst_base_addr[31:24] <= eff_wdata[31:24];
            base_addr_updated <= 1'b1;
          end

          ADDR_MAX_PKT_LEN: begin
            if (eff_wstrb[0]) max_pkt_len[7:0]  <= eff_wdata[7:0];
            if (eff_wstrb[1]) max_pkt_len[15:8] <= eff_wdata[15:8];
          end

          default: ;
        endcase
      end else if (s_axil_bvalid && s_axil_bready) begin
        s_axil_bvalid <= 1'b0;
      end
    end
  end

  // AXI4-Lite Read Channel
  assign s_axil_arready = !s_axil_rvalid;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s_axil_rvalid <= 1'b0;
      s_axil_rdata  <= '0;
      s_axil_rresp  <= AXI_RESP_OKAY;
    end else begin
      if (s_axil_arvalid && s_axil_arready) begin
        s_axil_rvalid <= 1'b1;
        s_axil_rresp  <= AXI_RESP_OKAY;
        case (s_axil_araddr[7:0])
          ADDR_CTRL:           s_axil_rdata <= {29'd0, 1'b0, filter_en, ctrl_enable};
          ADDR_STATUS:         s_axil_rdata <= {28'd0, err_overflow, fifo_empty, fifo_full, dma_busy};
          ADDR_FILTER_ID:      s_axil_rdata <= {16'd0, filter_id};
          ADDR_DST_BASE_ADDR:  s_axil_rdata <= dst_base_addr;
          ADDR_MAX_PKT_LEN:    s_axil_rdata <= {{(32-LEN_W){1'b0}}, max_pkt_len};
          ADDR_PKT_PASS_CNT:   s_axil_rdata <= pkt_pass_cnt;
          ADDR_PKT_DROP_CNT:   s_axil_rdata <= pkt_drop_cnt;
          ADDR_BYTES_XFER_CNT: s_axil_rdata <= bytes_xfer_cnt;
          default:             s_axil_rdata <= 32'h0000_0000;
        endcase
      end else if (s_axil_rvalid && s_axil_rready) begin
        s_axil_rvalid <= 1'b0;
      end
    end
  end

endmodule : axil_csr_regs
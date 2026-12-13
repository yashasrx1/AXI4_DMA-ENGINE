`timescale 1ns/1ps

module axis_pkt_filter_dma_top
  import axi_dma_pkg::*;
#(
  parameter int ADDR_W = ADDR_WIDTH,
  parameter int DATA_W = DATA_WIDTH,
  parameter int KEEP_W = KEEP_WIDTH,
  parameter int STRB_W = STRB_WIDTH,
  parameter int ID_W   = ID_WIDTH,
  parameter int LEN_W  = LEN_WIDTH,
  parameter int DEPTH  = FIFO_DEPTH
) (
  input  logic              clk,
  input  logic              rst_n,
  output logic              irq_pkt_done,

  // AXI4-Lite CSR Slave Interface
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

  // AXI4-Stream Packet Ingress Slave Interface
  input  logic [DATA_W-1:0] s_axis_tdata,
  input  logic [KEEP_W-1:0] s_axis_tkeep,
  input  logic              s_axis_tvalid,
  output logic              s_axis_tready,
  input  logic              s_axis_tlast,

  // AXI4 Memory-Mapped Master Write Interface
  output logic [ID_W-1:0]   m_axi_awid,
  output logic [ADDR_W-1:0] m_axi_awaddr,
  output logic [7:0]        m_axi_awlen,
  output logic [2:0]        m_axi_awsize,
  output logic [1:0]        m_axi_awburst,
  output logic              m_axi_awlock,
  output logic [3:0]        m_axi_awcache,
  output logic [2:0]        m_axi_awprot,
  output logic              m_axi_awvalid,
  input  logic              m_axi_awready,

  output logic [DATA_W-1:0] m_axi_wdata,
  output logic [STRB_W-1:0] m_axi_wstrb,
  output logic              m_axi_wlast,
  output logic              m_axi_wvalid,
  input  logic              m_axi_wready,

  input  logic [ID_W-1:0]   m_axi_bid,
  input  logic [1:0]        m_axi_bresp,
  input  logic              m_axi_bvalid,
  output logic              m_axi_bready
);

  // Internal Interconnect Wires
  logic                   ctrl_enable;
  logic                   filter_en;
  logic                   soft_rst;
  logic [15:0]            filter_id;
  logic [ADDR_W-1:0]      dst_base_addr;
  logic                   base_addr_updated;
  logic [LEN_W-1:0]       max_pkt_len;

  logic                   fifo_rd_en;
  logic [DATA_W+KEEP_W:0] fifo_rdata;
  logic                   fifo_empty;
  logic                   fifo_full;

  logic                   len_rd_en;
  logic [LEN_W-1:0]       len_fifo_dout;
  logic                   len_fifo_empty;

  logic [31:0]            pkt_pass_cnt;
  logic [31:0]            pkt_drop_cnt;
  logic [31:0]            bytes_xfer_cnt;
  logic                   err_overflow;
  logic                   filter_busy;
  logic                   engine_busy;
  logic                   dma_busy;

  assign dma_busy = filter_busy || engine_busy;

  // 1. AXI4-Lite Control & Status Register Block
  axil_csr_regs #(
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .STRB_W (STRB_W),
    .LEN_W  (LEN_W)
  ) u_csr (
    .clk               (clk),
    .rst_n             (rst_n),
    .s_axil_awaddr     (s_axil_awaddr),
    .s_axil_awprot     (s_axil_awprot),
    .s_axil_awvalid    (s_axil_awvalid),
    .s_axil_awready    (s_axil_awready),
    .s_axil_wdata      (s_axil_wdata),
    .s_axil_wstrb      (s_axil_wstrb),
    .s_axil_wvalid     (s_axil_wvalid),
    .s_axil_wready     (s_axil_wready),
    .s_axil_bresp      (s_axil_bresp),
    .s_axil_bvalid     (s_axil_bvalid),
    .s_axil_bready     (s_axil_bready),
    .s_axil_araddr     (s_axil_araddr),
    .s_axil_arprot     (s_axil_arprot),
    .s_axil_arvalid    (s_axil_arvalid),
    .s_axil_arready    (s_axil_arready),
    .s_axil_rdata      (s_axil_rdata),
    .s_axil_rresp      (s_axil_rresp),
    .s_axil_rvalid     (s_axil_rvalid),
    .s_axil_rready     (s_axil_rready),
    .ctrl_enable       (ctrl_enable),
    .filter_en         (filter_en),
    .soft_rst          (soft_rst),
    .filter_id         (filter_id),
    .dst_base_addr     (dst_base_addr),
    .base_addr_updated (base_addr_updated),
    .max_pkt_len       (max_pkt_len),
    .dma_busy          (dma_busy),
    .fifo_full         (fifo_full),
    .fifo_empty        (fifo_empty),
    .err_overflow      (err_overflow),
    .pkt_pass_cnt      (pkt_pass_cnt),
    .pkt_drop_cnt      (pkt_drop_cnt),
    .bytes_xfer_cnt    (bytes_xfer_cnt)
  );

  // 2. AXI4-Stream Packet Filter & Store-and-Forward FIFO
  axis_packet_filter #(
    .DATA_W (DATA_W),
    .KEEP_W (KEEP_W),
    .LEN_W  (LEN_W),
    .DEPTH  (DEPTH)
  ) u_filter (
    .clk            (clk),
    .rst_n          (rst_n),
    .ctrl_enable    (ctrl_enable),
    .filter_en      (filter_en),
    .soft_rst       (soft_rst),
    .filter_id      (filter_id),
    .max_pkt_len    (max_pkt_len),
    .s_axis_tdata   (s_axis_tdata),
    .s_axis_tkeep   (s_axis_tkeep),
    .s_axis_tvalid  (s_axis_tvalid),
    .s_axis_tready  (s_axis_tready),
    .s_axis_tlast   (s_axis_tlast),
    .fifo_rd_en     (fifo_rd_en),
    .fifo_rdata     (fifo_rdata),
    .fifo_empty     (fifo_empty),
    .fifo_full      (fifo_full),
    .len_rd_en      (len_rd_en),
    .len_fifo_dout  (len_fifo_dout),
    .len_fifo_empty (len_fifo_empty),
    .pkt_pass_cnt   (pkt_pass_cnt),
    .pkt_drop_cnt   (pkt_drop_cnt),
    .err_overflow   (err_overflow),
    .filter_busy    (filter_busy)
  );

  // 3. AXI4 Memory-Mapped Burst Write Engine
  axi4_dma_write_engine #(
    .ADDR_W (ADDR_W),
    .DATA_W (DATA_W),
    .KEEP_W (KEEP_W),
    .STRB_W (STRB_W),
    .ID_W   (ID_W),
    .LEN_W  (LEN_W)
  ) u_wr_engine (
    .clk               (clk),
    .rst_n             (rst_n),
    .soft_rst          (soft_rst),
    .dst_base_addr     (dst_base_addr),
    .base_addr_updated (base_addr_updated),
    .fifo_rd_en        (fifo_rd_en),
    .fifo_rdata        (fifo_rdata),
    .fifo_empty        (fifo_empty),
    .len_rd_en         (len_rd_en),
    .len_fifo_dout     (len_fifo_dout),
    .len_fifo_empty    (len_fifo_empty),
    .bytes_xfer_cnt    (bytes_xfer_cnt),
    .engine_busy       (engine_busy),
    .irq_pkt_done      (irq_pkt_done),
    .m_axi_awid        (m_axi_awid),
    .m_axi_awaddr      (m_axi_awaddr),
    .m_axi_awlen       (m_axi_awlen),
    .m_axi_awsize      (m_axi_awsize),
    .m_axi_awburst     (m_axi_awburst),
    .m_axi_awlock      (m_axi_awlock),
    .m_axi_awcache     (m_axi_awcache),
    .m_axi_awprot      (m_axi_awprot),
    .m_axi_awvalid     (m_axi_awvalid),
    .m_axi_awready     (m_axi_awready),
    .m_axi_wdata       (m_axi_wdata),
    .m_axi_wstrb       (m_axi_wstrb),
    .m_axi_wlast       (m_axi_wlast),
    .m_axi_wvalid      (m_axi_wvalid),
    .m_axi_wready      (m_axi_wready),
    .m_axi_bid         (m_axi_bid),
    .m_axi_bresp       (m_axi_bresp),
    .m_axi_bvalid      (m_axi_bvalid),
    .m_axi_bready      (m_axi_bready)
  );

endmodule : axis_pkt_filter_dma_top
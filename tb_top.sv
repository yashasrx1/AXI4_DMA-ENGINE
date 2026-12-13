`timescale 1ns/1ps

module tb_top;
  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import axi_dma_pkg::*;
  import dma_tb_pkg::*;

  logic clk;
  logic rst_n;
  logic irq_pkt_done;

  // 100 MHz System Clock
  initial begin
    clk = 1'b0;
    forever #5ns clk = ~clk;
  end

  // Active-Low Reset Sequence
  initial begin
    rst_n = 1'b0;
    repeat (10) @(posedge clk);
    rst_n = 1'b1;
  end

  // Protocol Interface Instances
  axil_if    u_axil_if (.clk(clk), .rst_n(rst_n));
  axis_if    u_axis_if (.clk(clk), .rst_n(rst_n));
  axi4_mm_if u_axi4_if (.clk(clk), .rst_n(rst_n));

  // DUT Instantiation
  axis_pkt_filter_dma_top #(
    .ADDR_W (ADDR_WIDTH),
    .DATA_W (DATA_WIDTH),
    .KEEP_W (KEEP_WIDTH),
    .DEPTH  (FIFO_DEPTH)
  ) u_dut (
    .clk            (clk),
    .rst_n          (rst_n),

    .s_axil_awaddr  (u_axil_if.awaddr),
    .s_axil_awprot  (u_axil_if.awprot),
    .s_axil_awvalid (u_axil_if.awvalid),
    .s_axil_awready (u_axil_if.awready),
    .s_axil_wdata   (u_axil_if.wdata),
    .s_axil_wstrb   (u_axil_if.wstrb),
    .s_axil_wvalid  (u_axil_if.wvalid),
    .s_axil_wready  (u_axil_if.wready),
    .s_axil_bresp   (u_axil_if.bresp),
    .s_axil_bvalid  (u_axil_if.bvalid),
    .s_axil_bready  (u_axil_if.bready),
    .s_axil_araddr  (u_axil_if.araddr),
    .s_axil_arprot  (u_axil_if.arprot),
    .s_axil_arvalid (u_axil_if.arvalid),
    .s_axil_arready (u_axil_if.arready),
    .s_axil_rdata   (u_axil_if.rdata),
    .s_axil_rresp   (u_axil_if.rresp),
    .s_axil_rvalid  (u_axil_if.rvalid),
    .s_axil_rready  (u_axil_if.rready),

    .s_axis_tdata   (u_axis_if.tdata),
    .s_axis_tkeep   (u_axis_if.tkeep),
    .s_axis_tvalid  (u_axis_if.tvalid),
    .s_axis_tready  (u_axis_if.tready),
    .s_axis_tlast   (u_axis_if.tlast),

    .m_axi_awid     (u_axi4_if.awid),
    .m_axi_awaddr   (u_axi4_if.awaddr),
    .m_axi_awlen    (u_axi4_if.awlen),
    .m_axi_awsize   (u_axi4_if.awsize),
    .m_axi_awburst  (u_axi4_if.awburst),
    .m_axi_awvalid  (u_axi4_if.awvalid),
    .m_axi_awready  (u_axi4_if.awready),
    .m_axi_wdata    (u_axi4_if.wdata),
    .m_axi_wstrb    (u_axi4_if.wstrb),
    .m_axi_wlast    (u_axi4_if.wlast),
    .m_axi_wvalid   (u_axi4_if.wvalid),
    .m_axi_wready   (u_axi4_if.wready),
    .m_axi_bid      (u_axi4_if.bid),
    .m_axi_bresp    (u_axi4_if.bresp),
    .m_axi_bvalid   (u_axi4_if.bvalid),
    .m_axi_bready   (u_axi4_if.bready),

    .irq_pkt_done   (irq_pkt_done)
  );

  // Concurrent Protocol Assertions Instance
  dma_sva u_sva (
    .clk           (clk),
    .rst_n         (rst_n),
    .s_axis_tdata  (u_axis_if.tdata),
    .s_axis_tkeep  (u_axis_if.tkeep),
    .s_axis_tvalid (u_axis_if.tvalid),
    .s_axis_tready (u_axis_if.tready),
    .s_axis_tlast  (u_axis_if.tlast),
    .m_axi_awaddr  (u_axi4_if.awaddr),
    .m_axi_awlen   (u_axi4_if.awlen),
    .m_axi_awsize  (u_axi4_if.awsize),
    .m_axi_awvalid (u_axi4_if.awvalid),
    .m_axi_awready (u_axi4_if.awready),
    .m_axi_wdata   (u_axi4_if.wdata),
    .m_axi_wstrb   (u_axi4_if.wstrb),
    .m_axi_wlast   (u_axi4_if.wlast),
    .m_axi_wvalid  (u_axi4_if.wvalid),
    .m_axi_wready  (u_axi4_if.wready)
  );

  // Register Virtual Interfaces & Start UVM Test
  initial begin
    uvm_config_db#(virtual axil_if)::set(null,    "uvm_test_top.m_env.m_axil_agent*", "vif", u_axil_if);
    uvm_config_db#(virtual axis_if)::set(null,    "uvm_test_top.m_env.m_axis_agent*", "vif", u_axis_if);
    uvm_config_db#(virtual axi4_mm_if)::set(null, "uvm_test_top.m_env.m_axi4_agent*", "vif", u_axi4_if);

    run_test("dma_full_regression_test");
  end

  // Simulation Watchdog Timeout
  initial begin
    #500us;
    `uvm_fatal("TIMEOUT", "Global simulation watchdog expired!")
  end

endmodule : tb_top
`timescale 1ns/1ps

module dma_sva (
  input logic        clk,
  input logic        rst_n,

  // AXI4-Stream Ingress
  input logic [31:0] s_axis_tdata,
  input logic [3:0]  s_axis_tkeep,
  input logic        s_axis_tvalid,
  input logic        s_axis_tready,
  input logic        s_axis_tlast,

  // AXI4 Full Master Write
  input logic [31:0] m_axi_awaddr,
  input logic [7:0]  m_axi_awlen,
  input logic [2:0]  m_axi_awsize,
  input logic        m_axi_awvalid,
  input logic        m_axi_awready,

  input logic [31:0] m_axi_wdata,
  input logic [3:0]  m_axi_wstrb,
  input logic        m_axi_wlast,
  input logic        m_axi_wvalid,
  input logic        m_axi_wready
);

  // AXI4-Stream TVALID stability
  assert_axis_valid_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (s_axis_tvalid && !s_axis_tready) |=> s_axis_tvalid
  ) else $error("[SVA] AXI4-Stream TVALID dropped before TREADY!");

  // AXI4-Stream TDATA stability while stalled
  assert_axis_tdata_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (s_axis_tvalid && !s_axis_tready) |=> $stable(s_axis_tdata)
  ) else $error("[SVA] AXI4-Stream TDATA changed while stalled!");

  // AXI4-Stream TLAST stability while stalled
  assert_axis_tlast_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (s_axis_tvalid && !s_axis_tready) |=> $stable(s_axis_tlast)
  ) else $error("[SVA] AXI4-Stream TLAST changed while stalled!");

  // AXI4 Master AWVALID stability
  assert_axi_awvalid_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (m_axi_awvalid && !m_axi_awready) |=> m_axi_awvalid
  ) else $error("[SVA] AXI4 AWVALID dropped before AWREADY!");

  // AXI4 Master AWADDR stability while stalled
  assert_axi_awaddr_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (m_axi_awvalid && !m_axi_awready) |=> $stable(m_axi_awaddr)
  ) else $error("[SVA] AXI4 AWADDR changed before AWREADY!");

  // AXI4 Master WVALID stability
  assert_axi_wvalid_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (m_axi_wvalid && !m_axi_wready) |=> m_axi_wvalid
  ) else $error("[SVA] AXI4 WVALID dropped before WREADY!");

  // AXI4 Master WDATA stability while stalled
  assert_axi_wdata_stable: assert property (
    @(posedge clk) disable iff (!rst_n)
    (m_axi_wvalid && !m_axi_wready) |=> $stable(m_axi_wdata)
  ) else $error("[SVA] AXI4 WDATA changed before WREADY!");

  // AXI4 Master 4KB boundary check
  logic [12:0] burst_end_offset;
  assign burst_end_offset = {1'b0, m_axi_awaddr[11:0]} + (({5'd0, m_axi_awlen} + 13'd1) << m_axi_awsize);

  assert_axi_no_4kb_cross: assert property (
    @(posedge clk) disable iff (!rst_n)
    (m_axi_awvalid && m_axi_awready) |-> (burst_end_offset <= 13'd4096)
  ) else $error("[SVA] AXI4 burst crossed 4KB boundary! awaddr=0x%08h awlen=%0d", m_axi_awaddr, m_axi_awlen);

endmodule : dma_sva
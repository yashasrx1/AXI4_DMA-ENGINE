`timescale 1ns/1ps

package dma_tb_pkg;
  import uvm_pkg::*;
  `include "uvm_macros.svh"
  import axi_dma_pkg::*;

  // =========================================================================
  // 1. Sequence Items (XSim-Safe Randomization)
  // =========================================================================

  class axil_seq_item extends uvm_sequence_item;
    rand bit        is_write;
    rand bit [31:0] addr;
    rand bit [31:0] data;
    rand bit [3:0]  strb;
    bit [1:0]       resp;

    constraint c_addr_align {
      addr[1:0] == 2'b00;
    }

    `uvm_object_utils(axil_seq_item)

    function new(string name = "axil_seq_item");
      super.new(name);
      strb = 4'hF;
    endfunction
  endclass : axil_seq_item


  class axis_pkt_item extends uvm_sequence_item;
    rand bit [15:0]   pkt_id;
    rand bit [15:0]   pkt_flags;
    rand int unsigned num_payload_words;
    bit [31:0]        payload_words[];
    rand bit [3:0]    last_keep;
    rand int unsigned beat_gap_cycles;

    constraint c_valid_pkt {
      num_payload_words inside {[0:70]};
      last_keep inside {4'b0001, 4'b0011, 4'b0111, 4'b1111};
      beat_gap_cycles inside {[0:2]};
    }

    `uvm_object_utils(axis_pkt_item)

    function new(string name = "axis_pkt_item");
      super.new(name);
    endfunction

    function void post_randomize();
      payload_words = new[num_payload_words];
      for (int unsigned i = 0; i < num_payload_words; i++) begin
        payload_words[i] = $urandom();
      end
    endfunction

    function int unsigned get_num_beats();
      return 1 + payload_words.size();
    endfunction

    function int unsigned get_total_bytes();
      int unsigned total;
      total = payload_words.size() * 4;
      total += count_strobe_bytes(last_keep);
      return total;
    endfunction
  endclass : axis_pkt_item


  class axi4_wr_burst_item extends uvm_sequence_item;
    bit [3:0]  awid;
    bit [31:0] awaddr;
    bit [7:0]  awlen;
    bit [2:0]  awsize;
    bit [1:0]  awburst;
    bit [31:0] wdata[$];
    bit [3:0]  wstrb[$];
    bit [1:0]  bresp;

    `uvm_object_utils(axi4_wr_burst_item)

    function new(string name = "axi4_wr_burst_item");
      super.new(name);
    endfunction
  endclass : axi4_wr_burst_item


  // =========================================================================
  // 2. AXI4-Lite Master Agent (Driver, Monitor, Agent)
  // =========================================================================

  class axil_driver extends uvm_driver #(axil_seq_item);
    `uvm_component_utils(axil_driver)
    virtual axil_if vif;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axil_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axil_driver missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      axil_seq_item req;
      vif.drv_cb.awvalid <= 1'b0;
      vif.drv_cb.wvalid  <= 1'b0;
      vif.drv_cb.bready  <= 1'b0;
      vif.drv_cb.arvalid <= 1'b0;
      vif.drv_cb.rready  <= 1'b0;
      vif.drv_cb.awprot  <= 3'b000;
      vif.drv_cb.arprot  <= 3'b000;

      wait (vif.rst_n === 1'b1);
      @(vif.drv_cb);

      forever begin
        seq_item_port.get_next_item(req);
        if (req.is_write) begin
          drive_write(req);
        end else begin
          drive_read(req);
        end
        seq_item_port.item_done();
      end
    endtask

    task drive_write(axil_seq_item req);
      bit aw_done = 0;
      bit w_done  = 0;

      vif.drv_cb.awaddr  <= req.addr;
      vif.drv_cb.awvalid <= 1'b1;
      vif.drv_cb.wdata   <= req.data;
      vif.drv_cb.wstrb   <= req.strb;
      vif.drv_cb.wvalid  <= 1'b1;

      while (!aw_done || !w_done) begin
        @(vif.drv_cb);
        if (!aw_done && vif.drv_cb.awready) begin
          aw_done = 1;
          vif.drv_cb.awvalid <= 1'b0;
        end
        if (!w_done && vif.drv_cb.wready) begin
          w_done = 1;
          vif.drv_cb.wvalid <= 1'b0;
        end
      end

      vif.drv_cb.bready <= 1'b1;
      do @(vif.drv_cb); while (!vif.drv_cb.bvalid);
      req.resp = vif.drv_cb.bresp;
      vif.drv_cb.bready <= 1'b0;
    endtask

    task drive_read(axil_seq_item req);
      vif.drv_cb.araddr  <= req.addr;
      vif.drv_cb.arvalid <= 1'b1;
      do @(vif.drv_cb); while (!vif.drv_cb.arready);
      vif.drv_cb.arvalid <= 1'b0;

      vif.drv_cb.rready <= 1'b1;
      do @(vif.drv_cb); while (!vif.drv_cb.rvalid);
      req.data = vif.drv_cb.rdata;
      req.resp = vif.drv_cb.rresp;
      vif.drv_cb.rready <= 1'b0;
    endtask
  endclass : axil_driver


  class axil_monitor extends uvm_monitor;
    `uvm_component_utils(axil_monitor)
    virtual axil_if vif;
    uvm_analysis_port #(axil_seq_item) ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axil_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axil_monitor missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      bit [31:0] wr_addr, wr_data;
      bit [3:0]  wr_strb;
      bit        got_aw, got_w;

      wait (vif.rst_n === 1'b1);
      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) begin
          got_aw = 0;
          got_w  = 0;
          continue;
        end
        if (vif.mon_cb.awvalid && vif.mon_cb.awready) begin
          wr_addr = vif.mon_cb.awaddr;
          got_aw  = 1;
        end
        if (vif.mon_cb.wvalid && vif.mon_cb.wready) begin
          wr_data = vif.mon_cb.wdata;
          wr_strb = vif.mon_cb.wstrb;
          got_w   = 1;
        end
        if (got_aw && got_w && vif.mon_cb.bvalid && vif.mon_cb.bready) begin
          axil_seq_item tr = axil_seq_item::type_id::create("tr");
          tr.is_write = 1'b1;
          tr.addr     = wr_addr;
          tr.data     = wr_data;
          tr.strb     = wr_strb;
          tr.resp     = vif.mon_cb.bresp;
          ap.write(tr);
          got_aw = 0;
          got_w  = 0;
        end
      end
    endtask
  endclass : axil_monitor


  class axil_agent extends uvm_agent;
    `uvm_component_utils(axil_agent)
    uvm_sequencer #(axil_seq_item) sqr;
    axil_driver                    drv;
    axil_monitor                   mon;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      sqr = uvm_sequencer#(axil_seq_item)::type_id::create("sqr", this);
      drv = axil_driver::type_id::create("drv", this);
      mon = axil_monitor::type_id::create("mon", this);
    endfunction

    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass : axil_agent


  // =========================================================================
  // 3. AXI4-Stream Ingress Agent (Driver, Monitor, Agent)
  // =========================================================================

  class axis_driver extends uvm_driver #(axis_pkt_item);
    `uvm_component_utils(axis_driver)
    virtual axis_if vif;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axis_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axis_driver missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      axis_pkt_item req;
      vif.drv_cb.tvalid <= 1'b0;
      vif.drv_cb.tdata  <= '0;
      vif.drv_cb.tkeep  <= '0;
      vif.drv_cb.tlast  <= 1'b0;

      wait (vif.rst_n === 1'b1);
      @(vif.drv_cb);

      forever begin
        seq_item_port.get_next_item(req);
        drive_packet(req);
        seq_item_port.item_done();
      end
    endtask

    task drive_packet(axis_pkt_item req);
      int unsigned total_beats;
      total_beats = req.get_num_beats();

      for (int unsigned b = 0; b < total_beats; b++) begin
        if (b > 0 && req.beat_gap_cycles > 0) begin
          vif.drv_cb.tvalid <= 1'b0;
          repeat (req.beat_gap_cycles) @(vif.drv_cb);
        end

        vif.drv_cb.tvalid <= 1'b1;
        vif.drv_cb.tdata  <= (b == 0) ? {req.pkt_flags, req.pkt_id} : req.payload_words[b - 1];
        vif.drv_cb.tlast  <= (b == (total_beats - 1));
        vif.drv_cb.tkeep  <= (b == (total_beats - 1)) ? req.last_keep : 4'b1111;

        do @(vif.drv_cb); while (!vif.drv_cb.tready);
      end

      vif.drv_cb.tvalid <= 1'b0;
      vif.drv_cb.tlast  <= 1'b0;
      vif.drv_cb.tkeep  <= 4'b0000;
    endtask
  endclass : axis_driver


  class axis_monitor extends uvm_monitor;
    `uvm_component_utils(axis_monitor)
    virtual axis_if vif;
    uvm_analysis_port #(axis_pkt_item) ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axis_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axis_monitor missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      axis_pkt_item cur_pkt;
      bit [31:0]    rx_words[$];
      int unsigned  beat_idx;

      wait (vif.rst_n === 1'b1);
      beat_idx = 0;

      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) begin
          beat_idx = 0;
          rx_words.delete();
          continue;
        end

        if (vif.mon_cb.tvalid && vif.mon_cb.tready) begin
          if (beat_idx == 0) begin
            cur_pkt           = axis_pkt_item::type_id::create("cur_pkt");
            cur_pkt.pkt_id    = vif.mon_cb.tdata[15:0];
            cur_pkt.pkt_flags = vif.mon_cb.tdata[31:16];
            rx_words.delete();
          end else begin
            rx_words.push_back(vif.mon_cb.tdata);
          end

          beat_idx++;

          if (vif.mon_cb.tlast) begin
            cur_pkt.last_keep         = vif.mon_cb.tkeep;
            cur_pkt.num_payload_words = rx_words.size();
            cur_pkt.payload_words     = new[rx_words.size()];
            for (int unsigned k = 0; k < rx_words.size(); k++) begin
              cur_pkt.payload_words[k] = rx_words[k];
            end
            ap.write(cur_pkt);
            beat_idx = 0;
          end
        end
      end
    endtask
  endclass : axis_monitor


  class axis_agent extends uvm_agent;
    `uvm_component_utils(axis_agent)
    uvm_sequencer #(axis_pkt_item) sqr;
    axis_driver                    drv;
    axis_monitor                   mon;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      sqr = uvm_sequencer#(axis_pkt_item)::type_id::create("sqr", this);
      drv = axis_driver::type_id::create("drv", this);
      mon = axis_monitor::type_id::create("mon", this);
    endfunction

    function void connect_phase(uvm_phase phase);
      drv.seq_item_port.connect(sqr.seq_item_export);
    endfunction
  endclass : axis_agent


  // =========================================================================
  // 4. AXI4 Reactive Memory Slave Agent (Memory Responder + Monitor)
  // =========================================================================

  class axi4_slv_responder extends uvm_component;
    `uvm_component_utils(axi4_slv_responder)
    virtual axi4_mm_if vif;

    // Flat 64KB System Memory Model (Byte-Addressable)
    bit [7:0] sys_mem [0:65535];

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axi4_mm_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axi4_slv_responder missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      bit [3:0]    latched_awid;
      int unsigned cur_waddr;
      int unsigned stall_cycles;

      vif.slv_cb.awready <= 1'b0;
      vif.slv_cb.wready  <= 1'b0;
      vif.slv_cb.bvalid  <= 1'b0;
      vif.slv_cb.bresp   <= AXI_RESP_OKAY;
      vif.slv_cb.bid     <= 4'd0;

      wait (vif.rst_n === 1'b1);
      @(vif.slv_cb);

      forever begin
        // 1. Accept AW burst request with randomized backpressure
        stall_cycles = $urandom_range(0, 2);
        repeat (stall_cycles) @(vif.slv_cb);

        vif.slv_cb.awready <= 1'b1;
        do @(vif.slv_cb); while (!vif.slv_cb.awvalid);
        latched_awid = vif.slv_cb.awid;
        cur_waddr    = vif.slv_cb.awaddr;
        vif.slv_cb.awready <= 1'b0;

        // 2. Accept W data beats until WLAST
        forever begin
          stall_cycles = $urandom_range(0, 1);
          if (stall_cycles > 0) begin
            vif.slv_cb.wready <= 1'b0;
            repeat (stall_cycles) @(vif.slv_cb);
          end
          vif.slv_cb.wready <= 1'b1;

          do @(vif.slv_cb); while (!vif.slv_cb.wvalid);

          for (int b = 0; b < 4; b++) begin
            if (vif.slv_cb.wstrb[b]) begin
              sys_mem[(cur_waddr + b) & 32'h0000_FFFF] = vif.slv_cb.wdata[b*8 +: 8];
            end
          end
          cur_waddr += 32'd4;

          if (vif.slv_cb.wlast) begin
            vif.slv_cb.wready <= 1'b0;
            break;
          end
        end

        // 3. Issue B response
        vif.slv_cb.bid    <= latched_awid;
        vif.slv_cb.bresp  <= AXI_RESP_OKAY;
        vif.slv_cb.bvalid <= 1'b1;
        do @(vif.slv_cb); while (!vif.slv_cb.bready);
        vif.slv_cb.bvalid <= 1'b0;
      end
    endtask
  endclass : axi4_slv_responder


  class axi4_slv_monitor extends uvm_monitor;
    `uvm_component_utils(axi4_slv_monitor)
    virtual axi4_mm_if vif;
    uvm_analysis_port #(axi4_wr_burst_item) ap;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      ap = new("ap", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      if (!uvm_config_db#(virtual axi4_mm_if)::get(this, "", "vif", vif))
        `uvm_fatal("NOVIF", "axi4_slv_monitor missing virtual interface")
    endfunction

    task run_phase(uvm_phase phase);
      axi4_wr_burst_item cur_burst;
      bit in_burst = 0;

      wait (vif.rst_n === 1'b1);
      forever begin
        @(vif.mon_cb);
        if (!vif.rst_n) begin
          in_burst = 0;
          continue;
        end

        if (vif.mon_cb.awvalid && vif.mon_cb.awready) begin
          cur_burst         = axi4_wr_burst_item::type_id::create("cur_burst");
          cur_burst.awid    = vif.mon_cb.awid;
          cur_burst.awaddr  = vif.mon_cb.awaddr;
          cur_burst.awlen   = vif.mon_cb.awlen;
          cur_burst.awsize  = vif.mon_cb.awsize;
          cur_burst.awburst = vif.mon_cb.awburst;
          in_burst          = 1;
        end

        if (in_burst && vif.mon_cb.wvalid && vif.mon_cb.wready) begin
          cur_burst.wdata.push_back(vif.mon_cb.wdata);
          cur_burst.wstrb.push_back(vif.mon_cb.wstrb);
        end

        if (in_burst && vif.mon_cb.bvalid && vif.mon_cb.bready) begin
          cur_burst.bresp = vif.mon_cb.bresp;
          ap.write(cur_burst);
          in_burst = 0;
        end
      end
    endtask
  endclass : axi4_slv_monitor


  class axi4_slv_agent extends uvm_agent;
    `uvm_component_utils(axi4_slv_agent)
    axi4_slv_responder rsp;
    axi4_slv_monitor   mon;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      rsp = axi4_slv_responder::type_id::create("rsp", this);
      mon = axi4_slv_monitor::type_id::create("mon", this);
    endfunction
  endclass : axi4_slv_agent


  // =========================================================================
  // 5. Reference Model & Self-Checking Scoreboard
  // =========================================================================

  `uvm_analysis_imp_decl(_axil)
  `uvm_analysis_imp_decl(_axis)
  `uvm_analysis_imp_decl(_axi4)

  class exp_dma_pkt;
    bit [31:0]   start_addr;
    bit [7:0]    exp_bytes[$];
    int unsigned total_beats;
    int unsigned recv_beats;

    function new();
      start_addr  = 32'd0;
      total_beats = 0;
      recv_beats  = 0;
    endfunction
  endclass : exp_dma_pkt

  class dma_scoreboard extends uvm_scoreboard;
    `uvm_component_utils(dma_scoreboard)

    uvm_analysis_imp_axil #(axil_seq_item,      dma_scoreboard) axil_imp;
    uvm_analysis_imp_axis #(axis_pkt_item,      dma_scoreboard) axis_imp;
    uvm_analysis_imp_axi4 #(axi4_wr_burst_item, dma_scoreboard) axi4_imp;

    // Mirrored CSR State
    bit        mir_enable;
    bit        mir_filter_en;
    bit [15:0] mir_filter_id;
    bit [31:0] mir_dst_base_addr;
    bit [15:0] mir_max_pkt_len;
    bit [31:0] pred_cur_addr;

    // Expected Transfer Queue & Counters
    exp_dma_pkt  exp_pkt_q[$];
    int unsigned exp_pass_cnt;
    int unsigned exp_drop_cnt;
    int unsigned exp_bytes_cnt;
    int unsigned act_burst_cnt;

    function new(string name, uvm_component parent);
      super.new(name, parent);
      axil_imp = new("axil_imp", this);
      axis_imp = new("axis_imp", this);
      axi4_imp = new("axi4_imp", this);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      mir_enable        = 1'b0;
      mir_filter_en     = 1'b0;
      mir_filter_id     = 16'h0000;
      mir_dst_base_addr = 32'h0000_0000;
      mir_max_pkt_len   = 16'd256;
      pred_cur_addr     = 32'h0000_0000;
      exp_pass_cnt      = 0;
      exp_drop_cnt      = 0;
      exp_bytes_cnt     = 0;
      act_burst_cnt     = 0;
    endfunction

    // Update Mirrored CSR Model
    function void write_axil(axil_seq_item tr);
      if (!tr.is_write) return;
      case (tr.addr[7:0])
        ADDR_CTRL: begin
          if (tr.strb[0]) begin
            mir_enable    = tr.data[0];
            mir_filter_en = tr.data[1];
            if (tr.data[2]) begin
              pred_cur_addr = mir_dst_base_addr;
              exp_pkt_q.delete();
            end
          end
        end
        ADDR_FILTER_ID: begin
          if (tr.strb[0]) mir_filter_id[7:0]  = tr.data[7:0];
          if (tr.strb[1]) mir_filter_id[15:8] = tr.data[15:8];
        end
        ADDR_DST_BASE_ADDR: begin
          if (tr.strb[0]) mir_dst_base_addr[7:0]   = {tr.data[7:2], 2'b00};
          if (tr.strb[1]) mir_dst_base_addr[15:8]  = tr.data[15:8];
          if (tr.strb[2]) mir_dst_base_addr[23:16] = tr.data[23:16];
          if (tr.strb[3]) mir_dst_base_addr[31:24] = tr.data[31:24];
          pred_cur_addr = mir_dst_base_addr;
        end
        ADDR_MAX_PKT_LEN: begin
          if (tr.strb[0]) mir_max_pkt_len[7:0]  = tr.data[7:0];
          if (tr.strb[1]) mir_max_pkt_len[15:8] = tr.data[15:8];
        end
        default: ;
      endcase
    endfunction

    // Predict Packet Acceptance / Filtering on Ingress
    function void write_axis(axis_pkt_item pkt);
      int unsigned pkt_bytes;
      int unsigned num_beats;
      bit          id_ok;
      bit          len_ok;

      pkt_bytes = pkt.get_total_bytes();
      num_beats = pkt.get_num_beats();
      id_ok     = (!mir_filter_en) || (pkt.pkt_id == mir_filter_id);
      len_ok    = (pkt_bytes > 0) && (pkt_bytes <= mir_max_pkt_len);

      if (id_ok && len_ok) begin
        exp_dma_pkt exp_item;
        bit [31:0]  word;
        bit [3:0]   keep;

        exp_item             = new();
        exp_item.start_addr  = pred_cur_addr;
        exp_item.total_beats = num_beats;
        exp_item.recv_beats  = 0;

        for (int unsigned b = 0; b < num_beats; b++) begin
          word = (b == 0) ? {pkt.pkt_flags, pkt.pkt_id} : pkt.payload_words[b - 1];
          keep = (b == (num_beats - 1)) ? pkt.last_keep : 4'b1111;
          for (int byte_i = 0; byte_i < 4; byte_i++) begin
            if (keep[byte_i]) begin
              exp_item.exp_bytes.push_back(word[byte_i*8 +: 8]);
            end
          end
        end

        exp_pkt_q.push_back(exp_item);
        exp_pass_cnt  += 1;
        exp_bytes_cnt += pkt_bytes;
        pred_cur_addr += (num_beats * 4);

        `uvm_info("SCB_PRED", $sformatf("ACCEPT pkt_id=0x%04h bytes=%0d beats=%0d exp_addr=0x%08h",
                  pkt.pkt_id, pkt_bytes, num_beats, exp_item.start_addr), UVM_MEDIUM)
      end else begin
        exp_drop_cnt += 1;
        `uvm_info("SCB_PRED", $sformatf("DROP   pkt_id=0x%04h bytes=%0d (id_ok=%0b len_ok=%0b)",
                  pkt.pkt_id, pkt_bytes, id_ok, len_ok), UVM_MEDIUM)
      end
    endfunction

    // Verify Outgoing AXI4 Memory Write Bursts Against Predicted Packets
    function void write_axi4(axi4_wr_burst_item burst);
      bit [31:0]   exp_burst_addr;
      int unsigned num_burst_beats;

      act_burst_cnt++;
      num_burst_beats = burst.awlen + 1;

      if (exp_pkt_q.size() == 0) begin
        `uvm_error("SCB_ERR", $sformatf("Unexpected AXI4 write burst at 0x%08h (len=%0d) with empty expected queue!",
                   burst.awaddr, num_burst_beats))
        return;
      end

      if (({1'b0, burst.awaddr[11:0]} + (num_burst_beats * 4)) > 4096) begin
        `uvm_error("SCB_4KB", $sformatf("AXI4 burst crossed 4KB boundary! addr=0x%08h beats=%0d",
                   burst.awaddr, num_burst_beats))
      end

      exp_burst_addr = exp_pkt_q[0].start_addr + (exp_pkt_q[0].recv_beats * 4);
      if (burst.awaddr !== exp_burst_addr) begin
        `uvm_error("SCB_ADDR", $sformatf("Address mismatch! Expected 0x%08h, Got 0x%08h",
                   exp_burst_addr, burst.awaddr))
      end

      if (burst.wdata.size() != num_burst_beats) begin
        `uvm_error("SCB_LEN", $sformatf("Beat count mismatch! AWLEN+1=%0d, WDATA beats=%0d",
                   num_burst_beats, burst.wdata.size()))
        return;
      end

      for (int unsigned b = 0; b < num_burst_beats; b++) begin
        for (int byte_i = 0; byte_i < 4; byte_i++) begin
          if (burst.wstrb[b][byte_i]) begin
            bit [7:0] act_byte;
            bit [7:0] exp_byte;
            if (exp_pkt_q[0].exp_bytes.size() == 0) begin
              `uvm_error("SCB_OVER", "More valid WSTRB bytes received than expected in packet!")
              return;
            end
            act_byte = burst.wdata[b][byte_i*8 +: 8];
            exp_byte = exp_pkt_q[0].exp_bytes.pop_front();
            if (act_byte !== exp_byte) begin
              `uvm_error("SCB_DATA", $sformatf("Data mismatch at addr 0x%08h! Expected 0x%02h, Got 0x%02h",
                         burst.awaddr + (b*4) + byte_i, exp_byte, act_byte))
            end
          end
        end
        exp_pkt_q[0].recv_beats += 1;
      end

      if (exp_pkt_q[0].recv_beats == exp_pkt_q[0].total_beats) begin
        if (exp_pkt_q[0].exp_bytes.size() != 0) begin
          `uvm_error("SCB_UNDER", $sformatf("Packet finished beats but %0d expected bytes remained!",
                     exp_pkt_q[0].exp_bytes.size()))
        end else begin
          `uvm_info("SCB_MATCH", $sformatf("VERIFIED packet at start_addr=0x%08h (%0d beats)",
                    exp_pkt_q[0].start_addr, exp_pkt_q[0].total_beats), UVM_MEDIUM)
        end
        void'(exp_pkt_q.pop_front());
      end
    endfunction

    function void check_phase(uvm_phase phase);
      super.check_phase(phase);
      if (exp_pkt_q.size() != 0) begin
        `uvm_error("SCB_INCOMPLETE", $sformatf("%0d expected packets were never written to memory!", exp_pkt_q.size()))
      end
      `uvm_info("SCB_SUMMARY", $sformatf(
        "\n============================================================\n  DMA SCOREBOARD SUMMARY\n  Expected Passed Packets : %0d\n  Expected Dropped Packets: %0d\n  Expected Bytes Written  : %0d\n  Observed AXI4 Bursts    : %0d\n============================================================",
        exp_pass_cnt, exp_drop_cnt, exp_bytes_cnt, act_burst_cnt), UVM_LOW)
    endfunction
  endclass : dma_scoreboard


  // =========================================================================
  // 6. Functional Coverage Collector (XSim-Safe Bin Tracking)
  // =========================================================================

  class dma_coverage extends uvm_subscriber #(axis_pkt_item);
    `uvm_component_utils(dma_coverage)

    int unsigned id_bins[3];       // 0: 0xCAFE, 1: 0x1234, 2: Other
    int unsigned size_bins[5];     // 0: 1..4B, 1: 5..32B, 2: 33..128B, 3: 129..256B, 4: >256B
    int unsigned keep_bins[4];     // 0: 0001, 1: 0011, 2: 0111, 3: 1111
    int unsigned cross_bins[5][4]; // Size x Keep cross matrix

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void write(axis_pkt_item t);
      int unsigned pkt_bytes;
      int          id_idx, sz_idx, kp_idx;

      pkt_bytes = t.get_total_bytes();

      if (t.pkt_id == 16'hCAFE)      id_idx = 0;
      else if (t.pkt_id == 16'h1234) id_idx = 1;
      else                           id_idx = 2;

      if (pkt_bytes <= 4)        sz_idx = 0;
      else if (pkt_bytes <= 32)  sz_idx = 1;
      else if (pkt_bytes <= 128) sz_idx = 2;
      else if (pkt_bytes <= 256) sz_idx = 3;
      else                       sz_idx = 4;

      case (t.last_keep)
        4'b0001: kp_idx = 0;
        4'b0011: kp_idx = 1;
        4'b0111: kp_idx = 2;
        default: kp_idx = 3;
      endcase

      id_bins[id_idx]++;
      size_bins[sz_idx]++;
      keep_bins[kp_idx]++;
      cross_bins[sz_idx][kp_idx]++;
    endfunction

    function void report_phase(uvm_phase phase);
      int unsigned hit_bins   = 0;
      int unsigned total_bins = 3 + 5 + 4 + 20;
      real         cov_pct;

      super.report_phase(phase);
      for (int i = 0; i < 3; i++) if (id_bins[i] > 0) hit_bins++;
      for (int i = 0; i < 5; i++) if (size_bins[i] > 0) hit_bins++;
      for (int i = 0; i < 4; i++) if (keep_bins[i] > 0) hit_bins++;
      for (int s = 0; s < 5; s++)
        for (int k = 0; k < 4; k++)
          if (cross_bins[s][k] > 0) hit_bins++;

      cov_pct = (real'(hit_bins) / real'(total_bins)) * 100.0;
      `uvm_info("COV_REPORT", $sformatf("Functional Coverage = %0.2f%% (%0d/%0d bins hit)",
                cov_pct, hit_bins, total_bins), UVM_LOW)
    endfunction
  endclass : dma_coverage


  // =========================================================================
  // 7. UVM Environment
  // =========================================================================

  class dma_env extends uvm_env;
    `uvm_component_utils(dma_env)

    axil_agent     m_axil_agent;
    axis_agent     m_axis_agent;
    axi4_slv_agent m_axi4_agent;
    dma_scoreboard m_scb;
    dma_coverage   m_cov;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      m_axil_agent = axil_agent::type_id::create("m_axil_agent", this);
      m_axis_agent = axis_agent::type_id::create("m_axis_agent", this);
      m_axi4_agent = axi4_slv_agent::type_id::create("m_axi4_agent", this);
      m_scb        = dma_scoreboard::type_id::create("m_scb", this);
      m_cov        = dma_coverage::type_id::create("m_cov", this);
    endfunction

    function void connect_phase(uvm_phase phase);
      super.connect_phase(phase);
      m_axil_agent.mon.ap.connect(m_scb.axil_imp);
      m_axis_agent.mon.ap.connect(m_scb.axis_imp);
      m_axis_agent.mon.ap.connect(m_cov.analysis_export);
      m_axi4_agent.mon.ap.connect(m_scb.axi4_imp);
    endfunction
  endclass : dma_env


  // =========================================================================
  // 8. Sequences & Regression Test
  // =========================================================================

  class axil_reg_access_seq extends uvm_sequence #(axil_seq_item);
    `uvm_object_utils(axil_reg_access_seq)
    rand bit        is_write;
    rand bit [31:0] addr;
    rand bit [31:0] data;
    bit [31:0]      rdata;

    function new(string name = "axil_reg_access_seq");
      super.new(name);
    endfunction

    task body();
      axil_seq_item req = axil_seq_item::type_id::create("req");
      start_item(req);
      req.is_write = is_write;
      req.addr     = addr;
      req.data     = data;
      req.strb     = 4'hF;
      finish_item(req);
      rdata = req.data;
    endtask
  endclass : axil_reg_access_seq


  class axis_traffic_seq extends uvm_sequence #(axis_pkt_item);
    `uvm_object_utils(axis_traffic_seq)
    rand bit [15:0]   target_id;
    rand int unsigned num_pkts;

    function new(string name = "axis_traffic_seq");
      super.new(name);
    endfunction

    task body();
      axis_pkt_item pkt;

      // Directed Multi-Burst Packet (159 bytes = 40 beats -> splits into 16+16+8 bursts)
      pkt = axis_pkt_item::type_id::create("pkt_multiburst");
      start_item(pkt);
      assert(pkt.randomize() with {
        pkt_id == target_id;
        num_payload_words == 39;
        last_keep == 4'b0111;
        beat_gap_cycles == 0;
      });
      finish_item(pkt);

      // Directed Mismatched Header ID Packet (Must be dropped)
      pkt = axis_pkt_item::type_id::create("pkt_drop_id");
      start_item(pkt);
      assert(pkt.randomize() with {
        pkt_id == (target_id ^ 16'h00FF);
        num_payload_words == 5;
        last_keep == 4'b1111;
      });
      finish_item(pkt);

      // Directed Oversized Packet (264 bytes > MAX_PKT_LEN 256 -> Must be dropped)
      pkt = axis_pkt_item::type_id::create("pkt_drop_oversize");
      start_item(pkt);
      assert(pkt.randomize() with {
        pkt_id == target_id;
        num_payload_words == 65;
        last_keep == 4'b1111;
      });
      finish_item(pkt);

      // Constrained-Random Mixed Traffic
      for (int unsigned i = 0; i < num_pkts; i++) begin
        pkt = axis_pkt_item::type_id::create($sformatf("pkt_rand_%0d", i));
        start_item(pkt);
        assert(pkt.randomize() with {
          pkt_id dist { target_id := 65, 16'h1234 := 20, [16'h0001:16'hFFFE] := 15 };
          num_payload_words dist { [0:7] := 40, [8:35] := 40, [36:68] := 20 };
        });
        finish_item(pkt);
      end
    endtask
  endclass : axis_traffic_seq


  class dma_full_regression_test extends uvm_test;
    `uvm_component_utils(dma_full_regression_test)
    dma_env m_env;

    function new(string name, uvm_component parent);
      super.new(name, parent);
    endfunction

    function void build_phase(uvm_phase phase);
      super.build_phase(phase);
      m_env = dma_env::type_id::create("m_env", this);
    endfunction

    task wr_csr(bit [31:0] addr, bit [31:0] data);
      axil_reg_access_seq seq = axil_reg_access_seq::type_id::create("wr_seq");
      seq.is_write = 1'b1;
      seq.addr     = addr;
      seq.data     = data;
      seq.start(m_env.m_axil_agent.sqr);
    endtask

    task automatic rd_csr(input bit [31:0] addr, output bit [31:0] data);
      axil_reg_access_seq seq = axil_reg_access_seq::type_id::create("rd_seq");
      seq.is_write = 1'b0;
      seq.addr     = addr;
      seq.start(m_env.m_axil_agent.sqr);
      data = seq.rdata;
    endtask

    task run_phase(uvm_phase phase);
      axis_traffic_seq traffic;
      bit [31:0] pass_cnt, drop_cnt, bytes_cnt, status_val;

      phase.raise_objection(this);

      // Phase 1: Configure CSRs (Start near a 4KB boundary: 0x0000_0F80 to test 4KB splitting!)
      wr_csr({24'd0, ADDR_DST_BASE_ADDR}, 32'h0000_0F80);
      wr_csr({24'd0, ADDR_FILTER_ID},     32'h0000_CAFE);
      wr_csr({24'd0, ADDR_MAX_PKT_LEN},   32'd256);
      wr_csr({24'd0, ADDR_CTRL},          32'h0000_0003);

      traffic = axis_traffic_seq::type_id::create("traffic_filtered");
      traffic.target_id = 16'hCAFE;
      traffic.num_pkts  = 25;
      traffic.start(m_env.m_axis_agent.sqr);

      // Phase 2: Switch to Promiscuous / Filter-Bypass Mode (filter_en=0)
      wr_csr({24'd0, ADDR_CTRL}, 32'h0000_0001);
      traffic = axis_traffic_seq::type_id::create("traffic_bypass");
      traffic.target_id = 16'h1234;
      traffic.num_pkts  = 10;
      traffic.start(m_env.m_axis_agent.sqr);

      // Poll STATUS until DMA finishes draining all bursts
      do begin
        #100ns;
        rd_csr({24'd0, ADDR_STATUS}, status_val);
      end while (status_val[0] == 1'b1 || status_val[2] == 1'b0);
      #200ns;

      // Read back hardware statistics registers and cross-check with Scoreboard
      rd_csr({24'd0, ADDR_PKT_PASS_CNT},   pass_cnt);
      rd_csr({24'd0, ADDR_PKT_DROP_CNT},   drop_cnt);
      rd_csr({24'd0, ADDR_BYTES_XFER_CNT}, bytes_cnt);

      `uvm_info("CSR_CHK", $sformatf("HW Counters -> PASS=%0d, DROP=%0d, BYTES=%0d",
                pass_cnt, drop_cnt, bytes_cnt), UVM_LOW)

      if (pass_cnt !== m_env.m_scb.exp_pass_cnt)
        `uvm_error("CSR_ERR", $sformatf("PKT_PASS_CNT mismatch! HW=%0d SCB=%0d", pass_cnt, m_env.m_scb.exp_pass_cnt))
      if (drop_cnt !== m_env.m_scb.exp_drop_cnt)
        `uvm_error("CSR_ERR", $sformatf("PKT_DROP_CNT mismatch! HW=%0d SCB=%0d", drop_cnt, m_env.m_scb.exp_drop_cnt))
      if (bytes_cnt !== m_env.m_scb.exp_bytes_cnt)
        `uvm_error("CSR_ERR", $sformatf("BYTES_XFER_CNT mismatch! HW=%0d SCB=%0d", bytes_cnt, m_env.m_scb.exp_bytes_cnt))

      phase.drop_objection(this);
    endtask
  endclass : dma_full_regression_test

endpackage : dma_tb_pkg
`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// axil_gpu_ctrl Testbench
//
// Drives the AXI4-Lite slave through independent per-channel master processes
// (AW, W, AR plus B and R ready generators) so any ordering, delay and
// backpressure pattern can be queued up. axil_checker watches the same link and
// its violation count is turned into a counted check at the end.
//
// Tests: reset values and constants, byte-strobe merge on every RW register,
// START pulse width, BUSY/DONE/CLEAR, CYCLES counting and freezing, the busy
// output, SLVERR cases (busy locks, read-only, unmapped), ERR latching,
// AW/W ordering, B and R backpressure, pipelined transactions, stale
// kernel_done during the START cycle, mid-run reset, checker coverage.
//////////////////////////////////////////////////////////////////////////////////

import common_pkg::*;
import tb_common_pkg::*;

module tb_axil_gpu_ctrl;

    localparam int AW = 8;
    localparam logic [AW-1:0] A_CTRL   = 8'h00;
    localparam logic [AW-1:0] A_STATUS = 8'h04;
    localparam logic [AW-1:0] A_NB     = 8'h08;
    localparam logic [AW-1:0] A_NW     = 8'h0C;
    localparam logic [AW-1:0] A_BI     = 8'h10;
    localparam logic [AW-1:0] A_BD     = 8'h14;
    localparam logic [AW-1:0] A_CYC    = 8'h18;
    localparam logic [AW-1:0] A_ID     = 8'h1C;
    localparam logic [AW-1:0] A_HW     = 8'h20;

    localparam logic [1:0] OKAY   = 2'b00;
    localparam logic [1:0] SLVERR = 2'b10;

    logic clk = 0;
    logic aresetn = 0;
    always #5 clk = ~clk;

    // axi-lite link
    logic                  awvalid = 0, awready;
    logic [AW-1:0]         awaddr = '0;
    logic                  wvalid = 0, wready;
    logic [31:0]           wdata = '0;
    logic [3:0]            wstrb = '0;
    logic                  bvalid, bready = 0;
    logic [1:0]            bresp;
    logic                  arvalid = 0, arready;
    logic [AW-1:0]         araddr = '0;
    logic                  rvalid, rready = 0;
    logic [31:0]           rdata;
    logic [1:0]            rresp;

    // gpu side
    kernel_config_t kernel_config;
    logic kernel_start, irq, busy;
    logic done_drv = 0;
    logic stale_en = 0;
    wire  kernel_done = done_drv | (stale_en & kernel_start);

    axil_gpu_ctrl #(.ADDR_WIDTH(AW), .NUM_CORES(4), .WARPS_PER_CORE(2), .THREADS_PER_WARP(32)) dut (
        .aclk(clk), .aresetn(aresetn),
        .s_axil_awvalid(awvalid), .s_axil_awready(awready), .s_axil_awaddr(awaddr), .s_axil_awprot(3'b000),
        .s_axil_wvalid(wvalid),   .s_axil_wready(wready),   .s_axil_wdata(wdata),   .s_axil_wstrb(wstrb),
        .s_axil_bvalid(bvalid),   .s_axil_bready(bready),   .s_axil_bresp(bresp),
        .s_axil_arvalid(arvalid), .s_axil_arready(arready), .s_axil_araddr(araddr), .s_axil_arprot(3'b000),
        .s_axil_rvalid(rvalid),   .s_axil_rready(rready),   .s_axil_rdata(rdata),   .s_axil_rresp(rresp),
        .kernel_config(kernel_config), .kernel_start(kernel_start), .kernel_done(kernel_done),
        .irq(irq), .busy(busy)
    );

    axil_checker #(.ADDR_WIDTH(AW)) chk (
        .aclk(clk), .aresetn(aresetn),
        .awvalid(awvalid), .awready(awready), .awaddr(awaddr),
        .wvalid(wvalid), .wready(wready), .wdata(wdata), .wstrb(wstrb),
        .bvalid(bvalid), .bready(bready), .bresp(bresp),
        .arvalid(arvalid), .arready(arready), .araddr(araddr),
        .rvalid(rvalid), .rready(rready), .rdata(rdata), .rresp(rresp)
    );

    // =========================================================================
    // master side: queues and per-channel drivers
    // drive happens 1ns after the edge and handshakes are sampled at the edge
    // =========================================================================
    typedef struct packed { logic [AW-1:0] addr; int unsigned dly; } addr_item_t;
    typedef struct packed { logic [31:0] data; logic [3:0] strb; int unsigned dly; } w_item_t;

    addr_item_t aw_q[$];
    addr_item_t ar_q[$];
    w_item_t    w_q[$];
    logic [1:0]  b_resp_q[$];
    logic [31:0] r_data_q[$];
    logic [1:0]  r_resp_q[$];
    int b_cnt = 0, r_cnt = 0;
    int b_hold = 0, r_hold = 0; // cycles bready/rready stay low after valid first seen

    initial begin : aw_driver
        addr_item_t it;
        forever begin
            if (aw_q.size() == 0) begin @(posedge clk); #1; end
            else begin
                it = aw_q.pop_front();
                repeat (it.dly) begin @(posedge clk); #1; end
                awvalid = 1; awaddr = it.addr;
                do @(posedge clk); while (!awready);
                #1; awvalid = 0;
            end
        end
    end

    initial begin : w_driver
        w_item_t it;
        forever begin
            if (w_q.size() == 0) begin @(posedge clk); #1; end
            else begin
                it = w_q.pop_front();
                repeat (it.dly) begin @(posedge clk); #1; end
                wvalid = 1; wdata = it.data; wstrb = it.strb;
                do @(posedge clk); while (!wready);
                #1; wvalid = 0;
            end
        end
    end

    initial begin : ar_driver
        addr_item_t it;
        forever begin
            if (ar_q.size() == 0) begin @(posedge clk); #1; end
            else begin
                it = ar_q.pop_front();
                repeat (it.dly) begin @(posedge clk); #1; end
                arvalid = 1; araddr = it.addr;
                do @(posedge clk); while (!arready);
                #1; arvalid = 0;
            end
        end
    end

    initial begin : b_ready_gen
        static int waited = 0;
        forever begin
            @(posedge clk);
            if (bvalid && bready) begin
                b_resp_q.push_back(bresp);
                b_cnt++;
                waited = 0;
            end else if (bvalid) waited++;
            else waited = 0;
            #1;
            bready = (waited >= b_hold);
        end
    end

    initial begin : r_ready_gen
        static int waited = 0;
        forever begin
            @(posedge clk);
            if (rvalid && rready) begin
                r_data_q.push_back(rdata);
                r_resp_q.push_back(rresp);
                r_cnt++;
                waited = 0;
            end else if (rvalid) waited++;
            else waited = 0;
            #1;
            rready = (waited >= r_hold);
        end
    end

    // =========================================================================
    // gpu side monitor: start pulse width and the cycle expected in CYCLES
    // =========================================================================
    int cyc = 0, start_edge = -1, done_edge = -1;
    int start_pulses = 0, max_start_width = 0, cur_width = 0;

    always @(posedge clk) begin
        cyc++;
        if (kernel_start === 1'b1) begin
            cur_width++;
            if (cur_width == 1) begin start_pulses++; start_edge = cyc; end
            if (cur_width > max_start_width) max_start_width = cur_width;
        end else cur_width = 0;
        // same condition the dut uses to finish: busy, not the start cycle, done seen
        if (busy === 1'b1 && kernel_start === 1'b0 && kernel_done === 1'b1) done_edge = cyc;
    end

    // =========================================================================
    // helpers
    // =========================================================================
    logic [1:0]  last_bresp, last_rresp;
    logic [31:0] last_rdata;

    task automatic wait_cycles(input int n);
        repeat (n) @(posedge clk);
        #1;
    endtask

    task automatic wait_b(input int target);
        int t = 0;
        while (b_cnt < target && t < 2000) begin @(posedge clk); t++; end
        if (b_cnt < target) check_true("AXIL", "write_response_arrives", 1'b0);
        #1;
    endtask

    task automatic wait_r(input int target);
        int t = 0;
        while (r_cnt < target && t < 2000) begin @(posedge clk); t++; end
        if (r_cnt < target) check_true("AXIL", "read_response_arrives", 1'b0);
        #1;
    endtask

    task automatic push_aw(input logic [AW-1:0] a, input int dly = 0);
        addr_item_t it; it.addr = a; it.dly = dly; aw_q.push_back(it);
    endtask

    task automatic push_w(input logic [31:0] d, input logic [3:0] s = 4'hF, input int dly = 0);
        w_item_t it; it.data = d; it.strb = s; it.dly = dly; w_q.push_back(it);
    endtask

    task automatic push_ar(input logic [AW-1:0] a, input int dly = 0);
        addr_item_t it; it.addr = a; it.dly = dly; ar_q.push_back(it);
    endtask

    // one write, waits for its response, result in last_bresp
    task automatic wr(input logic [AW-1:0] a, input logic [31:0] d, input logic [3:0] s = 4'hF,
                      input int aw_dly = 0, input int w_dly = 0);
        int target = b_cnt + 1;
        push_aw(a, aw_dly);
        push_w(d, s, w_dly);
        wait_b(target);
        last_bresp = b_resp_q.pop_front();
    endtask

    // one read, result in last_rdata and last_rresp
    task automatic rd(input logic [AW-1:0] a);
        int target = r_cnt + 1;
        push_ar(a);
        wait_r(target);
        last_rdata = r_data_q.pop_front();
        last_rresp = r_resp_q.pop_front();
    endtask

    task automatic expect_rd(input string name, input logic [AW-1:0] a, input logic [31:0] exp);
        rd(a);
        compare_data({name, "_data"}, last_rdata, exp);
        compare_data({name, "_resp"}, {30'd0, last_rresp}, 32'd0);
    endtask

    task automatic expect_wr(input string name, input logic [AW-1:0] a, input logic [31:0] d,
                             input logic [1:0] exp_resp, input logic [3:0] s = 4'hF);
        wr(a, d, s);
        compare_data({name, "_bresp"}, {30'd0, last_bresp}, {30'd0, exp_resp});
    endtask

    task automatic expect_status(input string name, input logic [2:0] exp);
        rd(A_STATUS);
        compare_data({name, "_status"}, last_rdata, {29'd0, exp});
    endtask

    task automatic pulse_done(input int n = 1);
        @(posedge clk); #1;
        done_drv = 1;
        repeat (n) @(posedge clk);
        #1; done_drv = 0;
    endtask

    task automatic do_reset(input int cycles = 3);
        @(posedge clk); #1;
        aresetn = 0;
        repeat (cycles) @(posedge clk);
        #1; aresetn = 1;
        repeat (2) @(posedge clk);
        #1;
    endtask

    function automatic logic [31:0] merge(input logic [31:0] old_v, input logic [31:0] new_v, input logic [3:0] s);
        logic [31:0] m = old_v;
        for (int b = 0; b < 4; b++) if (s[b]) m[b*8 +: 8] = new_v[b*8 +: 8];
        return m;
    endfunction

    task automatic configure(input logic [31:0] nb, input logic [31:0] nw, input logic [31:0] bi, input logic [31:0] bd);
        wr(A_NB, nb); wr(A_NW, nw); wr(A_BI, bi); wr(A_BD, bd);
    endtask

    // =========================================================================
    // tests
    // =========================================================================
    initial watchdog("tb_axil_gpu_ctrl", 1000000);

    initial begin
        $display("========================================");
        $display("axil_gpu_ctrl Testbench Starting");
        $display("========================================");

        repeat (3) @(posedge clk);
        #1 aresetn = 1;
        repeat (2) @(posedge clk);
        #1;

        test_reset_and_constants();
        test_rw_registers();
        test_launch_and_status();
        test_stale_and_idle_done();
        test_slverr_and_err();
        test_ordering_and_backpressure();
        test_reset_midrun();
        test_checker_results();

        report_summary();
        $display("========================================");
        $display("axil_gpu_ctrl Testbench Complete");
        $display("========================================");
        $finish;
    end

    //========================================
    // reset values, constant registers
    //========================================
    task automatic test_reset_and_constants();
        $display("\n--- Testing Reset Values and Constants ---");
        expect_rd("Reset_CTRL",     A_CTRL, 32'h0);
        expect_rd("Reset_STATUS",   A_STATUS, 32'h0);
        expect_rd("Reset_NUM_BLOCKS", A_NB, 32'h0);
        expect_rd("Reset_NUM_WARPS",  A_NW, 32'h0);
        expect_rd("Reset_BASE_INSTR", A_BI, 32'h0);
        expect_rd("Reset_BASE_DATA",  A_BD, 32'h0);
        expect_rd("Reset_CYCLES",   A_CYC, 32'h0);
        expect_rd("ID",             A_ID, 32'h4C475055);
        expect_rd("HW_CONFIG",      A_HW, {8'd0, 8'd32, 8'd2, 8'd4});
        compare_bit_simple(1'b0, busy, "Reset_busy_low");
        compare_bit_simple(1'b0, irq,  "Reset_irq_low");
        compare_bit_simple(1'b0, kernel_start, "Reset_kernel_start_low");
    endtask

    //========================================
    // byte-strobe merge on every RW register, all 16 strobes
    //========================================
    task automatic test_rw_registers();
        logic [AW-1:0] addrs [4] = '{A_NB, A_NW, A_BI, A_BD};
        string names [4] = '{"NUM_BLOCKS", "NUM_WARPS", "BASE_INSTR", "BASE_DATA"};
        logic [31:0] model [4];
        logic [31:0] d;
        $display("\n--- Testing RW Registers and Byte Strobes ---");
        for (int r = 0; r < 4; r++) model[r] = 32'h0;
        for (int r = 0; r < 4; r++) begin
            for (int s = 0; s < 16; s++) begin
                d = 32'hA1B2C3D4 ^ (32'h01010101 * (s + 1)) ^ (32'h10000000 * r);
                expect_wr($sformatf("%s_wr_strb%0d", names[r], s), addrs[r], d, OKAY, s[3:0]);
                model[r] = merge(model[r], d, s[3:0]);
                expect_rd($sformatf("%s_rd_strb%0d", names[r], s), addrs[r], model[r]);
            end
        end
        // registers are independent
        for (int r = 0; r < 4; r++) expect_rd($sformatf("%s_independent", names[r]), addrs[r], model[r]);
        // kernel_config outputs follow the registers
        compare_data("kernel_config_num_blocks", kernel_config.num_blocks, model[0]);
        compare_data("kernel_config_num_warps",  kernel_config.num_warps_per_block, model[1]);
        compare_data("kernel_config_base_instr", kernel_config.base_instr_addr, model[2]);
        compare_data("kernel_config_base_data",  kernel_config.base_data_addr, model[3]);
        // constants cannot be written
        expect_rd("ID_after_rw",        A_ID, 32'h4C475055);
        expect_rd("HW_CONFIG_after_rw", A_HW, {8'd0, 8'd32, 8'd2, 8'd4});
    endtask

    //========================================
    // launch, busy, done sticky, clear, cycles
    //========================================
    task automatic test_launch_and_status();
        logic [31:0] c1, c2, c_frozen;
        int pulses_before;
        $display("\n--- Testing Launch, Status and CYCLES ---");
        configure(32'd128, 32'd2, 32'h100, 32'h200);
        expect_status("Pre_launch", 3'b000);

        pulses_before = start_pulses;
        expect_wr("START_write", A_CTRL, 32'h1, OKAY);
        wait_cycles(2);
        compare_data("START_pulse_count", start_pulses - pulses_before, 1);
        compare_data("START_pulse_width", max_start_width, 1);
        compare_bit_simple(1'b1, busy, "busy_high_after_start");
        compare_bit_simple(1'b0, irq,  "irq_low_while_busy");
        expect_status("Busy", 3'b001);

        wait_cycles(10);
        rd(A_CYC); c1 = last_rdata;
        wait_cycles(5);
        rd(A_CYC); c2 = last_rdata;
        check_true("CYCLES", "counts_while_busy", c1 != 0 && c2 > c1);
        // config readable and unchanged while busy
        expect_rd("NUM_BLOCKS_while_busy", A_NB, 32'd128);
        expect_rd("BASE_DATA_while_busy",  A_BD, 32'h200);

        pulse_done(1);
        wait_cycles(3);
        compare_bit_simple(1'b0, busy, "busy_low_after_done");
        compare_bit_simple(1'b1, irq,  "irq_high_after_done");
        for (int i = 0; i < 10; i++) expect_status($sformatf("Done_sticky_%0d", i), 3'b010);
        wait_cycles(10);
        rd(A_CYC); c_frozen = last_rdata;
        compare_data("CYCLES_equals_measured", c_frozen, done_edge - start_edge);
        wait_cycles(10);
        expect_rd("CYCLES_frozen", A_CYC, c_frozen);

        expect_wr("CLEAR_write", A_CTRL, 32'h2, OKAY);
        expect_status("After_clear", 3'b000);
        compare_bit_simple(1'b0, irq, "irq_low_after_clear");
        expect_rd("CTRL_reads_zero", A_CTRL, 32'h0);

        // second launch without CLEAR: START clears DONE and restarts CYCLES
        pulse_done(1); wait_cycles(2); // done while idle must be ignored
        expect_status("Idle_done_ignored", 3'b000);
        expect_wr("START2_write", A_CTRL, 32'h1, OKAY);
        wait_cycles(1);
        rd(A_CYC);
        check_true("CYCLES", "restarts_on_start", last_rdata < c_frozen);
        expect_status("Busy2", 3'b001);
        wait_cycles(7);
        pulse_done(2);
        wait_cycles(10);
        expect_status("Done2", 3'b010);
        expect_rd("CYCLES2_equals_measured", A_CYC, done_edge - start_edge);
        expect_wr("START3_clears_done", A_CTRL, 32'h1, OKAY);
        expect_status("Busy3_done_cleared", 3'b001);
        pulse_done(1); wait_cycles(3);
        expect_wr("CLEAR2_write", A_CTRL, 32'h2, OKAY);
        expect_status("After_clear2", 3'b000);
    endtask

    //========================================
    // kernel_done high during the START cycle is ignored; done while idle ignored
    //========================================
    task automatic test_stale_and_idle_done();
        logic [31:0] c;
        $display("\n--- Testing Stale kernel_done During START ---");
        stale_en = 1;
        expect_wr("Stale_START", A_CTRL, 32'h1, OKAY);
        wait_cycles(20);
        expect_status("Stale_still_busy", 3'b001);
        compare_bit_simple(1'b1, busy, "Stale_busy_high");
        rd(A_CYC); c = last_rdata;
        check_true("Stale", "cycles_kept_counting", c >= 15);
        stale_en = 0;
        pulse_done(1); wait_cycles(3);
        expect_status("Stale_real_done", 3'b010);
        expect_wr("Stale_CLEAR", A_CTRL, 32'h2, OKAY);
        expect_status("Stale_after_clear", 3'b000);
    endtask

    //========================================
    // SLVERR cases and ERR latching
    //========================================
    task automatic test_slverr_and_err();
        int pulses_before;
        logic [AW-1:0] cfg_addrs [4] = '{A_NB, A_NW, A_BI, A_BD};
        logic [31:0] cfg_vals [4];
        $display("\n--- Testing SLVERR and ERR ---");
        configure(32'd7, 32'd3, 32'h40, 32'h80);
        cfg_vals = '{32'd7, 32'd3, 32'h40, 32'h80};
        expect_wr("Err_START", A_CTRL, 32'h1, OKAY);
        wait_cycles(2);
        expect_status("Err_busy", 3'b001);

        pulses_before = start_pulses;
        expect_wr("START_while_busy", A_CTRL, 32'h1, SLVERR);
        wait_cycles(3);
        compare_data("START_while_busy_no_pulse", start_pulses - pulses_before, 0);
        expect_status("ERR_latched_by_START", 3'b101);
        expect_wr("CLEAR_while_busy", A_CTRL, 32'h2, OKAY);
        expect_status("CLEAR_keeps_busy", 3'b001);

        for (int r = 0; r < 4; r++) begin
            expect_wr($sformatf("cfg%0d_write_while_busy", r), cfg_addrs[r], 32'hDEAD0000 + r, SLVERR);
            expect_rd($sformatf("cfg%0d_unchanged_while_busy", r), cfg_addrs[r], cfg_vals[r]);
        end
        compare_data("kernel_config_stable_num_blocks", kernel_config.num_blocks, 32'd7);
        compare_data("kernel_config_stable_base_data", kernel_config.base_data_addr, 32'h80);
        expect_status("ERR_latched_by_cfg", 3'b101);

        // clear and error in the same write: error wins
        expect_wr("CTRL_clear_and_start_busy", A_CTRL, 32'h3, SLVERR);
        expect_status("ERR_survives_same_write_clear", 3'b101);

        pulse_done(1); wait_cycles(3);
        expect_status("Done_with_err", 3'b110);
        expect_status("ERR_sticky_across_reads", 3'b110);
        expect_wr("CLEAR_done_err", A_CTRL, 32'h2, OKAY);
        expect_status("Cleared_done_err", 3'b000);

        // read-only registers
        expect_wr("Write_STATUS", A_STATUS, 32'h7, SLVERR);
        expect_wr("Write_CYCLES", A_CYC, 32'h5, SLVERR);
        expect_wr("Write_ID", A_ID, 32'h0, SLVERR);
        expect_wr("Write_HW_CONFIG", A_HW, 32'h0, SLVERR);
        expect_rd("ID_unchanged", A_ID, 32'h4C475055);
        expect_rd("HW_unchanged", A_HW, {8'd0, 8'd32, 8'd2, 8'd4});
        expect_status("ERR_from_readonly", 3'b100);
        expect_wr("Clear_err_only", A_CTRL, 32'h2, OKAY);

        // unmapped offsets
        expect_wr("Write_0x24", 8'h24, 32'h1, SLVERR);
        expect_wr("Write_0x28", 8'h28, 32'h1, SLVERR);
        expect_wr("Write_0x40", 8'h40, 32'h1, SLVERR);
        expect_wr("Write_0xFC", 8'hFC, 32'h1, SLVERR);
        expect_wr("Clear_after_unmapped", A_CTRL, 32'h2, OKAY);
        begin
            logic [AW-1:0] bad [4] = '{8'h24, 8'h3C, 8'h80, 8'hFC};
            for (int i = 0; i < 4; i++) begin
                rd(bad[i]);
                compare_data($sformatf("Read_unmapped_%0d_data", i), last_rdata, 32'h0);
                compare_data($sformatf("Read_unmapped_%0d_resp", i), {30'd0, last_rresp}, {30'd0, SLVERR});
            end
        end
        expect_status("Reads_do_not_latch_ERR", 3'b000);

        // writes that must be accepted without effect
        pulses_before = start_pulses;
        expect_wr("CTRL_strb0_start_ignored", A_CTRL, 32'h3, OKAY, 4'b1110);
        expect_wr("CTRL_zero", A_CTRL, 32'h0, OKAY);
        expect_wr("CTRL_other_bits", A_CTRL, 32'hFFFFFFFC, OKAY);
        wait_cycles(3);
        compare_data("CTRL_noops_no_pulse", start_pulses - pulses_before, 0);
        expect_status("CTRL_noops_idle", 3'b000);
    endtask

    //========================================
    // AW/W ordering, backpressure, pipelining
    //========================================
    task automatic test_ordering_and_backpressure();
        int target;
        $display("\n--- Testing Ordering and Backpressure ---");
        // reset so config is known
        configure(0, 0, 0, 0);

        wr(A_NB, 32'h11, 4'hF, 0, 5); // AW before W
        compare_data("AW_before_W_bresp", {30'd0, last_bresp}, 32'd0);
        expect_rd("AW_before_W_value", A_NB, 32'h11);
        wr(A_NW, 32'h22, 4'hF, 5, 0); // W before AW
        expect_rd("W_before_AW_value", A_NW, 32'h22);
        wr(A_BI, 32'h33, 4'hF, 0, 0); // same cycle
        expect_rd("AW_W_same_value", A_BI, 32'h33);
        wr(A_BD, 32'h44, 4'hF, 3, 3);
        expect_rd("AW_W_both_delayed_value", A_BD, 32'h44);

        // b backpressure
        b_hold = 6;
        wr(A_BD, 32'h55);
        compare_data("B_backpressure_bresp", {30'd0, last_bresp}, 32'd0);
        b_hold = 0;
        expect_rd("B_backpressure_value", A_BD, 32'h55);

        // r backpressure
        r_hold = 6;
        expect_rd("R_backpressure_NB", A_NB, 32'h11);
        expect_rd("R_backpressure_ID", A_ID, 32'h4C475055);
        r_hold = 0;

        // pipelined writes behind a stalled b response
        b_hold = 6;
        target = b_cnt + 3;
        push_aw(A_NB); push_w(32'h1);
        push_aw(A_NW); push_w(32'h2);
        push_aw(A_BI); push_w(32'h3);
        wait_b(target);
        for (int i = 0; i < 3; i++) begin
            last_bresp = b_resp_q.pop_front();
            compare_data($sformatf("Pipelined_write_%0d_bresp", i), {30'd0, last_bresp}, 32'd0);
        end
        b_hold = 0;
        expect_rd("Pipelined_NB", A_NB, 32'h1);
        expect_rd("Pipelined_NW", A_NW, 32'h2);
        expect_rd("Pipelined_BI", A_BI, 32'h3);

        // pipelined reads behind a stalled r response
        r_hold = 3;
        target = r_cnt + 5;
        push_ar(A_NB); push_ar(A_NW); push_ar(A_BI); push_ar(A_ID); push_ar(A_HW);
        wait_r(target);
        begin
            logic [31:0] exp [5] = '{32'h1, 32'h2, 32'h3, 32'h4C475055, {8'd0, 8'd32, 8'd2, 8'd4}};
            for (int i = 0; i < 5; i++) begin
                last_rdata = r_data_q.pop_front();
                last_rresp = r_resp_q.pop_front();
                compare_data($sformatf("Pipelined_read_%0d_data", i), last_rdata, exp[i]);
                compare_data($sformatf("Pipelined_read_%0d_resp", i), {30'd0, last_rresp}, 32'd0);
            end
        end
        r_hold = 0;

        // back-to-back writes with no gaps and no backpressure
        target = b_cnt + 8;
        for (int i = 0; i < 8; i++) begin push_aw(A_NB); push_w(32'h100 + i); end
        wait_b(target);
        for (int i = 0; i < 8; i++) begin
            last_bresp = b_resp_q.pop_front();
            compare_data($sformatf("B2B_write_%0d_bresp", i), {30'd0, last_bresp}, 32'd0);
        end
        expect_rd("B2B_last_write_wins", A_NB, 32'h107);

        // AW stalls behind a held AW while W is late
        target = b_cnt + 2;
        push_aw(A_NB); push_aw(A_NW);
        push_w(32'h7, 4'hF, 6); push_w(32'h8, 4'hF, 0);
        wait_b(target);
        void'(b_resp_q.pop_front()); void'(b_resp_q.pop_front());
        expect_rd("AW_stall_NB", A_NB, 32'h7);
        expect_rd("AW_stall_NW", A_NW, 32'h8);

        // W stalls behind a held W while AW is late
        target = b_cnt + 2;
        push_w(32'h9); push_w(32'hA);
        push_aw(A_NB, 6); push_aw(A_NW, 0);
        wait_b(target);
        void'(b_resp_q.pop_front()); void'(b_resp_q.pop_front());
        expect_rd("W_stall_NB", A_NB, 32'h9);
        expect_rd("W_stall_NW", A_NW, 32'hA);

        // write and read issued together
        target = b_cnt + 1;
        push_aw(A_BD); push_w(32'h55AA);
        rd(A_ID);
        compare_data("Concurrent_read_ID", last_rdata, 32'h4C475055);
        wait_b(target);
        void'(b_resp_q.pop_front());
        expect_rd("Concurrent_write_value", A_BD, 32'h55AA);
    endtask

    //========================================
    // reset during a running kernel
    //========================================
    task automatic test_reset_midrun();
        $display("\n--- Testing Reset Mid-run ---");
        configure(32'd9, 32'd9, 32'h90, 32'h90);
        expect_wr("Midrun_START", A_CTRL, 32'h1, OKAY);
        wait_cycles(5);
        compare_bit_simple(1'b1, busy, "Midrun_busy_before_reset");
        do_reset(3);
        compare_bit_simple(1'b0, busy, "Midrun_busy_after_reset");
        compare_bit_simple(1'b0, irq,  "Midrun_irq_after_reset");
        expect_status("Midrun_status_after_reset", 3'b000);
        expect_rd("Midrun_NB_after_reset", A_NB, 32'h0);
        expect_rd("Midrun_NW_after_reset", A_NW, 32'h0);
        expect_rd("Midrun_BI_after_reset", A_BI, 32'h0);
        expect_rd("Midrun_BD_after_reset", A_BD, 32'h0);
        expect_rd("Midrun_CYCLES_after_reset", A_CYC, 32'h0);
        // device is usable again
        configure(32'd1, 32'd1, 32'h0, 32'h0);
        expect_wr("Midrun_START_again", A_CTRL, 32'h1, OKAY);
        wait_cycles(3);
        pulse_done(1); wait_cycles(3);
        expect_status("Midrun_done_again", 3'b010);
    endtask

    //========================================
    // protocol checker results and coverage
    //========================================
    task automatic test_checker_results();
        $display("\n--- Checking Protocol Checker Results ---");
        chk.print_coverage();
        check_true("AXIL_CHECKER", "no_violations", chk.violations == 0);
        check_true("AXIL_COVERAGE", "aw_before_w",  chk.cov_aw_before_w > 0);
        check_true("AXIL_COVERAGE", "w_before_aw",  chk.cov_w_before_aw > 0);
        check_true("AXIL_COVERAGE", "aw_w_same",    chk.cov_aw_w_same > 0);
        check_true("AXIL_COVERAGE", "aw_stall",     chk.cov_aw_stall > 0);
        check_true("AXIL_COVERAGE", "w_stall",      chk.cov_w_stall > 0);
        check_true("AXIL_COVERAGE", "ar_stall",     chk.cov_ar_stall > 0);
        check_true("AXIL_COVERAGE", "b_stall",      chk.cov_b_stall > 0);
        check_true("AXIL_COVERAGE", "r_stall",      chk.cov_r_stall > 0);
        check_true("AXIL_COVERAGE", "slverr_b",     chk.cov_slverr_b > 0);
        check_true("AXIL_COVERAGE", "slverr_r",     chk.cov_slverr_r > 0);
    endtask

endmodule

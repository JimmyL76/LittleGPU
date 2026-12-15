`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// AXI4-Lite Protocol Checker (SVA)
//
// Passive monitor bound to one AXI4-Lite master/slave link. Checks the rules
// from the AMBA AXI4-Lite spec that a hand-written slave most often breaks:
//   - VALID, once asserted, stays asserted until the handshake (all 5 channels)
//   - payload (ADDR/DATA/STRB/RESP) is stable while VALID && !READY
//   - no X/Z on VALID/READY after reset, no X/Z on payload while VALID
//   - VALIDs low during reset (master side) and right after reset (slave side)
//   - a write response only after both its AW and W handshakes
//   - a read response only after its AR handshake
//   - EXOKAY is never returned (not legal in AXI4-Lite)
//   - bounded liveness: a pending write/read gets a response in MAX_WAIT cycles
//
// Every failure increments `violations`, which the testbench turns into a
// counted check so assertion failures fail the regression. Coverage counters
// record whether the stimulus actually exercised the interesting orderings
// (AW before W, W before AW, same cycle) and backpressure on every channel.
//////////////////////////////////////////////////////////////////////////////////

`ifndef AXIL_CHECKER_SV
`define AXIL_CHECKER_SV

module axil_checker #(
    parameter int ADDR_WIDTH = 8,
    parameter int MAX_WAIT   = 64
)(
    input logic                  aclk,
    input logic                  aresetn,
    input logic                  awvalid, awready,
    input logic [ADDR_WIDTH-1:0] awaddr,
    input logic                  wvalid, wready,
    input logic [31:0]           wdata,
    input logic [3:0]            wstrb,
    input logic                  bvalid, bready,
    input logic [1:0]            bresp,
    input logic                  arvalid, arready,
    input logic [ADDR_WIDTH-1:0] araddr,
    input logic                  rvalid, rready,
    input logic [31:0]           rdata,
    input logic [1:0]            rresp
);

    int violations = 0;

    // Coverage counters
    int cov_aw_before_w   = 0;
    int cov_w_before_aw   = 0;
    int cov_aw_w_same     = 0;
    int cov_aw_stall      = 0;  // awvalid && !awready
    int cov_w_stall       = 0;
    int cov_ar_stall      = 0;
    int cov_b_stall       = 0;  // bvalid && !bready (master backpressure)
    int cov_r_stall       = 0;
    int cov_slverr_b      = 0;
    int cov_slverr_r      = 0;

    // Handshake counters (for ordering and liveness)
    int aw_cnt = 0, w_cnt = 0, b_cnt = 0, ar_cnt = 0, r_cnt = 0;
    int b_wait = 0, r_wait = 0;

    wire aw_hs = awvalid && awready;
    wire w_hs  = wvalid  && wready;
    wire b_hs  = bvalid  && bready;
    wire ar_hs = arvalid && arready;
    wire r_hs  = rvalid  && rready;

    wire wr_pending = (aw_cnt > b_cnt) && (w_cnt > b_cnt);
    wire rd_pending = (ar_cnt > r_cnt);

    always @(posedge aclk) begin
        if (!aresetn) begin
            aw_cnt <= 0; w_cnt <= 0; b_cnt <= 0; ar_cnt <= 0; r_cnt <= 0;
            b_wait <= 0; r_wait <= 0;
        end else begin
            if (aw_hs) aw_cnt <= aw_cnt + 1;
            if (w_hs)  w_cnt  <= w_cnt + 1;
            if (b_hs)  b_cnt  <= b_cnt + 1;
            if (ar_hs) ar_cnt <= ar_cnt + 1;
            if (r_hs)  r_cnt  <= r_cnt + 1;

            b_wait <= (wr_pending && !bvalid) ? b_wait + 1 : 0;
            r_wait <= (rd_pending && !rvalid) ? r_wait + 1 : 0;

            // Ordering coverage: compare handshake counts at the moment each
            // side completes (strictly-before vs same-cycle).
            if (aw_hs && w_hs && (aw_cnt == w_cnt)) cov_aw_w_same++;
            else if (w_hs && (w_cnt < aw_cnt))      cov_aw_before_w++;
            else if (aw_hs && (aw_cnt < w_cnt))     cov_w_before_aw++;

            if (awvalid && !awready) cov_aw_stall++;
            if (wvalid  && !wready)  cov_w_stall++;
            if (arvalid && !arready) cov_ar_stall++;
            if (bvalid  && !bready)  cov_b_stall++;
            if (rvalid  && !rready)  cov_r_stall++;
            if (b_hs && bresp == 2'b10) cov_slverr_b++;
            if (r_hs && rresp == 2'b10) cov_slverr_r++;
        end
    end

    `define AXIL_FAIL(msg) begin violations++; $error("[AXIL_CHECKER] %s at %0t", msg, $time); end

    // ---------------- Reset behavior ----------------
    a_master_valid_low_in_reset: assert property (@(posedge aclk)
        !aresetn |-> (!awvalid && !wvalid && !arvalid))
        else `AXIL_FAIL("master VALID asserted during reset")

    a_slave_valid_low_after_reset: assert property (@(posedge aclk)
        !aresetn |=> (!bvalid && !rvalid))
        else `AXIL_FAIL("slave VALID not low after reset")

    // ---------------- No X/Z ----------------
    a_no_x_handshake: assert property (@(posedge aclk) disable iff (!aresetn)
        !$isunknown({awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready}))
        else `AXIL_FAIL("X/Z on a VALID or READY signal")

    a_no_x_aw: assert property (@(posedge aclk) disable iff (!aresetn) awvalid |-> !$isunknown(awaddr))
        else `AXIL_FAIL("X/Z on AWADDR while AWVALID")
    a_no_x_w:  assert property (@(posedge aclk) disable iff (!aresetn) wvalid  |-> !$isunknown({wdata, wstrb}))
        else `AXIL_FAIL("X/Z on WDATA/WSTRB while WVALID")
    a_no_x_b:  assert property (@(posedge aclk) disable iff (!aresetn) bvalid  |-> !$isunknown(bresp))
        else `AXIL_FAIL("X/Z on BRESP while BVALID")
    a_no_x_ar: assert property (@(posedge aclk) disable iff (!aresetn) arvalid |-> !$isunknown(araddr))
        else `AXIL_FAIL("X/Z on ARADDR while ARVALID")
    a_no_x_r:  assert property (@(posedge aclk) disable iff (!aresetn) rvalid  |-> !$isunknown({rdata, rresp}))
        else `AXIL_FAIL("X/Z on RDATA/RRESP while RVALID")

    // ---------------- VALID held until handshake ----------------
    a_aw_valid_hold: assert property (@(posedge aclk) disable iff (!aresetn) (awvalid && !awready) |=> awvalid)
        else `AXIL_FAIL("AWVALID dropped before AWREADY")
    a_w_valid_hold:  assert property (@(posedge aclk) disable iff (!aresetn) (wvalid && !wready)   |=> wvalid)
        else `AXIL_FAIL("WVALID dropped before WREADY")
    a_b_valid_hold:  assert property (@(posedge aclk) disable iff (!aresetn) (bvalid && !bready)   |=> bvalid)
        else `AXIL_FAIL("BVALID dropped before BREADY")
    a_ar_valid_hold: assert property (@(posedge aclk) disable iff (!aresetn) (arvalid && !arready) |=> arvalid)
        else `AXIL_FAIL("ARVALID dropped before ARREADY")
    a_r_valid_hold:  assert property (@(posedge aclk) disable iff (!aresetn) (rvalid && !rready)   |=> rvalid)
        else `AXIL_FAIL("RVALID dropped before RREADY")

    // ---------------- Payload stable while stalled ----------------
    a_aw_stable: assert property (@(posedge aclk) disable iff (!aresetn) (awvalid && !awready) |=> $stable(awaddr))
        else `AXIL_FAIL("AWADDR changed while stalled")
    a_w_stable:  assert property (@(posedge aclk) disable iff (!aresetn) (wvalid && !wready)   |=> $stable({wdata, wstrb}))
        else `AXIL_FAIL("WDATA/WSTRB changed while stalled")
    a_b_stable:  assert property (@(posedge aclk) disable iff (!aresetn) (bvalid && !bready)   |=> $stable(bresp))
        else `AXIL_FAIL("BRESP changed while stalled")
    a_ar_stable: assert property (@(posedge aclk) disable iff (!aresetn) (arvalid && !arready) |=> $stable(araddr))
        else `AXIL_FAIL("ARADDR changed while stalled")
    a_r_stable:  assert property (@(posedge aclk) disable iff (!aresetn) (rvalid && !rready)   |=> $stable({rdata, rresp}))
        else `AXIL_FAIL("RDATA/RRESP changed while stalled")

    // ---------------- Response ordering ----------------
    a_b_after_aw_w: assert property (@(posedge aclk) disable iff (!aresetn) bvalid |-> wr_pending)
        else `AXIL_FAIL("BVALID without completed AW and W handshakes")
    a_r_after_ar:   assert property (@(posedge aclk) disable iff (!aresetn) rvalid |-> rd_pending)
        else `AXIL_FAIL("RVALID without completed AR handshake")

    // ---------------- Legal response codes ----------------
    a_no_exokay_b: assert property (@(posedge aclk) disable iff (!aresetn) bvalid |-> (bresp != 2'b01))
        else `AXIL_FAIL("EXOKAY on BRESP (illegal in AXI4-Lite)")
    a_no_exokay_r: assert property (@(posedge aclk) disable iff (!aresetn) rvalid |-> (rresp != 2'b01))
        else `AXIL_FAIL("EXOKAY on RRESP (illegal in AXI4-Lite)")

    // ---------------- Bounded liveness ----------------
    a_b_liveness: assert property (@(posedge aclk) disable iff (!aresetn) b_wait < MAX_WAIT)
        else `AXIL_FAIL("write response not returned within MAX_WAIT cycles")
    a_r_liveness: assert property (@(posedge aclk) disable iff (!aresetn) r_wait < MAX_WAIT)
        else `AXIL_FAIL("read response not returned within MAX_WAIT cycles")

    `undef AXIL_FAIL

    task automatic print_coverage();
        $display("AXIL coverage: aw_before_w=%0d w_before_aw=%0d aw_w_same=%0d | stalls aw=%0d w=%0d ar=%0d b=%0d r=%0d | slverr b=%0d r=%0d",
                 cov_aw_before_w, cov_w_before_aw, cov_aw_w_same, cov_aw_stall, cov_w_stall, cov_ar_stall,
                 cov_b_stall, cov_r_stall, cov_slverr_b, cov_slverr_r);
    endtask

endmodule

`endif

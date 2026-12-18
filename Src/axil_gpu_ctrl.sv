`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Module Name: axil_gpu_ctrl
// Description: axi4-lite slave for gpu kernel launch control
//
// register map (byte offsets, 32-bit registers)
//   0x00 CTRL        W   bit0 START  write 1 launches kernel  slverr if busy
//                        bit1 CLEAR  write 1 clears DONE and ERR
//                        reads as 0
//   0x04 STATUS      R   bit0 BUSY  bit1 DONE (sticky)  bit2 ERR (sticky)
//   0x08 NUM_BLOCKS  RW  kernel_config.num_blocks           slverr on write if busy
//   0x0C NUM_WARPS   RW  kernel_config.num_warps_per_block  slverr on write if busy
//   0x10 BASE_INSTR  RW  kernel_config.base_instr_addr      slverr on write if busy
//   0x14 BASE_DATA   RW  kernel_config.base_data_addr       slverr on write if busy
//   0x18 CYCLES      R   cycles from launch to kernel_done  frozen after done
//   0x1C ID          R   0x4C475055 ascii LGPU
//   0x20 HW_CONFIG   R   [7:0] cores  [15:8] warps per core  [23:16] threads per warp
//   other offsets    slverr  reads return 0
//
// ERR latches on any write slverr so software ignoring bresp still sees it
// reads never change state so retried or speculative reads are safe
// config registers are write-locked while busy so kernel_config stays stable
// from kernel_start until kernel_done
// irq is level high while DONE is set
//////////////////////////////////////////////////////////////////////////////////

`include "common.sv"
import common_pkg::*;

module axil_gpu_ctrl #(
    parameter int ADDR_WIDTH       = 8, // 256 byte window
    parameter int NUM_CORES        = 4,
    parameter int WARPS_PER_CORE   = 2,
    parameter int THREADS_PER_WARP = 32
    )(
    input  logic aclk,
    input  logic aresetn, // synchronous active-low per axi spec
    // write address channel
    input  logic                  s_axil_awvalid,
    output logic                  s_axil_awready,
    input  logic [ADDR_WIDTH-1:0] s_axil_awaddr,
    input  logic [2:0]            s_axil_awprot, // unused
    // write data channel
    input  logic                  s_axil_wvalid,
    output logic                  s_axil_wready,
    input  logic [31:0]           s_axil_wdata,
    input  logic [3:0]            s_axil_wstrb,
    // write response channel
    output logic                  s_axil_bvalid,
    input  logic                  s_axil_bready,
    output logic [1:0]            s_axil_bresp,
    // read address channel
    input  logic                  s_axil_arvalid,
    output logic                  s_axil_arready,
    input  logic [ADDR_WIDTH-1:0] s_axil_araddr,
    input  logic [2:0]            s_axil_arprot, // unused
    // read data channel
    output logic                  s_axil_rvalid,
    input  logic                  s_axil_rready,
    output logic [31:0]           s_axil_rdata,
    output logic [1:0]            s_axil_rresp,
    // gpu launch interface
    output kernel_config_t kernel_config,
    output logic           kernel_start, // one cycle pulse
    input  logic           kernel_done,
    output logic           irq,
    output logic           busy // high from START until kernel_done, same as STATUS.BUSY
    );

    localparam logic [1:0] RESP_OKAY   = 2'b00;
    localparam logic [1:0] RESP_SLVERR = 2'b10;

    localparam int IDX_WIDTH = ADDR_WIDTH - 2;
    localparam logic [IDX_WIDTH-1:0] REG_CTRL       = 'h0;
    localparam logic [IDX_WIDTH-1:0] REG_STATUS     = 'h1;
    localparam logic [IDX_WIDTH-1:0] REG_NUM_BLOCKS = 'h2;
    localparam logic [IDX_WIDTH-1:0] REG_NUM_WARPS  = 'h3;
    localparam logic [IDX_WIDTH-1:0] REG_BASE_INSTR = 'h4;
    localparam logic [IDX_WIDTH-1:0] REG_BASE_DATA  = 'h5;
    localparam logic [IDX_WIDTH-1:0] REG_CYCLES     = 'h6;
    localparam logic [IDX_WIDTH-1:0] REG_ID         = 'h7;
    localparam logic [IDX_WIDTH-1:0] REG_HW_CONFIG  = 'h8;

    localparam int CTRL_START_BIT = 0;
    localparam int CTRL_CLEAR_BIT = 1;

    localparam logic [31:0] GPU_ID = 32'h4C47_5055;
    localparam logic [31:0] HW_CONFIG_VAL = {8'd0, 8'(THREADS_PER_WARP), 8'(WARPS_PER_CORE), 8'(NUM_CORES)};

    initial begin
        if (ADDR_WIDTH < 6) $fatal(1, "axil_gpu_ctrl ADDR_WIDTH must be >= 6 to decode register map");
    end

    // architectural state
    data_t           num_blocks_q, num_warps_q, cycles_q;
    instr_mem_addr_t base_instr_q;
    data_mem_addr_t  base_data_q;
    logic busy_q, done_q, err_q;

    assign kernel_config.num_blocks          = num_blocks_q;
    assign kernel_config.num_warps_per_block = num_warps_q;
    assign kernel_config.base_instr_addr     = base_instr_q;
    assign kernel_config.base_data_addr      = base_data_q;
    assign irq  = done_q;
    assign busy = busy_q;

    // byte-strobe merge for rw registers
    function automatic logic [31:0] apply_wstrb(input logic [31:0] old_val, input logic [31:0] new_val,
                                                input logic [3:0] strb);
        logic [31:0] merged;
        merged = old_val;
        for (int b = 0; b < 4; b++)
            if (strb[b]) merged[b*8 +: 8] = new_val[b*8 +: 8];
        return merged;
    endfunction

    // =========================================================================
    // write path
    // aw and w captured independently into hold registers in either order
    // write commits once both held and b channel free  ready depends only on hold state
    // =========================================================================
    logic                  aw_hold, w_hold;
    logic [ADDR_WIDTH-1:0] aw_addr_q;
    logic [31:0]           w_data_q;
    logic [3:0]            w_strb_q;

    assign s_axil_awready = !aw_hold;
    assign s_axil_wready  = !w_hold;

    logic wr_fire;
    assign wr_fire = aw_hold && w_hold && (!s_axil_bvalid || s_axil_bready);

    logic [IDX_WIDTH-1:0] wr_idx;
    assign wr_idx = aw_addr_q[ADDR_WIDTH-1:2];

    // write decode
    logic [1:0] wr_resp;
    logic do_start, do_clear, cfg_we;
    always_comb begin
        wr_resp  = RESP_OKAY;
        do_start = 0;
        do_clear = 0;
        cfg_we   = 0;
        case (wr_idx)
            REG_CTRL: begin
                // action bits live in byte 0 so only honored with wstrb[0]
                if (w_strb_q[0] && w_data_q[CTRL_CLEAR_BIT]) do_clear = 1;
                if (w_strb_q[0] && w_data_q[CTRL_START_BIT]) begin
                    if (busy_q) wr_resp = RESP_SLVERR; // no relaunch while running
                    else do_start = 1;
                end
            end
            REG_NUM_BLOCKS, REG_NUM_WARPS, REG_BASE_INSTR, REG_BASE_DATA: begin
                if (busy_q) wr_resp = RESP_SLVERR; // config locked while running
                else cfg_we = 1;
            end
            default: wr_resp = RESP_SLVERR; // read-only or unmapped
        endcase
    end

    // =========================================================================
    // read path
    // one read in flight  arready low while rvalid held  reads have no side effects
    // =========================================================================
    assign s_axil_arready = !s_axil_rvalid;

    logic [IDX_WIDTH-1:0] rd_idx;
    assign rd_idx = s_axil_araddr[ADDR_WIDTH-1:2];

    logic [31:0] rd_data;
    logic [1:0]  rd_resp;
    always_comb begin
        rd_data = '0;
        rd_resp = RESP_OKAY;
        case (rd_idx)
            REG_CTRL:       rd_data = '0; // write-only action register
            REG_STATUS:     rd_data = {29'd0, err_q, done_q, busy_q};
            REG_NUM_BLOCKS: rd_data = num_blocks_q;
            REG_NUM_WARPS:  rd_data = num_warps_q;
            REG_BASE_INSTR: rd_data = base_instr_q;
            REG_BASE_DATA:  rd_data = base_data_q;
            REG_CYCLES:     rd_data = cycles_q;
            REG_ID:         rd_data = GPU_ID;
            REG_HW_CONFIG:  rd_data = HW_CONFIG_VAL;
            default:        rd_resp = RESP_SLVERR;
        endcase
    end

    // =========================================================================
    // sequential logic
    // =========================================================================
    always_ff @(posedge aclk) begin
        if (!aresetn) begin
            aw_hold       <= 0;
            w_hold        <= 0;
            aw_addr_q     <= '0;
            w_data_q      <= '0;
            w_strb_q      <= '0;
            s_axil_bvalid <= 0;
            s_axil_bresp  <= RESP_OKAY;
            s_axil_rvalid <= 0;
            s_axil_rdata  <= '0;
            s_axil_rresp  <= RESP_OKAY;
            num_blocks_q  <= '0;
            num_warps_q   <= '0;
            base_instr_q  <= '0;
            base_data_q   <= '0;
            cycles_q      <= '0;
            busy_q        <= 0;
            done_q        <= 0;
            err_q         <= 0;
            kernel_start  <= 0;
        end else begin
            kernel_start <= 0;

            // capture write address and data independently
            if (s_axil_awvalid && s_axil_awready) begin
                aw_hold   <= 1;
                aw_addr_q <= s_axil_awaddr;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_hold   <= 1;
                w_data_q <= s_axil_wdata;
                w_strb_q <= s_axil_wstrb;
            end

            if (s_axil_bvalid && s_axil_bready) s_axil_bvalid <= 0;

            // commit write and raise response
            if (wr_fire) begin
                aw_hold       <= 0;
                w_hold        <= 0;
                s_axil_bvalid <= 1;
                s_axil_bresp  <= wr_resp;

                if (cfg_we) begin
                    case (wr_idx)
                        REG_NUM_BLOCKS: num_blocks_q <= apply_wstrb(num_blocks_q, w_data_q, w_strb_q);
                        REG_NUM_WARPS:  num_warps_q  <= apply_wstrb(num_warps_q,  w_data_q, w_strb_q);
                        REG_BASE_INSTR: base_instr_q <= apply_wstrb(base_instr_q, w_data_q, w_strb_q);
                        REG_BASE_DATA:  base_data_q  <= apply_wstrb(base_data_q,  w_data_q, w_strb_q);
                        default: ;
                    endcase
                end
                if (do_clear) begin
                    done_q <= 0;
                    err_q  <= 0;
                end
                if (do_start) begin
                    kernel_start <= 1;
                    busy_q       <= 1;
                    done_q       <= 0;
                    cycles_q     <= '0;
                end
                // after clear so error on same write still latches
                if (wr_resp == RESP_SLVERR) err_q <= 1;
            end

            // read response
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1;
                s_axil_rdata  <= rd_data;
                s_axil_rresp  <= rd_resp;
            end else if (s_axil_rvalid && s_axil_rready) begin
                s_axil_rvalid <= 0;
            end

            // completion tracking
            // kernel_done from previous kernel still high during start pulse so ignore it then
            if (busy_q && !kernel_start && kernel_done) begin
                busy_q <= 0;
                done_q <= 1;
            end else if (busy_q) begin
                cycles_q <= cycles_q + 1;
            end
        end
    end

endmodule

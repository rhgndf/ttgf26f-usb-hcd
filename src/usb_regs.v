/*
 * usb_regs.v - register file for USB FS host/device controller
 * Two register-bus ports (SPI port A, I2C port B); port A wins while active.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module usb_regs (
    input  wire        clk,
    input  wire        rst_n,

    // register bus port A (SPI)
    input  wire        a_active,
    input  wire [3:0]  a_addr,
    input  wire [7:0]  a_wdata,
    input  wire        a_we,
    input  wire        a_re,
    output wire [7:0]  a_rdata,

    // register bus port B (I2C)
    input  wire [3:0]  b_addr,
    input  wire [7:0]  b_wdata,
    input  wire        b_we,
    input  wire        b_re,
    output wire [7:0]  b_rdata,

    // status inputs
    input  wire        vbus,
    input  wire        busy,
    input  wire        dp_sync,
    input  wire        dm_sync,
    input  wire        se0_long,
    input  wire [10:0] frame,

    // SIE interface
    output reg  [5:0]  ctrl,
    output reg  [6:0]  addr_reg,
    output reg  [3:0]  cmd_ep,
    output reg  [1:0]  cmd_op,
    output reg         cmd_data1,
    output reg         cmd_any,
    output reg         cmd_pend,
    output wire [6:0]  len_reg,
    output reg         iso,
    output wire [7:0]  buf_rdata,
    input  wire        sie_buf_we,
    input  wire [7:0]  sie_buf_wdata,
    input  wire        sie_buf_inc,
    input  wire        sie_bufptr_clr,
    input  wire        sie_op_done,
    input  wire        sie_res_wr,
    input  wire [7:0]  sie_res_val,
    input  wire        sie_tok_wr,
    input  wire [7:0]  sie_tok_val,
    input  wire        sie_len_wr,
    input  wire [6:0]  sie_len_val,
    input  wire [3:0]  sie_irq_set,

    output wire        irq_pin
);

    localparam ADDR_ID = 4'h0, ADDR_CTRL = 4'h1, ADDR_STATUS = 4'h2,
               ADDR_IRQ = 4'h3, ADDR_IRQ_EN = 4'h4, ADDR_ADDR = 4'h5,
               ADDR_CMD = 4'h6, ADDR_RESULT = 4'h7, ADDR_TOKEN = 4'h8,
               ADDR_LEN = 4'h9, ADDR_DATA = 4'hA, ADDR_FL = 4'hB,
               ADDR_FH = 4'hC, ADDR_BUF = 4'hD, ADDR_HBUF = 4'hE;

    reg [3:0] irq, irq_en;
    reg [7:0] result;
    reg [7:0] token;

    // BUF: [1] SBUF (SIE buffer) [2] AUTO_SWAP [3] ISO
    reg       sbuf, auto_swap;
    // HBUF: [0] buffer accessed by DATA/LEN over SPI/I2C
    reg       hbuf;
    reg [6:0] len0, len1;
    reg [5:0] sptr, hptr;

    assign len_reg = sbuf ? len1 : len0;    // SIE's buffer
    wire [6:0] hlen = hbuf ? len1 : len0;   // host's buffer

    // 128-byte packet buffer in a single-port SRAM (pkt_ram): buffer b is
    // bytes {b, ptr}. Each register (sie_q, host_q) holds the byte at its
    // pointer while *_ok is set; see "packet buffer" below.

    // select the active port (SPI while CS_N is low, else I2C), registered
    // (timing): an SPI access comes >= 8 SCK bits after CS_N falls
    reg         sel_a;
    always @(posedge clk) sel_a <= a_active;
    wire [3:0]  raddr  = sel_a ? a_addr  : b_addr;
    // The SPI/I2C strobes come combinationally from their SCK/SCL edge
    // detectors, so the access is registered here: register writes and the
    // DATA pointer move a clock after the strobe (timing). Read data is
    // still for the current address; the next DATA byte is taken >= 6
    // clocks after the strobe, and its refill now ends 3-4 clocks after.
    reg  [3:0]  waddr;
    reg  [7:0]  wdata;
    reg         wr_en, rd_en;
    always @(posedge clk) begin
        waddr <= raddr;
        wdata <= sel_a ? a_wdata : b_wdata;
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_en <= 0;
            rd_en <= 0;
        end else begin
            wr_en <= sel_a ? a_we : b_we;
            rd_en <= sel_a ? a_re : b_re;
        end
    end

    wire data_wr = wr_en && (waddr == ADDR_DATA);
    wire data_rd = rd_en && (waddr == ADDR_DATA);
    wire len_wr  = wr_en && (waddr == ADDR_LEN);
    wire buf_wr  = wr_en && (waddr == ADDR_BUF);
    wire hbuf_wr = wr_en && (waddr == ADDR_HBUF);

    // ---- pointers ----
    wire [5:0] sptr_next = sie_bufptr_clr ? 6'd0 :
                           (sie_buf_inc || sie_buf_we) ? sptr + 6'd1 : sptr;

    // one-entry pending host write: a host DATA write landing in the same
    // cycle as an SIE write is deferred by one cycle; enough because SIE
    // writes are >=32 clocks apart and host DATA accesses >= ~96.
    reg       hpend;
    reg [7:0] hpend_byte;
    wire      host_issue = !sie_buf_we && (data_wr || hpend);
    wire [7:0] host_byte = hpend ? hpend_byte : wdata;

    wire hptr_clr = len_wr || hbuf_wr || (sie_len_wr && sbuf == hbuf);
    wire [5:0] hptr_next = hptr_clr ? 6'd0 :
                           (data_rd || host_issue) ? hptr + 6'd1 : hptr;

    // AUTO_SWAP: toggle SBUF on a completed non-NAK/non-STALL op
    wire swap_now  = sie_op_done && auto_swap && sie_res_val[6:4] == 3'b0 &&
                     sie_res_val[3:0] != 4'ha && sie_res_val[3:0] != 4'he;
    // next-state buffer selects (same priority as the updates below)

    // ---- packet buffer ----
    // One SRAM access per clock: SIE write, else host write, else a read
    // that refills sie_q or host_q. The read is sampled at the next edge
    // and its data captured at the one after; a pointer move or a write to
    // the same byte in between kills it (and the register) so it is redone.
    // Refill takes 2-3 clocks: the SIE needs its byte >=32 clocks after
    // moving the pointer, the SPI port 6 (SCK <= clk/12).
    wire [6:0] s_addr = {sbuf, sptr};
    wire [6:0] h_addr = {hbuf, hptr};

    reg        sie_ok, host_ok;     // sie_q / host_q valid
    reg        sie_rd, host_rd;     // read sampled at the last edge
    reg  [7:0] sie_q, host_q;

    wire       ram_wr   = sie_buf_we || host_issue;
    wire       sie_want = !sie_ok && !sie_rd;
    wire       rd_sie   = !ram_wr && sie_want;
    wire       rd_host  = !ram_wr && !sie_want && !host_ok && !host_rd;
    // the SIE's address for its writes and refills, else the host's
    wire       a_sie    = sie_buf_we || (!host_issue && sie_want);
    wire [6:0] ram_a    = a_sie ? s_addr : h_addr;
    wire [7:0] ram_q;

    // a pointer move or a write to the byte a register holds kills it;
    // spelled out rather than as *_next != * and ram_a == *_addr, which
    // put the pointer adders and the address mux on the path
    wire same_a    = s_addr == h_addr;
    wire kill_sie  = swap_now || (buf_wr && wdata[1] != sbuf) ||
                     (sie_bufptr_clr ? sptr != 6'd0 : sie_buf_inc) ||
                     sie_buf_we || (host_issue && same_a);
    wire kill_host = (hbuf_wr && wdata[0] != hbuf) ||
                     (hptr_clr ? hptr != 6'd0 : data_rd) ||
                     host_issue || (sie_buf_we && same_a);

    pkt_ram i_ram (
        .clk  (clk),
        .cen  (!rst_n || !(ram_wr || rd_sie || rd_host)),
        .gwen (!ram_wr),
        .a    (ram_a),
        .d    (sie_buf_we ? sie_buf_wdata : host_byte),
        .q    (ram_q)
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sie_ok  <= 0;
            host_ok <= 0;
            sie_rd  <= 0;
            host_rd <= 0;
        end else begin
            sie_rd  <= rd_sie && !kill_sie;
            host_rd <= rd_host && !kill_host;
            sie_ok  <= !kill_sie && (sie_ok || sie_rd);
            host_ok <= !kill_host && (host_ok || host_rd);
        end
    end
    always @(posedge clk) begin
        if (sie_rd)  sie_q  <= ram_q;
        if (host_rd) host_q <= ram_q;
    end

    assign buf_rdata = sie_q;

    // single read port muxed by interface: SPI when CS_N low, else I2C
    reg [7:0] rdata_r;
    always @* begin
        case (raddr)
            ADDR_ID:     rdata_r = 8'h5B;
            ADDR_CTRL:   rdata_r = {2'b0, ctrl};
            ADDR_STATUS: rdata_r = {3'b0, vbus, busy | cmd_pend, se0_long, dp_sync, dm_sync};
            ADDR_IRQ:    rdata_r = {4'b0, irq};
            ADDR_IRQ_EN: rdata_r = {4'b0, irq_en};
            ADDR_ADDR:   rdata_r = {1'b0, addr_reg};
            ADDR_CMD:    rdata_r = {cmd_any, cmd_data1, cmd_op, cmd_ep};
            ADDR_RESULT: rdata_r = result;
            ADDR_TOKEN:  rdata_r = token;
            ADDR_LEN:    rdata_r = {1'b0, hlen};
            ADDR_FL:     rdata_r = frame[7:0];
            ADDR_FH:     rdata_r = {5'b0, frame[10:8]};
            ADDR_BUF:    rdata_r = {4'b0, iso, auto_swap, sbuf, 1'b0};
            ADDR_HBUF:   rdata_r = {7'b0, hbuf};
            default:     rdata_r = 8'h00;
        endcase
    end
    // Registered (timing), address decode included: a read is taken >= 6
    // clocks after its address. DATA comes live from host_q (already a
    // register): the next byte must reach the SPI port within 6 clocks of
    // the strobe.
    reg [7:0] rdata_q;
    reg       rdata_is_data;
    always @(posedge clk) begin
        rdata_q       <= rdata_r;
        rdata_is_data <= raddr == ADDR_DATA;
    end
    wire [7:0] rdata = rdata_is_data ? host_q : rdata_q;
    assign a_rdata = rdata;
    assign b_rdata = rdata;
    assign irq_pin = |(irq & irq_en);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl      <= 0;
            addr_reg  <= 0;
            irq       <= 0;
            irq_en    <= 0;
            cmd_ep    <= 0;
            cmd_op    <= 0;
            cmd_data1 <= 0;
            cmd_any   <= 0;
            len0      <= 0;
            len1      <= 0;
            result    <= 0;
            token     <= 0;
            sbuf      <= 0;
            auto_swap <= 0;
            iso       <= 0;
            hbuf      <= 0;
            sptr      <= 0;
            hptr      <= 0;
            hpend     <= 0;
            hpend_byte <= 0;
            cmd_pend  <= 0;
        end else begin

            sptr <= sptr_next;
            hptr <= hptr_next;

            // deferred host DATA write on SIE-write collision
            if (sie_buf_we && data_wr) begin
                hpend <= 1;
                hpend_byte <= wdata;
            end else if (hpend && !sie_buf_we) begin
                hpend <= 0;
            end

            // completed op disarms CMD. Placed before the register write so a
            // CMD write in the same cycle wins (host: BUSY already reads 0
            // while op_done is in flight; the new op must not become SETUP).
            if (sie_op_done)
                cmd_op <= 0;

            if (wr_en) begin
                case (waddr)
                    ADDR_CTRL:   ctrl <= wdata[5:0];
                    ADDR_IRQ_EN: irq_en <= wdata[3:0];
                    ADDR_ADDR:   addr_reg <= wdata[6:0];
                    // host: queue the op until the SIE can start it
                    ADDR_CMD: if (!busy && (!ctrl[0] || (!cmd_pend && wdata[5:4] != 2'b11))) begin
                        {cmd_any, cmd_data1, cmd_op, cmd_ep} <= wdata;
                        if (ctrl[0]) cmd_pend <= 1;
                    end
                    ADDR_LEN: begin
                        if (hbuf) len1 <= wdata[6:0];
                        else      len0 <= wdata[6:0];
                    end
                    ADDR_BUF: begin
                        sbuf      <= wdata[1];
                        auto_swap <= wdata[2];
                        iso       <= wdata[3];
                    end
                    ADDR_HBUF: hbuf <= wdata[0];
                    default: ;
                endcase
            end

            // IRQ: W1C with set-wins
            irq <= (wr_en && waddr == ADDR_IRQ ? (irq & ~wdata[3:0]) : irq)
                   | sie_irq_set;

            if (sie_res_wr) result <= sie_res_val;
            // TOKEN freezes while IRQ.DONE is pending, so it still names the
            // completed op's token (its EP, with CMD.ANY) when software looks
            if (sie_tok_wr && !irq[0]) token <= sie_tok_val;
            // sie_len_wr arrives the same cycle as op_done: the LEN write
            // lands in the OLD SBUF (nonblocking), before any auto-swap.
            if (sie_len_wr) begin
                if (sbuf) len1 <= sie_len_val;
                else      len0 <= sie_len_val;
            end

            if (swap_now)
                sbuf <= ~sbuf;

            // pending host op: the SIE started it (BUSY), or host mode left
            if (busy || !ctrl[0])
                cmd_pend <= 0;
        end
    end

endmodule

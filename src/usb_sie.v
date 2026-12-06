/*
 * usb_sie.v - streaming USB full-speed host/device SIE.
 * Bit-level PHY (SYNC, NRZI, bit stuffing, EOP) is handled by the vendored
 * ultraembedded core_usb_fs_phy UTMI core; this module keeps the byte
 * layer: packet framing, serial CRC5/CRC16, token decode, transaction FSM.
 * No packet storage: RX bytes stream straight into the register buffer,
 * TX bytes stream out of it. All line I/O synchronous to the 48 MHz clk.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module usb_sie (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        dp_in,
    input  wire        dm_in,
    input  wire [5:0]  ctrl,
    input  wire [6:0]  addr_reg,
    input  wire [3:0]  cmd_ep,
    input  wire [1:0]  cmd_op,
    input  wire        cmd_data1,
    input  wire        cmd_any,
    input  wire        cmd_pend,
    input  wire [6:0]  len_reg,
    input  wire        iso,
    input  wire [7:0]  buf_rdata,
    output reg         busy,
    output reg         dp_sync,
    output reg         dm_sync,
    output reg         se0_long,
    output reg  [10:0] frame,
    output reg         buf_we,
    output wire [7:0]  buf_wdata,
    output reg         buf_inc,
    output reg         bufptr_clr,
    output reg         op_done,
    output wire        res_wr,
    output reg  [7:0]  res_val,
    output reg         tok_wr,
    output wire [7:0]  tok_val,
    output reg         len_wr,
    output wire [6:0]  len_val,
    output wire [3:0]  irq_set,
    output wire        tx_dp,
    output wire        tx_dm,
    output wire        tx_oe,
    output wire        tx_active
);

    // Transaction FSM states
    localparam S_IDLE=3'd0, S_WAIT=3'd1, S_DEVACK=3'd2, S_DEVDATA=3'd3;
    // response timeout in clocks, counted from the end of our EOP's J to
    // rxactive (the end of the reply's SYNC): a reply whose SYNC starts more
    // than ~17 bit times after our SE0->J times out (USB 2.0 7.1.19.1: 16-18)
    localparam [6:0] TIMEOUT = 7'd98;
    // packet IDs
    localparam [3:0] PID_OUT = 4'h1, PID_IN = 4'h9, PID_SOF = 4'h5, PID_SETUP = 4'hd,
                     PID_DATA0 = 4'h3, PID_DATA1 = 4'hb,
                     PID_ACK = 4'h2, PID_NAK = 4'ha, PID_STALL = 4'he;
    // CMD.OP (device: OP_SETUP = 0 means nothing armed)
    localparam [1:0] OP_SETUP = 2'd0, OP_OUT = 2'd1, OP_IN = 2'd2, OP_STALL = 2'd3;
    // RESULT.ERR codes
    localparam [2:0] ERR_OK = 3'd0, ERR_TIMEOUT = 3'd1, ERR_BAD = 3'd2,
                     ERR_OVERFLOW = 3'd3, ERR_UNEXPECTED = 3'd4;

    // ---- vendored UTMI PHY (core_usb_fs_phy) ----
    wire [7:0] utmi_data_in;
    wire       utmi_txready, utmi_rxvalid, utmi_rxactive, utmi_rxerror;
    wire [1:0] utmi_linestate;
    wire       phy_tx_dp, phy_tx_dm, phy_tx_oen;
    reg  [7:0] txd;          // utmi_data_out_i
    reg        txv;          // utmi_txvalid_i

    // the PHY's own reset flop, a clock behind rst_n (timing: its own
    // reset tree); rst_n is synchronised in project.v
    (* keep *) reg phy_rst;
    always @(posedge clk) phy_rst <= ~rst_n;

    usb_fs_phy u_phy (
        .clk_i              (clk),
        .rst_i              (phy_rst),
        .utmi_data_out_i    (txd),
        .utmi_txvalid_i     (txv),
        .utmi_op_mode_i     (2'b00),
        .utmi_xcvrselect_i  (2'b01),
        .utmi_termselect_i  (1'b0),
        .utmi_dppulldown_i  (1'b0),
        .utmi_dmpulldown_i  (1'b0),
        // no differential receiver: rcv = J detector like usb_transceiver.v
        .usb_rx_rcv_i       (dp_in & ~dm_in),
        .usb_rx_dp_i        (dp_in),
        .usb_rx_dn_i        (dm_in),
        .usb_reset_assert_i (ctrl[3]),        // FORCE_SE0 -> STATE_TX_RST
        .utmi_data_in_o     (utmi_data_in),
        .utmi_txready_o     (utmi_txready),
        .utmi_rxvalid_o     (utmi_rxvalid),
        .utmi_rxactive_o    (utmi_rxactive),
        .utmi_rxerror_o     (utmi_rxerror),
        .utmi_linestate_o   (utmi_linestate),
        .usb_tx_dp_o        (phy_tx_dp),
        .usb_tx_dn_o        (phy_tx_dm),
        .usb_tx_oen_o       (phy_tx_oen),
        .usb_reset_detect_o (),
        .usb_en_o           ()
    );

    wire phy_oe = ~phy_tx_oen;
    // The PHY releases the bus on the SE0->J edge of its EOP. Keep driving
    // its idle J for one more bit (EOP = 2 bits SE0 + 1 bit J, USB 2.0
    // 7.1.13.2): a sharp J edge, and >= 2 bit times between our packets.
    reg  [2:0] eop_j;
    wire drv_oe = phy_oe | (eop_j != 0);
    // blank our receiver while we transmit or while FORCE_K is asserted.
    // Registered, so a clock late both ways (timing): our own echo raises
    // rxactive only after a whole SYNC, and a reply starts bit times after
    // our EOP.
    reg  rx_blank;
    always @(posedge clk) rx_blank <= drv_oe | ctrl[4];
    wire rxact     = utmi_rxactive & ~rx_blank;
    wire rxv       = utmi_rxvalid & ~rx_blank;

    // Line outputs, registered together (timing: straight from flops to
    // the pins), so the bus sees all of them a clock late.
    wire line_oe = drv_oe | ctrl[3] | ctrl[4];
    reg  tx_dp_q, tx_dm_q, tx_oe_q, tx_active_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_dp_q <= 0;
            tx_dm_q <= 0;
            tx_oe_q <= 0;
            tx_active_q <= 0;
        end else begin
            tx_dp_q <= ctrl[3] ? 1'b0 : ctrl[4] ? 1'b0 : phy_tx_dp;
            tx_dm_q <= ctrl[3] ? 1'b0 : ctrl[4] ? 1'b1 : phy_tx_dm;
            tx_oe_q <= line_oe;
            tx_active_q <= phy_oe & ~ctrl[3];
        end
    end
    assign tx_dp = tx_dp_q;
    assign tx_dm = tx_dm_q;
    assign tx_oe = tx_oe_q;
    assign tx_active = tx_active_q;

    // ---- our own line state for STATUS/IRQ.LINE (unchanged semantics) ----
    reg [1:0] dp_s, dm_s;
    reg [6:0] se0_count;
    reg [6:0] line_idle_count;
    reg line_sample_dp, line_sample_dm;
    reg line_reported_dp, line_reported_dm;
    reg old_se0_long;

    // ---- shared RX/TX datapath ----
    reg [15:0] crc;
    reg [10:0] cf;           // serial CRC feed shift register (LSB first)
    reg [3:0]  cfcnt;        // bits left to feed
    reg        cf5;          // feed mode: 1 = crc5, 0 = crc16
    reg [6:0]  rxcnt;        // rxvalid bytes this packet (0=PID not yet,1=PID,2..=body)
    reg [3:0]  rx_pid;
    reg        rx_pid_ok;
    reg [7:0]  rx_byte;      // last received byte
    reg [7:0]  tok_lo;       // first byte after PID
    reg        rx_err;       // utmi_rxerror seen during packet
    reg        rxact_d;
    reg        pend_eval;    // EOP seen, waiting for CRC feed to drain
    reg        rx_packet_done;

    // ---- TX byte sequencer ----
    reg        tx_ours;      // a tx_job-issued packet is in flight
    reg        drv_oe_d;
    reg        tx_done;
    reg [3:0]  tx_pid;
    reg [10:0] tx_tok;
    reg [7:0]  tx_rem;       // bytes remaining after the PID byte

    // ---- transaction FSM ----
    reg [2:0] tstate;
    reg [6:0] tim;           // shared response timer (see TIMEOUT)
    reg [3:0] pend_hs;       // device: handshake queued for data EOP
    reg [3:0] tok_pid;       // device: PID of the token that opened this op
    reg       pend_iso;      // device: current op is isochronous (no handshake)
    // host uses cmd_op/cmd_ep/cmd_data1 live: regs freeze them while busy
    reg [3:1] irq_hi;
    reg [15:0] sof_timer;
    reg        sof_pending;
    reg        sof_room;     // sof_timer < 44928, from a clock earlier

    // ---- registered for timing ----
    // Host mode and SOF enable: CTRL fans out across the whole design, so
    // the SIE keeps its own copy, a clock behind (only delays a mode change).
    reg        host, sof_en;
    always @(posedge clk) begin
        host   <= ctrl[0];
        sof_en <= ctrl[0] & ctrl[2];
    end
    // Packet checks, registered every clock: their inputs settle while the
    // CRC feed drains, a clock or more before rx_packet_done reads them.
    reg        tok_good;     // token: 2 bytes, good CRC5
    reg        data_good;    // data: CRC16 present and good
    reg        rx_long;      // data: more than 64 bytes
    reg        addr_hit;     // token address is ours
    reg        ep_hit;       // token endpoint is CMD.EP
    reg        dev_rx_ok;    // device: this OUT/SETUP's data goes to the buffer
    reg        sof_rx;       // device: a good SOF ended (with rx_packet_done)
    // A packet to send (tx_job), loaded into the TX sequencer a clock later.
    reg        job_go;
    reg [3:0]  job_pid;
    reg [10:0] job_tok;      // a clock ago: the token job's payload
    reg [6:0]  job_dlen;     // len_reg a clock ago: the data job's length

    wire rx_se0 = (dp_s[1] == 0 && dm_s[1] == 0);
    // PID class from its low bits: 01 token, 11 data, 10 handshake
    wire       rx_crc5    = (rx_pid[1:0] == 2'b01);
    wire       tx_is_tok  = (tx_pid[1:0] == 2'b01);
    wire       tx_is_data = (tx_pid[1:0] == 2'b11);
    // a new packet may start only once the previous one is fully sent and
    // its tx_done seen (loading a job clears tx_done, else e.g. IRQ.SOF is
    // lost)
    wire       tx_idle    = !tx_ours && !drv_oe && !txv && !job_go;
    // received data goes to the buffer: host only during an IN op (OUT/SETUP
    // keep their TX data for a retry whatever the device answers); device in
    // the data phase of an OUT/SETUP it will ACK
    wire       rx_accept  = host    ? (busy && cmd_op == OP_IN)
                                    : (tstate == S_DEVDATA && pend_hs == PID_ACK);
    // token payload (USB 2.0 8.4.1, LSB first): ADDR[6:0] then ENDP[3:0]
    wire [6:0] tok_addr = tok_lo[6:0];
    wire [3:0] tok_ep   = {rx_byte[2:0], tok_lo[7]}; // last token byte in rx_byte
    assign tok_val = {rx_pid, tok_ep};
    assign len_val = rxcnt - 3;
    assign irq_set = {irq_hi, op_done};
    assign res_wr = op_done;
    wire ep_eq = (tok_ep == cmd_ep);
    always @(posedge clk) begin
        tok_good  <= rx_pid[1:0] == 2'b01 && rxcnt == 3 && crc[4:0] == 5'h6;
        data_good <= rxcnt >= 3 && crc == 16'hb001;
        rx_long   <= rxcnt > 67;
        addr_hit  <= tok_addr == addr_reg;
        ep_hit    <= ep_eq;
        // SETUP is accepted whenever any op is armed
        dev_rx_ok <= (rx_pid == PID_SETUP) ? (cmd_op != OP_SETUP)
                                           : (cmd_op == OP_OUT && (cmd_any || ep_eq));
        sof_room  <= sof_timer < 16'd44927;  // counting up: < 44928 next clock
        job_dlen  <= len_reg;
        // tokens come only from the host's idle state: the SOF job runs
        // while sof_pending, the command's token otherwise
        job_tok   <= sof_pending ? frame : {cmd_ep, addr_reg};
    end
    assign buf_wdata = rx_byte;

    // Queue a packet for transmission (loaded into the TX sequencer on the
    // next clock; tx_idle covers that clock). A token carries job_tok, a
    // data packet is len_reg bytes long and clears the buffer pointer now.
    task tx_job;
        input [3:0] pid;
        begin
            job_go <= 1;
            job_pid <= pid;
            if (pid[1:0] == 2'b11)
                bufptr_clr <= 1;
        end
    endtask

    // next TX byte after the one just accepted (tx_rem is pre-decrement count)
    wire [7:0] tx_next =
        tx_is_tok ? ((tx_rem == 8'd2) ? tx_tok[7:0] : {~crc[4:0], tx_tok[10:8]}) :
        /* data */  ((tx_rem > 8'd2)  ? buf_rdata :
                     (tx_rem == 8'd2) ? ~crc[7:0] : ~crc[15:8]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dp_s <= 2'b11;
            dm_s <= 2'b00;
            dp_sync <= 1;
            dm_sync <= 0;
            se0_count <= 0;
            line_idle_count <= 0;
            line_sample_dp <= 1;
            line_sample_dm <= 0;
            line_reported_dp <= 1;
            line_reported_dm <= 0;
            se0_long <= 0;
            old_se0_long <= 0;
            crc <= 0;
            cf <= 0;
            cfcnt <= 0;
            cf5 <= 0;
            rxcnt <= 0;
            rx_pid <= 0;
            rx_pid_ok <= 0;
            rx_byte <= 0;
            tok_lo <= 0;
            rx_err <= 0;
            rxact_d <= 0;
            pend_eval <= 0;
            rx_packet_done <= 0;
            tx_ours <= 0;
            drv_oe_d <= 0;
            eop_j <= 0;
            txv <= 0;
            txd <= 0;
            tx_pid <= 0;
            tx_tok <= 0;
            tx_rem <= 0;
            tx_done <= 0;
            tstate <= S_IDLE;
            tim <= 0;
            pend_hs <= 0;
            tok_pid <= 0;
            pend_iso <= 0;
            sof_timer <= 0;
            sof_pending <= 0;
            frame <= 0;
            busy <= 0;
            buf_we <= 0;
            buf_inc <= 0;
            bufptr_clr <= 0;
            op_done <= 0;
            res_val <= 0;
            tok_wr <= 0;
            len_wr <= 0;
            irq_hi <= 0;
            job_go <= 0;
            job_pid <= 0;
            sof_rx <= 0;
        end else begin
            dp_s <= {dp_s[0], dp_in};
            dm_s <= {dm_s[0], dm_in};
            dp_sync <= dp_s[1];
            dm_sync <= dm_s[1];
            tx_done <= 0;
            bufptr_clr <= 0;
            op_done <= 0;
            tok_wr <= 0;
            len_wr <= 0;
            irq_hi <= 0;
            rx_packet_done <= 0;
            buf_we <= 0;
            buf_inc <= 0;
            job_go <= 0;
            sof_rx <= 0;

            // SE0 detect / line-idle irq
            if (rx_se0) begin
                if (se0_count != 7'd127)
                    se0_count <= se0_count + 1;
                else
                    se0_long <= 1;
            end else begin
                se0_count <= 0;
                se0_long <= 0;
            end
            if (se0_long != old_se0_long) begin
                irq_hi[2] <= 1;
                old_se0_long <= se0_long;
                if (se0_long) begin
                    line_reported_dp <= 0;
                    line_reported_dm <= 0;
                end
            end
            if (line_oe || rxact || rx_se0) begin
                line_idle_count <= 0;
            end else if (dp_s[1] != line_sample_dp || dm_s[1] != line_sample_dm) begin
                line_sample_dp <= dp_s[1];
                line_sample_dm <= dm_s[1];
                line_idle_count <= 0;
            end else if (line_idle_count != 7'd127) begin
                line_idle_count <= line_idle_count + 1;
            end
            // report the settled sample, not the live line: a packet's
            // first K arrives while the count still reads 127
            if (line_idle_count == 7'd127 &&
                (line_sample_dp != line_reported_dp ||
                 line_sample_dm != line_reported_dm)) begin
                line_reported_dp <= line_sample_dp;
                line_reported_dm <= line_sample_dm;
                irq_hi[2] <= 1;
            end

            // Host SOF timer
            if (sof_en) begin
                if (sof_timer == 16'd47999) begin
                    sof_timer <= 0;
                    frame <= frame + 1;
                    sof_pending <= 1;
                end else sof_timer <= sof_timer + 1;
            end else begin
                sof_timer <= 0;
                sof_pending <= 0;
            end
            // device: frame number from SOF (at rx_packet_done, see below)
            if (sof_rx) begin
                frame <= {rx_byte[2:0], tok_lo};
                irq_hi[1] <= 1;
            end

            // ---------------- serial CRC feed ----------------
            if (cfcnt != 0) begin
                if (cf5)
                    crc[4:0] <= {1'b0, crc[4:1]} ^ ((crc[0] ^ cf[0]) ? 5'h14 : 5'h0);
                else
                    crc <= {1'b0, crc[15:1]} ^ ((crc[0] ^ cf[0]) ? 16'ha001 : 16'h0);
                cf <= {1'b0, cf[10:1]};
                cfcnt <= cfcnt - 1;
            end

            // ---------------- UTMI RX byte layer ----------------
            rxact_d <= rxact;
            drv_oe_d <= drv_oe;
            eop_j <= phy_oe ? 3'd4 : eop_j - {2'b0, eop_j != 0};
            if (rxact && !rxact_d) begin
                // start of packet (first byte after SYNC)
                rxcnt <= 0;
                crc <= 16'hffff;
                cfcnt <= 0;
                rx_err <= 0;
                rx_pid_ok <= 0;
            end
            // (rxact_d: an SE1 abort is flagged the cycle after rxactive drops)
            if ((rxact || rxact_d) && utmi_rxerror)
                rx_err <= 1;
            if (rxv) begin
                rx_byte <= utmi_data_in;
                if (rxcnt == 0) begin
                    // PID byte
                    rx_pid <= utmi_data_in[3:0];
                    rx_pid_ok <= (utmi_data_in[7:4] == ~utmi_data_in[3:0]);
                    rxcnt <= 1;
                end else begin
                    if (rxcnt != 127)
                        rxcnt <= rxcnt + 1;
                    if (rxcnt == 1)
                        tok_lo <= utmi_data_in;
                    if (rxcnt >= 1 && rxcnt < 65 && rx_accept) begin
                        buf_we <= 1;
                    end
                    // CRC covers every byte after the PID
                    cf <= {3'b0, utmi_data_in};
                    cfcnt <= 8;
                    cf5 <= rx_crc5;
                end
            end
            // end of packet: rxactive falls; evaluate once the CRC feed has
            // drained (the last byte's bits finish a few clocks later)
            if (rxact_d && !rxact)
                pend_eval <= 1;
            if (pend_eval && cfcnt == 0 && !rxv) begin
                pend_eval <= 0;
                rx_packet_done <= 1;
                sof_rx <= !host && rx_pid == PID_SOF && rx_pid_ok && !rx_err &&
                          rxcnt == 3 && crc[4:0] == 5'h6;
            end

            // ---------------- UTMI TX byte layer ----------------
            // tx_done when the PHY finishes driving (our packets only)
            if (drv_oe_d && !drv_oe && tx_ours) begin
                tx_done <= 1;
                tx_ours <= 0;
            end
            if (txv && utmi_txready) begin
                if (tx_rem == 0) begin
                    txv <= 0;
                end else begin
                    tx_rem <= tx_rem - 1;
                    txd <= tx_next;
                    // feed body bits into the CRC
                    if (tx_is_tok && tx_rem == 8'd2) begin
                        cf <= tx_tok;
                        cfcnt <= 11;
                        cf5 <= 1;
                    end else if (tx_is_data && tx_rem > 8'd2) begin
                        cf <= {3'b0, buf_rdata};
                        cfcnt <= 8;
                        cf5 <= 0;
                        buf_inc <= 1;
                    end
                end
            end

            // load a packet queued by tx_job last clock
            if (job_go) begin
                tx_pid <= job_pid;
                tx_tok <= job_tok;
                txd <= {~job_pid, job_pid};
                txv <= 1;
                tx_ours <= 1;
                tx_done <= 0;
                crc <= 16'hffff;
                case (job_pid[1:0])
                    2'b01:   tx_rem <= 8'd2;                    // token
                    2'b11:   tx_rem <= {1'b0, job_dlen} + 8'd2; // data
                    default: tx_rem <= 0;                       // handshake
                endcase
            end

            // ---------------- packet interpretation at EOP ----------------
            // Tokens end with rxcnt==3 (PID + 2 bytes); data length = rxcnt-3.
            if (rx_packet_done) begin
                if (!host) begin
                    // corrupted packets are ignored in device mode
                    if (rx_pid_ok && !rx_err) begin
                        // ---------- device ----------
                        if (tok_good) begin
                            // any new token ends a pending data/ACK phase: the
                            // host has moved on (possibly to another device)
                            tstate <= S_IDLE;
                            if (rx_pid != PID_SOF && addr_hit) begin  // SOF: sof_rx
                                tok_wr <= 1;
                                tok_pid <= rx_pid;
                                pend_iso <= iso && ep_hit &&
                                            (rx_pid == PID_OUT || rx_pid == PID_IN);

                                if (rx_pid == PID_IN) begin
                                    if (cmd_op == OP_IN && ep_hit) begin
                                        tx_job(cmd_data1 ? PID_DATA1 : PID_DATA0);
                                        tstate <= S_DEVACK;
                                        tim <= 0;
                                    end else begin
                                        // isochronous endpoint: never a handshake
                                        if (!(iso && ep_hit))
                                            tx_job((cmd_op == OP_STALL && ep_hit) ? PID_STALL : PID_NAK);
                                        irq_hi[3] <= 1;
                                    end
                                end else if (rx_pid == PID_OUT || rx_pid == PID_SETUP) begin
                                    // SETUP never NAKed: unarmed -> no handshake
                                    pend_hs <= dev_rx_ok                      ? PID_ACK :
                                               (rx_pid == PID_SETUP)          ? 4'h0 :
                                               (cmd_op == OP_STALL && ep_hit) ? PID_STALL : PID_NAK;
                                    if (dev_rx_ok) bufptr_clr <= 1;
                                    else           irq_hi[3] <= 1;
                                    tstate <= S_DEVDATA;
                                    tim <= 0;
                                end
                            end
                        end else if ((rx_pid == PID_DATA0 || rx_pid == PID_DATA1) && tstate == S_DEVDATA) begin
                            // data phase of OUT/SETUP
                            tstate <= S_IDLE;
                            if (data_good) begin
                                if (pend_hs == PID_ACK) begin
                                    len_wr <= 1;
                                    res_val <= {(rx_pid == PID_DATA1), 3'b0, tok_pid};
                                    op_done <= 1;
                                end
                                if (!pend_iso && pend_hs != 4'h0)
                                    tx_job(pend_hs);
                            end
                        end else if (rx_pid == PID_ACK && tstate == S_DEVACK) begin
                            op_done <= 1;
                            res_val <= {4'b0, tok_pid};
                            tstate <= S_IDLE;
                        end
                    end
                end else if (tstate == S_WAIT) begin
                    // ---------- host: the first packet after our token/data
                    // ends the transaction, whatever it is ----------
                    busy <= 0;
                    tstate <= S_IDLE;
                    op_done <= 1;
                    if (!rx_pid_ok || rx_err) begin
                        // PID check, bit-stuff or line error
                        res_val <= {1'b0, ERR_BAD, 4'h0};
                    end else if (rx_pid == PID_NAK || rx_pid == PID_STALL ||
                                 (rx_pid == PID_ACK && cmd_op != OP_IN)) begin
                        // NAK / STALL, or ACK to SETUP/OUT
                        res_val <= {4'b0, rx_pid};
                    end else if ((rx_pid == PID_DATA0 || rx_pid == PID_DATA1) && cmd_op == OP_IN) begin
                        // IN data
                        if (rx_long) begin
                            res_val <= {1'b0, ERR_OVERFLOW, rx_pid};
                        end else if (data_good) begin
                            len_wr <= 1;
                            if (!iso)
                                tx_job(PID_ACK);
                            res_val <= {(rx_pid == PID_DATA1), ERR_OK, rx_pid};
                        end else begin
                            res_val <= {1'b0, ERR_BAD, 4'h0};
                        end
                    end else begin
                        // valid packet of the wrong type (DATA to SETUP/OUT,
                        // ACK to IN, a token, ...)
                        res_val <= {1'b0, ERR_UNEXPECTED, rx_pid};
                    end
                end
            end

            // ---------------- transaction FSM ----------------
            case (tstate)
                S_IDLE: begin
                    if (host && !busy && sof_pending && tx_idle) begin
                        tx_job(PID_SOF);
                        sof_pending <= 0;
                    end else if (host && !busy && cmd_pend && cmd_op != OP_STALL && tx_idle &&
                                 (!sof_en || sof_room)) begin
                        busy <= 1;
                        tx_job(cmd_op == OP_IN ? PID_IN : cmd_op == OP_SETUP ? PID_SETUP : PID_OUT);
                        bufptr_clr <= 1;
                    end
                    // host token done -> chain data packet or wait for IN response
                    if (busy && tx_done) begin
                        if (tx_pid == PID_IN) begin
                            tstate <= S_WAIT;
                            tim <= 0;
                        end else if (tx_pid == PID_SETUP || tx_pid == PID_OUT) begin
                            // SETUP data is always DATA0
                            tx_job((cmd_data1 && tx_pid == PID_OUT) ? PID_DATA1 : PID_DATA0);
                        end else if (tx_pid == PID_DATA0 || tx_pid == PID_DATA1) begin
                            if (iso && cmd_op == OP_OUT) begin
                                // iso OUT: no handshake expected
                                busy <= 0;
                                op_done <= 1;
                                res_val <= 8'h00;
                            end else begin
                                tstate <= S_WAIT;
                                tim <= 0;
                            end
                        end
                    end
                    if (tx_done && tx_pid == PID_SOF)
                        irq_hi[1] <= 1;
                end
                S_WAIT, S_DEVACK, S_DEVDATA: begin
                    // iso device IN: complete when the data packet is sent
                    if (tstate == S_DEVACK && pend_iso && tx_done) begin
                        op_done <= 1;
                        res_val <= {4'b0, tok_pid};
                        tstate <= S_IDLE;
                    end else if (rxact || drv_oe || txv || job_go) begin
                        tim <= 0; // own transmit still in flight
                    end else if (tim == TIMEOUT-1) begin
                        tstate <= S_IDLE;
                        if (tstate == S_WAIT) begin
                            busy <= 0;
                            op_done <= 1;
                            res_val <= {1'b0, ERR_TIMEOUT, 4'h0};
                        end
                        // device: no ACK keeps the IN endpoint armed; no data
                        // packet after an OUT/SETUP token drops the transaction
                    end else tim <= tim + 1;
                end
                default: tstate <= S_IDLE;
            endcase
        end
    end

    wire _unused = &{utmi_linestate, 1'b0};

endmodule

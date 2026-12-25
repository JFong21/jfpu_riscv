// Debug Module, RISC-V External Debug Support 0.13.2 (the version OpenOCD 0.12 speaks)
//
// One hart, no program buffer. What a debugger gets:
//   - halt, resume, single-step (dmcontrol haltreq/resumereq, dcsr.step), reset (ndmreset)
//   - abstract commands, Access Register only, 32-bit: x0-x31 (regno 0x1000-0x101f), f0-f31
//     (0x1020-0x103f, with the F extension) and every CSR (0x0000-0x0fff), including dcsr, dpc
//     and the trigger CSRs. The core has to be halted.
//     The core does the access itself, through rv32i_datapath's dbg_reg port
//   - System Bus Access (sbcs/sbaddress0/sbdata0, sbversion 1): 8/16/32-bit reads and writes
//     anywhere the core's loads and stores reach (RAM, the timer, Wishbone), with
//     sbreadonaddr, sbreadondata and sbautoincrement, while the core runs or is halted.
//     rv32i_core slips each access into a cycle the core's own MEM stage isn't using, and a
//     write to RAM also lands in the instruction memory (that is how a debugger loads a
//     program or plants a software breakpoint)
// OpenOCD needs no program buffer for any of that (it warns that it can't run fence.i, which
// this core doesn't need: nothing caches instructions, and the instruction memory takes the
// debugger's writes directly).
//
// Not here: hartreset, resethaltreq, abstractauto, aarpostincrement, postexec, quick access,
// abstract memory access, authentication. dmactive = 0 holds everything else in reset.
//
// The DMI side is rv32i_dtm's: dmi_req is a one-cycle pulse, and dmi_rdata (the register as it
// was, before the access's side effects) is valid the cycle after.
// rst_n is the Debug Module's own reset; ndmreset must not reach it.

module rv32i_dm (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        dmi_req,
    input  logic        dmi_wr,
    input  logic [6:0]  dmi_addr,
    input  logic [31:0] dmi_wdata,
    output logic [31:0] dmi_rdata,

    output logic        ndmreset,       // reset the core and the rest of the system, not this

    // the hart (rv32i_datapath dbg_*)
    output logic        halt_req,
    output logic        resume_req,     // pulse
    input  logic        halted,
    input  logic        resume_ack,     // pulse
    output logic        reg_req,        // held until reg_ack
    output logic        reg_wr,
    output logic [15:0] reg_addr,
    output logic [31:0] reg_wdata,
    input  logic        reg_ack,
    input  logic        reg_err,
    input  logic [31:0] reg_rdata,

    // system bus (rv32i_core): held until mem_ack, read data with it
    output logic        mem_req,
    output logic        mem_wr,
    output logic [31:0] mem_addr,
    output logic [1:0]  mem_size,       // 0 byte, 1 half, 2 word
    output logic [31:0] mem_wdata,
    input  logic        mem_ack,
    input  logic [31:0] mem_rdata
);

    localparam logic [6:0] A_DATA0      = 7'h04;
    localparam logic [6:0] A_DMCONTROL  = 7'h10;
    localparam logic [6:0] A_DMSTATUS   = 7'h11;
    localparam logic [6:0] A_HARTINFO   = 7'h12;
    localparam logic [6:0] A_ABSTRACTCS = 7'h16;
    localparam logic [6:0] A_COMMAND    = 7'h17;
    localparam logic [6:0] A_SBCS       = 7'h38;
    localparam logic [6:0] A_SBADDRESS0 = 7'h39;
    localparam logic [6:0] A_SBDATA0    = 7'h3C;
    localparam logic [6:0] A_HALTSUM0   = 7'h40;

    // cmderr
    localparam logic [2:0] ERR_BUSY  = 3'd1;
    localparam logic [2:0] ERR_NOTSUP = 3'd2;
    localparam logic [2:0] ERR_EXC   = 3'd3;
    localparam logic [2:0] ERR_HALT  = 3'd4;

    logic        dmactive, haltreq, ndmreset_q, resumeack, havereset, resume_wait;
    logic        busy;
    logic [2:0]  cmderr;
    logic [31:0] data0;
    logic        sbbusy, sbbusyerror, sbreadonaddr, sbautoinc, sbreadondata;
    logic [2:0]  sbaccess, sberror;
    logic [31:0] sbaddr, sbdata;

    assign ndmreset = ndmreset_q;
    assign halt_req = haltreq;

    // ---- what a read returns: the register before this access changes anything
    logic [31:0] rdata;
    logic        unavail, running;
    assign unavail = ndmreset_q;
    assign running = !halted && !unavail;
    always_comb begin
        case (dmi_addr)
            A_DATA0:      rdata = data0;
            A_DMCONTROL:  rdata = {haltreq, 29'd0, ndmreset_q, dmactive};
            // impebreak 0, havereset 19:18, resumeack 17:16, nonexistent 0, unavail 13:12,
            // running 11:10, halted 9:8, authenticated, version 2 (0.13)
            A_DMSTATUS:   rdata = {12'd0, havereset, havereset, resumeack, resumeack, 2'b00,
                                   unavail, unavail, running, running, halted, halted,
                                   1'b1, 3'b000, 4'd2};
            A_HARTINFO:   rdata = 32'd0;
            // progbufsize 0, busy, cmderr, datacount 1
            A_ABSTRACTCS: rdata = {3'd0, 5'd0, 11'd0, busy, 1'b0, cmderr, 4'd0, 4'd1};
            // sbversion 1, sbasize 32, 32/16/8-bit accesses
            A_SBCS:       rdata = {3'd1, 6'd0, sbbusyerror, sbbusy, sbreadonaddr, sbaccess,
                                   sbautoinc, sbreadondata, sberror, 7'd32, 5'b00111};
            A_SBADDRESS0: rdata = sbaddr;
            A_SBDATA0:    rdata = sbdata;
            A_HALTSUM0:   rdata = {31'd0, halted};
            default:      rdata = 32'd0;
        endcase
    end

    // ---- a system bus access can start: legal size, aligned, no error waiting to be cleared
    function automatic logic [2:0] sb_check(input logic [2:0] acc, input logic [31:0] a);
        if (acc > 3'd2)                                     return 3'd4;   // size not supported
        if ((acc == 3'd1 && a[0]) || (acc == 3'd2 && |a[1:0])) return 3'd3; // misaligned
        return 3'd0;
    endfunction

    logic wr, rd;
    assign wr = dmi_req && dmi_wr;
    assign rd = dmi_req && !dmi_wr;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dmi_rdata   <= '0;
            dmactive    <= 1'b0;
            havereset   <= 1'b1;
        end else begin
            if (dmi_req) dmi_rdata <= rdata;
            if (wr && dmi_addr == A_DMCONTROL) begin
                dmactive <= dmi_wdata[0];
                if (dmactive && dmi_wdata[28]) havereset <= 1'b0;     // ackhavereset
            end
            if (ndmreset_q) havereset <= 1'b1;
        end
    end

    // everything dmactive = 0 resets
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            haltreq      <= 1'b0;
            ndmreset_q   <= 1'b0;
            resumeack    <= 1'b0;
            resume_req   <= 1'b0;
            resume_wait  <= 1'b0;
            busy         <= 1'b0;
            cmderr       <= '0;
            data0        <= '0;
            reg_req      <= 1'b0;
            reg_wr       <= 1'b0;
            reg_addr     <= '0;
            reg_wdata    <= '0;
            sbbusy       <= 1'b0;
            sbbusyerror  <= 1'b0;
            sbreadonaddr <= 1'b0;
            sbaccess     <= 3'd2;
            sbautoinc    <= 1'b0;
            sbreadondata <= 1'b0;
            sberror      <= '0;
            sbaddr       <= '0;
            sbdata       <= '0;
            mem_req      <= 1'b0;
            mem_wr       <= 1'b0;
            mem_addr     <= '0;
            mem_size     <= '0;
            mem_wdata    <= '0;
        end else if (!dmactive) begin
            haltreq      <= 1'b0;
            ndmreset_q   <= 1'b0;
            resumeack    <= 1'b0;
            resume_req   <= 1'b0;
            resume_wait  <= 1'b0;
            busy         <= 1'b0;
            cmderr       <= '0;
            data0        <= '0;
            reg_req      <= 1'b0;
            sbbusy       <= 1'b0;
            sbbusyerror  <= 1'b0;
            sbreadonaddr <= 1'b0;
            sbaccess     <= 3'd2;
            sbautoinc    <= 1'b0;
            sbreadondata <= 1'b0;
            sberror      <= '0;
            sbaddr       <= '0;
            sbdata       <= '0;
            mem_req      <= 1'b0;
        end else begin
            resume_req <= 1'b0;

            // ---- run control
            if (wr && dmi_addr == A_DMCONTROL) begin
                haltreq    <= dmi_wdata[31];
                ndmreset_q <= dmi_wdata[1];
                // resumereq (ignored with haltreq set): once, if halted. A hart that is
                // already running has nothing to do, so it counts as resumed at once
                if (dmi_wdata[30] && !dmi_wdata[31]) begin
                    resumeack <= !halted;
                    if (halted) begin
                        resume_req  <= 1'b1;
                        resume_wait <= 1'b1;
                    end
                end
            end
            if (resume_wait && resume_ack) begin
                resume_wait <= 1'b0;
                resumeack   <= 1'b1;
            end

            // ---- abstract commands
            if (wr && dmi_addr == A_ABSTRACTCS)
                cmderr <= cmderr & ~dmi_wdata[10:8];                  // write 1 to clear
            if (dmi_req && (dmi_addr == A_DATA0 || (wr && dmi_addr == A_COMMAND)) && busy) begin
                if (cmderr == 3'd0) cmderr <= ERR_BUSY;
            end else begin
                if (wr && dmi_addr == A_DATA0) data0 <= dmi_wdata;
                if (wr && dmi_addr == A_COMMAND && cmderr == 3'd0) begin
                    // Access Register: cmdtype 0. aarsize 22:20, aarpostincrement 19,
                    // postexec 18, transfer 17, write 16, regno 15:0
                    if (dmi_wdata[31:24] != 8'd0 || dmi_wdata[19] || dmi_wdata[18])
                        cmderr <= ERR_NOTSUP;
                    else if (dmi_wdata[17]) begin
                        if (dmi_wdata[22:20] != 3'd2) cmderr <= ERR_NOTSUP;   // 32-bit only
                        else if (!halted)             cmderr <= ERR_HALT;
                        else begin
                            busy      <= 1'b1;
                            reg_req   <= 1'b1;
                            reg_wr    <= dmi_wdata[16];
                            reg_addr  <= dmi_wdata[15:0];
                            reg_wdata <= data0;
                        end
                    end
                    // transfer = 0 and no postexec: nothing to do
                end
            end
            if (reg_req && reg_ack) begin
                reg_req <= 1'b0;
                busy    <= 1'b0;
                if (reg_err)      cmderr <= ERR_EXC;
                else if (!reg_wr) data0  <= reg_rdata;
            end

            // ---- system bus access
            if (wr && dmi_addr == A_SBCS) begin
                if (dmi_wdata[22]) sbbusyerror <= 1'b0;
                sberror <= sberror & ~dmi_wdata[14:12];
                if (!sbbusy) begin
                    sbreadonaddr <= dmi_wdata[20];
                    sbaccess     <= dmi_wdata[19:17];
                    sbautoinc    <= dmi_wdata[16];
                    sbreadondata <= dmi_wdata[15];
                end
            end
            if (dmi_req && (dmi_addr == A_SBADDRESS0 || dmi_addr == A_SBDATA0) && sbbusy) begin
                // touched while an access is still running (a read just returns the old data)
                if (wr || dmi_addr == A_SBDATA0) sbbusyerror <= 1'b1;
            end else if (dmi_req && !sbbusyerror && sberror == 3'd0) begin
                // a write to sbaddress0 (with sbreadonaddr) or a read of sbdata0 (with
                // sbreadondata) starts a read, a write to sbdata0 starts a write
                if ((wr && dmi_addr == A_SBADDRESS0 && sbreadonaddr) ||
                    (rd && dmi_addr == A_SBDATA0 && sbreadondata) ||
                    (wr && dmi_addr == A_SBDATA0)) begin
                    logic [31:0] a;
                    a = (wr && dmi_addr == A_SBADDRESS0) ? dmi_wdata : sbaddr;
                    if (sb_check(sbaccess, a) != 3'd0) begin
                        sberror <= sb_check(sbaccess, a);
                    end else begin
                        sbbusy    <= 1'b1;
                        mem_req   <= 1'b1;
                        mem_wr    <= wr && dmi_addr == A_SBDATA0;
                        mem_addr  <= a;
                        mem_size  <= sbaccess[1:0];
                        mem_wdata <= dmi_wdata;
                    end
                end
            end
            if (wr && dmi_addr == A_SBADDRESS0 && !sbbusy) sbaddr <= dmi_wdata;
            if (wr && dmi_addr == A_SBDATA0    && !sbbusy) sbdata <= dmi_wdata;
            if (mem_req && mem_ack) begin
                mem_req <= 1'b0;
                sbbusy  <= 1'b0;
                if (!mem_wr) sbdata <= mem_rdata;
                if (sbautoinc) sbaddr <= mem_addr + (32'd1 << mem_size);
            end
        end
    end

endmodule

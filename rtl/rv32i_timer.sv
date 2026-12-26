// machine timer and software interrupt, laid out like the RISC-V CLINT for one hart, so
// firmware written for the usual mtime/mtimecmp/msip addresses works unchanged
//
//   +0x0000  msip         bit 0 raises the machine software interrupt
//   +0x4000  mtimecmp     low word   \  the timer interrupt is pending while
//   +0x4004  mtimecmp     high word  /  mtime >= mtimecmp (unsigned, 64 bits)
//   +0xBFF8  mtime        low word, read/write, counts up once every DIV clocks
//   +0xBFFC  mtime        high word
//   anything else in the 64 KiB reads 0, and writes to it are dropped
//
// mtimecmp resets to all ones, so nothing fires until firmware sets it. Clearing the interrupt
// means writing mtimecmp (or msip) - the usual way is to add the period to it.
//
// The access comes from the MEM stage like any other store or load (rv32i_dbus routes it here),
// and a read's data is registered so it lands in WB with the others.
//
// irq_timer and irq_soft come straight from flops, which rv32i_csr needs. irq_timer is computed
// from what mtime and mtimecmp become on this edge, not what they were, so the write that clears
// it takes effect on the same edge as the write itself. Otherwise an instruction right behind
// that write that turns interrupts on (csrsi mstatus, 8) would let the next one see the stale
// pending bit and take a spurious interrupt.
//
// That compare is done once per kind of write, in parallel, and the address decode only picks
// one of five results at the end: each compare sees at most the write data merged into one
// half, never the decode. One 64-bit compare after the decode and the next-value mux was the
// SoC's worst estimated path (the bus address -> decode -> mux -> carry chain, 10.2 ns est,
// SoC guide 52). The result is the same bit on every edge (the writes are exclusive).

module rv32i_timer #(
    parameter int DIV = 1               // mtime ticks every DIV clocks: CLK_HZ/1e6 gives microseconds
)(
    input  logic        clk,
    input  logic        rst_n,

    input  logic        sel,            // an access in MEM this cycle
    input  logic        we,
    input  logic [15:0] addr,           // byte offset in the block
    input  logic [3:0]  be,             // byte lanes of a write
    input  logic [31:0] wdata,          // already on its lanes
    output logic [31:0] rdata,          // the read, a cycle later (WB)

    output logic [63:0] mtime,
    output logic        irq_timer,
    output logic        irq_soft
);

    logic [63:0] mtimecmp, mtime_n, mtimecmp_n;
    logic        tick;

    function automatic logic [31:0] merge(input logic [31:0] old, input logic [31:0] d,
                                          input logic [3:0] lanes);
        for (int i = 0; i < 4; i++)
            if (lanes[i]) old[8*i +: 8] = d[8*i +: 8];
        return old;
    endfunction

    generate
        if (DIV > 1) begin : g_div
            logic [$clog2(DIV)-1:0] cnt;
            always_ff @(posedge clk or negedge rst_n)
                if (!rst_n)                       cnt <= '0;
                else if (cnt == DIV[$clog2(DIV)-1:0] - 1'b1) cnt <= '0;
                else                              cnt <= cnt + 1'b1;
            assign tick = cnt == DIV[$clog2(DIV)-1:0] - 1'b1;
        end else begin : g_nodiv
            assign tick = 1'b1;
        end
    endgenerate

    logic w_msip, w_cmp_lo, w_cmp_hi, w_time_lo, w_time_hi;
    assign w_msip    = sel && we && addr[15:2] == 14'h0000;
    assign w_cmp_lo  = sel && we && addr[15:2] == 14'h1000;
    assign w_cmp_hi  = sel && we && addr[15:2] == 14'h1001;
    assign w_time_lo = sel && we && addr[15:2] == 14'h2FFE;
    assign w_time_hi = sel && we && addr[15:2] == 14'h2FFF;

    // a write to mtime replaces that cycle's tick
    always_comb begin
        mtime_n = tick ? mtime + 64'd1 : mtime;
        if (w_time_lo) mtime_n = {mtime[63:32], merge(mtime[31:0], wdata, be)};
        if (w_time_hi) mtime_n = {merge(mtime[63:32], wdata, be), mtime[31:0]};
        mtimecmp_n = mtimecmp;
        if (w_cmp_lo)  mtimecmp_n[31:0]  = merge(mtimecmp[31:0],  wdata, be);
        if (w_cmp_hi)  mtimecmp_n[63:32] = merge(mtimecmp[63:32], wdata, be);
    end

    // irq_timer_n = mtime_n >= mtimecmp_n, without the decode in front of the compare
    logic [63:0] mtime_t;               // mtime_n when no write to mtime
    logic        ge_none, ge_tlo, ge_thi, ge_clo, ge_chi, irq_timer_n;
    assign mtime_t = tick ? mtime + 64'd1 : mtime;
    assign ge_none = mtime_t >= mtimecmp;
    assign ge_tlo  = {mtime[63:32], merge(mtime[31:0], wdata, be)} >= mtimecmp;
    assign ge_thi  = {merge(mtime[63:32], wdata, be), mtime[31:0]} >= mtimecmp;
    assign ge_clo  = mtime_t >= {mtimecmp[63:32], merge(mtimecmp[31:0], wdata, be)};
    assign ge_chi  = mtime_t >= {merge(mtimecmp[63:32], wdata, be), mtimecmp[31:0]};
    always_comb begin
        irq_timer_n = ge_none;
        if (w_time_lo) irq_timer_n = ge_tlo;
        if (w_time_hi) irq_timer_n = ge_thi;
        if (w_cmp_lo)  irq_timer_n = ge_clo;
        if (w_cmp_hi)  irq_timer_n = ge_chi;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mtime     <= '0;
            mtimecmp  <= '1;
            irq_timer <= 1'b0;
            irq_soft  <= 1'b0;
            rdata     <= '0;
        end else begin
            mtime     <= mtime_n;
            mtimecmp  <= mtimecmp_n;
            irq_timer <= irq_timer_n;
            if (w_msip && be[0]) irq_soft <= wdata[0];
            if (sel && !we) begin
                case (addr[15:2])
                    14'h0000: rdata <= {31'd0, irq_soft};
                    14'h1000: rdata <= mtimecmp[31:0];
                    14'h1001: rdata <= mtimecmp[63:32];
                    14'h2FFE: rdata <= mtime[31:0];
                    14'h2FFF: rdata <= mtime[63:32];
                    default:  rdata <= 32'd0;
                endcase
            end
        end
    end

endmodule

// shared machine timer and software interrupts for several harts (rv32i_core HARTS > 1,
// docs/smp.md), laid out like the RISC-V CLINT, as a Wishbone slave:
//
//   +0x0000 + 4*h     msip[h]       bit 0 raises hart h's machine software interrupt
//   +0x4000 + 8*h     mtimecmp[h]   low word  \  hart h's timer interrupt is pending while
//   +0x4004 + 8*h     mtimecmp[h]   high word /  mtime >= mtimecmp[h] (unsigned, 64 bits)
//   +0xBFF8           mtime         low word, read/write, counts up once every DIV clocks
//   +0xBFFC           mtime         high word
//   anything else in the 64 KiB reads 0, and writes to it are dropped
//
// It is rv32i_timer (the one-hart timer inside the core) made shareable: one mtime for all, a
// mtimecmp and an msip per hart, so any hart can interrupt any other by writing its msip (an
// inter-processor interrupt). Every access is acked the next cycle with registered data.
// irq_timer and irq_soft come straight from flops, and irq_timer is worked out from what mtime
// and mtimecmp become on this edge, as in rv32i_timer, so the write that clears it takes effect
// on the edge it is taken.

module rv32i_clint #(
    parameter int HARTS = 2,
    parameter int DIV   = 1             // mtime ticks every DIV clocks
)(
    input  logic             clk,
    input  logic             rst_n,

    input  logic             cyc,
    input  logic             stb,
    input  logic             we,
    input  logic [15:0]      adr,       // byte offset in the block
    input  logic [31:0]      dat_w,
    input  logic [3:0]       sel,
    output logic             ack,
    output logic [31:0]      dat_r,

    output logic [63:0]      mtime,
    output logic [HARTS-1:0] irq_timer,
    output logic [HARTS-1:0] irq_soft
);
    logic [63:0] mtimecmp [HARTS];
    logic [63:0] mtimecmp_n [HARTS];
    logic [63:0] mtime_n;
    logic        tick, req, wr;
    assign req = cyc && stb;
    assign wr  = req && we;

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
                if (!rst_n)                                  cnt <= '0;
                else if (cnt == DIV[$clog2(DIV)-1:0] - 1'b1) cnt <= '0;
                else                                         cnt <= cnt + 1'b1;
            assign tick = cnt == DIV[$clog2(DIV)-1:0] - 1'b1;
        end else begin : g_nodiv
            assign tick = 1'b1;
        end
    endgenerate

    always_comb begin
        mtime_n = tick ? mtime + 64'd1 : mtime;
        if (wr && adr[15:2] == 14'h2FFE) mtime_n = {mtime[63:32], merge(mtime[31:0], dat_w, sel)};
        if (wr && adr[15:2] == 14'h2FFF) mtime_n = {merge(mtime[63:32], dat_w, sel), mtime[31:0]};
        for (int h = 0; h < HARTS; h++) begin
            mtimecmp_n[h] = mtimecmp[h];
            if (wr && adr[15:2] == 14'h1000 + 14'(2*h))
                mtimecmp_n[h][31:0]  = merge(mtimecmp[h][31:0], dat_w, sel);
            if (wr && adr[15:2] == 14'h1000 + 14'(2*h + 1))
                mtimecmp_n[h][63:32] = merge(mtimecmp[h][63:32], dat_w, sel);
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mtime     <= '0;
            irq_timer <= '0;
            irq_soft  <= '0;
            ack       <= 1'b0;
            dat_r     <= '0;
            for (int h = 0; h < HARTS; h++) mtimecmp[h] <= '1;
        end else begin
            mtime <= mtime_n;
            ack   <= req;
            for (int h = 0; h < HARTS; h++) begin
                mtimecmp[h]  <= mtimecmp_n[h];
                irq_timer[h] <= mtime_n >= mtimecmp_n[h];
                if (wr && adr[15:2] == 14'(h) && sel[0]) irq_soft[h] <= dat_w[0];
            end
            if (req && !we) begin
                dat_r <= 32'd0;
                if (adr[15:2] == 14'h2FFE) dat_r <= mtime[31:0];
                if (adr[15:2] == 14'h2FFF) dat_r <= mtime[63:32];
                for (int h = 0; h < HARTS; h++) begin
                    if (adr[15:2] == 14'(h))                  dat_r <= {31'd0, irq_soft[h]};
                    if (adr[15:2] == 14'h1000 + 14'(2*h))     dat_r <= mtimecmp[h][31:0];
                    if (adr[15:2] == 14'h1000 + 14'(2*h + 1)) dat_r <= mtimecmp[h][63:32];
                end
            end
        end
    end

endmodule

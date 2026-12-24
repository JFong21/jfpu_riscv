// the memory behind rv32i_core's cache port, for the cached dv configs (ICACHE_SETS/DCACHE_SETS > 0)
//
// WORDS 32-bit words, aliased like the instruction and data memories (the ISS's memory is 4 KiB
// and wraps): a line address is taken modulo WORDS / 4. Commands are taken when m_ready is high;
// a write lands at once (its bytes in m_wbe), a read takes a snapshot of its line at once and
// hands it back LAT cycles later, so every read sees every write taken before it, as with the
// in-order DDR2 bridge. Read data returns in order; the core keeps at most one read in flight,
// but this queues up to 4 anyway.
//
// wait_mode: 0 ready every cycle, a read back in 2 cycles; 1 random ready and 2-9 cycles;
// 2 random ready (often low) and 2-40 cycles. Reset drops reads in flight.
// mem is loaded through the backdoor (marked public), like the core's memories.
module cache_mem #(
    parameter int WORDS = 1024
)(
    input  logic         clk,
    input  logic         rst_n,
    input  logic [1:0]   wait_mode,
    input  logic         m_valid,
    output logic         m_ready,
    input  logic         m_we,
    input  logic [27:0]  m_addr,
    input  logic [127:0] m_wdata,
    input  logic [15:0]  m_wbe,
    output logic         m_rvalid,
    output logic [127:0] m_rdata,
    output logic [31:0]  n_reads,
    output logic [31:0]  n_writes
);
    localparam int LINES = WORDS / 4;
    logic [31:0] mem [0:WORDS-1] /* verilator public */;

    logic [$clog2(LINES)-1:0] line;
    assign line = m_addr[$clog2(LINES)-1:0];

    // queue of reads in flight: data and the cycle it is due
    logic [127:0] q_d   [0:3];
    int           q_due [0:3];
    logic [1:0]   q_h, q_t;
    logic [2:0]   q_n;
    int           now;

    logic rdy_r;
    always_ff @(posedge clk) begin
        case (wait_mode)
            2'd0:    rdy_r <= 1'b1;
            2'd1:    rdy_r <= ($urandom % 4) != 0;
            default: rdy_r <= ($urandom % 3) == 0;
        endcase
    end
    assign m_ready = rdy_r && q_n < 3'd4;

    function automatic int lat();
        case (wait_mode)
            2'd0:    return 2;
            2'd1:    return 2 + int'($urandom % 8);
            default: return 2 + int'($urandom % 39);
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_h <= '0; q_t <= '0; q_n <= '0;
            m_rvalid <= 1'b0;
            now <= 0;
            n_reads <= '0; n_writes <= '0;
        end else begin
            logic push, pop;
            now <= now + 1;
            push = m_valid && m_ready && !m_we;
            pop  = q_n != 0 && q_due[q_h] <= now;
            m_rvalid <= pop;
            if (pop) begin
                m_rdata <= q_d[q_h];
                q_h <= q_h + 2'd1;
            end
            if (m_valid && m_ready && m_we) begin
                for (int w = 0; w < 4; w++)
                    for (int b = 0; b < 4; b++)
                        if (m_wbe[4*w + b]) mem[4*line + w][8*b +: 8] <= m_wdata[32*w + 8*b +: 8];
                n_writes <= n_writes + 1;
            end
            if (push) begin
                q_d[q_t]   <= {mem[4*line + 3], mem[4*line + 2], mem[4*line + 1], mem[4*line]};
                q_due[q_t] <= now + lat();
                q_t <= q_t + 2'd1;
                n_reads <= n_reads + 1;
            end
            q_n <= q_n + 3'(push) - 3'(pop);
        end
    end
endmodule

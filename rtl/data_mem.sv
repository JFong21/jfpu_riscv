`define LB  3'b000
`define LH  3'b001
`define LW  3'b010
`define LBU 3'b100
`define LHU 3'b101
`define SB  3'b000
`define SH  3'b001
`define SW  3'b010

module data_mem #(
    parameter DEPTH       = 1024,
    parameter SYNCHRONOUS = 0
)(
    input  logic         clk,
    input  logic  [31:0] addr,
    input  logic  [31:0] write_data,
    input  logic         MemRead,
    input  logic         MemWrite,
    input  logic  [2:0]  funct3,
    output logic [31:0]  read_data
);

    logic [$clog2(DEPTH)-1:0] word_addr;
    logic [1:0]                byte_offset;
    logic [31:0]                current_word;
    logic [3:0]                 byte_we;
    logic [31:0]                write_data_aligned;

    assign word_addr   = addr[31:2];
    assign byte_offset = addr[1:0];

    // Byte-enable + lane-aligned write data, decoded straight from
    // funct3/byte_offset - base_mem writes only the enabled lanes, so
    // there's no read-modify-write step and no dependency on current_word
    // being up to date (the old merge-based version broke under
    // SYNCHRONOUS=1 for exactly that reason).
    always_comb begin
        byte_we            = 4'b0000;
        write_data_aligned = 32'd0;
        case (funct3)
            `SB: begin
                byte_we                                = 4'b0001 << byte_offset;
                write_data_aligned[8*byte_offset +: 8] = write_data[7:0];
            end
            `SH: begin
                byte_we                                      = byte_offset[1] ? 4'b1100 : 4'b0011;
                write_data_aligned[16*byte_offset[1] +: 16] = write_data[15:0];
            end
            `SW: begin
                byte_we            = 4'b1111;
                write_data_aligned = write_data;
            end
            default: ; // unrecognized funct3: no lanes enabled, no-op
        endcase
    end

    base_mem #(.DEPTH(DEPTH), .SYNCHRONOUS(SYNCHRONOUS)) u_base_mem (
        .clk        (clk),
        .word_addr  (word_addr),
        .byte_we    (MemWrite ? byte_we : 4'b0000),
        .write_data (write_data_aligned),
        .read_data  (current_word)
    );

    // extend logic (LB/LH/LW/LBU/LHU) — unchanged, still operates on
    // current_word (base_mem's read output)
    always_comb begin
        case (funct3)
            `LB:
                case (byte_offset)
                    2'd0: read_data = {{24{current_word[7]}},  current_word[7:0]};
                    2'd1: read_data = {{24{current_word[15]}}, current_word[15:8]};
                    2'd2: read_data = {{24{current_word[23]}}, current_word[23:16]};
                    2'd3: read_data = {{24{current_word[31]}}, current_word[31:24]};
                endcase
            `LH:
                case (byte_offset[1])
                    1'b0: read_data = {{16{current_word[15]}}, current_word[15:0]};
                    1'b1: read_data = {{16{current_word[31]}}, current_word[31:16]};
                endcase
            `LW:  read_data = current_word;
            `LBU:
                case (byte_offset)
                    2'd0: read_data = {24'd0, current_word[7:0]};
                    2'd1: read_data = {24'd0, current_word[15:8]};
                    2'd2: read_data = {24'd0, current_word[23:16]};
                    2'd3: read_data = {24'd0, current_word[31:24]};
                endcase
            `LHU:
                case (byte_offset[1])
                    1'b0: read_data = {16'd0, current_word[15:0]};
                    1'b1: read_data = {16'd0, current_word[31:16]};
                endcase
            default: read_data = 32'd0;
        endcase
    end

endmodule

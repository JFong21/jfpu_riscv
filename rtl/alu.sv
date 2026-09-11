// rv32i alu. op encoding below - control_unit has to agree with it

`define ADD     4'b0000
`define SUB     4'b0001
`define SLL     4'b0010
`define SLT     4'b0011
`define SLTU    4'b0100
`define XOR     4'b0101
`define SRL     4'b0110
`define SRA     4'b0111
`define OR      4'b1000
`define AND     4'b1001

module alu (
    input  logic [31:0] a,
    input  logic [31:0] b,
    input  logic [3:0]  alu_op,
    output logic [31:0] result,
    output logic        less_than,
    output logic        zero
);

    // Computed sperate due to SV inline casting behaviour
    logic [31:0] sra_result;
    assign sra_result = $signed(a) >>> b[4:0];
    assign less_than =  alu_op == `SLT  ? ($signed(a) < $signed(b))     :
                        alu_op == `SLTU ? ($unsigned(a) < $unsigned(b)) :
                        1'b0;

    assign zero   = (result == 32'b0);
    assign result = alu_op == `ADD  ? a + b :
                alu_op == `SUB  ? a - b :
                alu_op == `SLL  ? a << b[4:0] :
                alu_op == `SLT  ? {31'd0, less_than} :
                alu_op == `SLTU ? {31'd0, less_than} :
                alu_op == `XOR  ? a ^ b :
                alu_op == `SRL  ? a >> b[4:0] :
                alu_op == `SRA  ? sra_result :
                alu_op == `OR   ? a | b :
                alu_op == `AND  ? a & b : '0;

endmodule

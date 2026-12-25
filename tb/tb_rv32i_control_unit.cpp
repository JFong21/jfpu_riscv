// table driven, one row per instruction out of docs/control_unit_spec.md
// every output gets checked, not just the ones that move

#include <cstdio>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include "Vrv32i_control_unit.h"

struct Expect {
    uint32_t alu_op, alu_src_a, alu_src_b, imm_fmt, reg_write,
             mem_read, mem_write, wb_sel, branch, jump, jump_src,
             uses_rs1, uses_rs2;
};

struct Vector {
    const char* name;
    uint32_t opcode, funct3, funct7;
    Expect exp;
};

static const Vector kVectors[] = {
    // R-type (opcode 0110011): ALUSrcA=0,ALUSrcB=0,imm_fmt=xxx,RegWrite=1
    {"add",  0b0110011, 0b000, 0b0000000, {0b0000,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"sub",  0b0110011, 0b000, 0b0100000, {0b0001,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"sll",  0b0110011, 0b001, 0b0000000, {0b0010,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"slt",  0b0110011, 0b010, 0b0000000, {0b0011,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"sltu", 0b0110011, 0b011, 0b0000000, {0b0100,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"xor",  0b0110011, 0b100, 0b0000000, {0b0101,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"srl",  0b0110011, 0b101, 0b0000000, {0b0110,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"sra",  0b0110011, 0b101, 0b0100000, {0b0111,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"or",   0b0110011, 0b110, 0b0000000, {0b1000,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},
    {"and",  0b0110011, 0b111, 0b0000000, {0b1001,0,0,0b000,1,0,0,0b00,0,0,0,1,1}},

    // I-type ALU (opcode 0010011): ALUSrcA=0,ALUSrcB=1,imm_fmt=000,RegWrite=1
    {"addi",  0b0010011, 0b000, 0b0000000, {0b0000,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"slti",  0b0010011, 0b010, 0b0000000, {0b0011,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"sltiu", 0b0010011, 0b011, 0b0000000, {0b0100,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"xori",  0b0010011, 0b100, 0b0000000, {0b0101,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"ori",   0b0010011, 0b110, 0b0000000, {0b1000,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"andi",  0b0010011, 0b111, 0b0000000, {0b1001,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"slli",  0b0010011, 0b001, 0b0000000, {0b0010,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"srli",  0b0010011, 0b101, 0b0000000, {0b0110,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},
    {"srai",  0b0010011, 0b101, 0b0100000, {0b0111,0,1,0b000,1,0,0,0b00,0,0,0,1,0}},

    // load/store, one representative each - no sub-table to sweep
    {"lw", 0b0000011, 0b010, 0b0000000, {0b0000,0,1,0b000,1,1,0,0b01,0,0,0,1,0}},
    {"sw", 0b0100011, 0b010, 0b0000000, {0b0000,0,1,0b001,0,0,1,0b00,0,0,0,1,1}},

    // Branch (opcode 1100011): ALUSrcA=0,ALUSrcB=0,imm_fmt=010,Branch=1
    {"beq",  0b1100011, 0b000, 0b0000000, {0b0001,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},
    {"bne",  0b1100011, 0b001, 0b0000000, {0b0001,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},
    {"blt",  0b1100011, 0b100, 0b0000000, {0b0011,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},
    {"bge",  0b1100011, 0b101, 0b0000000, {0b0011,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},
    {"bltu", 0b1100011, 0b110, 0b0000000, {0b0100,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},
    {"bgeu", 0b1100011, 0b111, 0b0000000, {0b0100,0,0,0b010,0,0,0,0b00,1,0,0,1,1}},

    {"jal",   0b1101111, 0, 0, {0b0000,0,0,0b100,1,0,0,0b10,0,1,0,0,0}},
    {"jalr",  0b1100111, 0, 0, {0b0000,0,1,0b000,1,0,0,0b10,0,1,1,1,0}},
    {"lui",   0b0110111, 0, 0, {0b0000,0,0,0b011,1,0,0,0b11,0,0,0,0,0}},
    {"auipc", 0b0010111, 0, 0, {0b0000,1,1,0b011,1,0,0,0b00,0,0,0,0,0}},

    {"fence",          0b0001111, 0, 0, {0,0,0,0,0,0,0,0,0,0,0,0,0}},
    {"ecall_ebreak",   0b1110011, 0, 0, {0,0,0,0,0,0,0,0,0,0,0,0,0}},
    {"unrecognized_opcode", 0b1111111, 0, 0, {0,0,0,0,0,0,0,0,0,0,0,0,0}},
};

static int pass_count = 0;
static int fail_count = 0;
static vluint64_t sim_time = 0;

static bool check_field(uint32_t got, uint32_t expected, const char* sig, const char* name) {
    if (got == expected) return true;
    printf("FAIL [%s]: %s=%u expected=%u\n", name, sig, got, expected);
    return false;
}

static void check(Vrv32i_control_unit* dut, VerilatedVcdC* tfp, const Vector& v) {
    dut->opcode = v.opcode;
    dut->funct3 = v.funct3;
    dut->funct7 = v.funct7;
    dut->eval();
    tfp->dump(sim_time++);

    const Expect& e = v.exp;
    bool ok = true;
    ok &= check_field(dut->ALUOp,    e.alu_op,    "ALUOp",    v.name);
    ok &= check_field(dut->ALUSrcA,  e.alu_src_a, "ALUSrcA",  v.name);
    ok &= check_field(dut->ALUSrcB,  e.alu_src_b, "ALUSrcB",  v.name);
    ok &= check_field(dut->imm_fmt,  e.imm_fmt,   "imm_fmt",  v.name);
    ok &= check_field(dut->RegWrite, e.reg_write, "RegWrite", v.name);
    ok &= check_field(dut->MemRead,  e.mem_read,  "MemRead",  v.name);
    ok &= check_field(dut->MemWrite, e.mem_write, "MemWrite", v.name);
    ok &= check_field(dut->WBSel,    e.wb_sel,    "WBSel",    v.name);
    ok &= check_field(dut->Branch,   e.branch,    "Branch",   v.name);
    ok &= check_field(dut->Jump,     e.jump,      "Jump",     v.name);
    ok &= check_field(dut->JumpSrc,  e.jump_src,  "JumpSrc",  v.name);
    ok &= check_field(dut->uses_rs1, e.uses_rs1,  "uses_rs1", v.name);
    ok &= check_field(dut->uses_rs2, e.uses_rs2,  "uses_rs2", v.name);

    ok ? pass_count++ : fail_count++;
}

// Xjfnn (custom-0, rv32i_nnu): whole words, since nn.mac and nn.acc check the rd/rs2 fields.
// Decoded with the default NN_EXT=1
struct NnVector {
    const char* name;
    uint32_t instr;
    uint32_t nn, illegal, reg_write, uses_rs1, uses_rs2;
};
static const NnVector kNn[] = {
    {"nn.mac acc0",        0x00b5000b, 1, 0, 0, 1, 1},
    {"nn.mac acc3",        0x06b5000b, 1, 0, 0, 1, 1},
    {"nn.acc",             0x0205150b, 1, 0, 1, 1, 0},
    {"nn.rq",              0x02b5250b, 1, 0, 1, 1, 1},
    {"nn.mac rd!=0",       0x00b5058b, 0, 1, 0, 0, 0},
    {"nn.acc rs2!=0",      0x00b5150b, 0, 1, 0, 0, 0},
    {"custom-0 funct3 011",0x00b5350b, 0, 1, 0, 0, 0},
    {"custom-0 funct3 111",0x00b5750b, 0, 1, 0, 0, 0},
    {"nn.rq funct7 0000100",0x08b5250b, 0, 1, 0, 0, 0},
    {"nn.rq funct7 1000000",0x80b5250b, 0, 1, 0, 0, 0},
};

static void check_nn(Vrv32i_control_unit* dut, VerilatedVcdC* tfp, const NnVector& v) {
    dut->instr  = v.instr;
    dut->opcode = v.instr & 0x7F;
    dut->funct3 = (v.instr >> 12) & 7;
    dut->funct7 = v.instr >> 25;
    dut->eval();
    tfp->dump(sim_time++);
    bool ok = true;
    ok &= check_field(dut->Nn,       v.nn,        "Nn",       v.name);
    ok &= check_field(dut->Illegal,  v.illegal,   "Illegal",  v.name);
    ok &= check_field(dut->RegWrite, v.reg_write, "RegWrite", v.name);
    ok &= check_field(dut->uses_rs1, v.uses_rs1,  "uses_rs1", v.name);
    ok &= check_field(dut->uses_rs2, v.uses_rs2,  "uses_rs2", v.name);
    ok &= check_field(dut->MemRead | dut->MemWrite | dut->Branch | dut->Jump | dut->Mdu | dut->Csr,
                      0, "other", v.name);
    ok ? pass_count++ : fail_count++;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    const char* vcd_path = (argc > 1) ? argv[1] : "waves/rv32i_control_unit.vcd";

    Vrv32i_control_unit* dut = new Vrv32i_control_unit;
    VerilatedVcdC* tfp = new VerilatedVcdC;
    dut->trace(tfp, 99);
    tfp->open(vcd_path);

    for (const auto& v : kVectors) {
        check(dut, tfp, v);
    }
    for (const auto& v : kNn) check_nn(dut, tfp, v);

    tfp->close();
    delete tfp;
    delete dut;

    printf("\n=== tb_rv32i_control_unit results: %d passed, %d failed ===\n", pass_count, fail_count);
    return (fail_count == 0) ? 0 : 1;
}

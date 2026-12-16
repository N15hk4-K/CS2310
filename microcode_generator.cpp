/*
 * microcode_gen.cpp - control ROM generator for the TARA / TH5 control unit.
 *
 * Writes control_rom.hex (Logisim "v2.0 raw" image, 2048 words) into the
 * output directory, which must already exist.
 *
 * ROM address (11 bits):  { Z, N, OPCODE[4:0], TSTATE[3:0] }
 *
 * Build:  g++ -O2 -Wall -Wextra -o microcode_gen microcode_gen.cpp
 * Run:    ./microcode_gen            (writes into the current directory)
 *         ./microcode_gen some_dir
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ROM_DEPTH   2048
#define ROM_WIDTH   23      /* bits per ROM word; must be >= USED_BITS */
#define NUM_TSTATES 16
#define FETCH_LEN   3       /* T0..T2 are the shared fetch sequence */
#define MAX_STEPS   16      /* most micro-steps one instruction may use */
#define HEX_DIGITS  ((ROM_WIDTH + 3) / 4)

/* ------------------------------------------------------------------------
 * Control word layout (LSB first).  Each position follows the previous one.
 * ---------------------------------------------------------------------- */

enum {
    POS_PC_CTRL       = 0,
    POS_MDR_SELECT    = POS_PC_CTRL + 2,
    POS_MDR_LOAD      = POS_MDR_SELECT + 1,
    POS_MAR_LOAD      = POS_MDR_LOAD + 1,
    POS_BYTE_EN       = POS_MAR_LOAD + 1,
    POS_MEM_READ      = POS_BYTE_EN + 1,
    POS_MEM_WRITE     = POS_MEM_READ + 1,
    POS_IR_LOAD       = POS_MEM_WRITE + 1,
    POS_RF_WRITE      = POS_IR_LOAD + 1,
    POS_WR_SEL        = POS_RF_WRITE + 1,
    POS_ACC_LOAD      = POS_WR_SEL + 1,
    POS_STATUS_WE     = POS_ACC_LOAD + 1,
    POS_ALU_OP        = POS_STATUS_WE + 1,
    POS_BUS_SOURCE    = POS_ALU_OP + 5,
    POS_STEP_RESET    = POS_BUS_SOURCE + 3,
    POS_HALT          = POS_STEP_RESET + 1
};
#define USED_BITS (POS_HALT + 1)

/* Values for the multi-bit fields. */
enum {   /* BUS_SOURCE: which device drives the common bus */
    SRC_NONE, SRC_PC, SRC_MDR, SRC_IR, SRC_IMM, SRC_RF_A, SRC_RF_B, SRC_ACC
};
enum {   /* PC_CTRL */
    PC_HOLD, PC_LOAD_BUS, PC_ADD_OFF, PC_INC
};
enum {   // MDR_SELECT.
    MDR_FROM_MEM = 0, MDR_FROM_BUS = 1
};
enum {   /* which flag decides a conditional branch */
    COND_NONE, COND_Z, COND_N
};

/* Building blocks for one micro-step: OR them together. */
#define BUS(x)         ((unsigned)(x) << POS_BUS_SOURCE)
#define PC(x)          ((unsigned)(x) << POS_PC_CTRL)
#define ALU(x)         ((unsigned)(x) << POS_ALU_OP)
#define MDR_SEL(x)     ((unsigned)(x) << POS_MDR_SELECT)
#define BYTE_EN(x)     ((unsigned)(x) << POS_BYTE_EN)
#define WR_SEL         (1u << POS_WR_SEL)     /* register write index forced to R7 */
#define MAR_LOAD       (1u << POS_MAR_LOAD)
#define MDR_LOAD       (1u << POS_MDR_LOAD)
#define IR_LOAD        (1u << POS_IR_LOAD)
#define ACC_LOAD       (1u << POS_ACC_LOAD)   /* enables ALU output, loads ACC */
#define RF_WRITE       (1u << POS_RF_WRITE)
#define MEM_READ       (1u << POS_MEM_READ)
#define MEM_WRITE      (1u << POS_MEM_WRITE)
#define STATUS_WE      (1u << POS_STATUS_WE)
#define STEP_RESET     (1u << POS_STEP_RESET)
#define HALT           (1u << POS_HALT)

/* ------------------------------------------------------------------------
 * Names (used for the documentation and for looking up opcodes)
 * ---------------------------------------------------------------------- */
static const char *OP_NAMES[32] = {
    "NOP", "HLT", "MOV", "LIL", "LIH",          /*  0..4  */
    "LDW", "STW", "LDB", "STB",                 /*  5..8  */
    "ADD", "SUB", "ADDI", "MUL",                /*  9..12 */
    "AND", "OR", "XOR", "NOT",                  /* 13..16 */
    "SHL", "SHR", "SLT",                        /* 17..19 */
    "BZ", "BN", "JMP", "CALL", "RET",           /* 20..24 */
    "PUSH", "POP",                              /* 25..26 */
    "UND27", "UND28", "UND29", "UND30", "UND31" /* 27..31 undefined -> NOP */
};
struct Field {
    const char *name;
    int         pos;
    int         width;
};

/* Listed in bit order, lowest bit first (check_layout verifies this). */
static const struct Field FIELDS[] = {
    { "PC_CTRL",    POS_PC_CTRL,    2 },
    { "MDR_SELECT", POS_MDR_SELECT, 1 },
    { "MDR_LOAD",   POS_MDR_LOAD,   1 },
    { "MAR_LOAD",   POS_MAR_LOAD,   1 },
    { "BYTE_EN",    POS_BYTE_EN,    1 },
    { "MEM_READ",   POS_MEM_READ,   1 },
    { "MEM_WRITE",  POS_MEM_WRITE,  1 },
    { "IR_LOAD",    POS_IR_LOAD,    1 },
    { "RF_WRITE",   POS_RF_WRITE,   1 },
    { "WR_SEL",     POS_WR_SEL,     1 },
    { "ACC_LOAD",   POS_ACC_LOAD,   1 },
    { "STATUS_WE",  POS_STATUS_WE,  1 },
    { "ALU_OP",     POS_ALU_OP,     5 },
    { "BUS_SOURCE", POS_BUS_SOURCE, 3 },
    { "STEP_RESET", POS_STEP_RESET, 1 },
    { "HALT",       POS_HALT,       1 },
};
#define NUM_FIELDS ((int)(sizeof(FIELDS) / sizeof(FIELDS[0])))

static int bus_of(unsigned w)     { return (int)((w >> POS_BUS_SOURCE) & 7); }
static int pc_ctrl_of(unsigned w) { return (int)((w >> POS_PC_CTRL) & 3); }
static int mdr_sel_of(unsigned w) { return (int)((w >> POS_MDR_SELECT) & 1); }

/* ------------------------------------------------------------------------
 * Microcode storage
 * ---------------------------------------------------------------------- */
struct Instr {
    int      num_steps;               /* 0 = not implemented yet */
    unsigned steps[MAX_STEPS];        /* one control word per T-state */
    int      cond;                    /* COND_NONE, COND_Z or COND_N */
    unsigned taken;                   /* conditional branches only: replaces the
                                         LAST step when the condition is true */
};

static struct Instr instr[32];        /* indexed by opcode, starts all zero */
static unsigned     fetch[FETCH_LEN];
static unsigned     rom[ROM_DEPTH];

static int find_op(const char *name)
{
    for (int i = 0; i < 32; i++) {
        if (OP_NAMES[i] != 0 && strcmp(OP_NAMES[i], name) == 0)
            return i;
    }
    printf("internal error: unknown instruction %s\n", name);
    exit(1);
}

static void add_step(int op, unsigned word)
{
    if (instr[op].num_steps >= MAX_STEPS) {
        printf("internal error: too many steps for %s\n", OP_NAMES[op]);
        exit(1);
    }
    instr[op].steps[instr[op].num_steps] = word;
    instr[op].num_steps++;
}

/* ------------------------------------------------------------------------
 * Microcode for each instruction
 * ---------------------------------------------------------------------- */

/* Rd = Ra op Rb : operands come straight from the register file (B mux
 * picks QB from the instruction format); result goes through ACC.
 * STEP_RESET in the same step as RF_WRITE is fine: the register file and
 * the T-state counter both act on the same clock edge. */
static void alu_reg(const char *name)
{
    int op = find_op(name);
    add_step(op, ALU(op) | ACC_LOAD | STATUS_WE);
    add_step(op, BUS(SRC_ACC) | RF_WRITE | STEP_RESET);
}

/* Rd = Rd op imm : the immediate is put on the common bus; the B mux picks
 * the bus (instead of QB) because the instruction format is F3.
 * alu_name is the instruction whose opcode the ALU should be given.  It is
 * normally the instruction itself, but ADDI must run the ALU as ADD: the ALU
 * decodes ALU_OP[2:0]=011 (ADDI's low bits) to an unconnected mux input, and
 * ADDI's bit 1 would also turn the adder into a subtractor. */
static void alu_imm(const char *name, const char *alu_name)
{
    int op  = find_op(name);
    int alu = find_op(alu_name);
    add_step(op, BUS(SRC_IMM) | ALU(alu) | ACC_LOAD | STATUS_WE);
    add_step(op, BUS(SRC_ACC) | RF_WRITE | STEP_RESET);
}

/* NOP-type instruction: no side effects, just go back to T0. */
static void nop_op(int op)
{
    if (instr[op].num_steps != 0) {
        printf("internal error: nop_op on %s which already has steps\n",
               OP_NAMES[op]);
        exit(1);
    }
    add_step(op, STEP_RESET);
}

/* LDW / LDB / STW / STB : ACC = Rb + off5, MAR = ACC, then access memory.
 * kind is 'l' for a load and 's' for a store; byte is 1 for LDB / STB.
 * BYTE_EN must be set in the step that actually touches memory. */
static void mem_op(const char *name, char kind, int byte)
{
    int op  = find_op(name);
    int add = find_op("ADD");

    add_step(op, BUS(SRC_IMM) | ALU(add) | ACC_LOAD | STATUS_WE);
    add_step(op, BUS(SRC_ACC) | MAR_LOAD);
    if (kind == 's') {
        add_step(op, BUS(SRC_RF_B) | MDR_LOAD | MDR_SEL(MDR_FROM_BUS));
        add_step(op, MEM_WRITE | BYTE_EN(byte) | STEP_RESET);
    } else {
        add_step(op, MEM_READ | MDR_LOAD | MDR_SEL(MDR_FROM_MEM) | BYTE_EN(byte));
        add_step(op, BUS(SRC_MDR) | RF_WRITE | STEP_RESET);
    }
}

/* BZ / BN Rt, label : step 1 latches Z and N from Rt (the ALU's NOP passes A);
 * the ROM then sees the new flags in the last step.  If the condition holds
 * the branch is taken, otherwise the instruction just ends. */
static void f5_op(const char *name, int cond)
{
    int op  = find_op(name);
    int nop = find_op("NOP");

    add_step(op, ALU(nop) | STATUS_WE);
    add_step(op, STEP_RESET);                              /* not taken */
    instr[op].cond  = cond;
    instr[op].taken = BUS(SRC_IMM) | PC(PC_ADD_OFF) | STEP_RESET;
}

static void jmp(void)
{
    int op = find_op("JMP");
    add_step(op, PC(PC_ADD_OFF) | BUS(SRC_IMM) | STEP_RESET);
}

static void call(void)
{
    int op = find_op("CALL");
    add_step(op, BUS(SRC_PC) | RF_WRITE);
    add_step(op, PC(PC_ADD_OFF) | BUS(SRC_IMM) | STEP_RESET);
}

static void ret(void)
{
    int op = find_op("RET");
    add_step(op, BUS(SRC_RF_A) | PC(PC_LOAD_BUS) | STEP_RESET);
}

static void push(void)
{
    int op    = find_op("PUSH");
    int sub_2 = find_op("MOV");
    add_step(op, ALU(sub_2) | ACC_LOAD);
    add_step(op, BUS(SRC_ACC) | WR_SEL | RF_WRITE | MAR_LOAD);
    add_step(op, BUS(SRC_RF_B) | MDR_LOAD | MDR_SEL(MDR_FROM_BUS));
    add_step(op, MEM_WRITE | STEP_RESET);
}

static void pop(void)
{
    int op    = find_op("POP");
    int add_2 = find_op("HLT");
    add_step(op, BUS(SRC_RF_A) | MAR_LOAD | ALU(add_2) | ACC_LOAD);
    add_step(op, MEM_READ | MDR_SEL(MDR_FROM_MEM) | MDR_LOAD |
                 BUS(SRC_ACC) | WR_SEL | RF_WRITE);
    add_step(op, BUS(SRC_MDR) | RF_WRITE | STEP_RESET);
}

static void build_program(void)
{
    /* Shared fetch (the assignment's 3-state sequence):
     *   T0: MAR <- PC
     *   T1: MDR <- Mem[MAR];  PC <- PC + 2
     *   T2: IR  <- MDR
     * The IR still holds the PREVIOUS instruction during T0..T2, so these
     * rows are written for every opcode and every Z/N combination. */
    fetch[0] = BUS(SRC_PC) | MAR_LOAD;
    fetch[1] = MEM_READ | MDR_SEL(MDR_FROM_MEM) | MDR_LOAD | PC(PC_INC);
    fetch[2] = BUS(SRC_MDR) | IR_LOAD;

    add_step(find_op("NOP"), STEP_RESET);
    add_step(find_op("HLT"), HALT);
    add_step(find_op("MOV"), BUS(SRC_RF_A) | RF_WRITE | STEP_RESET);
    add_step(find_op("LIL"), BUS(SRC_IMM) | RF_WRITE | STEP_RESET);
    add_step(find_op("LIH"), BUS(SRC_RF_A));
    add_step(find_op("LIH"), BUS(SRC_IMM) | RF_WRITE | STEP_RESET);

    alu_reg("ADD");
    alu_reg("SUB");
    // alu_reg("MUL");
    alu_reg("AND");
    alu_reg("OR");
    alu_reg("XOR");
    alu_reg("NOT");
    alu_reg("SLT");

    alu_imm("ADDI", "ADD");
    alu_imm("SHL",  "SHL");
    alu_imm("SHR",  "SHR");

    mem_op("LDW", 'l', 0);
    mem_op("LDB", 'l', 1);
    mem_op("STW", 's', 0);
    mem_op("STB", 's', 1);

    f5_op("BZ", COND_Z);
    f5_op("BN", COND_N);
    jmp();
    call();
    ret();
    push();
    pop();

    /* Undefined opcodes 27..31 are written out explicitly as NOP-type
     * instructions (fetch, then STEP_RESET).  MUL is also a NOP while
     * alu_reg("MUL") above is commented out - the ALU has no multiplier. */
    for (int op = 27; op < 32; op++)
        nop_op(op);
    if (instr[find_op("MUL")].num_steps == 0)
        nop_op(find_op("MUL"));
}

/* ------------------------------------------------------------------------
 * Building the ROM
 * ---------------------------------------------------------------------- */
static int rom_address(int z, int n, int op, int t)
{
    return (z << 10) | (n << 9) | (op << 4) | t;
}

static int is_taken(int cond, int z, int n)
{
    return (cond == COND_Z && z) || (cond == COND_N && n);
}

static unsigned step_for(int op, int t, int z, int n)
{
    if (t < FETCH_LEN)
        return fetch[t];

    const struct Instr *p = &instr[op];
    int idx = t - FETCH_LEN;

    /* No step here: either the opcode has no microcode at all, or we are
     * past its last step.  Just restart at T0. */
    if (idx >= p->num_steps)
        return STEP_RESET;

    /* last step of a conditional branch: depends on the latched flag */
    if (idx == p->num_steps - 1 && is_taken(p->cond, z, n))
        return p->taken;
    return p->steps[idx];
}

static void build_rom(void)
{
    for (int z = 0; z < 2; z++)
        for (int n = 0; n < 2; n++)
            for (int op = 0; op < 32; op++)
                for (int t = 0; t < NUM_TSTATES; t++)
                    rom[rom_address(z, n, op, t)] = step_for(op, t, z, n);
}

/* ------------------------------------------------------------------------
 * Self-checks
 * ---------------------------------------------------------------------- */
static int num_errors = 0;

static void error_at(int addr, const char *msg)
{
    num_errors++;
    if (num_errors <= 20)
        printf("  - addr %03x (Z=%d N=%d op=%d T%d): %s\n", addr,
               (addr >> 10) & 1, (addr >> 9) & 1, (addr >> 4) & 31,
               addr & 15, msg);
}

static void error_text(const char *name, const char *msg)
{
    num_errors++;
    if (num_errors <= 20)
        printf("  - %s: %s\n", name, msg);
}

static int is_named(int op, const char *name)
{
    return OP_NAMES[op] != 0 && strcmp(OP_NAMES[op], name) == 0;
}

/* Instructions whose ALU B operand comes from the common bus (an immediate
 * or an offset) instead of the register file. */
/* ALU_OP values the alu_mod circuit actually implements (it decodes the
 * 5-bit value directly):  0 pass A, 1/2/9/10 add-sub, 13 AND, 14 OR, 15 XOR,
 * 16 NOT, 17 SHL, 18 SHR, 19 SLT.  Everything else selects an unconnected
 * mux input and would load garbage into ACC / the flags. */
static int alu_op_supported(int a)
{
    switch (a) {
    case 0: case 1: case 2: case 9: case 10:
    case 13: case 14: case 15:
    case 16: case 17: case 18: case 19:
        return 1;
    }
    return 0;
}

static int b_from_bus(int op)
{
    return is_named(op, "ADDI") || is_named(op, "SHL") || is_named(op, "SHR") ||
           is_named(op, "LDW")  || is_named(op, "STW") ||
           is_named(op, "LDB")  || is_named(op, "STB");
}

/* The one row of a conditional branch that is allowed to depend on Z/N. */
static int is_decision_row(int op, int t)
{
    return instr[op].cond != COND_NONE &&
           t == FETCH_LEN + instr[op].num_steps - 1;
}

static void check_layout(void)
{
    int expected = 0;
    for (int i = 0; i < NUM_FIELDS; i++) {
        if (FIELDS[i].pos != expected)
            error_text(FIELDS[i].name, "field does not start where the previous one ends");
        expected += FIELDS[i].width;
    }
    if (expected != USED_BITS)
        error_text("layout", "field table does not cover the control word");
    if (USED_BITS > ROM_WIDTH)
        error_text("layout", "control word is wider than ROM_WIDTH");
}

static void check_instructions(void)
{
    for (int op = 0; op < 32; op++) {
        const struct Instr *p = &instr[op];
        if (p->num_steps == 0)
            continue;
        if (FETCH_LEN + p->num_steps > NUM_TSTATES)
            error_text(OP_NAMES[op], "needs more than 16 T-states");
        unsigned last = p->steps[p->num_steps - 1];
        if (!(last & STEP_RESET) && !(last & HALT))
            error_text(OP_NAMES[op], "last step has neither STEP_RESET nor HALT");
        if (p->cond != COND_NONE && !(p->taken & STEP_RESET))
            error_text(OP_NAMES[op], "taken branch step has no STEP_RESET");
    }
}

static void check_word(int addr)
{
    unsigned w  = rom[addr];
    int      op = (addr >> 4) & 31;
    int      t  = addr & 15;
    int      bus = bus_of(w);
    int      pcc = pc_ctrl_of(w);

    if (w >> ROM_WIDTH)
        error_at(addr, "word is wider than the ROM");

    /* anything that loads from the bus needs something driving it */
    int loads_from_bus = (w & MAR_LOAD) || (w & IR_LOAD) || (w & RF_WRITE) ||
                         ((w & MDR_LOAD) && mdr_sel_of(w) == MDR_FROM_BUS) ||
                         pcc == PC_LOAD_BUS || pcc == PC_ADD_OFF;
    if (loads_from_bus && bus == SRC_NONE)
        error_at(addr, "something loads from the bus but nothing drives it");

    if ((w & (ACC_LOAD | STATUS_WE)) &&
        !alu_op_supported((int)((w >> POS_ALU_OP) & 31)))
        error_at(addr, "ALU_OP is not implemented by the ALU circuit");

    if ((w & ACC_LOAD) && t >= FETCH_LEN && b_from_bus(op) && bus == SRC_NONE)
        error_at(addr, "ALU op needs B on the bus but nothing drives it");

    if ((w & MEM_READ) && (w & MEM_WRITE))
        error_at(addr, "MEM_READ and MEM_WRITE both set");
    if ((w & HALT) && (w & STEP_RESET))
        error_at(addr, "HALT and STEP_RESET both set");
    if ((w & WR_SEL) && !(w & RF_WRITE))
        error_at(addr, "WR_SEL set without RF_WRITE");
    if (((w >> POS_BYTE_EN) & 1) && !(w & MEM_READ) && !(w & MEM_WRITE))
        error_at(addr, "BYTE_EN set outside a memory access");
}

static void check_flag_independence(void)
{
    /* the fetch rows must be the same for every opcode and Z/N combination */
    for (int t = 0; t < FETCH_LEN; t++)
        for (int z = 0; z < 2; z++)
            for (int n = 0; n < 2; n++)
                for (int op = 0; op < 32; op++)
                    if (rom[rom_address(z, n, op, t)] != fetch[t])
                        error_at(rom_address(z, n, op, t),
                                 "fetch row differs from the shared fetch");

    /* every other row must ignore Z and N, except a branch's decision row */
    for (int op = 0; op < 32; op++) {
        for (int t = 0; t < NUM_TSTATES; t++) {
            if (is_decision_row(op, t))
                continue;
            unsigned first = rom[rom_address(0, 0, op, t)];
            for (int zn = 1; zn < 4; zn++) {
                int a = rom_address(zn >> 1, zn & 1, op, t);
                if (rom[a] != first)
                    error_at(a, "row depends on Z/N");
            }
        }
    }
}

static void self_check(void)
{
    check_layout();
    check_instructions();
    for (int addr = 0; addr < ROM_DEPTH; addr++)
        check_word(addr);
    check_flag_independence();
}

/* ------------------------------------------------------------------------
 * Output files
 * ---------------------------------------------------------------------- */
static FILE *open_for_write(const char *path)
{
    FILE *f = fopen(path, "w");
    if (f == 0) {
        printf("cannot write %s (does the folder exist?)\n", path);
        exit(1);
    }
    return f;
}

static void write_hex(const char *path)
{
    FILE *f = open_for_write(path);
    fprintf(f, "v2.0 raw\n");
    for (int i = 0; i < ROM_DEPTH; i += 8) {
        for (int j = 0; j < 8; j++) {
            if (j > 0)
                fprintf(f, " ");
            fprintf(f, "%0*x", HEX_DIGITS, rom[i + j]);
        }
        fprintf(f, "\n");
    }
    fclose(f);
}

/* ------------------------------------------------------------------------ */
int main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : ".";
    char path[512];

    build_program();
    build_rom();
    self_check();

    if (num_errors > 0) {
        printf("%d self-check failure(s) - no files written\n", num_errors);
        return 1;
    }

    snprintf(path, sizeof path, "%s/control_rom.hex", dir);
    write_hex(path);

    int nonzero = 0;
    for (int i = 0; i < ROM_DEPTH; i++)
        if (rom[i] != 0)
            nonzero++;
    printf("OK: %d words x %d bits, %d non-zero, %d bits used. "
           "Wrote control_rom.hex\n",
           ROM_DEPTH, ROM_WIDTH, nonzero, USED_BITS);
    return 0;
}

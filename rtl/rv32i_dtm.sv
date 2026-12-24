// JTAG Debug Transport Module, RISC-V External Debug Support 0.13.2 section 6.1
//
// The TAP that OpenOCD talks to. Its data registers are the spec's: IDCODE (IR 0x01), dtmcs
// (0x10), dmi (0x11), everything else BYPASS. A dmi scan carries one access to the Debug
// Module (rv32i_dm): address, data and op in, the previous access's data and status out.
//
// The TAP runs in clk's domain, not TCK's. TCK, TMS and TDI go through two-flop synchronizers
// and the TAP acts on TCK's edges as clk sees them: on a rising edge it captures, shifts and
// changes state, on a falling edge it updates and drives TDO. So TCK has to be slow next to
// clk, at most about clk/8 (12 MHz with a 100 MHz clk; on a board clk/16, since TDO changes ~3 clk
// after TCK falls, plus pad delay), but nothing here needs a TCK clock
// net, a clock-domain crossing to the Debug Module, or timing constraints of its own; the
// whole debug path is ordinary clk logic. The same block works with a JTAG adapter on board
// pins and with OpenOCD's remote_bitbang driving a simulation.
//
// A dmi access finishes in the clk after the Update-DR edge, long before the next Capture-DR
// (that is at least two TCK periods later), so dmi never reports busy in practice. If it ever
// did (a Capture-DR with the access still running), it returns op 3 and keeps it (sticky)
// until dtmcs.dmireset, as the spec says.

module rv32i_dtm #(
    parameter logic [31:0] IDCODE = 32'h1DEB_0001,  // bit 0 must be 1
    parameter int          ABITS  = 7               // dmi address bits: rv32i_dm uses 0x00-0x7f
)(
    input  logic             clk,
    input  logic             rst_n,

    input  logic             tck,
    input  logic             tms,
    input  logic             tdi,
    output logic             tdo,

    // to rv32i_dm: one access per pulse, its read data in dmi_rdata the next cycle
    output logic             dmi_req,
    output logic             dmi_wr,
    output logic [ABITS-1:0] dmi_addr,
    output logic [31:0]      dmi_wdata,
    input  logic [31:0]      dmi_rdata
);

    localparam int DRW = ABITS + 34;

    localparam logic [4:0] IR_IDCODE = 5'h01;
    localparam logic [4:0] IR_DTMCS  = 5'h10;
    localparam logic [4:0] IR_DMI    = 5'h11;

    typedef enum logic [3:0] {
        TLR, RTI, SEL_DR, CAP_DR, SH_DR, EX1_DR, PAU_DR, EX2_DR, UPD_DR,
        SEL_IR, CAP_IR, SH_IR, EX1_IR, PAU_IR, EX2_IR, UPD_IR
    } tap_t;

    // ---- synchronizers and edges
    logic [2:0] tck_s;
    logic [1:0] tms_s, tdi_s;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tck_s <= '0;
            tms_s <= '1;
            tdi_s <= '0;
        end else begin
            tck_s <= {tck_s[1:0], tck};
            tms_s <= {tms_s[0], tms};
            tdi_s <= {tdi_s[0], tdi};
        end
    end
    logic rise, fall, tms_i, tdi_i;
    assign rise  = tck_s[1] && !tck_s[2];
    assign fall  = !tck_s[1] && tck_s[2];
    assign tms_i = tms_s[1];
    assign tdi_i = tdi_s[1];

    // ---- TAP controller
    tap_t st, st_n;
    always_comb begin
        case (st)
            TLR:    st_n = tms_i ? TLR    : RTI;
            RTI:    st_n = tms_i ? SEL_DR : RTI;
            SEL_DR: st_n = tms_i ? SEL_IR : CAP_DR;
            CAP_DR: st_n = tms_i ? EX1_DR : SH_DR;
            SH_DR:  st_n = tms_i ? EX1_DR : SH_DR;
            EX1_DR: st_n = tms_i ? UPD_DR : PAU_DR;
            PAU_DR: st_n = tms_i ? EX2_DR : PAU_DR;
            EX2_DR: st_n = tms_i ? UPD_DR : SH_DR;
            UPD_DR: st_n = tms_i ? SEL_DR : RTI;
            SEL_IR: st_n = tms_i ? TLR    : CAP_IR;
            CAP_IR: st_n = tms_i ? EX1_IR : SH_IR;
            SH_IR:  st_n = tms_i ? EX1_IR : SH_IR;
            EX1_IR: st_n = tms_i ? UPD_IR : PAU_IR;
            PAU_IR: st_n = tms_i ? EX2_IR : PAU_IR;
            EX2_IR: st_n = tms_i ? UPD_IR : SH_IR;
            default: st_n = tms_i ? SEL_DR : RTI;     // UPD_IR
        endcase
    end

    logic [4:0]       ir, ir_sr;
    logic [DRW-1:0]   dr;
    logic [1:0]       dmistat;        // sticky: 0 ok, 3 busy (2, failed, never happens here)
    logic             pending;        // a dmi access is still running
    logic [ABITS-1:0] last_addr;
    logic [31:0]      last_data;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st        <= TLR;
            ir        <= IR_IDCODE;
            ir_sr     <= '0;
            dr        <= '0;
            tdo       <= 1'b0;
            dmistat   <= 2'd0;
            pending   <= 1'b0;
            dmi_req   <= 1'b0;
            dmi_wr    <= 1'b0;
            dmi_addr  <= '0;
            dmi_wdata <= '0;
            last_addr <= '0;
            last_data <= '0;
        end else begin
            dmi_req <= 1'b0;
            // the access issued last cycle is done: keep its read data for the next capture
            if (pending && !dmi_req) begin
                pending   <= 1'b0;
                last_data <= dmi_rdata;
            end

            if (rise) begin
                case (st)
                    TLR: ir <= IR_IDCODE;
                    CAP_DR: begin
                        dr <= '0;
                        case (ir)
                            IR_IDCODE: dr[31:0] <= IDCODE;
                            // dmihardreset 17, dmireset 16, idle 14:12 (1: one Run-Test/Idle
                            // cycle is plenty), dmistat 11:10, abits 9:4, version 3:0 (1 = 0.13)
                            IR_DTMCS:  dr[31:0] <= {14'd0, 2'b00, 1'b0, 3'd1, dmistat,
                                                    6'(ABITS), 4'd1};
                            IR_DMI: begin
                                dr <= {last_addr, last_data, pending ? 2'd3 : dmistat};
                                if (pending) dmistat <= 2'd3;
                            end
                            default: ;                 // BYPASS captures 0
                        endcase
                    end
                    SH_DR: begin
                        case (ir)
                            IR_DMI:              dr <= {tdi_i, dr[DRW-1:1]};
                            IR_IDCODE, IR_DTMCS: dr[31:0] <= {tdi_i, dr[31:1]};
                            default:             dr[0] <= tdi_i;
                        endcase
                    end
                    CAP_IR: ir_sr <= 5'b00001;
                    SH_IR:  ir_sr <= {tdi_i, ir_sr[4:1]};
                    default: ;
                endcase
                st <= st_n;
            end

            if (fall) begin
                case (st)
                    SH_DR: tdo <= dr[0];
                    SH_IR: tdo <= ir_sr[0];
                    UPD_IR: ir <= ir_sr;
                    UPD_DR: begin
                        if (ir == IR_DTMCS && (dr[16] || dr[17])) begin
                            dmistat <= 2'd0;           // dmireset / dmihardreset
                        end else if (ir == IR_DMI && dmistat == 2'd0 &&
                                     (dr[1:0] == 2'd1 || dr[1:0] == 2'd2)) begin
                            if (pending) begin
                                dmistat <= 2'd3;
                            end else begin
                                dmi_req   <= 1'b1;
                                dmi_wr    <= dr[1:0] == 2'd2;
                                dmi_addr  <= dr[DRW-1:34];
                                dmi_wdata <= dr[33:2];
                                last_addr <= dr[DRW-1:34];
                                pending   <= 1'b1;
                            end
                        end
                    end
                    default: ;
                endcase
            end
        end
    end

endmodule

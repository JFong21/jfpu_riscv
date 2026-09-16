// board LEDs as a Wishbone B4 pipelined slave. acks the cycle after every request,
// which is what rv32i_core needs
//   +0x00  LEDS  rw   low NLEDS bits, the rest read 0
// any other offset acks and reads 0, so a stray access can't hang anything

module gpio #(
    parameter NLEDS = 8
)(
    input  logic             clk,
    input  logic             rst_n,

    input  logic             wb_cyc_i,
    input  logic             wb_stb_i,
    input  logic             wb_we_i,
    input  logic [31:0]      wb_adr_i,
    input  logic [31:0]      wb_dat_i,
    input  logic [3:0]       wb_sel_i,
    output logic             wb_ack_o,
    output logic [31:0]      wb_dat_o,
    output logic             wb_stall_o,

    output logic [NLEDS-1:0] leds
);

    localparam logic [7:0] LEDS_OFF = 8'h00;

    logic        req, hit_leds;
    logic [31:0] leds_word, lane_mask;

    assign req       = wb_cyc_i && wb_stb_i;
    assign hit_leds  = wb_adr_i[7:0] == LEDS_OFF;   // only one slave on this board, so no upper decode
    assign leds_word = 32'(leds);
    assign lane_mask = {{8{wb_sel_i[3]}}, {8{wb_sel_i[2]}}, {8{wb_sel_i[1]}}, {8{wb_sel_i[0]}}};

    assign wb_stall_o = 1'b0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            leds     <= '0;
            wb_ack_o <= 1'b0;
        end else begin
            wb_ack_o <= req;
            if (req && wb_we_i && hit_leds)
                leds <= NLEDS'((leds_word & ~lane_mask) | (wb_dat_i & lane_mask));
        end
    end

    always_ff @(posedge clk) begin
        wb_dat_o <= (req && !wb_we_i && hit_leds) ? leds_word : 32'd0;
    end

endmodule

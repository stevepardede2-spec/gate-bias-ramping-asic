/*
 * Digital Gate Bias Ramping Controller
 * Tiny Tapeout top-level: tt_um_stevepardede2_gate_bias_ramping
 *
 * Based on the user's DE1-SoC / MCP4725 / TL071 prototype.
 * Digital ASIC only: MCP4725 DAC and TL071 remain external.
 *
 * Controls:
 *   ui_in[0]   : START button, active HIGH, debounced
 *   ui_in[2:1] : Ramp duration selection
 *                00 = 30 seconds per direction
 *                01 = 60 seconds per direction
 *                10 = 120 seconds per direction
 *                11 = 180 seconds per direction
 *
 * Bidirectional pins:
 *   uio[0] : MCP4725 SDA (open drain)
 *   uio[1] : MCP4725 SCL (open drain)
 *
 * Outputs:
 *   uo_out[0] : I2C busy
 *   uo_out[1] : At CODE_START endpoint (~ -5 V calibrated)
 *   uo_out[2] : At CODE_END endpoint (~ -2.7 V calibrated)
 *   uo_out[3] : Ramp active
 *   uo_out[4] : I2C/controller error
 *   uo_out[5] : ACK seen
 *   uo_out[6] : I2C transaction done pulse
 *   uo_out[7] : Initialization complete
 *
 * Default clock: 50 MHz, matching the original DE1-SoC design.
 * Confirm the actual Tiny Tapeout shuttle clock before fabrication.
 */

`default_nettype none

module tt_um_stevepardede2_gate_bias_ramping #(
    parameter integer CLK_HZ          = 50000000,
    parameter integer POWERUP_CYCLES  = 5000000,   // 100 ms at 50 MHz
    parameter integer DEBOUNCE_CYCLES = 1000000,   // 20 ms at 50 MHz
    parameter integer I2C_DIV         = 125,       // approx. 100 kHz at 50 MHz
    parameter [6:0] DAC_ADDR          = 7'h61,
    parameter [11:0] CODE_START       = 12'd3103,  // calibrated ~ -5 V
    parameter [11:0] CODE_END         = 12'd1676   // calibrated ~ -2.7 V
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // --------------------------------------------------
    // Input synchronizer and debounce for START button
    // --------------------------------------------------

    reg start_meta;
    reg start_sync;
    reg start_stable;
    reg [31:0] debounce_count;
    reg start_press;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            start_meta     <= 1'b0;
            start_sync     <= 1'b0;
            start_stable   <= 1'b0;
            debounce_count <= 32'd0;
            start_press    <= 1'b0;
        end else begin
            start_meta  <= ui_in[0];
            start_sync  <= start_meta;
            start_press <= 1'b0;

            if (start_sync == start_stable) begin
                debounce_count <= 32'd0;
            end else if (debounce_count >= DEBOUNCE_CYCLES-1) begin
                debounce_count <= 32'd0;
                start_stable   <= start_sync;
                if (start_sync)
                    start_press <= 1'b1;
            end else begin
                debounce_count <= debounce_count + 1'b1;
            end
        end
    end

    // --------------------------------------------------
    // Ramp duration selection
    // ui_in[2:1]: 00=30s, 01=60s, 10=120s, 11=180s
    // Each direction consists of exactly 200 DAC updates.
    // 64-bit constants avoid elaboration-time overflow.
    // --------------------------------------------------

    localparam integer RAMP_STEPS = 200;

    localparam [63:0] STEP_CYCLES_30 =
        (64'd30 * CLK_HZ) / RAMP_STEPS;
    localparam [63:0] STEP_CYCLES_60 =
        (64'd60 * CLK_HZ) / RAMP_STEPS;
    localparam [63:0] STEP_CYCLES_120 =
        (64'd120 * CLK_HZ) / RAMP_STEPS;
    localparam [63:0] STEP_CYCLES_180 =
        (64'd180 * CLK_HZ) / RAMP_STEPS;

    // --------------------------------------------------
    // Main controller FSM
    // --------------------------------------------------

    localparam [3:0] ST_BOOT       = 4'd0;
    localparam [3:0] ST_INIT_SEND  = 4'd1;
    localparam [3:0] ST_INIT_WAIT  = 4'd2;
    localparam [3:0] ST_AT_START   = 4'd3;
    localparam [3:0] ST_DELAY_STEP = 4'd4;
    localparam [3:0] ST_SEND_STEP  = 4'd5;
    localparam [3:0] ST_WAIT_STEP  = 4'd6;
    localparam [3:0] ST_AT_END     = 4'd7;
    localparam [3:0] ST_ERROR      = 4'd8;

    reg [3:0] state;
    reg [31:0] powerup_count;
    reg [31:0] step_countdown;
    reg [31:0] step_cycles;
    reg [7:0]  step_index;
    reg [7:0]  remainder_accum;
    reg [11:0] dac_code;
    reg        ramp_to_end;
    reg        send_dac;

    wire i2c_busy;
    wire i2c_done;
    wire i2c_failed;
    wire [3:0] i2c_error_code;
    wire i2c_ack_seen;

    // Bresenham-style exact 1427-code ramp:
    // 1427 / 200 = 7 remainder 27.
    // Each update changes the DAC code by 7 or 8.
    wire [8:0] remainder_sum =
        {1'b0, remainder_accum} + 9'd27;

    wire [3:0] code_increment =
        (remainder_sum >= 9'd200) ? 4'd8 : 4'd7;

    wire [7:0] next_remainder =
        (remainder_sum >= 9'd200) ?
        (remainder_sum - 9'd200) :
        remainder_sum[7:0];

    wire ramp_active =
        (state == ST_DELAY_STEP) ||
        (state == ST_SEND_STEP)  ||
        (state == ST_WAIT_STEP);

    // --------------------------------------------------
    // MCP4725 I2C writer
    // --------------------------------------------------

    mcp4725_i2c_writer #(
        .DIVIDER(I2C_DIV),
        .ADDR(DAC_ADDR)
    ) i2c_writer (
        .clk(clk),
        .rst_n(rst_n),
        .start(send_dac),
        .code(dac_code),
        .busy(i2c_busy),
        .done(i2c_done),
        .failed(i2c_failed),
        .error_code(i2c_error_code),
        .ack_seen(i2c_ack_seen),
        .sda_in(uio_in[0]),
        .scl_in(uio_in[1]),
        .sda_drive_low(uio_oe[0]),
        .scl_drive_low(uio_oe[1])
    );

    // Open-drain outputs: output data is always zero.
    // uio_oe=1 means actively pull the line low.
    assign uio_out = 8'h00;
    assign uio_oe[7:2] = 6'b000000;

    // --------------------------------------------------
    // Main ramp controller
    // --------------------------------------------------

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state            <= ST_BOOT;
            powerup_count    <= 32'd0;
            step_countdown   <= 32'd0;
            step_cycles      <= 32'd0;
            step_index       <= 8'd0;
            remainder_accum  <= 8'd0;
            dac_code         <= CODE_START;
            ramp_to_end      <= 1'b0;
            send_dac         <= 1'b0;
        end else begin
            send_dac <= 1'b0;

            case (state)

                ST_BOOT: begin
                    if (powerup_count >= POWERUP_CYCLES-1) begin
                        powerup_count <= 32'd0;
                        state <= ST_INIT_SEND;
                    end else begin
                        powerup_count <= powerup_count + 1'b1;
                    end
                end

                ST_INIT_SEND: begin
                    if (!i2c_busy) begin
                        dac_code <= CODE_START;
                        send_dac <= 1'b1;
                        state <= ST_INIT_WAIT;
                    end
                end

                ST_INIT_WAIT: begin
                    if (i2c_done) begin
                        if (i2c_failed)
                            state <= ST_ERROR;
                        else
                            state <= ST_AT_START;
                    end
                end

                // CODE_START: nominally calibrated to about -5 V.
                ST_AT_START: begin
                    if (start_press) begin
                        ramp_to_end <= 1'b1;
                        step_index <= 8'd0;
                        remainder_accum <= 8'd0;
                        step_countdown <= 32'd0;

                        case (ui_in[2:1])
                            2'b00: step_cycles <= STEP_CYCLES_30[31:0];
                            2'b01: step_cycles <= STEP_CYCLES_60[31:0];
                            2'b10: step_cycles <= STEP_CYCLES_120[31:0];
                            default: step_cycles <= STEP_CYCLES_180[31:0];
                        endcase

                        state <= ST_DELAY_STEP;
                    end
                end

                // CODE_END: nominally calibrated to about -2.7 V.
                ST_AT_END: begin
                    if (start_press) begin
                        ramp_to_end <= 1'b0;
                        step_index <= 8'd0;
                        remainder_accum <= 8'd0;
                        step_countdown <= 32'd0;

                        case (ui_in[2:1])
                            2'b00: step_cycles <= STEP_CYCLES_30[31:0];
                            2'b01: step_cycles <= STEP_CYCLES_60[31:0];
                            2'b10: step_cycles <= STEP_CYCLES_120[31:0];
                            default: step_cycles <= STEP_CYCLES_180[31:0];
                        endcase

                        state <= ST_DELAY_STEP;
                    end
                end

                ST_DELAY_STEP: begin
                    if (step_countdown >= step_cycles-1) begin
                        step_countdown <= 32'd0;

                        if (ramp_to_end)
                            dac_code <= dac_code - code_increment;
                        else
                            dac_code <= dac_code + code_increment;

                        remainder_accum <= next_remainder;
                        step_index <= step_index + 1'b1;
                        state <= ST_SEND_STEP;
                    end else begin
                        step_countdown <= step_countdown + 1'b1;
                    end
                end

                ST_SEND_STEP: begin
                    if (!i2c_busy) begin
                        send_dac <= 1'b1;
                        state <= ST_WAIT_STEP;
                    end
                end

                ST_WAIT_STEP: begin
                    if (i2c_done) begin
                        if (i2c_failed) begin
                            state <= ST_ERROR;
                        end else if (step_index >= RAMP_STEPS) begin
                            if (ramp_to_end)
                                state <= ST_AT_END;
                            else
                                state <= ST_AT_START;
                        end else begin
                            step_countdown <= 32'd0;
                            state <= ST_DELAY_STEP;
                        end
                    end
                end

                ST_ERROR: begin
                    // Latched safe state: no further DAC commands.
                    send_dac <= 1'b0;
                end

                default: begin
                    state <= ST_BOOT;
                    powerup_count <= 32'd0;
                end
            endcase
        end
    end

    // --------------------------------------------------
    // Tiny Tapeout status outputs
    // --------------------------------------------------

    assign uo_out[0] = i2c_busy;
    assign uo_out[1] = (state == ST_AT_START);
    assign uo_out[2] = (state == ST_AT_END);
    assign uo_out[3] = ramp_active;
    assign uo_out[4] = (state == ST_ERROR) || i2c_failed;
    assign uo_out[5] = i2c_ack_seen;
    assign uo_out[6] = i2c_done;
    assign uo_out[7] = (state != ST_BOOT) &&
                       (state != ST_INIT_SEND) &&
                       (state != ST_INIT_WAIT);

    // ena is reserved by the Tiny Tapeout wrapper.
    wire _unused = &{ena, ui_in[7:3], uio_in[7:2], i2c_error_code, 1'b0};

endmodule


// ======================================================
// MCP4725 I2C writer, open-drain interface
// Sends Fast Mode write packet: address + command + 12-bit DAC code.
// ======================================================

module mcp4725_i2c_writer #(
    parameter integer DIVIDER = 125,
    parameter [6:0] ADDR = 7'h61,
    parameter integer TIMEOUT_CYCLES = 500000
) (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       start,
    input  wire [11:0] code,

    output reg        busy,
    output reg        done,
    output reg        failed,
    output reg [3:0]  error_code,
    output reg        ack_seen,

    input  wire       sda_in,
    input  wire       scl_in,
    output reg        sda_drive_low,
    output reg        scl_drive_low
);

    // Synchronize external I2C lines into the clock domain.
    reg [1:0] sda_sync;
    reg [1:0] scl_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_sync <= 2'b11;
            scl_sync <= 2'b11;
        end else begin
            sda_sync <= {sda_sync[0], sda_in};
            scl_sync <= {scl_sync[0], scl_in};
        end
    end

    localparam [3:0] IDLE         = 4'd0;
    localparam [3:0] BUS_FREE     = 4'd1;
    localparam [3:0] START_HOLD   = 4'd2;
    localparam [3:0] START_LOW    = 4'd3;
    localparam [3:0] BIT_SETUP    = 4'd4;
    localparam [3:0] BIT_RISE     = 4'd5;
    localparam [3:0] BIT_HIGH     = 4'd6;
    localparam [3:0] BIT_FALL     = 4'd7;
    localparam [3:0] ACK_SETUP    = 4'd8;
    localparam [3:0] ACK_RISE     = 4'd9;
    localparam [3:0] ACK_SAMPLE   = 4'd10;
    localparam [3:0] ACK_FALL     = 4'd11;
    localparam [3:0] STOP_SETUP   = 4'd12;
    localparam [3:0] STOP_RISE    = 4'd13;
    localparam [3:0] STOP_RELEASE = 4'd14;
    localparam [3:0] FINISH       = 4'd15;

    reg [3:0] state;
    reg [31:0] div_count;
    reg [31:0] stall_count;
    reg [23:0] packet;
    reg [2:0] bit_index;
    reg [1:0] byte_index;

    wire tick = (div_count >= DIVIDER-1);

    wire wait_high =
        (state == BUS_FREE) ||
        (state == BIT_HIGH) ||
        (state == ACK_SAMPLE) ||
        (state == STOP_RELEASE);

    wire line_ready =
        scl_sync[1] &&
        ((state != BUS_FREE) || sda_sync[1]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= IDLE;
            busy           <= 1'b0;
            done           <= 1'b0;
            failed         <= 1'b0;
            error_code     <= 4'd0;
            ack_seen       <= 1'b0;
            sda_drive_low  <= 1'b0;
            scl_drive_low  <= 1'b0;
            div_count      <= 32'd0;
            stall_count    <= 32'd0;
            packet         <= 24'd0;
            bit_index      <= 3'd7;
            byte_index     <= 2'd0;
        end else begin
            done <= 1'b0;

            if (tick)
                div_count <= 32'd0;
            else
                div_count <= div_count + 1'b1;

            // Timeout if a line that should be high remains low.
            if (busy && wait_high && !line_ready) begin
                if (stall_count >= TIMEOUT_CYCLES-1) begin
                    state         <= IDLE;
                    busy          <= 1'b0;
                    failed        <= 1'b1;
                    done          <= 1'b1;
                    sda_drive_low <= 1'b0;
                    scl_drive_low <= 1'b0;
                    stall_count   <= 32'd0;

                    if (state == BUS_FREE)
                        error_code <= (!scl_sync[1]) ? 4'd2 : 4'd1;
                    else if (state == STOP_RELEASE)
                        error_code <= 4'd6;
                    else
                        error_code <= 4'd2;
                end else begin
                    stall_count <= stall_count + 1'b1;
                end
            end else begin
                stall_count <= 32'd0;

                if (state == IDLE) begin
                    if (start) begin
                        packet <= {ADDR, 1'b0, 4'b0000, code};
                        bit_index <= 3'd7;
                        byte_index <= 2'd0;
                        failed <= 1'b0;
                        error_code <= 4'd0;
                        ack_seen <= 1'b0;
                        busy <= 1'b1;
                        state <= BUS_FREE;
                        div_count <= 32'd0;
                        sda_drive_low <= 1'b0;
                        scl_drive_low <= 1'b0;
                    end
                end else if (tick) begin
                    case (state)
                        BUS_FREE: begin
                            sda_drive_low <= 1'b1;
                            state <= START_HOLD;
                        end

                        START_HOLD: begin
                            scl_drive_low <= 1'b1;
                            state <= START_LOW;
                        end

                        START_LOW: begin
                            state <= BIT_SETUP;
                        end

                        BIT_SETUP: begin
                            sda_drive_low <= !packet[23];
                            state <= BIT_RISE;
                        end

                        BIT_RISE: begin
                            scl_drive_low <= 1'b0;
                            state <= BIT_HIGH;
                        end

                        BIT_HIGH: begin
                            state <= BIT_FALL;
                        end

                        BIT_FALL: begin
                            scl_drive_low <= 1'b1;
                            packet <= {packet[22:0], 1'b0};

                            if (bit_index == 0) begin
                                state <= ACK_SETUP;
                            end else begin
                                bit_index <= bit_index - 1'b1;
                                state <= BIT_SETUP;
                            end
                        end

                        ACK_SETUP: begin
                            sda_drive_low <= 1'b0;
                            state <= ACK_RISE;
                        end

                        ACK_RISE: begin
                            scl_drive_low <= 1'b0;
                            state <= ACK_SAMPLE;
                        end

                        ACK_SAMPLE: begin
                            if (sda_sync[1]) begin
                                failed <= 1'b1;
                                case (byte_index)
                                    2'd0: error_code <= 4'd3;
                                    2'd1: error_code <= 4'd4;
                                    default: error_code <= 4'd5;
                                endcase
                            end else begin
                                ack_seen <= 1'b1;
                            end
                            state <= ACK_FALL;
                        end

                        ACK_FALL: begin
                            scl_drive_low <= 1'b1;
                            if (failed || (byte_index == 2'd2)) begin
                                state <= STOP_SETUP;
                            end else begin
                                byte_index <= byte_index + 1'b1;
                                bit_index <= 3'd7;
                                state <= BIT_SETUP;
                            end
                        end

                        STOP_SETUP: begin
                            sda_drive_low <= 1'b1;
                            state <= STOP_RISE;
                        end

                        STOP_RISE: begin
                            scl_drive_low <= 1'b0;
                            state <= STOP_RELEASE;
                        end

                        STOP_RELEASE: begin
                            sda_drive_low <= 1'b0;
                            state <= FINISH;
                        end

                        FINISH: begin
                            busy <= 1'b0;
                            done <= 1'b1;
                            state <= IDLE;
                        end

                        default: begin
                            state <= IDLE;
                            busy <= 1'b0;
                            sda_drive_low <= 1'b0;
                            scl_drive_low <= 1'b0;
                        end
                    endcase
                end
            end
        end
    end

endmodule

`default_nettype wire

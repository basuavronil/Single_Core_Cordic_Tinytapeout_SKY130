// ============================================================================
// cordic_iter.v  --  Simple single-core CORDIC (16-bit, 16 steps)
// ============================================================================
// WHAT IT DOES
//   mode = 1 (vectoring): give (x, y)  -> get magnitude and angle
//                         x_out = 1.6468 * sqrt(x^2 + y^2)
//                         z_out = angle of (x, y)
//   mode = 0 (rotation) : give (x, y) and an angle z -> arrow turned by z
//                         (x_in = 19898, y_in = 0 gives 32767*cos z, 32767*sin z)
//
// ANGLES: 16-bit number where 65536 = 360 deg  (16384 = 90 deg, 32768 = 180 deg)
//
// THE FORMULAS (one step per clock, i = step number 0..15)
//   Turning down:  x_next = x + (y >>> i)    y_next = y - (x >>> i)    z_next = z + angle[i]
//   Turning up  :  x_next = x - (y >>> i)    y_next = y + (x >>> i)    z_next = z - angle[i]
//
// HOW TO USE
//   Put inputs on x_in/y_in/z_in/mode, pulse start for 1 clock.
//   16 clocks later done = 1 for 1 clock, and the outputs are ready.
// ============================================================================
module cordic_iter (
    input  wire               clk,
    input  wire               rst,
    input  wire               start,
    input  wire               mode,     // 1 = find magnitude/angle, 0 = rotate
    input  wire signed [15:0] x_in,
    input  wire signed [15:0] y_in,
    input  wire signed [15:0] z_in,
    output reg  signed [17:0] x_out,
    output reg  signed [17:0] y_out,
    output reg  signed [15:0] z_out,
    output reg                busy,
    output reg                done
);

    // ------------------------------------------------------------------
    // Registers: the present values
    //   x, y : 22 bits = 2 extra on top (arrow grows) + 16 + 4 extra on
    //          the bottom (keep the fractions lost when shifting)
    //   z    : 20 bits = 16 + 4 extra on the bottom
    // ------------------------------------------------------------------
    reg signed [21:0] x, y;
    reg signed [19:0] z;
    reg        [3:0]  step;       // step number i = 0..15
    reg               mode_reg;   // mode saved at start

    // ------------------------------------------------------------------
    // BLOCK 1: angle for this step = atan(1 / 2^step)
    //          (20-bit units, 2^20 = 360 deg)
    // ------------------------------------------------------------------
    reg signed [19:0] step_angle;

    always @(*) begin
        case (step)
            4'd0 : step_angle = 20'sd131072;  // 45.000 deg
            4'd1 : step_angle = 20'sd77376;   // 26.565 deg
            4'd2 : step_angle = 20'sd40884;   // 14.036 deg
            4'd3 : step_angle = 20'sd20753;   //  7.125 deg
            4'd4 : step_angle = 20'sd10417;   //  3.576 deg
            4'd5 : step_angle = 20'sd5213;    //  1.790 deg
            4'd6 : step_angle = 20'sd2607;    //  0.895 deg
            4'd7 : step_angle = 20'sd1304;    //  0.448 deg
            4'd8 : step_angle = 20'sd652;
            4'd9 : step_angle = 20'sd326;
            4'd10: step_angle = 20'sd163;
            4'd11: step_angle = 20'sd81;
            4'd12: step_angle = 20'sd41;
            4'd13: step_angle = 20'sd20;
            4'd14: step_angle = 20'sd10;
            4'd15: step_angle = 20'sd5;
            default: step_angle = 20'sd0;
        endcase
    end

    // ------------------------------------------------------------------
    // BLOCK 2: one CORDIC step (the formulas)
    // ------------------------------------------------------------------
    reg               turn_up;               // 1 = turn up, 0 = turn down
    reg signed [21:0] x_shifted, y_shifted;  // x / 2^step, y / 2^step
    reg signed [21:0] x_next, y_next;        // next values
    reg signed [19:0] z_next;

    always @(*) begin
        // which way to turn?
        if (mode_reg == 1'b1)
            turn_up = (y < 0);    // find angle : y below axis -> turn up
        else
            turn_up = (z >= 0);   // rotate     : angle still left -> turn up

        // shift right by the step number
        x_shifted = x >>> step;
        y_shifted = y >>> step;

        // add / subtract (always using the PRESENT x and y)
        if (turn_up) begin
            x_next = x - y_shifted;
            y_next = y + x_shifted;
            z_next = z - step_angle;
        end else begin
            x_next = x + y_shifted;
            y_next = y - x_shifted;
            z_next = z + step_angle;
        end
    end

    // ------------------------------------------------------------------
    // BLOCK 3: starting values
    //   Add the 4 extra bits (x16), and if the arrow is too far away
    //   (more than 90 deg) turn it by 90 deg first, because the 16 small
    //   step angles only add up to about 100 deg.
    // ------------------------------------------------------------------
    reg signed [21:0] x_big, y_big, x_start, y_start;
    reg signed [19:0] z_big, z_start;

    always @(*) begin
        // widen: 2 copies of the sign bit on top, 4 zeros on the bottom
        x_big = {{2{x_in[15]}}, x_in, 4'b0000};
        y_big = {{2{y_in[15]}}, y_in, 4'b0000};
        z_big = {z_in, 4'b0000};

        // default: no pre-turn
        x_start = x_big;
        y_start = y_big;
        z_start = z_big;

        if (mode == 1'b1) begin
            // find angle: arrow on the left side (x < 0)?
            if (x_in < 0 && y_in >= 0) begin       // top-left: turn down 90
                x_start =  y_big;
                y_start = -x_big;
                z_start =  z_big + 20'sd262144;      // + 90 deg
            end
            if (x_in < 0 && y_in < 0) begin        // bottom-left: turn up 90
                x_start = -y_big;
                y_start =  x_big;
                z_start =  z_big - 20'sd262144;      // - 90 deg
            end
        end else begin
            // rotate: angle bigger than 90 deg?
            if (z_in >= 16'sd16384) begin          // 90..180 deg: turn up 90
                x_start = -y_big;
                y_start =  x_big;
                z_start =  z_big - 20'sd262144;
            end
            if (z_in < -16'sd16384) begin          // -180..-90 deg: turn down 90
                x_start =  y_big;
                y_start = -x_big;
                z_start =  z_big + 20'sd262144;
            end
        end
    end

    // ------------------------------------------------------------------
    // BLOCK 4: registers -- start, run 16 steps, output
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            x <= 0;  y <= 0;  z <= 0;
            step <= 0;  mode_reg <= 0;
            busy <= 0;  done <= 0;
            x_out <= 0;  y_out <= 0;  z_out <= 0;
        end else begin
            done <= 0;

            if (busy == 0) begin
                // waiting: load the arrow when start comes
                if (start) begin
                    x <= x_start;
                    y <= y_start;
                    z <= z_start;
                    mode_reg <= mode;
                    step <= 0;
                    busy <= 1;
                end
            end else begin
                // running: save the next values (x and y together)
                x <= x_next;
                y <= y_next;
                z <= z_next;

                if (step == 15) begin
                    // last step: remove the 4 extra bits (+8 = round to nearest)
                    x_out <= (x_next + 22'sd8) >>> 4;
                    y_out <= (y_next + 22'sd8) >>> 4;
                    z_out <= (z_next + 20'sd8) >>> 4;
                    busy  <= 0;
                    done  <= 1;
                end else begin
                    step <= step + 1;
                end
            end
        end
    end

endmodule

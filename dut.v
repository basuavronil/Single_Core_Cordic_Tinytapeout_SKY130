// ============================================================================
// cordic_iter.v  --  Single-core (iterative) CORDIC, fixed 16-bit version
// ----------------------------------------------------------------------------
// One add/sub/shift datapath is reused for 16 clock cycles per operation.
// No parameters, functions or tasks: all combinational logic is in
// always @(*) blocks, all sequential logic in one always @(posedge clk).
//
// Modes (circular coordinates):
//   mode = 0  ROTATION : rotate (x,y) by angle z
//                         x_out = K*(x*cos z - y*sin z)
//                         y_out = K*(y*cos z + x*sin z)
//   mode = 1  VECTORING: rotate (x,y) onto the +x axis
//                         x_out = K*sqrt(x^2 + y^2)
//                         z_out = z + atan2(y, x)
//   K ~= 1.6467602581 (CORDIC gain, NOT compensated).
//   For sin/cos: rotation mode with x_in = 19898 (= 32767/K), y_in = 0.
//
// Number formats:
//   x_in, y_in   : signed 16-bit (any fixed-point scale, outputs use the same)
//   z_in, z_out  : signed 16-bit binary angle: 65536 == 2*pi
//                  (0x4000 = +pi/2, 0x8000 = -pi, full +-pi range supported)
//   x_out, y_out : signed 18-bit (2 extra MSBs absorb K*sqrt(2) growth)
//
// Internal widths: x/y = 22 bits (2 MSB guard + 16 + 4 LSB guard)
//                  z   = 20 bits (16 + 4 LSB guard), 2^20 == 2*pi
//
// Timing: pulse `start` while busy=0. `done` is high for one cycle 16 clocks
// later, with outputs valid in that same cycle; outputs hold until the next
// result. A new start is accepted in the cycle done is high (17-cycle rate).
// ============================================================================
module cordic_iter (
    input  wire               clk,
    input  wire               rst,      // synchronous, active high
    input  wire               start,
    input  wire               mode,     // 0 = rotation, 1 = vectoring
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
    // State registers
    // ------------------------------------------------------------------
    reg signed [21:0] x, y;
    reg signed [19:0] z;
    reg        [3:0]  iter;
    reg               mode_r;

    // ------------------------------------------------------------------
    // atan(2^-i) ROM, 2^20 == 2*pi
    // ------------------------------------------------------------------
    reg signed [19:0] atan_i;
    always @(*) begin
        case (iter)
            4'd0 : atan_i = 20'sd131072;   // 45.000 deg
            4'd1 : atan_i = 20'sd77376;    // 26.565 deg
            4'd2 : atan_i = 20'sd40884;    // 14.036 deg
            4'd3 : atan_i = 20'sd20753;
            4'd4 : atan_i = 20'sd10417;
            4'd5 : atan_i = 20'sd5213;
            4'd6 : atan_i = 20'sd2607;
            4'd7 : atan_i = 20'sd1304;
            4'd8 : atan_i = 20'sd652;
            4'd9 : atan_i = 20'sd326;
            4'd10: atan_i = 20'sd163;
            4'd11: atan_i = 20'sd81;
            4'd12: atan_i = 20'sd41;
            4'd13: atan_i = 20'sd20;
            4'd14: atan_i = 20'sd10;
            4'd15: atan_i = 20'sd5;
            default: atan_i = 20'sd0;
        endcase
    end

    // ------------------------------------------------------------------
    // Shared micro-rotation datapath (the single core)
    // ------------------------------------------------------------------
    reg signed [21:0] x_sh, y_sh, x_nx, y_nx;
    reg signed [19:0] z_nx;
    reg               dir_ccw;           // 1 = rotate counter-clockwise

    always @(*) begin
        x_sh = x >>> iter;               // barrel shifters
        y_sh = y >>> iter;

        if (mode_r)
            dir_ccw = y[21];             // vectoring: drive y -> 0
        else
            dir_ccw = ~z[19];            // rotation : drive z -> 0

        if (dir_ccw) begin
            x_nx = x - y_sh;
            y_nx = y + x_sh;
            z_nx = z - atan_i;
        end else begin
            x_nx = x + y_sh;
            y_nx = y - x_sh;
            z_nx = z + atan_i;
        end
    end

    // ------------------------------------------------------------------
    // Input extension + quadrant pre-rotation by +-pi/2 (exact)
    // ------------------------------------------------------------------
    reg signed [21:0] xe, ye, x0, y0;
    reg signed [19:0] ze, z0;

    always @(*) begin
        xe = {{2{x_in[15]}}, x_in, 4'b0000};
        ye = {{2{y_in[15]}}, y_in, 4'b0000};
        ze = {z_in, 4'b0000};

        x0 = xe;
        y0 = ye;
        z0 = ze;

        if (mode == 1'b0) begin
            // rotation: bring z into [-pi/2, pi/2)
            if (z_in[15:14] == 2'b01) begin          // [ pi/2,  pi)
                x0 = -ye;
                y0 =  xe;
                z0 = ze - 20'sd262144;              // - pi/2
            end else if (z_in[15:14] == 2'b10) begin // [-pi, -pi/2)
                x0 =  ye;
                y0 = -xe;
                z0 = ze + 20'sd262144;              // + pi/2
            end
        end else if (x_in[15]) begin
            // vectoring: bring vector into right half-plane
            if (!y_in[15]) begin
                x0 =  ye;
                y0 = -xe;
                z0 = ze + 20'sd262144;
            end else begin
                x0 = -ye;
                y0 =  xe;
                z0 = ze - 20'sd262144;
            end
        end
    end

    // ------------------------------------------------------------------
    // Output rounding: drop 4 guard bits, round half up
    // ------------------------------------------------------------------
    reg signed [21:0] x_rnd, y_rnd;
    reg signed [19:0] z_rnd;

    always @(*) begin
        x_rnd = x_nx + 22'sd8;
        y_rnd = y_nx + 22'sd8;
        z_rnd = z_nx + 20'sd8;
    end

    // ------------------------------------------------------------------
    // Control / registers
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            busy   <= 1'b0;
            done   <= 1'b0;
            iter   <= 4'd0;
            mode_r <= 1'b0;
            x      <= 22'sd0;
            y      <= 22'sd0;
            z      <= 20'sd0;
            x_out  <= 18'sd0;
            y_out  <= 18'sd0;
            z_out  <= 16'sd0;
        end else begin
            done <= 1'b0;
            if (!busy) begin
                if (start) begin
                    x      <= x0;
                    y      <= y0;
                    z      <= z0;
                    mode_r <= mode;
                    iter   <= 4'd0;
                    busy   <= 1'b1;
                end
            end else begin
                x <= x_nx;
                y <= y_nx;
                z <= z_nx;
                if (iter == 4'd15) begin
                    busy  <= 1'b0;
                    done  <= 1'b1;
                    x_out <= x_rnd[21:4];
                    y_out <= y_rnd[21:4];
                    z_out <= z_rnd[19:4];
                end else begin
                    iter <= iter + 4'd1;
                end
            end
        end
    end
endmodule

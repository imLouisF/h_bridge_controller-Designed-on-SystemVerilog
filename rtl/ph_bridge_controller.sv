`timescale 1ns/1ps

// ============================================================================
// Half-bridge con dead-time simétrico (una instancia por rama del puente H)
// ============================================================================
module half_bridge_deadtime #(
    parameter int DT = 10                    // ciclos de separación (DT >= 1)
)(
    input  logic clk,
    input  logic rst_n,
    input  logic want_high,
    input  logic want_low,
    output logic out_high,
    output logic out_low
);
    logic [$clog2(DT+1)-1:0] cnt_h, cnt_l;   // ciclos restantes tras apagarse cada lado
    logic wh, wl;

    // Petición ilegal (ambos a 1) = no se enciende nada
    assign wh = want_high & ~want_low;
    assign wl = want_low  & ~want_high;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_high <= 1'b0;
            out_low  <= 1'b0;
            cnt_h    <= '0;
            cnt_l    <= '0;
        end else begin
            // Apagado: inmediato
            if (!wh) out_high <= 1'b0;
            if (!wl) out_low  <= 1'b0;

            // Temporizadores: se recargan en el flanco en que cada lado cae
            if (out_high && !wh)   cnt_h <= DT - 1;
            else if (cnt_h != 0)   cnt_h <= cnt_h - 1'b1;

            if (out_low && !wl)    cnt_l <= DT - 1;
            else if (cnt_l != 0)   cnt_l <= cnt_l - 1'b1;

            // Encendido: solo si el lado opuesto ya está apagado y pasó el dead-time
            if (wh && !out_low  && cnt_l == 0) out_high <= 1'b1;
            if (wl && !out_high && cnt_h == 0) out_low  <= 1'b1;
        end
    end
endmodule


// ============================================================================
// Controlador de puente H: PWM + FSM + dead-time + falla
// ============================================================================
module h_bridge_controller #(
    parameter int CLK_FREQ_HZ     = 50_000_000,
    parameter int PWM_FREQ_HZ     = 20_000,
    parameter int DEAD_TIME_CYCLES = 10
)(
    input  logic       clk,
    input  logic       rst_n,        // reset activo en bajo
    input  logic       enable,       // 1: motor habilitado, 0: coast (rueda libre)
    input  logic       dir,          // 0: adelante, 1: atrás
    input  logic [7:0] duty,         // 0..255
    input  logic       fault_in,     // 1: sobrecorriente (asíncrona)

    output logic       out_high_a,
    output logic       out_low_a,
    output logic       out_high_b,
    output logic       out_low_b,
    output logic       fault_status
);

    // ------------------------------------------------------------------
    // Sincronizador de falla (2 flip-flops)
    // ------------------------------------------------------------------
    logic [1:0] fault_ff;
    logic       fault_s;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) fault_ff <= 2'b00;
        else        fault_ff <= {fault_ff[0], fault_in};
    end
    assign fault_s = fault_ff[1];

    // ------------------------------------------------------------------
    // PWM de 8 bits
    // ------------------------------------------------------------------
    // Redondeado (no truncado): con 50 MHz / 20 kHz da 10 -> 19.53 kHz reales
    localparam int PWM_DIV_RAW = (CLK_FREQ_HZ + (PWM_FREQ_HZ*256)/2) / (PWM_FREQ_HZ*256);
    localparam int PWM_COUNTER_MAX = (PWM_DIV_RAW < 1) ? 1 : PWM_DIV_RAW;

    logic [15:0] prescaler_cnt;
    logic [7:0]  pwm_cnt;
    logic [7:0]  duty_l;             // duty latcheado al final de cada periodo
    logic        pwm_sig;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prescaler_cnt <= '0;
            pwm_cnt       <= '0;
            duty_l        <= '0;
            pwm_sig       <= 1'b0;
        end else begin
            if (prescaler_cnt >= (PWM_COUNTER_MAX - 1)) begin
                prescaler_cnt <= '0;
                pwm_cnt       <= pwm_cnt + 1'b1;
                if (pwm_cnt == 8'hFF) duty_l <= duty;   // fin de periodo
            end else begin
                prescaler_cnt <= prescaler_cnt + 1'b1;
            end

            // duty = 255 se trata como 100 %
            pwm_sig <= (pwm_cnt < duty_l) || (duty_l == 8'hFF);
        end
    end

    // ------------------------------------------------------------------
    // FSM
    // ------------------------------------------------------------------
    typedef enum logic [2:0] {
        ST_RESET   = 3'b000,
        ST_IDLE    = 3'b001,
        ST_FORWARD = 3'b010,
        ST_REVERSE = 3'b011,
        ST_BRAKE   = 3'b100,
        ST_FAULT   = 3'b101
    } state_t;

    state_t current_state, next_state;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) current_state <= ST_RESET;
        else        current_state <= next_state;
    end

    always_comb begin
        next_state = current_state;

        if (fault_s) begin
            next_state = ST_FAULT;
        end else begin
            case (current_state)
                ST_RESET: next_state = ST_IDLE;

                ST_IDLE: begin
                    if (enable && duty != 8'd0)
                        next_state = dir ? ST_REVERSE : ST_FORWARD;
                end

                ST_FORWARD: begin
                    if (!enable)           next_state = ST_IDLE;   // coast
                    else if (duty == 8'd0) next_state = ST_BRAKE;  // freno activo
                    else if (dir)          next_state = ST_IDLE;   // cambio de sentido
                end

                ST_REVERSE: begin
                    if (!enable)           next_state = ST_IDLE;
                    else if (duty == 8'd0) next_state = ST_BRAKE;
                    else if (!dir)         next_state = ST_IDLE;
                end

                ST_BRAKE: begin
                    if (!enable)           next_state = ST_IDLE;
                    else if (duty != 8'd0) next_state = dir ? ST_REVERSE : ST_FORWARD;
                end

                ST_FAULT: begin
                    // Falla enclavada: se sale solo con enable = 0 (y sin falla)
                    if (!enable)           next_state = ST_IDLE;
                end

                default: next_state = ST_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // Salidas "crudas" según el estado (antes del dead-time)
    // ------------------------------------------------------------------
    logic raw_high_a, raw_low_a, raw_high_b, raw_low_b;

    always_comb begin
        raw_high_a = 1'b0;
        raw_low_a  = 1'b0;
        raw_high_b = 1'b0;
        raw_low_b  = 1'b0;

        case (current_state)
            ST_FORWARD: begin
                raw_high_a = pwm_sig;
                raw_low_b  = 1'b1;
            end
            ST_REVERSE: begin
                raw_high_b = pwm_sig;
                raw_low_a  = 1'b1;
            end
            ST_BRAKE: begin
                raw_low_a  = 1'b1;
                raw_low_b  = 1'b1;
            end
            default: ;   // IDLE, RESET, FAULT: todo apagado
        endcase
    end

    // fault_status registrado (sin glitches)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) fault_status <= 1'b0;
        else        fault_status <= (current_state == ST_FAULT) || fault_s;
    end

    // ------------------------------------------------------------------
    // Dead-time por rama; la falla corta por el camino más corto
    // ------------------------------------------------------------------
    half_bridge_deadtime #(.DT(DEAD_TIME_CYCLES)) u_leg_a (
        .clk(clk), .rst_n(rst_n),
        .want_high(raw_high_a & ~fault_s),
        .want_low (raw_low_a  & ~fault_s),
        .out_high (out_high_a),
        .out_low  (out_low_a)
    );

    half_bridge_deadtime #(.DT(DEAD_TIME_CYCLES)) u_leg_b (
        .clk(clk), .rst_n(rst_n),
        .want_high(raw_high_b & ~fault_s),
        .want_low (raw_low_b  & ~fault_s),
        .out_high (out_high_b),
        .out_low  (out_low_b)
    );

endmodule
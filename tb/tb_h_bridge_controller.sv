`timescale 1ns/1ps

// ============================================================================
// Monitor por rama: detecta shoot-through y dead-time menor al configurado
// ============================================================================
module dt_checker #(parameter int DT = 10)(
    input  logic clk,
    input  logic rst_n,
    input  logic hi,
    input  logic lo,
    output int   n_err
);
    int   hi_low, lo_low;        // ciclos consecutivos que cada lado lleva apagado
    logic hi_q, lo_q;

    initial n_err = 0;

    always @(posedge clk) begin
        if (!rst_n) begin
            hi_low = DT;  lo_low = DT;
            hi_q   = 1'b0; lo_q  = 1'b0;
        end else begin
            if (hi && lo) begin
                n_err = n_err + 1;
                $error("[%0t] SHOOT-THROUGH: lado alto y bajo encendidos a la vez", $time);
            end
            if (hi && !hi_q && lo_low < DT) begin
                n_err = n_err + 1;
                $error("[%0t] Dead-time insuficiente antes de encender el lado ALTO (%0d < %0d)", $time, lo_low, DT);
            end
            if (lo && !lo_q && hi_low < DT) begin
                n_err = n_err + 1;
                $error("[%0t] Dead-time insuficiente antes de encender el lado BAJO (%0d < %0d)", $time, hi_low, DT);
            end

            hi_low = hi ? 0 : ((hi_low < 1000) ? hi_low + 1 : hi_low);
            lo_low = lo ? 0 : ((lo_low < 1000) ? lo_low + 1 : lo_low);
            hi_q = hi;
            lo_q = lo;
        end
    end
endmodule


// ============================================================================
// Testbench principal
// ============================================================================
module tb_h_bridge_controller;

    localparam int CLK_FREQ_HZ      = 50_000_000;
    localparam int PWM_FREQ_HZ      = 20_000;
    localparam int DEAD_TIME_CYCLES = 10;
    localparam int PWM_DIV    = (CLK_FREQ_HZ + (PWM_FREQ_HZ*256)/2) / (PWM_FREQ_HZ*256);
    localparam int PWM_PERIOD = PWM_DIV * 256;     // ciclos de reloj por periodo PWM

    logic       clk = 1'b0;
    logic       rst_n = 1'b0;
    logic       enable = 1'b0;
    logic       dir = 1'b0;
    logic [7:0] duty = 8'd0;
    logic       fault_in = 1'b0;

    logic out_high_a, out_low_a, out_high_b, out_low_b, fault_status;

    int errors = 0;
    int nerr_a, nerr_b;

    // Reloj de 50 MHz
    always #10 clk = ~clk;

    // DUT
    h_bridge_controller #(
        .CLK_FREQ_HZ(CLK_FREQ_HZ),
        .PWM_FREQ_HZ(PWM_FREQ_HZ),
        .DEAD_TIME_CYCLES(DEAD_TIME_CYCLES)
    ) dut (
        .clk(clk), .rst_n(rst_n), .enable(enable), .dir(dir), .duty(duty),
        .fault_in(fault_in),
        .out_high_a(out_high_a), .out_low_a(out_low_a),
        .out_high_b(out_high_b), .out_low_b(out_low_b),
        .fault_status(fault_status)
    );

    // Monitores permanentes (corren durante toda la simulación)
    dt_checker #(.DT(DEAD_TIME_CYCLES)) chk_a (
        .clk(clk), .rst_n(rst_n), .hi(out_high_a), .lo(out_low_a), .n_err(nerr_a));
    dt_checker #(.DT(DEAD_TIME_CYCLES)) chk_b (
        .clk(clk), .rst_n(rst_n), .hi(out_high_b), .lo(out_low_b), .n_err(nerr_b));

    // ------------------------------------------------------------------
    // Utilidades
    // ------------------------------------------------------------------
    task automatic tick(input int n);
        repeat (n) @(posedge clk);
        #1;
    endtask

    task automatic check(input bit cond, input string msg);
        if (!cond) begin
            errors = errors + 1;
            $display("[FAIL] %s", msg);
        end else begin
            $display("[ OK ] %s", msg);
        end
    endtask

    task automatic check_all_off(input string tag);
        check({out_high_a, out_low_a, out_high_b, out_low_b} === 4'b0000,
              {tag, ": las 4 salidas apagadas"});
    endtask

    // Mide cuántos ciclos está en alto el lado alto de una rama durante 4 periodos
    task automatic check_duty(input bit leg_b, input int d);
        int cnt, expected;
        tick(3 * PWM_PERIOD);                 // espera a que el duty nuevo se latchee
        cnt = 0;
        repeat (4 * PWM_PERIOD) begin
            @(posedge clk);
            if (leg_b ? out_high_b : out_high_a) cnt = cnt + 1;
        end
        #1;
        expected = (d == 255) ? 4 * PWM_PERIOD : 4 * d * PWM_DIV;
        check(cnt >= expected - 2 && cnt <= expected + 2,
              $sformatf("duty=%0d: %0d ciclos en alto (esperado %0d)", d, cnt, expected));
    endtask

    // ------------------------------------------------------------------
    // Estímulos
    // ------------------------------------------------------------------
    initial begin
        // 1) Reset
        rst_n = 1'b0;  tick(5);
        rst_n = 1'b1;  tick(5);
        check_all_off("Tras reset");

        // 2) Adelante con varios duty
        dir = 1'b0;  enable = 1'b1;
        duty = 8'd128;  check_duty(1'b0, 128);
        check(out_low_b === 1'b1 && out_low_a === 1'b0, "Adelante: low_b=1 y low_a=0");
        duty = 8'd255;  check_duty(1'b0, 255);
        duty = 8'd1;    check_duty(1'b0, 1);

        // 3) duty = 0 con enable -> freno activo (ambos bajos encendidos)
        duty = 8'd0;  tick(3 * PWM_PERIOD);
        check(out_low_a === 1'b1 && out_low_b === 1'b1 &&
              out_high_a === 1'b0 && out_high_b === 1'b0, "duty=0: freno activo");

        // 4) Reversa
        dir = 1'b1;  duty = 8'd100;
        check_duty(1'b1, 100);
        check(out_low_a === 1'b1 && out_low_b === 1'b0, "Reversa: low_a=1 y low_b=0");

        // 5) Cambio de sentido en marcha (los monitores vigilan el shoot-through)
        dir = 1'b0;  tick(200);
        check(out_low_b === 1'b1 && out_low_a === 1'b0, "Cambio a adelante en marcha");
        dir = 1'b1;  tick(200);
        check(out_low_a === 1'b1 && out_low_b === 1'b0, "Cambio a reversa en marcha");

        // 6) enable = 0 -> coast
        enable = 1'b0;  tick(20);
        check_all_off("enable=0 (coast)");

        // 7) Falla asíncrona
        enable = 1'b1;  dir = 1'b0;  duty = 8'd200;
        tick(3 * PWM_PERIOD);
        @(posedge clk);  #3 fault_in = 1'b1;          // llega fuera de flanco
        tick(4);
        check_all_off("Falla activa");
        check(fault_status === 1'b1, "fault_status = 1 con falla");

        fault_in = 1'b0;  tick(10);                   // falla enclavada mientras enable=1
        check_all_off("Falla liberada pero enclavada");
        check(fault_status === 1'b1, "fault_status sigue en 1 (enclavada)");

        enable = 1'b0;  tick(10);
        check(fault_status === 1'b0, "enable=0 libera la falla");
        enable = 1'b1;  tick(3 * PWM_PERIOD);
        check(out_low_b === 1'b1, "Reanuda en adelante tras la falla");

        // 8) Resumen
        tick(10);
        $display("------------------------------------------------");
        $display("Errores de checks: %0d | rama A: %0d | rama B: %0d", errors, nerr_a, nerr_b);
        if (errors == 0 && nerr_a == 0 && nerr_b == 0) $display("*** TODAS LAS PRUEBAS PASARON ***");
        else                                           $display("*** HAY FALLAS, revisa los [FAIL] / errores ***");
        $finish;
    end

    // Watchdog por si la FSM se atora
    initial begin
        #50ms;
        $fatal(1, "Timeout: la simulación no terminó");
    end

endmodule
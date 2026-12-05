-- 4096-point sine table, amplitude 32 767, shared by the NCO and the tx_chirp generator.
library ieee;
use ieee.numeric_std.all;
use ieee.math_real.all;
use work.dsp_fixed_point_pkg.all;

package tx_sine_table_pkg is
    constant TABLE_W : positive := 12;
    type sine_table_t is array (0 to 2**TABLE_W - 1) of sample_t;
    constant SINE_TABLE : sine_table_t;
end package;

package body tx_sine_table_pkg is
    function make_table return sine_table_t is
        variable t : sine_table_t;
    begin
        for k in t'range loop
            t(k) := to_signed(integer(round(32767.0 * sin(MATH_2_PI * real(k) / real(2**TABLE_W)))), SAMPLE_W);
        end loop;
        return t;
    end function;

    constant SINE_TABLE : sine_table_t := make_table;
end package body;

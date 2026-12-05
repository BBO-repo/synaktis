-- Types and accumulator width of the shared 16-tap FIR (dsp_fir16_shared).
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.dsp_fixed_point_pkg.all;

package dsp_fir16_pkg is
    constant FIR_ACC_W : positive := 38;
    type coefs16_t is array (0 to 15) of coef_t;
end package;

--------------------------------------------------------------------------------
-- fp_utils : fixed-point rounding / scaling primitives.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.num_utils.all;

package fp_utils is

    -- Enums
    type round_mode is (HALF_AWAY, HALF_EVEN);

    -- Functions
    function round_half_away(
        s_in      : signed;
        FRAC_DIFF : natural;
        OUT_LEN   : natural
    ) return signed;

    function round_half_even(
        s_in      : signed;
        FRAC_DIFF : natural;
        OUT_LEN   : natural
    ) return signed;

    function pad_signed(
        s_in     : signed;
        PAD_BITS : natural;
        OUT_LEN  : natural
    ) return signed;

    function saturate(
        s_in     : signed;
        OUT_LEN  : natural
    ) return signed;

    function requantise(
        s_in : signed;
        FRAC_DIFF : natural;
        OUT_LEN : natural;
        MODE : round_mode
    ) return signed;


    -- Signed bits holding 'v', and every value of 'v'.
    function bits_for(v : integer) return positive;
    function max_bits(v : integer_vector) return positive;

    -- 'x / 2^shift' rounded by 'mode', resized to 'out_len' without saturation.
    function rescale(
        x : signed; shift : natural; out_len : natural; mode : round_mode
    ) return signed;

    -- 'x * mult / 2^shift' rounded by 'mode', resized to 'out_len':
    -- an integer multiplier and a shift stand in for a real factor.
    function scale(
        x : signed;
        mult : integer;
        shift : natural;
        out_len : natural;
        mode : round_mode
    ) return signed;

    -- As scale, the multiplier at a given width:
    -- for one chosen at run time from a vector,
    -- sized once by max_bits.
    function scale_w(
        x : signed;
        mult : integer;
        mult_w : positive;
        shift : natural;
        out_len : natural;
        mode : round_mode
    ) return signed;

    -- 'v', or zero when it is negative.
    function non_negative(v : signed) return signed;

    -- |v| as a 'w'-bit unsigned, exact for every 'v'.
    function magnitude(v : signed; w : positive) return unsigned;

end package fp_utils;


package body fp_utils is

    ----------------------------------------------------------------------------
    -- Round half away from zero.
    --
    -- Bias is built with a shift so it never overflows the integer range.
    -- Costs one accumulation + wiring
    --
    -- Best used for the output sum - especially a bipolar signal symetric
    -- around zero (C++/Matlab's round(), LQR output)
    ----------------------------------------------------------------------------
    function round_half_away(
        s_in      : signed;
        FRAC_DIFF : natural;
        OUT_LEN   : natural
    ) return signed is
        variable v_ext  : signed(s_in'length downto 0);
        variable v_bias : signed(s_in'length downto 0);
    begin
        -- fast return
        if FRAC_DIFF = 0 then
            return resize(s_in, OUT_LEN);
        end if;

        v_ext  := resize(s_in, v_ext'length);
        v_bias := shift_left(to_signed(1, v_bias'length), FRAC_DIFF - 1); -- 2^(F-1)

        if s_in(s_in'high) = '1' then
            -- negative
            -- 2^(F-1) - 1
            v_bias := v_bias - 1;
        end if;

        v_ext := v_ext + v_bias;

        return resize(shift_right(v_ext, FRAC_DIFF), OUT_LEN);
    end function;

    ----------------------------------------------------------------------------
    -- Round half to even (banker's method).
    --
    -- Floor + non-negative remainder => symmetric across signs.
    -- Assumes s_in is a normalised signed and FRAC_DIFF <= s_in'length.
    -- Costs one increment adder + wiring.
    --
    -- Best used for re-accumulated values/values with a DC offset/asymetric
    -- pattern (Python/numpy round() ReLUs)
    ----------------------------------------------------------------------------
    function round_half_even(
        s_in      : signed;
        FRAC_DIFF : natural;
        OUT_LEN   : natural
    ) return signed is
        variable v_floor : signed(s_in'length downto 0); -- +1 guard bit
        variable v_drop  : unsigned(FRAC_DIFF - 1 downto 0);
        variable v_half  : unsigned(FRAC_DIFF - 1 downto 0);
        variable v_inc   : signed(s_in'length downto 0) := (others => '0');
    begin
        -- fast return
        if FRAC_DIFF = 0 then
            return resize(s_in, OUT_LEN);
        end if;

        v_floor := resize(shift_right(s_in, FRAC_DIFF), v_floor'length);
        v_drop  := unsigned(s_in(FRAC_DIFF - 1 downto 0));

        v_half  := (others => '0');
        v_half(FRAC_DIFF - 1) := '1'; -- 2^(F-1)

        if v_drop > v_half then
            v_inc := to_signed(1, v_inc'length);
        elsif v_drop = v_half then
            if v_floor(0) = '1' then
                -- odd => round to even
                v_inc := to_signed(1, v_inc'length);
            end if;
        end if;

        return resize(v_floor + v_inc, OUT_LEN);
    end function;

    ----------------------------------------------------------------------------
    -- Pad a signed for operations with other fixed point signed numbers.
    --
    -- Left-pad by PAD_BITS then resize to OUT_LEN.
    ----------------------------------------------------------------------------
    function pad_signed(
        s_in     : signed;
        PAD_BITS : natural;
        OUT_LEN  : natural
    ) return signed is
    begin
        if PAD_BITS /= 0 then
            return shift_left(resize(s_in, OUT_LEN), PAD_BITS);
        else
            return resize(s_in, OUT_LEN);
        end if;
    end function;

    ----------------------------------------------------------------------------
    -- Saturate by clamping a wide, rounded value to the output range.
    ----------------------------------------------------------------------------
    function saturate(
        s_in     : signed;
        OUT_LEN  : natural
    ) return signed is
    begin
        if s_in > max_s(OUT_LEN) then
            return max_s(OUT_LEN);
        elsif s_in < min_s(OUT_LEN) then
            return min_s(OUT_LEN);
        else
            return resize(s_in, OUT_LEN);
        end if;
    end function;

    ----------------------------------------------------------------------------
    -- Round to an intermediate of some guard width.
    -- 
    -- Prevents rounded values from overflowing before we clamp values.
    -- Intended to clamp down values, but technically does work fine if you
    -- don't try to narrow.
    ----------------------------------------------------------------------------
    function requantise(
        s_in : signed;
        FRAC_DIFF : natural;
        OUT_LEN : natural;
        MODE : round_mode
    ) return signed is
        -- wide intermediate, +1 for rounding carry
        constant FULL_LEN : natural := s_in'length - FRAC_DIFF + 1;
        variable rounded : signed(FULL_LEN - 1 downto 0);
    begin
        case MODE is
            when HALF_AWAY => rounded := round_half_away(s_in, FRAC_DIFF, FULL_LEN);
            when HALF_EVEN => rounded := round_half_even(s_in, FRAC_DIFF, FULL_LEN);
        end case;

        return saturate(rounded, OUT_LEN);
    end function;


    function bits_for(v : integer) return positive is
        variable n : positive := 1;
        variable m : integer := v;
    begin
        if m < 0 then
            m := -(m + 1);
        end if;

        while m > 0 loop
            m := m / 2;
            n := n + 1;
        end loop;

        return n;
    end function;

    function max_bits(v : integer_vector) return positive is
        variable n : positive := 1;
    begin
        for k in v'range loop
            n := maximum(n, bits_for(v(k)));
        end loop;

        return n;
    end function;

    function rescale(
        x : signed; shift : natural; out_len : natural; mode : round_mode
    ) return signed is
    begin
        case mode is
            when HALF_AWAY => return round_half_away(x, shift, out_len);
            when HALF_EVEN => return round_half_even(x, shift, out_len);
        end case;
    end function;

    function scale(
        x : signed;
        mult : integer;
        shift : natural;
        out_len : natural;
        mode : round_mode
    ) return signed is
        -- The multiplier at its own width,
        -- so a constant costs no more DSP width than it needs.
        constant MULT_W : positive := bits_for(mult);
        variable p : signed(x'length + MULT_W - 1 downto 0);
    begin
        p := x * to_signed(mult, MULT_W);

        return rescale(p, shift, out_len, mode);
    end function;

    function scale_w(
        x : signed;
        mult : integer;
        mult_w : positive;
        shift : natural;
        out_len : natural;
        mode : round_mode
    ) return signed is
        variable p : signed(x'length + mult_w - 1 downto 0);
    begin
        p := x * to_signed(mult, mult_w);

        return rescale(p, shift, out_len, mode);
    end function;

    function non_negative(v : signed) return signed is
    begin
        if v(v'high) = '1' then
            return to_signed(0, v'length);
        end if;

        return v;
    end function;

    function magnitude(v : signed; w : positive) return unsigned is
    begin
        return resize(unsigned(abs(resize(v, v'length + 1))), w);
    end function;

end package body fp_utils;

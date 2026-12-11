//! Soft-float implementation of the RISC-V F and D extensions.
//!
//! All arithmetic is exact integer arithmetic on decoded
//! (sign, exponent, mantissa) triples with `u128` intermediates and a
//! sticky bit, followed by a single round-and-pack step. This makes
//! every rounding mode (RNE/RTZ/RDN/RUP/RMM) and every exception flag
//! exact without depending on host floating point.
//!
//! Tininess for underflow is detected *after* rounding (the IEEE 754
//! default the RISC-V spec assumes): UF is raised when the rounded
//! result is subnormal or zero and the result is inexact (NX). A tiny
//! exact result that rounds up to the smallest normal raises NX only.
//!
//! NaN results are always the canonical NaN of the destination format
//! (RISC-V does not require payload propagation), except for
//! `fsgnj*`/`fmin`/`fmax` operand passthrough handled by the caller /
//! those functions below.
//!
//! Values are exchanged as raw bits in a `u64`: D uses all 64 bits, S
//! uses the low 32 bits. NaN-boxing of S values in the register file
//! is the caller's job.

/// Floating-point format selector.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fmt {
    S,
    D,
}

impl Fmt {
    /// Fraction (trailing significand) bits.
    pub fn frac_bits(self) -> u32 {
        match self {
            Fmt::S => 23,
            Fmt::D => 52,
        }
    }
    /// Precision including the hidden bit.
    pub fn prec(self) -> u32 {
        self.frac_bits() + 1
    }
    pub fn bias(self) -> i32 {
        match self {
            Fmt::S => 127,
            Fmt::D => 1023,
        }
    }
    /// Smallest unbiased exponent of a normal number.
    pub fn emin(self) -> i32 {
        1 - self.bias()
    }
    /// Largest unbiased exponent of a finite number.
    pub fn emax(self) -> i32 {
        self.bias()
    }
    pub fn sign_bit(self) -> u64 {
        match self {
            Fmt::S => 1 << 31,
            Fmt::D => 1 << 63,
        }
    }
    pub fn canonical_nan(self) -> u64 {
        match self {
            Fmt::S => 0x7fc0_0000,
            Fmt::D => 0x7ff8_0000_0000_0000,
        }
    }
    fn inf_bits(self, sign: bool) -> u64 {
        let exp = match self {
            Fmt::S => 0xffu64 << 23,
            Fmt::D => 0x7ffu64 << 52,
        };
        exp | if sign { self.sign_bit() } else { 0 }
    }
    fn zero_bits(self, sign: bool) -> u64 {
        if sign { self.sign_bit() } else { 0 }
    }
    fn max_finite_bits(self, sign: bool) -> u64 {
        let mag = match self {
            Fmt::S => 0x7f7f_ffff,
            Fmt::D => 0x7fef_ffff_ffff_ffff,
        };
        mag | if sign { self.sign_bit() } else { 0 }
    }
}

/// Integer conversion target/source kind for `fcvt`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntKind {
    W,
    Wu,
    L,
    Lu,
}

impl IntKind {
    pub fn bits(self) -> u32 {
        match self {
            IntKind::W | IntKind::Wu => 32,
            IntKind::L | IntKind::Lu => 64,
        }
    }
    pub fn signed(self) -> bool {
        matches!(self, IntKind::W | IntKind::L)
    }
}

/// Rounding mode. Values match the RISC-V `rm`/`frm` encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rm {
    Rne = 0,
    Rtz = 1,
    Rdn = 2,
    Rup = 3,
    Rmm = 4,
}

impl Rm {
    /// Decode an `rm` field value that is not dynamic (7). Returns
    /// `None` for the reserved values 5 and 6 (and 7).
    pub fn from_field(value: u8) -> Option<Rm> {
        Some(match value {
            0 => Rm::Rne,
            1 => Rm::Rtz,
            2 => Rm::Rdn,
            3 => Rm::Rup,
            4 => Rm::Rmm,
            _ => return None,
        })
    }
}

// Exception flag bits, in fflags positions.
pub const FLAG_NX: u32 = 0x01;
pub const FLAG_UF: u32 = 0x02;
pub const FLAG_OF: u32 = 0x04;
pub const FLAG_DZ: u32 = 0x08;
pub const FLAG_NV: u32 = 0x10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Class {
    Zero,
    Subnormal,
    Normal,
    Inf,
    QNaN,
    SNaN,
}

/// A decoded operand. For finite nonzero values the magnitude is
/// `mant * 2^lsb_exp`, with `mant` including the hidden bit for
/// normals.
#[derive(Clone, Copy, Debug)]
struct Fp {
    sign: bool,
    class: Class,
    mant: u64,
    lsb_exp: i32,
}

impl Fp {
    fn is_nan(self) -> bool {
        matches!(self.class, Class::QNaN | Class::SNaN)
    }
    fn is_snan(self) -> bool {
        self.class == Class::SNaN
    }
    fn is_zero(self) -> bool {
        self.class == Class::Zero
    }
    fn is_inf(self) -> bool {
        self.class == Class::Inf
    }
    fn is_finite_nonzero(self) -> bool {
        matches!(self.class, Class::Subnormal | Class::Normal)
    }
}

fn decode(bits: u64, fmt: Fmt) -> Fp {
    let frac_bits = fmt.frac_bits();
    let sign = bits & fmt.sign_bit() != 0;
    let exp_mask = (1u64
        << (match fmt {
            Fmt::S => 8,
            Fmt::D => 11,
        }))
        - 1;
    let exp_field = ((bits >> frac_bits) & exp_mask) as i32;
    let frac = bits & ((1u64 << frac_bits) - 1);
    if exp_field == exp_mask as i32 {
        let class = if frac == 0 {
            Class::Inf
        } else if frac >> (frac_bits - 1) != 0 {
            Class::QNaN
        } else {
            Class::SNaN
        };
        Fp {
            sign,
            class,
            mant: 0,
            lsb_exp: 0,
        }
    } else if exp_field == 0 {
        if frac == 0 {
            Fp {
                sign,
                class: Class::Zero,
                mant: 0,
                lsb_exp: 0,
            }
        } else {
            Fp {
                sign,
                class: Class::Subnormal,
                mant: frac,
                lsb_exp: fmt.emin() - frac_bits as i32,
            }
        }
    } else {
        Fp {
            sign,
            class: Class::Normal,
            mant: frac | (1u64 << frac_bits),
            lsb_exp: exp_field - fmt.bias() - frac_bits as i32,
        }
    }
}

/// An exact intermediate value: magnitude `(mant + d) * 2^exp` where
/// `d` is in `[0, 1)` and `sticky` records `d > 0`.
///
/// Invariant relied on by [`pack`]: when `sticky` is set, `mant` has
/// enough significant bits (its MSB is far above the destination
/// precision) that the guard/round bits are real mantissa bits and
/// the unknown fraction `d < 1` can only break an exact-half tie
/// upward. Every producer below maintains this: sticky only arises
/// from alignment shifts that lose bits far below the result ulp, or
/// from division/sqrt remainders with a wide quotient/root.
#[derive(Clone, Copy, Debug)]
struct Exact {
    sign: bool,
    exp: i32,
    mant: u128,
    sticky: bool,
}

/// Normalize a nonzero finite operand so its mantissa MSB is bit 126
/// (leaving one bit of headroom for addition carry).
fn exact_of(fp: Fp) -> Exact {
    debug_assert!(fp.is_finite_nonzero());
    let mant = fp.mant as u128;
    let msb = 127 - mant.leading_zeros() as i32;
    let shift = 126 - msb;
    Exact {
        sign: fp.sign,
        exp: fp.lsb_exp - shift,
        mant: mant << shift,
        sticky: false,
    }
}

/// Shift right by `shift`, returning the result and whether any set
/// bit was shifted out.
fn shr_sticky(mant: u128, shift: i32) -> (u128, bool) {
    if shift <= 0 {
        (mant, false)
    } else if shift >= 128 {
        (0, mant != 0)
    } else {
        let mask = (1u128 << shift) - 1;
        (mant >> shift, mant & mask != 0)
    }
}

/// Add two exact values (signs included). Both mantissas must be
/// normalized with MSB at bit 126 and neither may carry a sticky bit
/// (true for fresh operands and for the exact FMA product).
/// `rm` is only needed for the sign of an exact zero result.
fn add_exact(x: Exact, y: Exact, rm: Rm) -> Exact {
    debug_assert!(!x.sticky && !y.sticky);
    if x.sign == y.sign {
        let (big, small) = if x.exp >= y.exp { (x, y) } else { (y, x) };
        let (small_mant, sticky) = shr_sticky(small.mant, big.exp - small.exp);
        let mut mant = big.mant + small_mant;
        let mut exp = big.exp;
        let mut sticky = sticky;
        if mant >> 127 != 0 {
            // Carry out of bit 126: renormalize, folding the lost
            // LSB into the sticky fraction (still < 1).
            sticky |= mant & 1 != 0;
            mant >>= 1;
            exp += 1;
        }
        Exact {
            sign: x.sign,
            exp,
            mant,
            sticky,
        }
    } else {
        // Opposite signs: subtract the smaller magnitude. Both
        // mantissas are normalized to bit 126, so (exp, mant)
        // lexicographic order is magnitude order.
        let (big, small) = if (x.exp, x.mant) >= (y.exp, y.mant) {
            (x, y)
        } else {
            (y, x)
        };
        let (small_mant, lost) = shr_sticky(small.mant, big.exp - small.exp);
        if lost {
            // True difference is (big - small_mant - d) with
            // 0 < d < 1; rewrite as (big - small_mant - 1) + (1 - d)
            // so the sticky fraction stays in (0, 1). `lost` implies
            // the exponent gap exceeded the smaller operand's
            // significant-bit count, so the magnitudes differ enough
            // that this cannot underflow to zero.
            let mant = big.mant - small_mant - 1;
            debug_assert!(mant != 0);
            Exact {
                sign: big.sign,
                exp: big.exp,
                mant,
                sticky: true,
            }
        } else {
            let mant = big.mant - small_mant;
            if mant == 0 {
                // Exact cancellation: +0, except RDN gives -0.
                Exact {
                    sign: rm == Rm::Rdn,
                    exp: 0,
                    mant: 0,
                    sticky: false,
                }
            } else {
                Exact {
                    sign: big.sign,
                    exp: big.exp,
                    mant,
                    sticky: false,
                }
            }
        }
    }
}

/// Round an exact value to `fmt` and pack it into bits, returning
/// the bits and the OF/UF/NX flags raised.
fn pack(value: Exact, fmt: Fmt, rm: Rm) -> (u64, u32) {
    let sign = value.sign;
    if value.mant == 0 {
        if !value.sticky {
            return (fmt.zero_bits(sign), 0);
        }
        // A nonzero magnitude below 2^exp with no mantissa bits.
        // Producers only create this far below the smallest
        // subnormal, so it rounds to zero or the minimum subnormal
        // under directed modes; it is always inexact and tiny.
        let away = matches!(rm, Rm::Rup if !sign) || matches!(rm, Rm::Rdn if sign);
        let bits = if away {
            fmt.zero_bits(sign) | 1
        } else {
            fmt.zero_bits(sign)
        };
        return (bits, FLAG_UF | FLAG_NX);
    }
    let prec = fmt.prec() as i32;
    let msb = 127 - value.mant.leading_zeros() as i32;
    let e_val = value.exp + msb; // unbiased exponent of the leading bit
    // Exponent of one ulp of the rounded result. Below emin the ulp
    // stops shrinking (subnormal range).
    let ulp_exp = e_val.max(fmt.emin()) - (prec - 1);
    let shift = ulp_exp - value.exp; // mantissa bits to drop
    let (mut rounded, inexact) = if shift <= 0 {
        // Exact fit (sticky cannot be set here by the Exact
        // invariant; if it were, the value is still inexact and
        // directed modes must step away from zero).
        let mut rounded = value.mant << (-shift) as u32;
        if value.sticky && (matches!(rm, Rm::Rup if !sign) || matches!(rm, Rm::Rdn if sign)) {
            rounded += 1;
        }
        (rounded, value.sticky)
    } else if shift >= 129 {
        // The whole mantissa is below half an ulp (e_val is at
        // least two below ulp_exp), so only directed modes step up.
        let away = matches!(rm, Rm::Rup if !sign) || matches!(rm, Rm::Rdn if sign);
        (away as u128, true)
    } else {
        let dropped = if shift == 128 {
            value.mant
        } else {
            value.mant & ((1u128 << shift) - 1)
        };
        let kept = if shift >= 128 { 0 } else { value.mant >> shift };
        let half = 1u128 << (shift - 1);
        let inexact = dropped != 0 || value.sticky;
        let increment = match rm {
            // dropped == half with sticky is strictly above half.
            Rm::Rne => dropped > half || (dropped == half && (value.sticky || kept & 1 != 0)),
            Rm::Rmm => dropped >= half,
            Rm::Rtz => false,
            Rm::Rdn => sign && inexact,
            Rm::Rup => !sign && inexact,
        };
        (kept + increment as u128, inexact)
    };

    let mut flags = if inexact { FLAG_NX } else { 0 };
    if rounded == 0 {
        if inexact {
            flags |= FLAG_UF;
        }
        return (fmt.zero_bits(sign), flags);
    }
    if e_val < fmt.emin() {
        // Subnormal range: `rounded` counts minimum-subnormal ulps.
        if rounded >= (1u128 << (prec - 1)) {
            // Rounded up to the smallest normal. Tininess is judged
            // after rounding, so no UF.
            let bits = (1u64 << fmt.frac_bits()) | if sign { fmt.sign_bit() } else { 0 };
            return (bits, flags);
        }
        if inexact {
            flags |= FLAG_UF;
        }
        let bits = rounded as u64 | if sign { fmt.sign_bit() } else { 0 };
        return (bits, flags);
    }
    // Normal range: `rounded` is a prec-bit mantissa, possibly
    // carried to prec+1 bits by rounding up.
    let mut e = e_val;
    if rounded >> prec != 0 {
        rounded >>= 1;
        e += 1;
    }
    if e > fmt.emax() {
        // Overflow: infinity or the largest finite, per mode/sign.
        let to_inf = match rm {
            Rm::Rne | Rm::Rmm => true,
            Rm::Rtz => false,
            Rm::Rdn => sign,
            Rm::Rup => !sign,
        };
        let bits = if to_inf {
            fmt.inf_bits(sign)
        } else {
            fmt.max_finite_bits(sign)
        };
        return (bits, FLAG_OF | FLAG_NX);
    }
    let exp_field = (e + fmt.bias()) as u64;
    let frac = (rounded as u64) & ((1u64 << fmt.frac_bits()) - 1);
    let bits = (exp_field << fmt.frac_bits()) | frac | if sign { fmt.sign_bit() } else { 0 };
    (bits, flags)
}

/// Common NaN handling for arithmetic: returns the result if either
/// operand is a NaN (canonical NaN, NV iff an operand is signaling).
fn nan_result(a: Fp, b: Fp, fmt: Fmt) -> Option<(u64, u32)> {
    if a.is_nan() || b.is_nan() {
        let flags = if a.is_snan() || b.is_snan() {
            FLAG_NV
        } else {
            0
        };
        Some((fmt.canonical_nan(), flags))
    } else {
        None
    }
}

/// Sign of a zero sum/product etc.: equal signs keep the sign,
/// differing signs give +0 except under RDN.
fn zero_sum_sign(a: bool, b: bool, rm: Rm) -> bool {
    if a == b { a } else { rm == Rm::Rdn }
}

pub fn add(a_bits: u64, b_bits: u64, fmt: Fmt, rm: Rm) -> (u64, u32) {
    add_sub(a_bits, b_bits, fmt, rm, false)
}

pub fn sub(a_bits: u64, b_bits: u64, fmt: Fmt, rm: Rm) -> (u64, u32) {
    add_sub(a_bits, b_bits, fmt, rm, true)
}

fn add_sub(a_bits: u64, b_bits: u64, fmt: Fmt, rm: Rm, negate_b: bool) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let mut b = decode(b_bits, fmt);
    if let Some(result) = nan_result(a, b, fmt) {
        return result;
    }
    b.sign ^= negate_b;
    if a.is_inf() || b.is_inf() {
        if a.is_inf() && b.is_inf() && a.sign != b.sign {
            return (fmt.canonical_nan(), FLAG_NV);
        }
        let sign = if a.is_inf() { a.sign } else { b.sign };
        return (fmt.inf_bits(sign), 0);
    }
    if a.is_zero() && b.is_zero() {
        return (fmt.zero_bits(zero_sum_sign(a.sign, b.sign, rm)), 0);
    }
    if a.is_zero() {
        return (pack(exact_of(b), fmt, rm).0, 0);
    }
    if b.is_zero() {
        return (pack(exact_of(a), fmt, rm).0, 0);
    }
    pack(add_exact(exact_of(a), exact_of(b), rm), fmt, rm)
}

pub fn mul(a_bits: u64, b_bits: u64, fmt: Fmt, rm: Rm) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    if let Some(result) = nan_result(a, b, fmt) {
        return result;
    }
    let sign = a.sign ^ b.sign;
    if a.is_inf() || b.is_inf() {
        if a.is_zero() || b.is_zero() {
            return (fmt.canonical_nan(), FLAG_NV);
        }
        return (fmt.inf_bits(sign), 0);
    }
    if a.is_zero() || b.is_zero() {
        return (fmt.zero_bits(sign), 0);
    }
    pack(product_exact(a, b, sign), fmt, rm)
}

/// Exact product of two finite nonzero operands, normalized to
/// bit 126. The product mantissa is at most 106 bits, so this is
/// always exact in u128.
fn product_exact(a: Fp, b: Fp, sign: bool) -> Exact {
    let mant = a.mant as u128 * b.mant as u128;
    let msb = 127 - mant.leading_zeros() as i32;
    let shift = 126 - msb;
    Exact {
        sign,
        exp: a.lsb_exp + b.lsb_exp - shift,
        mant: mant << shift,
        sticky: false,
    }
}

pub fn div(a_bits: u64, b_bits: u64, fmt: Fmt, rm: Rm) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    if let Some(result) = nan_result(a, b, fmt) {
        return result;
    }
    let sign = a.sign ^ b.sign;
    if a.is_inf() && b.is_inf() {
        return (fmt.canonical_nan(), FLAG_NV);
    }
    if a.is_zero() && b.is_zero() {
        return (fmt.canonical_nan(), FLAG_NV);
    }
    if a.is_inf() {
        return (fmt.inf_bits(sign), 0);
    }
    if b.is_inf() || a.is_zero() {
        return (fmt.zero_bits(sign), 0);
    }
    if b.is_zero() {
        return (fmt.inf_bits(sign), FLAG_DZ);
    }
    // Normalize both mantissas to prec bits, then take a wide
    // quotient: (ma << 74) / mb has ~75 bits, far beyond prec, and
    // the remainder becomes the sticky fraction (remainder / mb < 1).
    let (ma, ea) = normalize_prec(a, fmt);
    let (mb, eb) = normalize_prec(b, fmt);
    let scaled = (ma as u128) << 74;
    let quotient = scaled / mb as u128;
    let remainder = scaled % mb as u128;
    pack(
        Exact {
            sign,
            exp: ea - eb - 74,
            mant: quotient,
            sticky: remainder != 0,
        },
        fmt,
        rm,
    )
}

/// Shift a finite nonzero operand's mantissa so its MSB is at
/// prec-1, returning (mantissa, lsb exponent).
fn normalize_prec(fp: Fp, fmt: Fmt) -> (u64, i32) {
    let msb = 63 - fp.mant.leading_zeros() as i32;
    let shift = (fmt.prec() as i32 - 1) - msb;
    debug_assert!(shift >= 0);
    (fp.mant << shift, fp.lsb_exp - shift)
}

pub fn sqrt(a_bits: u64, fmt: Fmt, rm: Rm) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    if a.is_nan() {
        let flags = if a.is_snan() { FLAG_NV } else { 0 };
        return (fmt.canonical_nan(), flags);
    }
    if a.sign && !a.is_zero() {
        // Negative nonzero, including -inf.
        return (fmt.canonical_nan(), FLAG_NV);
    }
    if a.is_zero() || a.is_inf() {
        // +inf or a signed zero: the operand bits unchanged.
        let mask = match fmt {
            Fmt::S => 0xffff_ffff,
            Fmt::D => u64::MAX,
        };
        return (a_bits & mask, 0);
    }
    // Normalize to prec bits, make the lsb exponent even, scale up
    // by 2^72 and take the integer square root (~63-bit root). The
    // remainder gives the sticky fraction: sqrt(N) = r + d with
    // 0 <= d < 1 because (r+1)^2 > N.
    let (mut mant, mut exp) = normalize_prec(a, fmt);
    if exp & 1 != 0 {
        mant <<= 1;
        exp -= 1;
    }
    let scaled = (mant as u128) << 72;
    let root = isqrt(scaled);
    let sticky = root * root != scaled;
    pack(
        Exact {
            sign: false,
            exp: (exp - 72) / 2,
            mant: root,
            sticky,
        },
        fmt,
        rm,
    )
}

/// Floor of the square root of `n` (Newton iteration).
fn isqrt(n: u128) -> u128 {
    if n == 0 {
        return 0;
    }
    let bits = 128 - n.leading_zeros();
    let mut x = 1u128 << bits.div_ceil(2);
    loop {
        let y = (x + n / x) / 2;
        if y >= x {
            return x;
        }
        x = y;
    }
}

/// Fused multiply-add: `a * b + c` with a single rounding.
/// `negate_product`/`negate_addend` select fmadd/fmsub/fnmadd/fnmsub.
pub fn fma(
    a_bits: u64,
    b_bits: u64,
    c_bits: u64,
    fmt: Fmt,
    rm: Rm,
    negate_product: bool,
    negate_addend: bool,
) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    let c = decode(c_bits, fmt);
    let prod_sign = a.sign ^ b.sign ^ negate_product;
    let add_sign = c.sign ^ negate_addend;
    // A signaling NaN anywhere, or an invalid product (0 * inf),
    // raises NV even if another operand is a quiet NaN.
    let invalid_product = (a.is_inf() && b.is_zero()) || (b.is_inf() && a.is_zero());
    if a.is_snan() || b.is_snan() || c.is_snan() || invalid_product {
        return (fmt.canonical_nan(), FLAG_NV);
    }
    if a.is_nan() || b.is_nan() || c.is_nan() {
        return (fmt.canonical_nan(), 0);
    }
    let prod_inf = a.is_inf() || b.is_inf();
    if prod_inf && c.is_inf() && prod_sign != add_sign {
        return (fmt.canonical_nan(), FLAG_NV);
    }
    if prod_inf {
        return (fmt.inf_bits(prod_sign), 0);
    }
    if c.is_inf() {
        return (fmt.inf_bits(add_sign), 0);
    }
    let prod_zero = a.is_zero() || b.is_zero();
    if prod_zero && c.is_zero() {
        return (fmt.zero_bits(zero_sum_sign(prod_sign, add_sign, rm)), 0);
    }
    if prod_zero {
        // Exact addend (with its effective sign).
        let mut exact = exact_of(c);
        exact.sign = add_sign;
        return (pack(exact, fmt, rm).0, 0);
    }
    let product = product_exact(a, b, prod_sign);
    if c.is_zero() {
        return pack(product, fmt, rm);
    }
    let mut addend = exact_of(c);
    addend.sign = add_sign;
    pack(add_exact(product, addend, rm), fmt, rm)
}

/// Total order comparison for non-NaN operands (-0 < +0). Raw
/// magnitude bits are monotonic within a sign.
fn compare(a_bits: u64, b_bits: u64, fmt: Fmt) -> core::cmp::Ordering {
    use core::cmp::Ordering::*;
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    if a.sign != b.sign {
        return if a.sign { Less } else { Greater };
    }
    let mag_mask = fmt.sign_bit() - 1;
    let ord = (a_bits & mag_mask).cmp(&(b_bits & mag_mask));
    if a.sign { ord.reverse() } else { ord }
}

pub fn min(a_bits: u64, b_bits: u64, fmt: Fmt) -> (u64, u32) {
    min_max(a_bits, b_bits, fmt, true)
}

pub fn max(a_bits: u64, b_bits: u64, fmt: Fmt) -> (u64, u32) {
    min_max(a_bits, b_bits, fmt, false)
}

fn min_max(a_bits: u64, b_bits: u64, fmt: Fmt, is_min: bool) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    if a.is_nan() || b.is_nan() {
        let flags = if a.is_snan() || b.is_snan() {
            FLAG_NV
        } else {
            0
        };
        let bits = match (a.is_nan(), b.is_nan()) {
            (true, true) => fmt.canonical_nan(),
            (true, false) => b_bits,
            _ => a_bits,
        };
        return (bits, flags);
    }
    let ord = compare(a_bits, b_bits, fmt);
    let pick_a = if is_min {
        ord != core::cmp::Ordering::Greater
    } else {
        ord != core::cmp::Ordering::Less
    };
    (if pick_a { a_bits } else { b_bits }, 0)
}

/// Comparison kind for feq/flt/fle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cmp {
    Eq,
    Lt,
    Le,
}

/// feq is quiet (NV only for signaling NaN inputs); flt/fle are
/// signaling (NV for any NaN input). NaN comparisons are false.
pub fn compare_op(a_bits: u64, b_bits: u64, fmt: Fmt, op: Cmp) -> (bool, u32) {
    let a = decode(a_bits, fmt);
    let b = decode(b_bits, fmt);
    if a.is_nan() || b.is_nan() {
        let nv = match op {
            Cmp::Eq => a.is_snan() || b.is_snan(),
            Cmp::Lt | Cmp::Le => true,
        };
        return (false, if nv { FLAG_NV } else { 0 });
    }
    // -0 == +0 for comparisons, unlike the total order above.
    if a.is_zero() && b.is_zero() {
        return (op != Cmp::Lt, 0);
    }
    let ord = compare(a_bits, b_bits, fmt);
    use core::cmp::Ordering::*;
    let result = match op {
        Cmp::Eq => ord == Equal,
        Cmp::Lt => ord == Less,
        Cmp::Le => ord != Greater,
    };
    (result, 0)
}

/// fclass: 10-bit class mask.
pub fn class(a_bits: u64, fmt: Fmt) -> u64 {
    let a = decode(a_bits, fmt);
    let bit = match (a.sign, a.class) {
        (true, Class::Inf) => 0,
        (true, Class::Normal) => 1,
        (true, Class::Subnormal) => 2,
        (true, Class::Zero) => 3,
        (false, Class::Zero) => 4,
        (false, Class::Subnormal) => 5,
        (false, Class::Normal) => 6,
        (false, Class::Inf) => 7,
        (_, Class::SNaN) => 8,
        (_, Class::QNaN) => 9,
    };
    1 << bit
}

/// Convert between S and D. NaN inputs become the destination
/// canonical NaN (NV iff signaling); S->D is otherwise exact.
pub fn cvt_fmt(a_bits: u64, src: Fmt, dst: Fmt, rm: Rm) -> (u64, u32) {
    debug_assert!(src != dst);
    let a = decode(a_bits, src);
    if a.is_nan() {
        let flags = if a.is_snan() { FLAG_NV } else { 0 };
        return (dst.canonical_nan(), flags);
    }
    if a.is_inf() {
        return (dst.inf_bits(a.sign), 0);
    }
    if a.is_zero() {
        return (dst.zero_bits(a.sign), 0);
    }
    pack(exact_of(a), dst, rm)
}

/// Convert float to integer with saturation. The result is the raw
/// target-width value zero-extended to u64; the caller sign-extends
/// W/WU results. Out-of-range (including NaN/inf) raises NV only;
/// inexact in-range results raise NX.
pub fn cvt_to_int(a_bits: u64, fmt: Fmt, kind: IntKind, rm: Rm) -> (u64, u32) {
    let a = decode(a_bits, fmt);
    let bits = kind.bits();
    let max_pos: u128 = if kind.signed() {
        (1u128 << (bits - 1)) - 1
    } else {
        (1u128 << bits) - 1
    };
    if a.is_nan() {
        // NaN converts to the maximum positive value.
        return (max_pos as u64, FLAG_NV);
    }
    if a.is_inf() {
        return (saturate(a.sign, kind), FLAG_NV);
    }
    if a.is_zero() {
        return (0, 0);
    }
    // Rounded magnitude.
    let (mag, inexact): (u128, bool) = if a.lsb_exp >= 0 {
        if a.lsb_exp > 75 {
            // Far beyond every target range.
            return (saturate(a.sign, kind), FLAG_NV);
        }
        ((a.mant as u128) << a.lsb_exp, false)
    } else {
        let shift = (-a.lsb_exp) as u32;
        let mant = a.mant as u128;
        if shift >= 128 {
            // Magnitude far below half of 1: rounds to zero except
            // under directed modes away from zero.
            let away = matches!(rm, Rm::Rup if !a.sign) || matches!(rm, Rm::Rdn if a.sign);
            (away as u128, true)
        } else {
            let kept = mant >> shift;
            let dropped = mant & ((1u128 << shift) - 1);
            let half = 1u128 << (shift - 1);
            let inexact = dropped != 0;
            let increment = match rm {
                Rm::Rne => dropped > half || (dropped == half && kept & 1 != 0),
                Rm::Rmm => dropped >= half,
                Rm::Rtz => false,
                Rm::Rdn => a.sign && inexact,
                Rm::Rup => !a.sign && inexact,
            };
            (kept + increment as u128, inexact)
        }
    };
    // Range check on the rounded result. A negative value that
    // rounds to zero is in range for unsigned targets.
    let out_of_range = if kind.signed() {
        let limit = if a.sign { max_pos + 1 } else { max_pos };
        mag > limit
    } else if a.sign {
        mag > 0
    } else {
        mag > max_pos
    };
    if out_of_range {
        return (saturate(a.sign, kind), FLAG_NV);
    }
    let value = if a.sign {
        (0u128).wrapping_sub(mag) as u64
    } else {
        mag as u64
    };
    let mask = if bits == 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    };
    (value & mask, if inexact { FLAG_NX } else { 0 })
}

fn saturate(sign: bool, kind: IntKind) -> u64 {
    let bits = kind.bits();
    if kind.signed() {
        if sign {
            1u64 << (bits - 1) // minimum, in target width
        } else {
            (1u64 << (bits - 1)) - 1
        }
    } else if sign {
        0
    } else if bits == 64 {
        u64::MAX
    } else {
        (1u64 << bits) - 1
    }
}

/// Convert integer to float. `value` is the raw register value; W/WU
/// sources use only the low 32 bits.
pub fn cvt_from_int(value: u64, kind: IntKind, fmt: Fmt, rm: Rm) -> (u64, u32) {
    let (sign, mag): (bool, u64) = match kind {
        IntKind::W => {
            let v = value as u32 as i32;
            (v < 0, v.unsigned_abs() as u64)
        }
        IntKind::Wu => (false, value as u32 as u64),
        IntKind::L => {
            let v = value as i64;
            (v < 0, v.unsigned_abs())
        }
        IntKind::Lu => (false, value),
    };
    if mag == 0 {
        return (fmt.zero_bits(false), 0);
    }
    pack(
        Exact {
            sign,
            exp: 0,
            mant: mag as u128,
            sticky: false,
        },
        fmt,
        rm,
    )
}

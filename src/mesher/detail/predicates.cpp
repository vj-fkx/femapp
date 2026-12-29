// Feature 022 (design §5.1, NFR-022-02): the adaptive exact orient2d and
// incircle of J. R. Shewchuk, "Adaptive Precision Floating-Point
// Arithmetic and Fast Robust Geometric Predicates" (1997), whose
// predicates.c is in the public domain. Ported to C++: the macros became
// inline functions, the reads past the end of an expansion are guarded,
// and the last stage of incircle evaluates the exact determinant of the
// exact differences with generic expansion products instead of the
// unrolled code of the original.
//
// The expansion arithmetic needs IEEE double with round to nearest even and
// no fused multiply-add: the build compiles this unit with
// -ffp-contract=off (GCC, Clang); the pragmas below say the same where the
// compiler honours them.

#include "detail/predicates.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#if defined(__clang__)
#pragma STDC FP_CONTRACT OFF
#elif defined(_MSC_VER)
#pragma fp_contract(off)
#endif

namespace fem::mesher::detail {

namespace {

static_assert(std::numeric_limits<double>::is_iec559, "the predicates need IEEE double");

// exactinit() for IEEE double: epsilon is half an ulp of 1.
constexpr double kEpsilon = 0x1p-53;
constexpr double kSplitter = 0x1p27 + 1.0;
constexpr double kResultErrBound = (3.0 + 8.0 * kEpsilon) * kEpsilon;
constexpr double kCcwErrBoundA = (3.0 + 16.0 * kEpsilon) * kEpsilon;
constexpr double kCcwErrBoundB = (2.0 + 12.0 * kEpsilon) * kEpsilon;
constexpr double kCcwErrBoundC = (9.0 + 64.0 * kEpsilon) * kEpsilon * kEpsilon;
constexpr double kIccErrBoundA = (10.0 + 96.0 * kEpsilon) * kEpsilon;
constexpr double kIccErrBoundB = (4.0 + 48.0 * kEpsilon) * kEpsilon;
constexpr double kIccErrBoundC = (44.0 + 576.0 * kEpsilon) * kEpsilon * kEpsilon;
constexpr double kO3dErrBoundA = (7.0 + 56.0 * kEpsilon) * kEpsilon;
constexpr double kIspErrBoundA = (16.0 + 224.0 * kEpsilon) * kEpsilon;

// x + y == a + b exactly, |a| >= |b|.
inline void fastTwoSum(double a, double b, double& x, double& y)
{
    x = a + b;
    const double bvirt = x - a;
    y = b - bvirt;
}

inline void twoSum(double a, double b, double& x, double& y)
{
    x = a + b;
    const double bvirt = x - a;
    const double avirt = x - bvirt;
    const double bround = b - bvirt;
    const double around = a - avirt;
    y = around + bround;
}

inline void twoDiffTail(double a, double b, double x, double& y)
{
    const double bvirt = a - x;
    const double avirt = x + bvirt;
    const double bround = bvirt - b;
    const double around = a - avirt;
    y = around + bround;
}

inline void twoDiff(double a, double b, double& x, double& y)
{
    x = a - b;
    twoDiffTail(a, b, x, y);
}

inline void split(double a, double& hi, double& lo)
{
    const double c = kSplitter * a;
    const double abig = c - a;
    hi = c - abig;
    lo = a - hi;
}

inline void twoProductPresplit(double a, double b, double bhi, double blo, double& x, double& y)
{
    x = a * b;
    double ahi = 0.0;
    double alo = 0.0;
    split(a, ahi, alo);
    const double err1 = x - (ahi * bhi);
    const double err2 = err1 - (alo * bhi);
    const double err3 = err2 - (ahi * blo);
    y = (alo * blo) - err3;
}

inline void twoProduct(double a, double b, double& x, double& y)
{
    double bhi = 0.0;
    double blo = 0.0;
    split(b, bhi, blo);
    twoProductPresplit(a, b, bhi, blo, x, y);
}

inline void twoOneDiff(double a1, double a0, double b, double& x2, double& x1, double& x0)
{
    double i = 0.0;
    twoDiff(a0, b, i, x0);
    twoSum(a1, i, x2, x1);
}

inline void twoTwoDiff(double a1, double a0, double b1, double b0, double& x3, double& x2,
                       double& x1, double& x0)
{
    double j = 0.0;
    double zero = 0.0;
    twoOneDiff(a1, a0, b0, j, zero, x0);
    twoOneDiff(j, zero, b1, x3, x2, x1);
}

double estimate(int elen, const double* e)
{
    double q = e[0];
    for (int i = 1; i < elen; ++i) {
        q += e[i];
    }
    return q;
}

// h = e + f, zero components dropped; e and f nonoverlapping, increasing
// magnitude. Returns the length of h (at least 1).
int fastExpansionSumZeroelim(int elen, const double* e, int flen, const double* f, double* h)
{
    const auto at = [](const double* x, int len, int i) { return i < len ? x[i] : 0.0; };
    double enow = e[0];
    double fnow = f[0];
    int eindex = 0;
    int findex = 0;
    double q = 0.0;
    if ((fnow > enow) == (fnow > -enow)) {
        q = enow;
        enow = at(e, elen, ++eindex);
    } else {
        q = fnow;
        fnow = at(f, flen, ++findex);
    }
    int hindex = 0;
    double qnew = 0.0;
    double hh = 0.0;
    if (eindex < elen && findex < flen) {
        if ((fnow > enow) == (fnow > -enow)) {
            fastTwoSum(enow, q, qnew, hh);
            enow = at(e, elen, ++eindex);
        } else {
            fastTwoSum(fnow, q, qnew, hh);
            fnow = at(f, flen, ++findex);
        }
        q = qnew;
        if (hh != 0.0) {
            h[hindex++] = hh;
        }
        while (eindex < elen && findex < flen) {
            if ((fnow > enow) == (fnow > -enow)) {
                twoSum(q, enow, qnew, hh);
                enow = at(e, elen, ++eindex);
            } else {
                twoSum(q, fnow, qnew, hh);
                fnow = at(f, flen, ++findex);
            }
            q = qnew;
            if (hh != 0.0) {
                h[hindex++] = hh;
            }
        }
    }
    while (eindex < elen) {
        twoSum(q, enow, qnew, hh);
        enow = at(e, elen, ++eindex);
        q = qnew;
        if (hh != 0.0) {
            h[hindex++] = hh;
        }
    }
    while (findex < flen) {
        twoSum(q, fnow, qnew, hh);
        fnow = at(f, flen, ++findex);
        q = qnew;
        if (hh != 0.0) {
            h[hindex++] = hh;
        }
    }
    if (q != 0.0 || hindex == 0) {
        h[hindex++] = q;
    }
    return hindex;
}

// h = b * e, zero components dropped. Returns the length of h.
int scaleExpansionZeroelim(int elen, const double* e, double b, double* h)
{
    double bhi = 0.0;
    double blo = 0.0;
    split(b, bhi, blo);
    double q = 0.0;
    double hh = 0.0;
    twoProductPresplit(e[0], b, bhi, blo, q, hh);
    int hindex = 0;
    if (hh != 0.0) {
        h[hindex++] = hh;
    }
    for (int i = 1; i < elen; ++i) {
        double product1 = 0.0;
        double product0 = 0.0;
        twoProductPresplit(e[i], b, bhi, blo, product1, product0);
        double sum = 0.0;
        twoSum(q, product0, sum, hh);
        if (hh != 0.0) {
            h[hindex++] = hh;
        }
        fastTwoSum(product1, sum, q, hh);
        if (hh != 0.0) {
            h[hindex++] = hh;
        }
    }
    if (q != 0.0 || hindex == 0) {
        h[hindex++] = q;
    }
    return hindex;
}

double orient2dAdapt(const Vec2& pa, const Vec2& pb, const Vec2& pc, double detsum)
{
    const double acx = pa.x() - pc.x();
    const double bcx = pb.x() - pc.x();
    const double acy = pa.y() - pc.y();
    const double bcy = pb.y() - pc.y();

    double detleft = 0.0;
    double detlefttail = 0.0;
    double detright = 0.0;
    double detrighttail = 0.0;
    twoProduct(acx, bcy, detleft, detlefttail);
    twoProduct(acy, bcx, detright, detrighttail);
    std::array<double, 4> b{};
    twoTwoDiff(detleft, detlefttail, detright, detrighttail, b[3], b[2], b[1], b[0]);

    double det = estimate(4, b.data());
    double errbound = kCcwErrBoundB * detsum;
    if (det >= errbound || -det >= errbound) {
        return det;
    }

    double acxtail = 0.0;
    double bcxtail = 0.0;
    double acytail = 0.0;
    double bcytail = 0.0;
    twoDiffTail(pa.x(), pc.x(), acx, acxtail);
    twoDiffTail(pb.x(), pc.x(), bcx, bcxtail);
    twoDiffTail(pa.y(), pc.y(), acy, acytail);
    twoDiffTail(pb.y(), pc.y(), bcy, bcytail);
    if (acxtail == 0.0 && acytail == 0.0 && bcxtail == 0.0 && bcytail == 0.0) {
        return det;
    }

    errbound = kCcwErrBoundC * detsum + kResultErrBound * std::abs(det);
    det += (acx * bcytail + bcy * acxtail) - (acy * bcxtail + bcx * acytail);
    if (det >= errbound || -det >= errbound) {
        return det;
    }

    std::array<double, 4> u{};
    std::array<double, 8> c1{};
    std::array<double, 12> c2{};
    std::array<double, 16> d{};
    double s1 = 0.0;
    double s0 = 0.0;
    double t1 = 0.0;
    double t0 = 0.0;

    twoProduct(acxtail, bcy, s1, s0);
    twoProduct(acytail, bcx, t1, t0);
    twoTwoDiff(s1, s0, t1, t0, u[3], u[2], u[1], u[0]);
    const int c1length = fastExpansionSumZeroelim(4, b.data(), 4, u.data(), c1.data());

    twoProduct(acx, bcytail, s1, s0);
    twoProduct(acy, bcxtail, t1, t0);
    twoTwoDiff(s1, s0, t1, t0, u[3], u[2], u[1], u[0]);
    const int c2length = fastExpansionSumZeroelim(c1length, c1.data(), 4, u.data(), c2.data());

    twoProduct(acxtail, bcytail, s1, s0);
    twoProduct(acytail, bcxtail, t1, t0);
    twoTwoDiff(s1, s0, t1, t0, u[3], u[2], u[1], u[0]);
    const int dlength = fastExpansionSumZeroelim(c2length, c2.data(), 4, u.data(), d.data());

    return d[static_cast<std::size_t>(dlength - 1)];
}

// Fixed-size expansions for the last stage of incircle (no allocation:
// the predicates are noexcept).
template <std::size_t N>
struct Expansion
{
    std::array<double, N> v{};
    int n = 0;
};

template <std::size_t A, std::size_t B>
Expansion<A + B> sumOf(const Expansion<A>& e, const Expansion<B>& f)
{
    Expansion<A + B> h;
    h.n = fastExpansionSumZeroelim(e.n, e.v.data(), f.n, f.v.data(), h.v.data());
    return h;
}

template <std::size_t A>
Expansion<A> negated(Expansion<A> e)
{
    for (int i = 0; i < e.n; ++i) {
        e.v[static_cast<std::size_t>(i)] = -e.v[static_cast<std::size_t>(i)];
    }
    return e;
}

template <std::size_t A, std::size_t B>
Expansion<2 * A * B> productOf(const Expansion<A>& e, const Expansion<B>& f)
{
    Expansion<2 * A * B> sum;
    sum.n = 1; // 0.0
    Expansion<2 * A * B> next;
    std::array<double, 2 * A> part{};
    for (int i = 0; i < f.n; ++i) {
        const int partLength =
            scaleExpansionZeroelim(e.n, e.v.data(), f.v[static_cast<std::size_t>(i)], part.data());
        next.n =
            fastExpansionSumZeroelim(sum.n, sum.v.data(), partLength, part.data(), next.v.data());
        std::swap(sum, next);
    }
    return sum;
}

// a - b exactly, as an expansion.
Expansion<2> differenceOf(double a, double b)
{
    Expansion<2> d;
    double x = 0.0;
    double y = 0.0;
    twoDiff(a, b, x, y);
    if (y != 0.0) {
        d.v = {y, x};
        d.n = 2;
    } else {
        d.v = {x, 0.0};
        d.n = 1;
    }
    return d;
}

double incircleExact(const Vec2& pa, const Vec2& pb, const Vec2& pc, const Vec2& pd)
{
    const Expansion<2> adx = differenceOf(pa.x(), pd.x());
    const Expansion<2> ady = differenceOf(pa.y(), pd.y());
    const Expansion<2> bdx = differenceOf(pb.x(), pd.x());
    const Expansion<2> bdy = differenceOf(pb.y(), pd.y());
    const Expansion<2> cdx = differenceOf(pc.x(), pd.x());
    const Expansion<2> cdy = differenceOf(pc.y(), pd.y());
    const Expansion<16> bc = sumOf(productOf(bdx, cdy), negated(productOf(cdx, bdy)));
    const Expansion<16> ca = sumOf(productOf(cdx, ady), negated(productOf(adx, cdy)));
    const Expansion<16> ab = sumOf(productOf(adx, bdy), negated(productOf(bdx, ady)));
    const Expansion<16> alift = sumOf(productOf(adx, adx), productOf(ady, ady));
    const Expansion<16> blift = sumOf(productOf(bdx, bdx), productOf(bdy, bdy));
    const Expansion<16> clift = sumOf(productOf(cdx, cdx), productOf(cdy, cdy));
    const auto det = sumOf(sumOf(productOf(alift, bc), productOf(blift, ca)), productOf(clift, ab));
    return det.v[static_cast<std::size_t>(det.n - 1)];
}

// lift * (x * y1 - y * x1) terms of incircle on the rounded differences:
// h = scale(scale(cross, x), x) + scale(scale(cross, y), y).
int liftedTerm(const std::array<double, 4>& cross, double x, double y, double* h)
{
    std::array<double, 8> xc{};
    std::array<double, 16> xxc{};
    std::array<double, 8> yc{};
    std::array<double, 16> yyc{};
    const int xlen = scaleExpansionZeroelim(4, cross.data(), x, xc.data());
    const int xxlen = scaleExpansionZeroelim(xlen, xc.data(), x, xxc.data());
    const int ylen = scaleExpansionZeroelim(4, cross.data(), y, yc.data());
    const int yylen = scaleExpansionZeroelim(ylen, yc.data(), y, yyc.data());
    return fastExpansionSumZeroelim(xxlen, xxc.data(), yylen, yyc.data(), h);
}

std::array<double, 4> crossOf(double x1, double y1, double x2, double y2)
{
    // x1 * y2 - x2 * y1, exactly.
    double p1 = 0.0;
    double p0 = 0.0;
    double q1 = 0.0;
    double q0 = 0.0;
    twoProduct(x1, y2, p1, p0);
    twoProduct(x2, y1, q1, q0);
    std::array<double, 4> r{};
    twoTwoDiff(p1, p0, q1, q0, r[3], r[2], r[1], r[0]);
    return r;
}

double incircleAdapt(const Vec2& pa, const Vec2& pb, const Vec2& pc, const Vec2& pd,
                     double permanent)
{
    const double adx = pa.x() - pd.x();
    const double bdx = pb.x() - pd.x();
    const double cdx = pc.x() - pd.x();
    const double ady = pa.y() - pd.y();
    const double bdy = pb.y() - pd.y();
    const double cdy = pc.y() - pd.y();

    const std::array<double, 4> bc = crossOf(bdx, bdy, cdx, cdy);
    const std::array<double, 4> ca = crossOf(cdx, cdy, adx, ady);
    const std::array<double, 4> ab = crossOf(adx, ady, bdx, bdy);
    std::array<double, 32> adet{};
    std::array<double, 32> bdet{};
    std::array<double, 32> cdet{};
    const int alen = liftedTerm(bc, adx, ady, adet.data());
    const int blen = liftedTerm(ca, bdx, bdy, bdet.data());
    const int clen = liftedTerm(ab, cdx, cdy, cdet.data());
    std::array<double, 64> abdet{};
    std::array<double, 96> fin{};
    const int ablen = fastExpansionSumZeroelim(alen, adet.data(), blen, bdet.data(), abdet.data());
    const int finlength =
        fastExpansionSumZeroelim(ablen, abdet.data(), clen, cdet.data(), fin.data());

    double det = estimate(finlength, fin.data());
    double errbound = kIccErrBoundB * permanent;
    if (det >= errbound || -det >= errbound) {
        return det;
    }

    double adxtail = 0.0;
    double adytail = 0.0;
    double bdxtail = 0.0;
    double bdytail = 0.0;
    double cdxtail = 0.0;
    double cdytail = 0.0;
    twoDiffTail(pa.x(), pd.x(), adx, adxtail);
    twoDiffTail(pa.y(), pd.y(), ady, adytail);
    twoDiffTail(pb.x(), pd.x(), bdx, bdxtail);
    twoDiffTail(pb.y(), pd.y(), bdy, bdytail);
    twoDiffTail(pc.x(), pd.x(), cdx, cdxtail);
    twoDiffTail(pc.y(), pd.y(), cdy, cdytail);
    if (adxtail == 0.0 && bdxtail == 0.0 && cdxtail == 0.0 && adytail == 0.0 && bdytail == 0.0 &&
        cdytail == 0.0) {
        return det;
    }

    errbound = kIccErrBoundC * permanent + kResultErrBound * std::abs(det);
    det += ((adx * adx + ady * ady) *
                ((bdx * cdytail + cdy * bdxtail) - (bdy * cdxtail + cdx * bdytail)) +
            2.0 * (adx * adxtail + ady * adytail) * (bdx * cdy - bdy * cdx)) +
           ((bdx * bdx + bdy * bdy) *
                ((cdx * adytail + ady * cdxtail) - (cdy * adxtail + adx * cdytail)) +
            2.0 * (bdx * bdxtail + bdy * bdytail) * (cdx * ady - cdy * adx)) +
           ((cdx * cdx + cdy * cdy) *
                ((adx * bdytail + bdy * adxtail) - (ady * bdxtail + bdx * adytail)) +
            2.0 * (cdx * cdxtail + cdy * cdytail) * (adx * bdy - ady * bdx));
    if (det >= errbound || -det >= errbound) {
        return det;
    }
    return incircleExact(pa, pb, pc, pd);
}

// Feature 037: the exact stages of the 3D predicates, the determinants of the
// exact differences. The expansions grow with the bits of the input only, so
// that points on a grid stay short; their longest (insphere) are too long for
// the stack.
using Terms = std::vector<double>;

Terms sumOf(const Terms& e, const Terms& f)
{
    Terms h(e.size() + f.size());
    h.resize(static_cast<std::size_t>(fastExpansionSumZeroelim(
        static_cast<int>(e.size()), e.data(), static_cast<int>(f.size()), f.data(), h.data())));
    return h;
}

Terms productOf(const Terms& e, const Terms& f)
{
    const Terms& shorter = e.size() < f.size() ? e : f;
    const Terms& longer = e.size() < f.size() ? f : e;
    Terms sum{0.0};
    Terms part;
    for (const double x : shorter) {
        part.resize(2 * longer.size());
        part.resize(static_cast<std::size_t>(scaleExpansionZeroelim(
            static_cast<int>(longer.size()), longer.data(), x, part.data())));
        sum = sumOf(sum, part);
    }
    return sum;
}

Terms negated(Terms e)
{
    for (double& x : e) {
        x = -x;
    }
    return e;
}

Terms differenceTerms(double a, double b)
{
    double x = 0.0;
    double y = 0.0;
    twoDiff(a, b, x, y);
    return y != 0.0 ? Terms{y, x} : Terms{x};
}

struct ExactVector
{
    Terms x;
    Terms y;
    Terms z;
};

ExactVector differenceTerms(const Vec3& a, const Vec3& b)
{
    return {.x = differenceTerms(a.x(), b.x()),
            .y = differenceTerms(a.y(), b.y()),
            .z = differenceTerms(a.z(), b.z())};
}

// a.x * b.y - b.x * a.y
Terms minorOf(const ExactVector& a, const ExactVector& b)
{
    return sumOf(productOf(a.x, b.y), negated(productOf(b.x, a.y)));
}

// det [a; b; c]
Terms determinantOf(const ExactVector& a, const ExactVector& b, const ExactVector& c)
{
    return sumOf(sumOf(productOf(a.z, minorOf(b, c)), productOf(b.z, minorOf(c, a))),
                 productOf(c.z, minorOf(a, b)));
}

Terms liftOf(const ExactVector& a)
{
    return sumOf(sumOf(productOf(a.x, a.x), productOf(a.y, a.y)), productOf(a.z, a.z));
}

double orient3dExact(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    return determinantOf(differenceTerms(a, d), differenceTerms(b, d), differenceTerms(c, d))
        .back();
}

double insphereExact(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& e)
{
    const ExactVector ae = differenceTerms(a, e);
    const ExactVector be = differenceTerms(b, e);
    const ExactVector ce = differenceTerms(c, e);
    const ExactVector de = differenceTerms(d, e);
    const Terms abc = productOf(liftOf(de), determinantOf(ae, be, ce));
    const Terms bcd = productOf(liftOf(ae), determinantOf(be, ce, de));
    const Terms acd = productOf(liftOf(be), determinantOf(ae, ce, de));
    const Terms abd = productOf(liftOf(ce), determinantOf(ae, be, de));
    return sumOf(sumOf(abc, negated(abd)), sumOf(acd, negated(bcd))).back();
}

} // namespace

double orient3d(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) noexcept
{
    const double adx = a.x() - d.x();
    const double bdx = b.x() - d.x();
    const double cdx = c.x() - d.x();
    const double ady = a.y() - d.y();
    const double bdy = b.y() - d.y();
    const double cdy = c.y() - d.y();
    const double adz = a.z() - d.z();
    const double bdz = b.z() - d.z();
    const double cdz = c.z() - d.z();

    const double bdxcdy = bdx * cdy;
    const double cdxbdy = cdx * bdy;
    const double cdxady = cdx * ady;
    const double adxcdy = adx * cdy;
    const double adxbdy = adx * bdy;
    const double bdxady = bdx * ady;
    const double det = adz * (bdxcdy - cdxbdy) + bdz * (cdxady - adxcdy) + cdz * (adxbdy - bdxady);
    const double permanent = (std::abs(bdxcdy) + std::abs(cdxbdy)) * std::abs(adz) +
                             (std::abs(cdxady) + std::abs(adxcdy)) * std::abs(bdz) +
                             (std::abs(adxbdy) + std::abs(bdxady)) * std::abs(cdz);
    const double errbound = kO3dErrBoundA * permanent;
    // det [a - d; b - d; c - d] is minus the volume of the header.
    if (det > errbound || -det > errbound) {
        return -det;
    }
    return -orient3dExact(a, b, c, d);
}

// NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
double insphere(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& e) noexcept
{
    const double aex = a.x() - e.x();
    const double bex = b.x() - e.x();
    const double cex = c.x() - e.x();
    const double dex = d.x() - e.x();
    const double aey = a.y() - e.y();
    const double bey = b.y() - e.y();
    const double cey = c.y() - e.y();
    const double dey = d.y() - e.y();
    const double aez = a.z() - e.z();
    const double bez = b.z() - e.z();
    const double cez = c.z() - e.z();
    const double dez = d.z() - e.z();

    const double aexbey = aex * bey;
    const double bexaey = bex * aey;
    const double ab = aexbey - bexaey;
    const double bexcey = bex * cey;
    const double cexbey = cex * bey;
    const double bc = bexcey - cexbey;
    const double cexdey = cex * dey;
    const double dexcey = dex * cey;
    const double cd = cexdey - dexcey;
    const double dexaey = dex * aey;
    const double aexdey = aex * dey;
    const double da = dexaey - aexdey;
    const double aexcey = aex * cey;
    const double cexaey = cex * aey;
    const double ac = aexcey - cexaey;
    const double bexdey = bex * dey;
    const double dexbey = dex * bey;
    const double bd = bexdey - dexbey;

    const double abc = aez * bc - bez * ac + cez * ab;
    const double bcd = bez * cd - cez * bd + dez * bc;
    const double cda = cez * da + dez * ac + aez * cd;
    const double dab = dez * ab + aez * bd + bez * da;

    const double alift = aex * aex + aey * aey + aez * aez;
    const double blift = bex * bex + bey * bey + bez * bez;
    const double clift = cex * cex + cey * cey + cez * cez;
    const double dlift = dex * dex + dey * dey + dez * dez;
    const double det = (dlift * abc - clift * dab) + (blift * cda - alift * bcd);

    const double az = std::abs(aez);
    const double bz = std::abs(bez);
    const double cz = std::abs(cez);
    const double dz = std::abs(dez);
    const double pab = std::abs(aexbey) + std::abs(bexaey);
    const double pbc = std::abs(bexcey) + std::abs(cexbey);
    const double pcd = std::abs(cexdey) + std::abs(dexcey);
    const double pda = std::abs(dexaey) + std::abs(aexdey);
    const double pac = std::abs(aexcey) + std::abs(cexaey);
    const double pbd = std::abs(bexdey) + std::abs(dexbey);
    const double permanent =
        (pcd * bz + pbd * cz + pbc * dz) * alift + (pda * cz + pac * dz + pcd * az) * blift +
        (pab * dz + pbd * az + pda * bz) * clift + (pbc * az + pac * bz + pab * cz) * dlift;
    const double errbound = kIspErrBoundA * permanent;
    // Negated, as orient3d: for a, b, c, d the other way round.
    if (det > errbound || -det > errbound) {
        return -det;
    }
    return -insphereExact(a, b, c, d, e);
}

double orient2d(const Vec2& a, const Vec2& b, const Vec2& c) noexcept
{
    const double detleft = (a.x() - c.x()) * (b.y() - c.y());
    const double detright = (a.y() - c.y()) * (b.x() - c.x());
    const double det = detleft - detright;
    double detsum = 0.0;
    if (detleft > 0.0) {
        if (detright <= 0.0) {
            return det;
        }
        detsum = detleft + detright;
    } else if (detleft < 0.0) {
        if (detright >= 0.0) {
            return det;
        }
        detsum = -detleft - detright;
    } else {
        return det;
    }
    const double errbound = kCcwErrBoundA * detsum;
    if (det >= errbound || -det >= errbound) {
        return det;
    }
    return orient2dAdapt(a, b, c, detsum);
}

double incircle(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d) noexcept
{
    const double adx = a.x() - d.x();
    const double bdx = b.x() - d.x();
    const double cdx = c.x() - d.x();
    const double ady = a.y() - d.y();
    const double bdy = b.y() - d.y();
    const double cdy = c.y() - d.y();

    const double bdxcdy = bdx * cdy;
    const double cdxbdy = cdx * bdy;
    const double alift = adx * adx + ady * ady;
    const double cdxady = cdx * ady;
    const double adxcdy = adx * cdy;
    const double blift = bdx * bdx + bdy * bdy;
    const double adxbdy = adx * bdy;
    const double bdxady = bdx * ady;
    const double clift = cdx * cdx + cdy * cdy;

    const double det =
        alift * (bdxcdy - cdxbdy) + blift * (cdxady - adxcdy) + clift * (adxbdy - bdxady);
    const double permanent = (std::abs(bdxcdy) + std::abs(cdxbdy)) * alift +
                             (std::abs(cdxady) + std::abs(adxcdy)) * blift +
                             (std::abs(adxbdy) + std::abs(bdxady)) * clift;
    const double errbound = kIccErrBoundA * permanent;
    if (det > errbound || -det > errbound) {
        return det;
    }
    return incircleAdapt(a, b, c, d, permanent);
}

} // namespace fem::mesher::detail

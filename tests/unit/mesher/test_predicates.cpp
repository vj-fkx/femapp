// Feature 022, T02 (design §5.1, NFR-022-02): the exact orient2d and
// incircle against an exact big-integer evaluation of the same
// determinants (every double is an integer times a power of two).

#include "detail/predicates.hpp"

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <random>
#include <vector>

namespace {

using fem::mesher::detail::incircle;
using fem::mesher::detail::orient2d;
using fem::mesher::detail::Vec2;

// A signed integer of any size, base 2^32, little-endian magnitude.
struct Big
{
    int sign = 0; // -1, 0, 1
    std::vector<std::uint32_t> mag;
};

void trim(Big& a)
{
    while (!a.mag.empty() && a.mag.back() == 0) {
        a.mag.pop_back();
    }
    if (a.mag.empty()) {
        a.sign = 0;
    }
}

int compareMagnitude(const std::vector<std::uint32_t>& a, const std::vector<std::uint32_t>& b)
{
    if (a.size() != b.size()) {
        return a.size() < b.size() ? -1 : 1;
    }
    for (std::size_t i = a.size(); i-- > 0;) {
        if (a[i] != b[i]) {
            return a[i] < b[i] ? -1 : 1;
        }
    }
    return 0;
}

std::vector<std::uint32_t> addMagnitude(const std::vector<std::uint32_t>& a,
                                        const std::vector<std::uint32_t>& b)
{
    std::vector<std::uint32_t> r(std::max(a.size(), b.size()) + 1, 0);
    std::uint64_t carry = 0;
    for (std::size_t i = 0; i < r.size(); ++i) {
        const std::uint64_t s = carry + (i < a.size() ? a[i] : 0U) + (i < b.size() ? b[i] : 0U);
        r[i] = static_cast<std::uint32_t>(s);
        carry = s >> 32U;
    }
    return r;
}

// |a| - |b|, |a| >= |b|.
std::vector<std::uint32_t> subtractMagnitude(const std::vector<std::uint32_t>& a,
                                             const std::vector<std::uint32_t>& b)
{
    std::vector<std::uint32_t> r(a.size(), 0);
    std::int64_t borrow = 0;
    for (std::size_t i = 0; i < a.size(); ++i) {
        std::int64_t d = static_cast<std::int64_t>(a[i]) - borrow -
                         static_cast<std::int64_t>(i < b.size() ? b[i] : 0U);
        borrow = 0;
        if (d < 0) {
            d += std::int64_t{1} << 32U;
            borrow = 1;
        }
        r[i] = static_cast<std::uint32_t>(d);
    }
    return r;
}

Big operator+(const Big& a, const Big& b)
{
    if (a.sign == 0) {
        return b;
    }
    if (b.sign == 0) {
        return a;
    }
    Big r;
    if (a.sign == b.sign) {
        r.sign = a.sign;
        r.mag = addMagnitude(a.mag, b.mag);
    } else {
        const int c = compareMagnitude(a.mag, b.mag);
        if (c == 0) {
            return {};
        }
        r.sign = c > 0 ? a.sign : b.sign;
        r.mag = c > 0 ? subtractMagnitude(a.mag, b.mag) : subtractMagnitude(b.mag, a.mag);
    }
    trim(r);
    return r;
}

Big operator-(const Big& a)
{
    Big r = a;
    r.sign = -r.sign;
    return r;
}

Big operator-(const Big& a, const Big& b)
{
    return a + (-b);
}

Big operator*(const Big& a, const Big& b)
{
    if (a.sign == 0 || b.sign == 0) {
        return {};
    }
    Big r;
    r.sign = a.sign * b.sign;
    r.mag.assign(a.mag.size() + b.mag.size(), 0);
    for (std::size_t i = 0; i < a.mag.size(); ++i) {
        std::uint64_t carry = 0;
        for (std::size_t j = 0; j < b.mag.size(); ++j) {
            const std::uint64_t t =
                static_cast<std::uint64_t>(a.mag[i]) * b.mag[j] + r.mag[i + j] + carry;
            r.mag[i + j] = static_cast<std::uint32_t>(t);
            carry = t >> 32U;
        }
        std::size_t k = i + b.mag.size();
        while (carry != 0) {
            const std::uint64_t t = static_cast<std::uint64_t>(r.mag[k]) + carry;
            r.mag[k] = static_cast<std::uint32_t>(t);
            carry = t >> 32U;
            ++k;
        }
    }
    trim(r);
    return r;
}

// The exponent e of x = M * 2^e with M a 53-bit integer.
int exponentOf(double x)
{
    int e = 0;
    static_cast<void>(std::frexp(x, &e));
    return e - 53;
}

// x / 2^emin as an integer (exact: emin <= exponentOf(x)).
Big integerOf(double x, int emin)
{
    if (x == 0.0) {
        return {};
    }
    int e = 0;
    const double m = std::frexp(std::abs(x), &e);
    auto mantissa = static_cast<std::uint64_t>(std::ldexp(m, 53));
    const int shift = e - 53 - emin;
    Big r;
    r.sign = x < 0.0 ? -1 : 1;
    const auto words = static_cast<std::size_t>(shift / 32);
    const auto bits = static_cast<unsigned>(shift % 32);
    r.mag.assign(words, 0);
    // The mantissa shifted by `bits`, in up to three words.
    const std::uint64_t low = mantissa << bits;
    const std::uint64_t high = bits == 0 ? 0 : mantissa >> (64U - bits);
    r.mag.push_back(static_cast<std::uint32_t>(low));
    r.mag.push_back(static_cast<std::uint32_t>(low >> 32U));
    r.mag.push_back(static_cast<std::uint32_t>(high));
    trim(r);
    return r;
}

// The coordinates of `points` as integers with one common scale.
std::vector<Big> integersOf(std::initializer_list<Vec2> points)
{
    int emin = std::numeric_limits<int>::max();
    for (const Vec2& p : points) {
        for (const double c : {p.x(), p.y()}) {
            if (c != 0.0) {
                emin = std::min(emin, exponentOf(c));
            }
        }
    }
    std::vector<Big> out;
    for (const Vec2& p : points) {
        out.push_back(integerOf(p.x(), emin));
        out.push_back(integerOf(p.y(), emin));
    }
    return out;
}

int exactOrient(const Vec2& a, const Vec2& b, const Vec2& c)
{
    const std::vector<Big> v = integersOf({a, b, c});
    const Big det = (v[0] - v[4]) * (v[3] - v[5]) - (v[1] - v[5]) * (v[2] - v[4]);
    return det.sign;
}

int exactIncircle(const Vec2& a, const Vec2& b, const Vec2& c, const Vec2& d)
{
    const std::vector<Big> v = integersOf({a, b, c, d});
    const Big adx = v[0] - v[6];
    const Big ady = v[1] - v[7];
    const Big bdx = v[2] - v[6];
    const Big bdy = v[3] - v[7];
    const Big cdx = v[4] - v[6];
    const Big cdy = v[5] - v[7];
    const Big det = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy) +
                    (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy) +
                    (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
    return det.sign;
}

int signOf(double x)
{
    return (x > 0.0) - (x < 0.0);
}

} // namespace

TEST_CASE("the exact big integers of the reference are right", "[mesher][predicates]")
{
    const auto small = [](std::uint32_t n) { return Big{.sign = 1, .mag = {n}}; };
    // 0.75 and 3 with one scale: the second is 4 times the first.
    const std::vector<Big> v = integersOf({Vec2(0.75, 3.0)});
    CHECK((v[1] - v[0] * small(4)).sign == 0);
    // (a + b)^2 = a^2 + 2ab + b^2 with a = 2^40 + 1 and b = -1, one scale.
    const std::vector<Big> w = integersOf({Vec2(std::ldexp(1.0, 40) + 1.0, -1.0)});
    const Big& a = w[0];
    const Big& b = w[1];
    CHECK(b.sign == -1);
    CHECK(((a + b) * (a + b) - (a * a + small(2) * a * b + b * b)).sign == 0);
    CHECK((a * b).sign == -1);
}

TEST_CASE("orient2d gives the side of easy points", "[mesher][predicates]")
{
    // NFR-022-02.
    const Vec2 o(0, 0);
    const Vec2 x(1, 0);
    const Vec2 y(0, 1);
    CHECK(orient2d(o, x, y) > 0.0);
    CHECK(orient2d(o, y, x) < 0.0);
    CHECK(orient2d(o, x, Vec2(3, 0)) == 0.0);
    // Points on y = x are exactly collinear whatever their rounding.
    CHECK(orient2d(Vec2(0.1, 0.1), Vec2(0.2, 0.2), Vec2(0.3, 0.3)) == 0.0);
    CHECK(orient2d(Vec2(1e-300, 1e-300), Vec2(1e300, 1e300), Vec2(7.3, 7.3)) == 0.0);
}

TEST_CASE("orient2d is exact on the classroom example", "[mesher][predicates]")
{
    // NFR-022-02: p = (0.5 + i u, 0.5 + j u), q = (12, 12), r = (24, 24) with u
    // the ulp of 0.5 (Kettner et al.); the naive formula gets some wrong.
    const double u = std::ldexp(1.0, -53);
    const Vec2 q(12, 12);
    const Vec2 r(24, 24);
    int naiveWrong = 0;
    int wrong = 0;
    for (int i = 0; i < 128; ++i) {
        for (int j = 0; j < 128; ++j) {
            const Vec2 p(0.5 + i * u, 0.5 + j * u);
            const int exact = exactOrient(p, q, r);
            if (signOf(orient2d(p, q, r)) != exact) {
                ++wrong;
            }
            const double naive =
                (p.x() - r.x()) * (q.y() - r.y()) - (p.y() - r.y()) * (q.x() - r.x());
            if (signOf(naive) != exact) {
                ++naiveWrong;
            }
        }
    }
    CHECK(wrong == 0);
    CHECK(naiveWrong > 0);
}

TEST_CASE("orient2d is exact near a line", "[mesher][predicates]")
{
    // NFR-022-02: c on the segment a b, rounded, then moved by a few ulps;
    // also far from the origin, where the differences lose bits.
    std::mt19937_64 random(20221218);
    std::uniform_real_distribution<double> coordinate(-1.0, 1.0);
    std::uniform_real_distribution<double> fraction(0.0, 1.0);
    std::uniform_int_distribution<int> steps(-3, 3);
    int wrong = 0;
    int zeros = 0;
    for (int k = 0; k < 4000; ++k) {
        const double offset = k % 2 == 0 ? 0.0 : 1e6;
        const Vec2 a(offset + coordinate(random), offset + coordinate(random));
        const Vec2 b(offset + coordinate(random), offset + coordinate(random));
        const double t = fraction(random);
        Vec2 c = a + t * (b - a);
        const int n = steps(random);
        for (int s = 0; s < std::abs(n); ++s) {
            c.x() = std::nextafter(c.x(), n > 0 ? 1e300 : -1e300);
        }
        const int exact = exactOrient(a, b, c);
        zeros += exact == 0 ? 1 : 0;
        if (signOf(orient2d(a, b, c)) != exact || signOf(orient2d(b, c, a)) != exact ||
            signOf(orient2d(b, a, c)) != -exact) {
            ++wrong;
        }
    }
    CHECK(wrong == 0);
    INFO(zeros);
}

TEST_CASE("incircle gives the side of easy points", "[mesher][predicates]")
{
    // NFR-022-02: the unit circle through a, b, c (counterclockwise).
    const Vec2 a(1, 0);
    const Vec2 b(0, 1);
    const Vec2 c(-1, 0);
    CHECK(incircle(a, b, c, Vec2(0, 0)) > 0.0);
    CHECK(incircle(a, b, c, Vec2(2, 0)) < 0.0);
    CHECK(incircle(a, b, c, Vec2(0, -1)) == 0.0);
    // Clockwise turns the sign.
    CHECK(incircle(c, b, a, Vec2(0, 0)) < 0.0);
}

TEST_CASE("incircle is zero on cocircular points", "[mesher][predicates]")
{
    // NFR-022-02: integer points on the circle of radius 5 (and 25), also
    // scaled by a power of two and moved far away, stay exactly cocircular.
    const std::vector<Vec2> circle{{5, 0}, {0, 5}, {-5, 0}, {3, 4}, {-4, 3}, {4, -3}, {-3, -4}};
    for (const double scale : {1.0, std::ldexp(1.0, -30), std::ldexp(1.0, 20)}) {
        for (const double shift : {0.0, 1e6, -3.0 * std::ldexp(1.0, 40)}) {
            const auto at = [&](std::size_t i) {
                return Vec2(circle[i].x() * scale + shift, circle[i].y() * scale + shift);
            };
            for (std::size_t d = 1; d < circle.size(); ++d) {
                INFO(scale << " " << shift << " " << d);
                CHECK(exactIncircle(at(0), at(1), at(2), at(d)) == 0);
                CHECK(incircle(at(0), at(1), at(2), at(d)) == 0.0);
            }
        }
    }
    const Vec2 a(25, 0);
    const Vec2 b(7, 24);
    const Vec2 c(-20, 15);
    CHECK(incircle(a, b, c, Vec2(-24, -7)) == 0.0);
    CHECK(incircle(a, b, c, Vec2(15, -20)) == 0.0);
}

TEST_CASE("incircle is exact near a circle", "[mesher][predicates]")
{
    // NFR-022-02: a, b, c on a circle (rounded), d on it (rounded) moved by a
    // few ulps; centers near and far from the origin.
    std::mt19937_64 random(1729);
    std::uniform_real_distribution<double> angle(0.0, 6.283185307179586);
    std::uniform_real_distribution<double> unit(-1.0, 1.0);
    std::uniform_int_distribution<int> steps(-3, 3);
    int wrong = 0;
    int naiveWrong = 0;
    for (int k = 0; k < 3000; ++k) {
        const double far = k % 3 == 0 ? 0.0 : (k % 3 == 1 ? 1e4 : 1e8);
        const Vec2 center(far + unit(random), far + unit(random));
        const double radius = 0.5 + std::abs(unit(random));
        const auto on = [&](double t) {
            return Vec2(center.x() + radius * std::cos(t), center.y() + radius * std::sin(t));
        };
        double t1 = angle(random);
        double t2 = angle(random);
        double t3 = angle(random);
        // Counterclockwise order.
        std::vector<double> ts{t1, t2, t3};
        std::ranges::sort(ts);
        t1 = ts[0];
        t2 = ts[1];
        t3 = ts[2];
        const Vec2 a = on(t1);
        const Vec2 b = on(t2);
        const Vec2 c = on(t3);
        Vec2 d = on(angle(random));
        const int n = steps(random);
        for (int s = 0; s < std::abs(n); ++s) {
            d.y() = std::nextafter(d.y(), n > 0 ? 1e300 : -1e300);
        }
        const int exact = exactIncircle(a, b, c, d);
        const double adx = a.x() - d.x();
        const double ady = a.y() - d.y();
        const double bdx = b.x() - d.x();
        const double bdy = b.y() - d.y();
        const double cdx = c.x() - d.x();
        const double cdy = c.y() - d.y();
        const double naive = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy) +
                             (bdx * bdx + bdy * bdy) * (cdx * ady - adx * cdy) +
                             (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
        naiveWrong += signOf(naive) != exact ? 1 : 0;
        if (signOf(incircle(a, b, c, d)) != exact || signOf(incircle(b, c, a, d)) != exact ||
            signOf(incircle(b, a, c, d)) != -exact) {
            ++wrong;
        }
    }
    CHECK(wrong == 0);
    // The cases reach the adaptive stages: the plain formula fails some.
    CHECK(naiveWrong > 0);
}

TEST_CASE("the predicates agree with the exact signs on random points", "[mesher][predicates]")
{
    // NFR-022-02: general points, mostly the fast path.
    std::mt19937_64 random(42);
    std::uniform_real_distribution<double> coordinate(-1e3, 1e3);
    int wrong = 0;
    for (int k = 0; k < 2000; ++k) {
        const Vec2 a(coordinate(random), coordinate(random));
        const Vec2 b(coordinate(random), coordinate(random));
        const Vec2 c(coordinate(random), coordinate(random));
        const Vec2 d(coordinate(random), coordinate(random));
        if (signOf(orient2d(a, b, c)) != exactOrient(a, b, c) ||
            signOf(incircle(a, b, c, d)) != exactIncircle(a, b, c, d)) {
            ++wrong;
        }
    }
    CHECK(wrong == 0);
}

// --- Feature 037: the 3D predicates -----------------------------------------

namespace {

using fem::mesher::detail::insphere;
using fem::mesher::detail::orient3d;
using fem::mesher::detail::Vec3;

using Big3 = std::array<Big, 3>;

std::vector<Big3> integersOf(std::initializer_list<Vec3> points)
{
    int emin = std::numeric_limits<int>::max();
    for (const Vec3& p : points) {
        for (int k = 0; k < 3; ++k) {
            if (p(k) != 0.0) {
                emin = std::min(emin, exponentOf(p(k)));
            }
        }
    }
    std::vector<Big3> out;
    for (const Vec3& p : points) {
        out.push_back({integerOf(p.x(), emin), integerOf(p.y(), emin), integerOf(p.z(), emin)});
    }
    return out;
}

Big3 minus(const Big3& a, const Big3& b)
{
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Big determinant(const Big3& a, const Big3& b, const Big3& c)
{
    return a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) +
           a[2] * (b[0] * c[1] - b[1] * c[0]);
}

Big squared(const Big3& a)
{
    return a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
}

int exactOrient(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    const auto v = integersOf({a, b, c, d});
    return determinant(minus(v[1], v[0]), minus(v[2], v[0]), minus(v[3], v[0])).sign;
}

int exactInsphere(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3& e)
{
    const auto v = integersOf({a, b, c, d, e});
    const Big3 ae = minus(v[0], v[4]);
    const Big3 be = minus(v[1], v[4]);
    const Big3 ce = minus(v[2], v[4]);
    const Big3 de = minus(v[3], v[4]);
    const Big det = squared(ae) * determinant(be, ce, de) - squared(be) * determinant(ae, ce, de) +
                    squared(ce) * determinant(ae, be, de) - squared(de) * determinant(ae, be, ce);
    return det.sign;
}

} // namespace

TEST_CASE("REQ-037-08: orient3d and insphere give the side of easy points",
          "[mesher][predicates][tetra]")
{
    const Vec3 o(0, 0, 0);
    const Vec3 x(1, 0, 0);
    const Vec3 y(0, 1, 0);
    const Vec3 z(0, 0, 1);
    CHECK(orient3d(o, x, y, z) > 0.0);
    CHECK(orient3d(o, y, x, z) < 0.0);
    CHECK(orient3d(o, x, y, Vec3(5, 7, 0)) == 0.0);
    CHECK(insphere(o, x, y, z, Vec3(0.5, 0.5, 0.5)) > 0.0);
    CHECK(insphere(o, x, y, z, Vec3(2, 0, 0)) < 0.0);
    CHECK(insphere(o, x, y, z, Vec3(1, 1, 1)) == 0.0);
}

TEST_CASE("REQ-037-08: orient3d and insphere are exact near a plane and a sphere",
          "[mesher][predicates][tetra]")
{
    std::mt19937_64 random(37);
    std::uniform_real_distribution<double> coordinate(-1.0, 1.0);
    std::uniform_int_distribution<int> grid(-2, 2);
    int wrong = 0;
    int zeros = 0;
    for (int k = 0; k < 3000; ++k) {
        const double offset = k % 3 == 0 ? 1e5 : 0.0;
        // Rounded points, and points of a grid of 0.1, many of them cospherical.
        const auto point = [&] {
            if (k % 2 == 0) {
                return Vec3(0.1 * grid(random), 0.1 * grid(random), 0.1 * grid(random));
            }
            return Vec3(offset + coordinate(random), offset + coordinate(random),
                        offset + coordinate(random));
        };
        const Vec3 a = point();
        Vec3 b = point();
        const Vec3 c = point();
        Vec3 d = point();
        if (k % 2 != 0) {
            d = a + 0.3 * (b - a) + 0.4 * (c - a); // on the plane, rounded
        }
        const int side = exactOrient(a, b, c, d);
        zeros += side == 0 ? 1 : 0;
        wrong += signOf(orient3d(a, b, c, d)) != side ? 1 : 0;
        wrong += signOf(orient3d(b, a, c, d)) != -side ? 1 : 0;

        d = point();
        Vec3 e = point();
        if (k % 2 != 0) {
            // On the sphere about a of radius |b - a|, rounded.
            const double r = (b - a).norm();
            b = a + r * (point() - a).normalized();
            const Vec3 f = a + r * (point() - a).normalized();
            e = a + r * (point() - a).normalized();
            d = a + r * (point() - a).normalized();
            wrong += signOf(insphere(b, f, d, e, a + r * Vec3::UnitX())) !=
                             exactInsphere(b, f, d, e, a + r * Vec3::UnitX())
                         ? 1
                         : 0;
        }
        const int inside = exactInsphere(a, b, c, d, e);
        zeros += inside == 0 ? 1 : 0;
        wrong += signOf(insphere(a, b, c, d, e)) != inside ? 1 : 0;
    }
    CHECK(wrong == 0);
    CHECK(zeros > 100);
}

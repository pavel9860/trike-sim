#include "render/sky/atmosphere.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace trike::render {
namespace {

constexpr float kPiF = 3.14159265f;

float saturate(float x) { return std::min(std::max(x, 0.0f), 1.0f); }
Vec3f exp3(const Vec3f& v) { return {std::exp(v.x), std::exp(v.y), std::exp(v.z)}; }
Vec3f max3(const Vec3f& v, float lo) { return {std::max(v.x, lo), std::max(v.y, lo), std::max(v.z, lo)}; }
Vec3f div3(const Vec3f& a, const Vec3f& b) { return {a.x / b.x, a.y / b.y, a.z / b.z}; }

// Double precision: r*r - R*R cancels badly in float near the ground.
double sphereDisc(float r, float mu, float R) {
    const double rd = static_cast<double>(r), md = static_cast<double>(mu), Rd = static_cast<double>(R);
    return rd * rd * (md * md - 1.0) + Rd * Rd;
}
float raySphereFar(float r, float mu, float R) {
    const double d = sphereDisc(r, mu, R);
    return d < 0.0 ? -1.0f : static_cast<float>(-static_cast<double>(r * mu) + std::sqrt(d));
}
float raySphereNear(float r, float mu, float R) {
    const double d = sphereDisc(r, mu, R);
    return d < 0.0 ? -1.0f : static_cast<float>(-static_cast<double>(r * mu) - std::sqrt(d));
}
float horizonDistance(float r, float Rg) {
    const double rd = static_cast<double>(r), g = static_cast<double>(Rg);
    return static_cast<float>(std::sqrt(std::max(rd * rd - g * g, 0.0)));
}

float rayleighPhase(float c) { return 3.0f / (16.0f * kPiF) * (1.0f + c * c); }
float cornetteShanks(float g, float c) {
    const float k = 3.0f / (8.0f * kPiF) * (1.0f - g * g) / (2.0f + g * g);
    const float d = 1.0f + g * g - 2.0f * g * c;
    return k * (1.0f + c * c) / (d * std::sqrt(d));
}

// Bilinear fetch of an RGBA float image with texel centres at x * (n - 1), matching toSub() in the shader.
Vec3f bilinear(const std::vector<float>& img, int w, int h, float x, float y) {
    const float fx = saturate(x) * static_cast<float>(w - 1), fy = saturate(y) * static_cast<float>(h - 1);
    const int x0 = static_cast<int>(fx), y0 = static_cast<int>(fy);
    const int x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
    const float ax = fx - static_cast<float>(x0), ay = fy - static_cast<float>(y0);
    auto at = [&](int i, int j) {
        const float* p = &img[(static_cast<size_t>(j) * static_cast<size_t>(w) + static_cast<size_t>(i)) * 4];
        return Vec3f{p[0], p[1], p[2]};
    };
    const Vec3f a = at(x0, y0) * (1.0f - ax) + at(x1, y0) * ax;
    const Vec3f b = at(x0, y1) * (1.0f - ax) + at(x1, y1) * ax;
    return a * (1.0f - ay) + b * ay;
}

double msSince(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace

Vec3f sunDirectionFromAngles(float el, float az) {
    return {std::cos(el) * std::sin(az), std::sin(el), -std::cos(el) * std::cos(az)};
}

Vec3f sunDirection(double lat, int dayOfYear, double solarHours) {
    const double dec = 23.45 * kDeg * std::sin(2.0 * kPi * (284.0 + dayOfYear) / 365.0);  // Cooper's declination
    const double w = 15.0 * kDeg * (solarHours - 12.0);
    const double up = std::cos(lat) * std::cos(dec) * std::cos(w) + std::sin(lat) * std::sin(dec);
    const double east = -std::cos(dec) * std::sin(w);
    const double north = std::sin(dec) * std::cos(lat) - std::cos(dec) * std::cos(w) * std::sin(lat);
    return normalize(Vec3f{static_cast<float>(east), static_cast<float>(up), static_cast<float>(-north)});
}

Atmosphere::Medium Atmosphere::medium(float h) const {
    h = std::max(h, 0.0f);
    const float dr = std::exp(-h / p_.rayleighScaleHeight), dm = std::exp(-h / p_.mieScaleHeight);
    const float doz = std::max(0.0f, 1.0f - std::fabs(h - p_.ozoneCenter) / p_.ozoneHalfWidth);
    Medium m;
    m.rayleigh = p_.rayleighScattering * dr;
    m.mie = p_.mieScattering * dm;
    m.scattering = m.rayleigh + Vec3f{m.mie, m.mie, m.mie};
    const float mieExt = (p_.mieScattering + p_.mieAbsorption) * dm;
    m.extinction = m.rayleigh + Vec3f{mieExt, mieExt, mieExt} + p_.ozoneAbsorption * doz;
    return m;
}

bool Atmosphere::rayHitsGround(float r, float mu) const {
    return mu < 0.0f && sphereDisc(r, mu, p_.bottomRadius) >= 0.0;
}

void Atmosphere::init(const AtmosphereParams& p, const LutConfig& c) {
    p_ = p;
    c_ = c;
    auto t0 = std::chrono::steady_clock::now();
    buildTransmittance();
    transMs_ = msSince(t0);
    t0 = std::chrono::steady_clock::now();
    buildMultiScattering();
    msMs_ = msSince(t0);
}

Vec3f Atmosphere::transmittanceExact(float r, float mu, int steps) const {
    const double d = static_cast<double>(std::max(0.0f, raySphereFar(r, mu, p_.topRadius)));
    const double dt = d / steps;
    const double rd = static_cast<double>(r), md = static_cast<double>(mu);
    double tau[3] = {0, 0, 0};
    for (int i = 0; i < steps; ++i) {
        const double t = (i + 0.5) * dt;
        const double len = std::sqrt(rd * rd + t * t + 2.0 * rd * md * t);
        const Medium m = medium(static_cast<float>(len - static_cast<double>(p_.bottomRadius)));
        tau[0] += static_cast<double>(m.extinction.x) * dt;
        tau[1] += static_cast<double>(m.extinction.y) * dt;
        tau[2] += static_cast<double>(m.extinction.z) * dt;
    }
    return {static_cast<float>(std::exp(-tau[0])), static_cast<float>(std::exp(-tau[1])),
            static_cast<float>(std::exp(-tau[2]))};
}

void Atmosphere::transmittanceUv(float r, float mu, float& u, float& v) const {
    const float H = horizonDistance(p_.topRadius, p_.bottomRadius), rho = horizonDistance(r, p_.bottomRadius);
    const float d = std::max(0.0f, raySphereFar(r, mu, p_.topRadius));
    const float dmin = p_.topRadius - r, dmax = rho + H;
    u = saturate(dmax > dmin ? (d - dmin) / (dmax - dmin) : 0.0f);
    v = saturate(rho / H);
}

void Atmosphere::transmittanceRMu(float u, float v, float& r, float& mu) const {
    const double g = static_cast<double>(p_.bottomRadius), top = static_cast<double>(p_.topRadius);
    const double H = std::sqrt(top * top - g * g), rho = static_cast<double>(v) * H;
    const double rr = std::sqrt(rho * rho + g * g);
    r = static_cast<float>(rr);
    const double dmin = top - rr, dmax = rho + H;
    const double d = dmin + static_cast<double>(u) * (dmax - dmin);
    // Using H^2 - rho^2 = top^2 - r^2 keeps the difference accurate.
    const double m = d > 0.0 ? (H * H - rho * rho - d * d) / (2.0 * rr * d) : 1.0;
    mu = static_cast<float>(clamp(m, -1.0, 1.0));
}

void Atmosphere::buildTransmittance() {
    trans_.assign(static_cast<size_t>(c_.transW) * static_cast<size_t>(c_.transH) * 4, 1.0f);
    for (int y = 0; y < c_.transH; ++y)
        for (int x = 0; x < c_.transW; ++x) {
            float r, mu;
            transmittanceRMu(static_cast<float>(x) / static_cast<float>(c_.transW - 1),
                             static_cast<float>(y) / static_cast<float>(c_.transH - 1), r, mu);
            // Midpoint rule in float: exp density varies slowly over d / transSteps except at the horizon.
            const float d = std::max(0.0f, raySphereFar(r, mu, p_.topRadius));
            const float dt = d / static_cast<float>(c_.transSteps);
            Vec3f tau{};
            for (int i = 0; i < c_.transSteps; ++i) {
                const float t = (static_cast<float>(i) + 0.5f) * dt;
                const float len = std::sqrt(r * r + t * t + 2.0f * r * mu * t);
                tau = tau + medium(len - p_.bottomRadius).extinction * dt;
            }
            const Vec3f T = exp3(-tau);
            float* o = &trans_[(static_cast<size_t>(y) * static_cast<size_t>(c_.transW) + static_cast<size_t>(x)) * 4];
            o[0] = T.x;
            o[1] = T.y;
            o[2] = T.z;
        }
}

Vec3f Atmosphere::transmittance(float r, float mu) const {
    float u, v;
    transmittanceUv(r, mu, u, v);
    return bilinear(trans_, c_.transW, c_.transH, u, v);
}

Vec3f Atmosphere::multipleScattering(float r, float muSun) const {
    return bilinear(ms_, c_.msSize, c_.msSize, 0.5f + 0.5f * muSun,
                    (r - p_.bottomRadius) / (p_.topRadius - p_.bottomRadius));
}

// Hillaire 2020 section 5.5: second-order scattering L2 and transfer factor f_ms from uniformly distributed
// directions with an isotropic phase, then Psi = L2 / (1 - f_ms) (infinite series of higher orders).
void Atmosphere::buildMultiScattering() {
    const int n = c_.msSize, nd = c_.msDirsSqrt;
    ms_.assign(static_cast<size_t>(n) * static_cast<size_t>(n) * 4, 0.0f);
    const float Rg = p_.bottomRadius, Rt = p_.topRadius;
    std::vector<Vec3f> dirs;
    for (int i = 0; i < nd; ++i)
        for (int j = 0; j < nd; ++j) {
            const float ct = 1.0f - 2.0f * (static_cast<float>(i) + 0.5f) / static_cast<float>(nd);
            const float st = std::sqrt(std::max(1.0f - ct * ct, 0.0f));
            const float ph = 2.0f * kPiF * (static_cast<float>(j) + 0.5f) / static_cast<float>(nd);
            dirs.push_back({st * std::cos(ph), ct, st * std::sin(ph)});
        }
    const float phaseU = 1.0f / (4.0f * kPiF);
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x) {
            const float muS = 2.0f * static_cast<float>(x) / static_cast<float>(n - 1) - 1.0f;
            const float r = std::clamp(static_cast<float>(Rg + (Rt - Rg) * (static_cast<float>(y) / static_cast<float>(n - 1))),
                                  Rg + 1e-3f, Rt - 1e-3f);
            const Vec3f sun{0.0f, muS, std::sqrt(std::max(1.0f - muS * muS, 0.0f))};
            Vec3f L2{}, F{};
            for (const Vec3f& v : dirs) {
                const bool ground = rayHitsGround(r, v.y);
                const float tEnd = ground ? raySphereNear(r, v.y, Rg) : raySphereFar(r, v.y, Rt);
                const float dt = tEnd / static_cast<float>(c_.msSteps);
                const Vec3f P0{0.0f, r, 0.0f};
                Vec3f thr{1, 1, 1};
                for (int k = 0; k < c_.msSteps; ++k) {
                    const Vec3f P = P0 + v * ((static_cast<float>(k) + 0.3f) * dt);
                    const float len = length(P), h = std::max(len, Rg + 1e-4f);
                    const float mus = dot(P, sun) / len;
                    const Medium m = medium(h - Rg);
                    const Vec3f sT = exp3(-(m.extinction * dt));
                    const Vec3f ext = max3(m.extinction, 1e-9f);
                    const float lit = rayHitsGround(h, mus) ? 0.0f : 1.0f;
                    const Vec3f S = transmittance(h, mus) * m.scattering * (phaseU * lit);
                    L2 = L2 + thr * div3(S - S * sT, ext);
                    F = F + thr * div3(m.scattering - m.scattering * sT, ext);
                    thr = thr * sT;
                }
                if (ground) {
                    const Vec3f hit = P0 + v * tEnd;
                    const Vec3f nrm = normalize(hit);
                    const float mus = dot(nrm, sun);
                    if (mus > 0.0f) L2 = L2 + thr * transmittance(Rg, mus) * p_.groundAlbedo * (mus / kPiF);
                }
            }
            const float inv = 1.0f / static_cast<float>(dirs.size());
            L2 = L2 * inv;  // (4 pi / N) sum * phase 1/(4 pi)
            F = F * inv;
            float* o = &ms_[(static_cast<size_t>(y) * static_cast<size_t>(n) + static_cast<size_t>(x)) * 4];
            o[0] = L2.x / (1.0f - F.x);
            o[1] = L2.y / (1.0f - F.y);
            o[2] = L2.z / (1.0f - F.z);
            o[3] = 1.0f;
        }
}

Vec3f Atmosphere::integrate(float r, const Vec3f& v, const Vec3f& s, int steps, float tMax, bool marchPast,
                            Vec3f* transOut) const {
    const float Rg = p_.bottomRadius, Rt = p_.topRadius;
    r = std::clamp(r, Rg + 1e-4f, Rt - 1e-4f);
    const bool g = rayHitsGround(r, v.y);
    const float tAtm = g ? raySphereNear(r, v.y, Rg) : raySphereFar(r, v.y, Rt);
    const float tEnd = marchPast ? tMax : std::min(tAtm, tMax);
    const float cosT = dot(v, s);
    const float phR = rayleighPhase(cosT), phM = cornetteShanks(p_.mieG, cosT);
    const Vec3f P0{0.0f, r, 0.0f};
    Vec3f L{}, thr{1, 1, 1};
    const float n = static_cast<float>(steps);
    for (int k = 0; k < steps; ++k) {
        const float a = static_cast<float>(k) / n, b = static_cast<float>(k + 1) / n;
        const float t0 = tEnd * a * a, t1 = tEnd * b * b;
        const float dt = t1 - t0, t = t0 + 0.3f * dt;
        const Vec3f P = P0 + v * t;
        const float len = length(P);
        const float h = std::max(len, Rg + 1e-4f);
        const float mus = dot(P, s) / len;
        const Medium m = medium(h - Rg);
        const Vec3f sT = exp3(-(m.extinction * dt));
        const float shadow = rayHitsGround(h, mus) ? 0.0f : 1.0f;
        const Vec3f ps = m.rayleigh * phR + Vec3f{1, 1, 1} * (m.mie * phM);
        const Vec3f S = transmittance(h, mus) * ps * shadow + multipleScattering(h, mus) * m.scattering;
        L = L + thr * div3(S - S * sT, max3(m.extinction, 1e-9f));
        thr = thr * sT;
    }
    if (transOut) *transOut = thr;
    return L;
}

void Atmosphere::skyViewDirToUv(bool hitsGround, float vz, float lv, float r, float Rg, float& u, float& v) {
    const double rd = static_cast<double>(r);
    const double beta = std::acos(clamp(static_cast<double>(horizonDistance(r, Rg)) / rd, -1.0, 1.0));
    const double zh = kPi - beta;
    const double zen = std::acos(clamp(static_cast<double>(vz), -1.0, 1.0));
    v = static_cast<float>(hitsGround ? 0.5 + 0.5 * std::sqrt(clamp((zen - zh) / beta, 0.0, 1.0))
                                      : 0.5 * (1.0 - std::sqrt(clamp(1.0 - zen / zh, 0.0, 1.0))));
    u = static_cast<float>(std::sqrt(clamp(-0.5 * static_cast<double>(lv) + 0.5, 0.0, 1.0)));
}

void Atmosphere::skyViewUvToDir(float u, float v, float r, float Rg, float& vz, float& lv) {
    const double beta = std::acos(clamp(static_cast<double>(horizonDistance(r, Rg) / r), -1.0, 1.0));
    const double zh = kPi - beta;
    const double y = static_cast<double>(v);
    double zen;
    if (y < 0.5) {
        const double c = 1.0 - 2.0 * y;
        zen = zh * (1.0 - c * c);
    } else {
        const double c = 2.0 * y - 1.0;
        zen = zh + beta * c * c;
    }
    vz = static_cast<float>(std::cos(zen));
    lv = -(u * u * 2.0f - 1.0f);
}

void Atmosphere::computeSkyView(float r, float muSun, std::vector<float>& out) const {
    out.resize(static_cast<size_t>(c_.skyW) * static_cast<size_t>(c_.skyH) * 4);
    const Vec3f s{0.0f, muSun, std::sqrt(std::max(1.0f - muSun * muSun, 0.0f))};
    float* o = out.data();
    for (int y = 0; y < c_.skyH; ++y)
        for (int x = 0; x < c_.skyW; ++x, o += 4) {
            const float u = static_cast<float>(x) / static_cast<float>(c_.skyW - 1);
            const float v = static_cast<float>(y) / static_cast<float>(c_.skyH - 1);
            float vz, lv;
            skyViewUvToDir(u, v, r, p_.bottomRadius, vz, lv);
            const float st = std::sqrt(std::max(1.0f - vz * vz, 0.0f));
            const Vec3f dir{st * std::sqrt(std::max(1.0f - lv * lv, 0.0f)), vz, st * lv};
            const Vec3f L = integrate(r, dir, s, c_.skySteps, 1e9f, false);
            o[0] = L.x;
            o[1] = L.y;
            o[2] = L.z;
            o[3] = 1.0f;
        }
}

void Atmosphere::computeAerialPerspective(float r, const Vec3f& sun, const Vec3f& fwd, const Vec3f& right,
                                          const Vec3f& up, float tanX, float tanY, std::vector<float>& out, int z0,
                                          int z1) const {
    const size_t layer = static_cast<size_t>(c_.apW) * static_cast<size_t>(c_.apH) * 4;
    out.resize(layer * static_cast<size_t>(c_.apD));
    if (z1 < 0) z1 = c_.apD;
    for (int z = z0; z < z1; ++z) {
        const float w = (static_cast<float>(z) + 0.5f) / static_cast<float>(c_.apD);
        float* o = out.data() + layer * static_cast<size_t>(z);
        for (int y = 0; y < c_.apH; ++y)
            for (int x = 0; x < c_.apW; ++x, o += 4) {
                const float sx = (static_cast<float>(x) + 0.5f) / static_cast<float>(c_.apW) * 2.0f - 1.0f;
                const float sy = (static_cast<float>(y) + 0.5f) / static_cast<float>(c_.apH) * 2.0f - 1.0f;
                const Vec3f v = normalize(fwd + right * (sx * tanX) + up * (sy * tanY));
                Vec3f T;
                const Vec3f L = integrate(r, v, sun, c_.apSteps, c_.apMaxDistanceKm * w * w, true, &T);
                o[0] = L.x;
                o[1] = L.y;
                o[2] = L.z;
                o[3] = (T.x + T.y + T.z) / 3.0f;
            }
    }
}

void Atmosphere::illuminance(float r, const Vec3f& sunIn, float* direct, float* sky) const {
    const Vec3f s = normalize(sunIn);
    const float mu = s.y;
    *direct = mu > 0.0f && !rayHitsGround(r, mu) ? luminance(transmittance(r, mu)) * mu : 0.0f;
    // Cosine-weighted hemisphere quadrature (equal-weight samples in sin^2 of the zenith angle and in azimuth,
    // half circle by symmetry about the sun's vertical plane).
    constexpr int kEl = 6, kAz = 8, kSteps = 16;
    const Vec3f sp{0.0f, mu, -std::sqrt(std::max(1.0f - mu * mu, 0.0f))};
    float sum = 0.0f;
    for (int i = 0; i < kEl; ++i) {
        const float s2 = (static_cast<float>(i) + 0.5f) / kEl;
        const float st = std::sqrt(s2), ct = std::sqrt(1.0f - s2);
        for (int j = 0; j < kAz; ++j) {
            const float az = kPiF * (static_cast<float>(j) + 0.5f) / kAz;
            const Vec3f v{st * std::sin(az), ct, -st * std::cos(az)};
            sum += luminance(integrate(r, v, sp, kSteps, 1e9f, false));
        }
    }
    *sky = kPiF * sum / (kEl * kAz);
}

}  // namespace trike::render

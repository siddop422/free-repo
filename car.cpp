// car.cpp v2 — procedural 3D sedan, zero dependencies, single file.
// Build: g++ -O2 -std=c++17 car.cpp -o cargen
// Run:   ./cargen [paint] [outname]     e.g. ./cargen blue mycar
//        paint = red|blue|black|white|silver|orange|green|yellow|purple|cyan or RRGGBB hex
#include <cmath>
#include <vector>
#include <string>
#include <fstream>
#include <iostream>
#include <algorithm>
#include <utility>
#include <cstdlib>

static const double PI = 3.14159265358979323846;

struct V3 {
    double x, y, z;
    V3(double x=0, double y=0, double z=0) : x(x), y(y), z(z) {}
    V3 operator+(const V3& o) const { return V3(x+o.x, y+o.y, z+o.z); }
    V3 operator-(const V3& o) const { return V3(x-o.x, y-o.y, z-o.z); }
    V3 operator*(double s)    const { return V3(x*s, y*s, z*s); }
};
static double dot(const V3& a, const V3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static V3 cross(const V3& a, const V3& b) {
    return V3(a.y*b.z - a.z*b.y, a.z*b.x - a.x*b.z, a.x*b.y - a.y*b.x);
}
static V3 unit(const V3& a) {
    double l = std::sqrt(dot(a, a));
    return l > 1e-12 ? a * (1.0/l) : V3(0, 1, 0);
}

// ---------- mesh: per-vertex normals, auto-corrected winding ----------
struct Mesh {
    std::vector<V3> pos, nrm;
    struct Face { std::vector<int> vi, ni; std::string mat; };
    std::vector<Face> faces;

    void polyN(const std::vector<V3>& pts, const std::vector<V3>& ns,
               const std::string& mat, const V3& hint) {
        if (pts.size() < 3) return;
        std::vector<V3> p = pts, n = ns;
        V3 gn = unit(cross(p[1]-p[0], p[2]-p[0]));
        if (dot(gn, hint) < 0) {
            std::reverse(p.begin(), p.end());
            std::reverse(n.begin(), n.end());
        }
        Face f; f.mat = mat;
        for (size_t i = 0; i < p.size(); i++) {
            pos.push_back(p[i]); f.vi.push_back((int)pos.size());
            nrm.push_back(unit(n[i])); f.ni.push_back((int)nrm.size());
        }
        faces.push_back(f);
    }
    void poly(const std::vector<V3>& pts, const std::string& mat, const V3& hint) {
        if (pts.size() < 3) return;
        V3 n = unit(cross(pts[1]-pts[0], pts[2]-pts[0]));
        polyN(pts, std::vector<V3>(pts.size(), n), mat, hint);
    }
};

// ---------- primitives ----------
static void hex(Mesh& m, const V3 p[8], const std::string& mat) {
    V3 c = (p[0]+p[1]+p[2]+p[3]+p[4]+p[5]+p[6]+p[7]) * (1.0/8.0);
    auto face = [&](int a, int b, int d, int e) {
        V3 ctr = (p[a]+p[b]+p[d]+p[e]) * 0.25;
        m.poly({p[a], p[b], p[d], p[e]}, mat, ctr - c);
    };
    face(0,1,2,3); face(4,5,6,7);
    face(0,4,5,1); face(1,5,6,2); face(2,6,7,3); face(3,7,4,0);
}

static void box(Mesh& m, const V3& c, const V3& s, const std::string& mat) {
    double hx=s.x/2, hy=s.y/2, hz=s.z/2;
    V3 p[8] = {
        c+V3(-hx,-hy,-hz), c+V3(hx,-hy,-hz), c+V3(hx,hy,-hz), c+V3(-hx,hy,-hz),
        c+V3(-hx,-hy, hz), c+V3(hx,-hy, hz), c+V3(hx,hy, hz), c+V3(-hx,hy, hz)
    };
    hex(m, p, mat);
}

static void beam(Mesh& m, const V3& a, const V3& b, double t, const std::string& mat) {
    V3 d = unit(b - a);
    V3 u = unit(cross(d, std::fabs(d.y) < 0.9 ? V3(0,1,0) : V3(1,0,0)));
    V3 v = cross(d, u);
    double h = t/2;
    V3 p[8] = { a-u*h-v*h, a+u*h-v*h, a+u*h+v*h, a-u*h+v*h,
                b-u*h-v*h, b+u*h-v*h, b+u*h+v*h, b-u*h+v*h };
    hex(m, p, mat);
}

// Surface of revolution. Profile = (radius, axial-offset) pairs ordered so
// that the 2D outward normal (da, -dr) points away from the solid.
// Smooth per-vertex normals -> round tires/rims instead of facets.
static void revolve(Mesh& m, const V3& c, const V3& axis,
                    const std::vector<std::pair<double,double>>& prof,
                    int seg, const std::string& mat) {
    V3 a = unit(axis);
    V3 u = unit(cross(a, std::fabs(a.y) < 0.9 ? V3(0,1,0) : V3(1,0,0)));
    V3 v = cross(a, u);
    int n = (int)prof.size();
    if (n < 2) return;
    std::vector<std::pair<double,double>> n2(n);
    for (int i = 0; i < n; i++) {
        const auto& p0 = prof[std::max(0, i-1)];
        const auto& p1 = prof[std::min(n-1, i+1)];
        double dr = p1.first - p0.first, da = p1.second - p0.second;
        double l = std::hypot(dr, da);
        n2[i] = l > 1e-9 ? std::make_pair(da/l, -dr/l) : std::make_pair(1.0, 0.0);
    }
    std::vector<std::vector<V3>> P(n, std::vector<V3>(seg)), N(n, std::vector<V3>(seg));
    for (int i = 0; i < n; i++)
        for (int j = 0; j < seg; j++) {
            double t = 2*PI*j/seg;
            V3 R = u*std::cos(t) + v*std::sin(t);
            P[i][j] = c + a*prof[i].second + R*prof[i].first;
            N[i][j] = R*n2[i].first + a*n2[i].second;
        }
    for (int i = 0; i < n-1; i++)
        for (int j = 0; j < seg; j++) {
            int k = (j+1) % seg;
            V3 hint = unit(N[i][j] + N[i][k] + N[i+1][j] + N[i+1][k]);
            m.polyN({P[i][j], P[i][k], P[i+1][k], P[i+1][j]},
                    {N[i][j], N[i][k], N[i+1][k], N[i+1][j]}, mat, hint);
        }
}

static void cylinder(Mesh& m, const V3& c, const V3& axis, double r, double hl,
                     int seg, const std::string& mat) {
    revolve(m, c, axis, {{r, -hl}, {r, hl}}, seg, mat);
    V3 a = unit(axis);
    V3 u = unit(cross(a, std::fabs(a.y) < 0.9 ? V3(0,1,0) : V3(1,0,0)));
    V3 v = cross(a, u);
    std::vector<V3> ra, rb;
    for (int i = 0; i < seg; i++) {
        double t = 2*PI*i/seg;
        V3 off = u*(r*std::cos(t)) + v*(r*std::sin(t));
        ra.push_back(c - a*hl + off); rb.push_back(c + a*hl + off);
    }
    m.poly(ra, mat, a * -1.0);
    m.poly(rb, mat, a);
}

// Extrude a CCW side profile (x,y) along z. Width tapers by height (tumblehome)
// and by |x| (plan-view rounding of nose/tail). Caps fan-triangulated.
static void extrude(Mesh& m, const std::vector<V3>& prof, double wBot, double wTop,
                    const std::string& mat, double planTaper = 0.0) {
    double y0 = 1e9, y1 = -1e9, xm = 1e-9;
    for (const V3& p : prof) {
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
        xm = std::max(xm, std::fabs(p.x));
    }
    auto W = [&](double x, double y) {
        double ty = (y - y0) / std::max(1e-9, y1 - y0);
        return (wBot + (wTop - wBot)*ty) * (1.0 - planTaper*std::pow(std::fabs(x)/xm, 2.2));
    };
    std::vector<V3> A, B;
    V3 ca(0,0,0), cb(0,0,0);
    for (const V3& p : prof) {
        A.push_back(V3(p.x, p.y,  W(p.x, p.y)));
        B.push_back(V3(p.x, p.y, -W(p.x, p.y)));
        ca = ca + A.back(); cb = cb + B.back();
    }
    int n = (int)prof.size();
    ca = ca * (1.0/n); cb = cb * (1.0/n);
    for (int i = 0; i < n; i++) {
        int j = (i+1) % n;
        m.poly({ca, A[i], A[j]}, mat, V3(0,0, 1));
        m.poly({cb, B[i], B[j]}, mat, V3(0,0,-1));
        V3 e = prof[j] - prof[i];
        V3 hint(e.y, -e.x, 0);
        m.poly({A[i], A[j], B[j]}, mat, hint);
        m.poly({A[i], B[j], B[i]}, mat, hint);
    }
}

// Solid upper-half annulus (fender flare), smooth-shaded arc.
static void arch(Mesh& m, const V3& c, double r0, double r1, double hl,
                 int seg, const std::string& mat) {
    std::vector<V3> O0, O1, I0, I1, NR;
    for (int i = 0; i <= seg; i++) {
        double t = PI*i/seg;
        double ct = std::cos(t), st = std::sin(t);
        O0.push_back(V3(c.x + r1*ct, c.y + r1*st, c.z-hl));
        O1.push_back(V3(c.x + r1*ct, c.y + r1*st, c.z+hl));
        I0.push_back(V3(c.x + r0*ct, c.y + r0*st, c.z-hl));
        I1.push_back(V3(c.x + r0*ct, c.y + r0*st, c.z+hl));
        NR.push_back(V3(ct, st, 0));
    }
    for (int i = 0; i < seg; i++) {
        V3 hint = unit(NR[i] + NR[i+1]);
        m.polyN({O0[i], O0[i+1], O1[i+1], O1[i]},
                {NR[i], NR[i+1], NR[i+1], NR[i]}, mat, hint);
        m.polyN({I0[i], I0[i+1], I1[i+1], I1[i]},
                {NR[i]*-1, NR[i+1]*-1, NR[i+1]*-1, NR[i]*-1}, mat, hint*-1);
        m.poly({O1[i], O1[i+1], I1[i+1], I1[i]}, mat, V3(0,0, 1));
        m.poly({O0[i], O0[i+1], I0[i+1], I0[i]}, mat, V3(0,0,-1));
    }
    m.poly({O0[0],   I0[0],   I1[0],   O1[0]},   mat, V3(0,-1,0));
    m.poly({O0[seg], I0[seg], I1[seg], O1[seg]}, mat, V3(0,-1,0));
}

static void halfDisc(Mesh& m, const V3& c, double r, int seg,
                     const std::string& mat, double z) {
    std::vector<V3> p;
    for (int i = 0; i <= seg; i++) {
        double t = PI*i/seg;
        p.push_back(V3(c.x + r*std::cos(t), c.y + r*std::sin(t), z));
    }
    m.poly(p, mat, V3(0, 0, z > 0 ? 1 : -1));
}

// ---------- wheels: tire profile, dished rim, twin spokes, brakes ----------
static void wheel(Mesh& m, double x, double z) {
    V3 c(x, 0.36, z);
    double s = z > 0 ? 1 : -1;
    V3 ax(0, 0, s); // profile +a = outboard

    revolve(m, c, ax, {
        {0.210,-0.105}, {0.300,-0.118}, {0.352,-0.088}, {0.362,-0.030},
        {0.362, 0.030}, {0.352, 0.088}, {0.300, 0.118}, {0.210, 0.105}
    }, 32, "tire");
    revolve(m, c, ax, {
        {0.190,-0.105}, {0.215,-0.090}, {0.215, 0.085}, {0.200, 0.105}
    }, 24, "rim");

    cylinder(m, V3(x, 0.36, z - s*0.03), V3(0,0,1), 0.155, 0.012, 24, "brake"); // disc
    box(m, V3(x - 0.055, 0.36 + 0.095, z - s*0.03), V3(0.07, 0.10, 0.055), "caliper");
    cylinder(m, c, V3(0,0,1), 0.055, 0.105, 16, "rim");                        // hub
    cylinder(m, c, V3(0,0,1), 0.022, 0.112, 10, "black");                      // center cap

    double zf = z + s*0.095;
    for (int k = 0; k < 5; k++) {
        double t = 2*PI*k/5 + 0.3;
        double ct = std::cos(t), st = std::sin(t);
        beam(m, V3(x + 0.05*ct, 0.36 + 0.05*st, zf),
                V3(x + 0.185*ct, 0.36 + 0.185*st, zf), 0.045, "rim");
        double t2 = t + 0.30;
        beam(m, V3(x + 0.06*std::cos(t2), 0.36 + 0.06*std::sin(t2), zf),
                V3(x + 0.185*std::cos(t2), 0.36 + 0.185*std::sin(t2), zf), 0.028, "rim");
        double tl = 2*PI*k/5;
        cylinder(m, V3(x + 0.075*std::cos(tl), 0.36 + 0.075*std::sin(tl), z),
                 V3(0,0,1), 0.012, 0.108, 6, "chrome");                        // lug nuts
    }
    arch(m, c, 0.40, 0.475, 0.15, 16, "paint");
    halfDisc(m, c, 0.475, 16, "black", z - s*0.16);
}

// ---------- car ----------
static void buildCar(Mesh& m) {
    // Lower body: 12-point profile, curved nose/trunk, plan-view taper.
    std::vector<V3> body = {
        {-2.30,0.46,0}, {2.30,0.46,0}, {2.36,0.58,0}, {2.26,0.70,0},
        {1.95,0.78,0}, {1.30,0.85,0}, {0.60,0.90,0}, {-1.05,0.92,0},
        {-1.62,0.90,0}, {-2.18,0.87,0}, {-2.32,0.74,0}, {-2.36,0.60,0}
    };
    extrude(m, body, 0.90, 0.90, "paint", 0.10);

    // Glasshouse + roof + sunroof.
    std::vector<V3> cab = { {-1.08,0.88,0}, {0.62,0.86,0}, {0.16,1.40,0}, {-0.74,1.42,0} };
    extrude(m, cab, 0.82, 0.62, "glass", 0.05);
    box(m, V3(-0.29, 1.425, 0), V3(0.94, 0.05, 1.26), "paint");
    box(m, V3(-0.28, 1.452, 0), V3(0.55, 0.006, 0.90), "glass"); // sunroof

    // Interior (visible through tinted glass).
    box(m, V3(-0.25, 0.90, 0), V3(1.70, 0.05, 1.45), "interior"); // floor
    box(m, V3( 0.32, 1.00, 0), V3(0.24, 0.12, 1.40), "interior"); // dash
    box(m, V3( 0.02, 0.99, 0), V3(0.55, 0.10, 0.22), "interior"); // console
    for (double sz : {-0.36, 0.36}) {
        box(m, V3(-0.10, 0.97, sz), V3(0.46, 0.12, 0.44), "interior"); // cushion
        box(m, V3(-0.31, 1.13, sz), V3(0.10, 0.32, 0.44), "interior"); // backrest
        box(m, V3(-0.31, 1.33, sz), V3(0.09, 0.10, 0.20), "interior"); // headrest
    }
    box(m, V3(-0.62, 0.97, 0), V3(0.44, 0.12, 1.30), "interior"); // rear bench
    box(m, V3(-0.78, 1.12, 0), V3(0.10, 0.30, 1.30), "interior");
    {   // steering wheel: small revolved ring + column
        std::vector<std::pair<double,double>> ring;
        for (int i = 0; i <= 8; i++) {
            double ph = 2*PI*i/8;
            ring.push_back({0.085 + 0.014*std::cos(ph), 0.014*std::sin(ph)});
        }
        revolve(m, V3(0.26, 1.07, 0.36), V3(-1, 0.45, 0), ring, 16, "black");
        beam(m, V3(0.40, 1.01, 0.36), V3(0.26, 1.07, 0.36), 0.03, "black");
    }

    // Wipers resting on the windshield plane.
    auto ws = [&](double t, double zz) {
        return V3(0.62 - 0.46*t + 0.009, 0.86 + 0.54*t + 0.008, zz);
    };
    beam(m, ws(0.05, -0.12), ws(0.42, -0.48), 0.018, "black");
    beam(m, ws(0.05,  0.34), ws(0.42,  0.02), 0.018, "black");

    for (double s : {-1.0, 1.0}) {
        // Pillars
        beam(m, V3( 0.62, 0.87, s*0.815), V3( 0.16, 1.41, s*0.625), 0.060, "paint");
        beam(m, V3(-1.08, 0.87, s*0.815), V3(-0.74, 1.43, s*0.625), 0.060, "paint");
        beam(m, V3(-0.22, 0.88, s*0.810), V3(-0.22, 1.41, s*0.628), 0.055, "paint");
        // Mirrors + mirror glass
        beam(m, V3(0.52, 0.88, s*0.88), V3(0.52, 0.99, s*0.99), 0.03, "black");
        box(m, V3(0.52, 1.01, s*1.03), V3(0.12, 0.09, 0.10), "paint");
        box(m, V3(0.455, 1.01, s*1.03), V3(0.006, 0.07, 0.08), "chrome");
        // Door handles + seams (front door / B-line / rear door)
        box(m, V3( 0.10, 0.80, s*0.900), V3(0.16, 0.03, 0.02), "chrome");
        box(m, V3(-0.80, 0.80, s*0.893), V3(0.16, 0.03, 0.02), "chrome");
        box(m, V3( 0.55, 0.68, s*0.896), V3(0.012, 0.40, 0.010), "seam");
        box(m, V3(-0.22, 0.68, s*0.900), V3(0.012, 0.40, 0.010), "seam");
        box(m, V3(-1.05, 0.68, s*0.885), V3(0.012, 0.40, 0.010), "seam");
        // Headlights: housing + twin projectors + DRL strip
        box(m, V3(2.02, 0.77, s*0.55), V3(0.14, 0.09, 0.36), "black");
        cylinder(m, V3(2.08, 0.77, s*0.47), V3(1,0,0), 0.032, 0.02, 12, "headlight");
        cylinder(m, V3(2.08, 0.77, s*0.63), V3(1,0,0), 0.032, 0.02, 12, "headlight");
        box(m, V3(2.245, 0.71, s*0.55), V3(0.02, 0.02, 0.36), "drl");
        // Fog lights + taillight clusters + exhaust tips
        cylinder(m, V3(2.37, 0.52, s*0.42), V3(1,0,0), 0.035, 0.015, 12, "headlight");
        box(m, V3(-2.30, 0.80, s*0.62), V3(0.08, 0.09, 0.30), "taillight");
        cylinder(m, V3(-2.30, 0.38, s*0.45), V3(1,0,0), 0.045, 0.10, 14, "chrome");
        cylinder(m, V3(-2.30, 0.38, s*0.45), V3(1,0,0), 0.032, 0.105, 12, "black");
    }

    // Chassis, aero, bumpers, grille, plates.
    box(m, V3( 0.00, 0.40, 0), V3(4.30, 0.14, 1.70), "black");
    for (double s : {-1.0, 1.0})
        box(m, V3(0, 0.44, s*0.86), V3(1.90, 0.10, 0.06), "black");   // side skirts
    box(m, V3( 2.30, 0.435, 0), V3(0.28, 0.03, 1.70), "black");       // splitter
    box(m, V3(-2.28, 0.470, 0), V3(0.24, 0.05, 1.50), "black");       // diffuser
    for (double fz : {-0.40, 0.0, 0.40})
        box(m, V3(-2.30, 0.43, fz), V3(0.20, 0.08, 0.02), "black");   // diffuser fins
    box(m, V3(-2.14, 0.905, 0), V3(0.16, 0.035, 1.30), "paint");      // ducktail
    box(m, V3( 2.32, 0.52, 0), V3(0.12, 0.14, 1.72), "paint");        // bumpers
    box(m, V3(-2.32, 0.52, 0), V3(0.12, 0.14, 1.72), "paint");
    box(m, V3( 2.30, 0.655, 0), V3(0.12, 0.11, 0.80), "black");       // grille
    for (double gy : {0.62, 0.655, 0.69})
        box(m, V3(2.365, gy, 0), V3(0.01, 0.012, 0.78), "chrome");    // slats
    box(m, V3( 2.33, 0.52, 0), V3(0.10, 0.10, 1.00), "black");        // intake
    box(m, V3(-2.33, 0.80, 0), V3(0.03, 0.05, 1.50), "taillight");    // LED light bar
    box(m, V3( 2.39, 0.52, 0), V3(0.02, 0.11, 0.36), "plate");
    box(m, V3(-2.39, 0.56, 0), V3(0.02, 0.11, 0.36), "plate");
    box(m, V3(-0.55, 1.47, 0), V3(0.12, 0.06, 0.04), "paint");        // antenna fin
    cylinder(m, V3(-1.70, 0.78, 0.856), V3(0,0,1), 0.05, 0.004, 12, "seam"); // fuel cap

    for (double x : {-1.45, 1.45})
        for (double z : {-0.78, 0.78})
            wheel(m, x, z);
}

// ---------- materials + exporters ----------
struct Mat { const char* name; double kd[3], ks[3], ke[3]; double ns, d; };
static Mat MATS[] = {
    {"paint",     {0.72,0.07,0.10}, {0.65,0.65,0.65}, {0,0,0},           90, 1.00},
    {"glass",     {0.07,0.11,0.16}, {0.90,0.95,1.00}, {0,0,0},          140, 0.62},
    {"tire",      {0.05,0.05,0.05}, {0.08,0.08,0.08}, {0,0,0},           10, 1.00},
    {"rim",       {0.70,0.71,0.73}, {0.95,0.95,0.95}, {0,0,0},          160, 1.00},
    {"chrome",    {0.55,0.56,0.58}, {1.00,1.00,1.00}, {0,0,0},          220, 1.00},
    {"black",     {0.07,0.07,0.08}, {0.12,0.12,0.12}, {0,0,0},           20, 1.00},
    {"headlight", {0.95,0.92,0.70}, {1.00,1.00,1.00}, {0.45,0.42,0.25}, 200, 1.00},
    {"taillight", {0.75,0.04,0.05}, {0.80,0.20,0.20}, {0.45,0.02,0.02}, 120, 1.00},
    {"drl",       {0.90,0.93,0.97}, {1.00,1.00,1.00}, {0.75,0.80,0.85}, 200, 1.00},
    {"plate",     {0.90,0.90,0.86}, {0.20,0.20,0.20}, {0,0,0},           30, 1.00},
    {"seam",      {0.02,0.02,0.02}, {0.00,0.00,0.00}, {0,0,0},            5, 1.00},
    {"brake",     {0.28,0.28,0.30}, {0.50,0.50,0.50}, {0,0,0},           80, 1.00},
    {"caliper",   {0.70,0.05,0.05}, {0.30,0.30,0.30}, {0,0,0},           60, 1.00},
    {"interior",  {0.10,0.09,0.09}, {0.05,0.05,0.05}, {0,0,0},           10, 1.00},
};

static bool parsePaint(const std::string& in, double out[3]) {
    std::string s = in;
    if (!s.empty() && s[0] == '#') s = s.substr(1);
    struct P { const char* n; double r, g, b; };
    static const P presets[] = {
        {"red",0.72,0.07,0.10}, {"blue",0.08,0.22,0.65}, {"black",0.05,0.05,0.06},
        {"white",0.85,0.85,0.86}, {"silver",0.62,0.63,0.65}, {"orange",0.85,0.35,0.05},
        {"green",0.05,0.35,0.15}, {"yellow",0.85,0.65,0.05}, {"purple",0.30,0.08,0.45},
        {"cyan",0.05,0.55,0.65},
    };
    for (const P& p : presets)
        if (s == p.n) { out[0]=p.r; out[1]=p.g; out[2]=p.b; return true; }
    if (s.size() == 6) {
        char* end = nullptr;
        long v = std::strtol(s.c_str(), &end, 16);
        if (end && *end == '\0') {
            out[0] = ((v>>16)&255)/255.0;
            out[1] = ((v>>8)&255)/255.0;
            out[2] = (v&255)/255.0;
            return true;
        }
    }
    return false;
}

static void writeMTL(const char* path) {
    std::ofstream f(path);
    for (const Mat& mt : MATS) {
        f << "newmtl " << mt.name << "\nKa 0 0 0\n"
          << "Kd " << mt.kd[0] << " " << mt.kd[1] << " " << mt.kd[2] << "\n"
          << "Ks " << mt.ks[0] << " " << mt.ks[1] << " " << mt.ks[2] << "\n"
          << "Ke " << mt.ke[0] << " " << mt.ke[1] << " " << mt.ke[2] << "\n"
          << "Ns " << mt.ns << "\nd " << mt.d << "\nillum 2\n\n";
    }
}

static void writeOBJ(Mesh& m, const char* path, const char* mtl) {
    std::stable_sort(m.faces.begin(), m.faces.end(),
        [](const Mesh::Face& a, const Mesh::Face& b){ return a.mat < b.mat; });
    std::ofstream f(path);
    f << "# Procedural sedan v2 - generated by car.cpp\nmtllib " << mtl << "\no Sedan\n";
    for (const V3& p : m.pos) f << "v "  << p.x << " " << p.y << " " << p.z << "\n";
    for (const V3& n : m.nrm) f << "vn " << n.x << " " << n.y << " " << n.z << "\n";
    f << "s 1\n";
    std::string cur;
    for (const Mesh::Face& fc : m.faces) {
        if (fc.mat != cur) { f << "usemtl " << fc.mat << "\n"; cur = fc.mat; }
        f << "f";
        for (size_t k = 0; k < fc.vi.size(); k++)
            f << " " << fc.vi[k] << "//" << fc.ni[k];
        f << "\n";
    }
}

int main(int argc, char** argv) {
    std::string paint = argc > 1 ? argv[1] : "red";
    std::string base  = argc > 2 ? argv[2] : "car";
    double kd[3];
    if (parsePaint(paint, kd)) { MATS[0].kd[0]=kd[0]; MATS[0].kd[1]=kd[1]; MATS[0].kd[2]=kd[2]; }
    else std::cout << "Unknown paint '" << paint << "', using red.\n";

    Mesh m;
    buildCar(m);
    writeMTL((base + ".mtl").c_str());
    writeOBJ(m, (base + ".obj").c_str(), (base + ".mtl").c_str());

    size_t tris = 0;
    for (const auto& fc : m.faces) tris += fc.vi.size() - 2;
    std::cout << base << ".obj + " << base << ".mtl written ("
              << m.pos.size() << " verts, " << m.faces.size()
              << " faces, ~" << tris << " tris)\n"
              << "Open in Blender, Windows 3D Viewer, or https://3dviewer.net\n";
    return 0;
}

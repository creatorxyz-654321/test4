// rd_motion.hpp - everything that moves a skeleton without physics: playback of the GTA IV clips retargeted onto a ped's own bones,
// ground fitting, two-bone IK and the upright injury layer. Depends only on Jolt's math, so it is tested headless (tests/test_motion.cpp).
// A pose is a std::vector<Mat44> of WORLD matrices in the game's node order.
#pragma once
#include "rd_anim_data.h"
#include <Jolt/Jolt.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace rdm {
using JPH::Vec3; using JPH::Vec4; using JPH::Quat; using JPH::Mat44;
typedef std::vector<Mat44> Pose;

inline float Sat(float x) { return std::min(1.0f, std::max(0.0f, x)); }
inline float Ease(float x) { x = Sat(x); return x * x * (3.0f - 2.0f * x); }
inline Vec3 Unit(Vec3 v, Vec3 d) { float l = v.Length(); return (l > 1e-5f && std::isfinite(l)) ? v / l : d; }
inline Quat Arc(Vec3 a, Vec3 b) {                       // shortest rotation a -> b (unit vectors)
    float c = a.Dot(b);
    if (c < -0.999f) return Quat::sRotation(a.GetNormalizedPerpendicular(), 3.14159265f);
    Vec3 x = a.Cross(b); return Quat(x.GetX(), x.GetY(), x.GetZ(), 1.0f + c).Normalized();
}
inline Quat Rot(const Mat44& m) {                       // rotation of a (possibly slightly skewed) game matrix
    Vec3 x = Unit(m.GetAxisX(), Vec3(1, 0, 0)), y = m.GetAxisY();
    y = Unit(y - x * x.Dot(y), x.GetNormalizedPerpendicular());
    return Mat44(Vec4(x, 0), Vec4(y, 0), Vec4(x.Cross(y), 0), Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
}
inline Quat Slerp(Quat a, Quat b, float s) { if (a.Dot(b) < 0.0f) b = -b; return a.SLERP(b, Sat(s)).Normalized(); }
inline Quat Frame(Vec3 dir, Vec3 side) {                 // X = along the segment, Z = its side axis
    Vec3 x = Unit(dir, Vec3(0, 0, 1)), z = Unit(side - x * x.Dot(side), x.GetNormalizedPerpendicular());
    return Mat44(Vec4(x, 0), Vec4(z.Cross(x), 0), Vec4(z, 0), Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
}

// ---------------- segments ----------------
enum Seg { PEL, CHEST, HEAD, CLAVL, CLAVR, UAL, FAL, HNL, UAR, FAR_, HNR, THL, CAL, FTL, THR, CAR, FTR, SEG_COUNT };
struct SegPose { Vec3 dir[SEG_COUNT], side[SEG_COUNT]; Vec3 root = Vec3::sZero(); };

struct Skel {
    std::vector<int> id, parent, order;                   // bone tag and parent index per node; order = parents first
    int Find(int tag) const { for (size_t k = 0; k < id.size(); k++) if (id[k] == tag) return (int)k; return -1; }
    size_t Size() const { return id.size(); }
    bool Init(const std::vector<int>& ids, const std::vector<int>& par) {
        id = ids; parent = par; order.clear();
        if (ids.size() != par.size() || ids.empty()) return false;
        std::vector<char> done(ids.size(), 0);
        for (int pass = 0; pass < 24 && order.size() < ids.size(); pass++)
            for (size_t k = 0; k < ids.size(); k++) { int p = par[k]; if (!done[k] && (p < 0 || done[p])) { done[k] = 1; order.push_back((int)k); } }
        static const int need[] = { 3, 4, 5, 22, 23, 24, 32, 33, 34, 41, 42, 43, 51, 52, 53 };
        for (int t : need) if (Find(t) < 0) return false;
        return order.size() == ids.size();
    }
    bool Below(int k, int root) const { for (int i = 0; k >= 0 && i < 32; k = parent[k], i++) if (k == root) return true; return false; }
};

// the segment directions of a world pose made by the game or by the ragdoll
inline SegPose Measure(const Skel& s, const Pose& w) {
    SegPose o;
    auto P = [&](int tag, int fallback) { int k = s.Find(tag); if (k < 0) k = s.Find(fallback); return w[k].GetTranslation(); };
    const Vec3 hipL = P(41, 41), hipR = P(51, 51), mid = (hipL + hipR) * 0.5f, neck = P(5, 4);
    const Vec3 pr = Unit(hipR - hipL, Vec3(1, 0, 0));
    const Vec3 chestLo = P(3, 4);
    const Vec3 pu = Unit(chestLo - mid, Unit(neck - mid, Vec3(0, 0, 1)));
    const Vec3 cu = Unit(neck - chestLo, pu), cr = Unit(P(22, 22) - P(32, 32), pr);
    o.dir[PEL] = pu; o.side[PEL] = pr; o.dir[CHEST] = cu; o.side[CHEST] = cr; o.dir[HEAD] = cu; o.side[HEAD] = cr;
    o.dir[CLAVL] = Unit(P(32, 32) - P(31, 4), -cr); o.side[CLAVL] = cu;
    o.dir[CLAVR] = Unit(P(22, 22) - P(21, 4), cr); o.side[CLAVR] = cu;
    auto chain = [&](int a, int b, int c, Vec3 p0, Vec3 p1, Vec3 p2, Vec3 p3, Vec3 rest, Vec3 side) {
        Vec3 d = Unit(p1 - p0, rest); o.dir[a] = d; o.side[a] = Arc(rest, d) * side;
        Vec3 e = Unit(p2 - p1, d); o.dir[b] = e; o.side[b] = Arc(d, e) * o.side[a];
        Vec3 f = Unit(p3 - p2, e); o.dir[c] = f; o.side[c] = Arc(e, f) * o.side[b];
    };
    chain(UAL, FAL, HNL, P(32, 32), P(33, 33), P(34, 34), P(35, 34), -cu, cr);
    chain(UAR, FAR_, HNR, P(22, 22), P(23, 23), P(24, 24), P(25, 24), -cu, cr);
    chain(THL, CAL, FTL, hipL, P(42, 42), P(43, 43), P(44, 43), -pu, pr);
    chain(THR, CAR, FTR, hipR, P(52, 52), P(53, 53), P(54, 53), -pu, pr);
    o.root = mid;
    return o;
}

// which segment(s) rotate a node; false = the node stays rigid on its parent (fingers, toes, face, breasts)
inline bool SegOf(int tag, int& a, int& b, float& t) {
    t = 0.0f;
    switch (tag) {
    case 0: case 1: case 2: a = b = PEL; return true;
    case 3: a = PEL; b = CHEST; t = 0.55f; return true;
    case 4: a = b = CHEST; return true;
    case 5: a = b = HEAD; return true;
    case 31: a = b = CLAVL; return true;   case 21: a = b = CLAVR; return true;
    case 32: a = b = UAL; return true;     case 33: a = b = FAL; return true;    case 34: a = b = HNL; return true;
    case 22: a = b = UAR; return true;     case 23: a = b = FAR_; return true;   case 24: a = b = HNR; return true;
    case 41: a = b = THL; return true;     case 42: a = b = CAL; return true;    case 43: a = b = FTL; return true;
    case 51: a = b = THR; return true;     case 52: a = b = CAR; return true;    case 53: a = b = FTR; return true;
    default: return false;
    }
}

// Calibration: the constant rotation between a ped's bone matrix and the anatomical frame of its segment, taken from one healthy pose.
struct Calib {
    std::vector<Quat> c; std::vector<Mat44> local; bool ok = false, upright = false;
    bool Take(const Skel& s, const Pose& w) {
        ok = false; if (w.size() != s.Size()) return false;
        SegPose m = Measure(s, w);
        c.assign(s.Size(), Quat::sIdentity()); local.assign(s.Size(), Mat44::sIdentity());
        for (size_t k = 0; k < s.Size(); k++) {
            int a, b; float t; int p = s.parent[k];
            local[k] = p >= 0 ? w[p].Inversed() * w[k] : Mat44::sRotation(Rot(w[k]));
            if (!SegOf(s.id[k], a, b, t)) continue;
            Quat f = Slerp(Frame(m.dir[a], m.side[a]), Frame(m.dir[b], m.side[b]), t);
            c[k] = (f.Conjugated() * Rot(w[k])).Normalized();
        }
        upright = m.dir[CHEST].GetZ() > 0.8f && m.dir[THL].GetZ() < -0.7f && m.dir[THR].GetZ() < -0.7f && m.dir[UAL].GetZ() < -0.5f && m.dir[UAR].GetZ() < -0.5f;
        return ok = true;
    }
};

// build the ped's skeleton in the clip pose. Bone lengths are the ped's own, so nothing can stretch. The hip midpoint is put at `hips`.
inline void Solve(const Skel& s, const Calib& cal, const SegPose& sp, Vec3 hips, Pose& out) {
    out.resize(s.Size());
    for (int k : s.order) {
        const int p = s.parent[k]; int a, b; float t;
        Vec3 pos = p >= 0 ? out[p] * cal.local[k].GetTranslation() : Vec3::sZero();
        Quat r;
        if (SegOf(s.id[k], a, b, t)) r = Slerp(Frame(sp.dir[a], sp.side[a]), Frame(sp.dir[b], sp.side[b]), t) * cal.c[k];
        else r = (p >= 0 ? Rot(out[p]) : Quat::sIdentity()) * Rot(cal.local[k]);
        out[k] = Mat44::sRotationTranslation(r.Normalized(), pos);
    }
    const Vec3 mid = (out[s.Find(41)].GetTranslation() + out[s.Find(51)].GetTranslation()) * 0.5f;
    for (auto& m : out) m.SetTranslation(m.GetTranslation() + hips - mid);
}

// ---------------- clips ----------------
inline SegPose Sample(int clip, float time, bool loop) {
    const rdanim::Clip& c = rdanim::kClips[clip];
    float u = c.duration > 0.0f ? time / c.duration : 0.0f;
    u = loop ? u - std::floor(u) : Sat(u);
    const float f = u * (c.frames - 1); const int i = std::min(c.frames - 1, (int)f), j = std::min(c.frames - 1, i + 1); const float a = f - i;
    const int16_t* x = rdanim::kFrames[c.start + i]; const int16_t* y = rdanim::kFrames[c.start + j];
    auto V = [&](int n) { const float k = 1.0f / 32767.0f; return Vec3((x[n * 3] + (y[n * 3] - x[n * 3]) * a) * k, (x[n * 3 + 1] + (y[n * 3 + 1] - x[n * 3 + 1]) * a) * k, (x[n * 3 + 2] + (y[n * 3 + 2] - x[n * 3 + 2]) * a) * k); };
    SegPose o; int n = 0;
    auto seg = [&](int g) { o.dir[g] = Unit(V(n), Vec3(0, 0, 1)); o.side[g] = Unit(V(n + 1), Vec3(1, 0, 0)); n += 2; };
    seg(PEL); seg(CHEST); seg(HEAD);
    o.dir[CLAVL] = Unit(V(n++), Vec3(-1, 0, 0)); o.dir[CLAVR] = Unit(V(n++), Vec3(1, 0, 0)); o.side[CLAVL] = o.side[CLAVR] = o.dir[CHEST];
    for (int g = UAL; g <= HNR; g++) seg(g);
    for (int g = THL; g <= FTR; g++) seg(g);
    o.root = V(n) * 4.0f;
    return o;
}
inline SegPose Yawed(SegPose p, float yaw) {
    const Quat q = Quat::sRotation(Vec3(0, 0, 1), yaw);
    for (int g = 0; g < SEG_COUNT; g++) { p.dir[g] = q * p.dir[g]; p.side[g] = q * p.side[g]; }
    p.root = q * p.root; return p;
}
inline SegPose Mirrored(const SegPose& p) {             // left <-> right, for a yaw-normalised clip (facing +Y)
    static const int other[SEG_COUNT] = { PEL, CHEST, HEAD, CLAVR, CLAVL, UAR, FAR_, HNR, UAL, FAL, HNL, THR, CAR, FTR, THL, CAL, FTL };
    auto mx = [](Vec3 v) { return Vec3(-v.GetX(), v.GetY(), v.GetZ()); };
    SegPose o;
    for (int g = 0; g < SEG_COUNT; g++) {
        o.dir[g] = mx(p.dir[other[g]]);
        const bool upIsSide = g == CLAVL || g == CLAVR;   // their side axis is the chest's up, not a right vector
        o.side[g] = upIsSide ? mx(p.side[other[g]]) : -mx(p.side[other[g]]);
    }
    o.root = mx(p.root); return o;
}
// best turn about the vertical that lays `clip` onto `body`, and how different they still are (0 = identical)
inline float Match(const SegPose& clip, const SegPose& body, float& yaw) {
    static const float wd[SEG_COUNT] = { 3, 4, 1.5f, 0, 0, 1, 0.7f, 0, 1, 0.7f, 0, 1.2f, 0.8f, 0, 1.2f, 0.8f, 0 };
    static const float ws[SEG_COUNT] = { 3, 4, 0.5f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    float s = 0, c = 0, total = 0;
    auto add = [&](Vec3 a, Vec3 b, float w) { c += w * (a.GetX() * b.GetX() + a.GetY() * b.GetY()); s += w * (a.GetX() * b.GetY() - a.GetY() * b.GetX()); total += w; };
    for (int g = 0; g < SEG_COUNT; g++) { add(clip.dir[g], body.dir[g], wd[g]); add(clip.side[g], body.side[g], ws[g]); }
    yaw = std::atan2(s, c);
    const SegPose t = Yawed(clip, yaw); float cost = 0;
    for (int g = 0; g < SEG_COUNT; g++) cost += wd[g] * (1.0f - t.dir[g].Dot(body.dir[g])) + ws[g] * (1.0f - t.side[g].Dot(body.side[g]));
    return cost / total;
}

// ---------------- pose utilities ----------------
// per node: out = base, moved toward target by weight(node), rotation by rotation down the tree (bones keep base's lengths)
template <class W> inline void Blend(const Skel& s, const Pose& base, const Pose& target, W weight, Pose& out) {
    out.resize(s.Size());
    for (int k : s.order) {
        const int p = s.parent[k]; const float w = Sat(weight(k));
        if (p < 0) { out[k] = Mat44::sRotationTranslation(Slerp(Rot(base[k]), Rot(target[k]), w), base[k].GetTranslation() * (1 - w) + target[k].GetTranslation() * w); continue; }
        const Mat44 lb = base[p].Inversed() * base[k], lt = target[p].Inversed() * target[k];
        out[k] = out[p] * Mat44::sRotationTranslation(Slerp(Rot(lb), Rot(lt), w), lb.GetTranslation());
    }
}
inline void Turn(const Skel& s, Pose& w, int node, Quat q) {          // rotate a node and everything below it about the node
    if (node < 0) return;
    const Vec3 o = w[node].GetTranslation();
    const Mat44 M = Mat44::sTranslation(o) * Mat44::sRotation(q) * Mat44::sTranslation(-o);
    for (size_t k = 0; k < s.Size(); k++) if (s.Below((int)k, node)) w[k] = M * w[k];
}
// two-bone IK: move `hand` (tag 24/34) toward target, keeping the elbow on the side it is on
inline void Reach(const Skel& s, Pose& w, bool right, Vec3 target, float weight) {
    const int u = s.Find(right ? 22 : 32), f = s.Find(right ? 23 : 33), h = s.Find(right ? 24 : 34);
    if (u < 0 || f < 0 || h < 0 || weight <= 0.0f) return;
    const Vec3 a = w[u].GetTranslation(), b = w[f].GetTranslation(), c = w[h].GetTranslation();
    const float l1 = (b - a).Length(), l2 = (c - b).Length();
    if (l1 < 0.05f || l2 < 0.05f) return;
    const Vec3 t = c + (target - c) * Sat(weight);
    const Vec3 dir = Unit(t - a, Unit(c - a, Vec3(0, 0, -1)));
    const float d = std::min((l1 + l2) * 0.985f, std::max(std::fabs(l1 - l2) + 0.03f, (t - a).Length()));
    const Vec3 pole = Unit((b - a) - dir * (b - a).Dot(dir), Vec3(0, 0, -1) - dir * dir.Dot(Vec3(0, 0, -1)));
    const float x = (l1 * l1 - l2 * l2 + d * d) / (2 * d), y = std::sqrt(std::max(0.0f, l1 * l1 - x * x));
    Turn(s, w, u, Arc(Unit(b - a, dir), Unit(dir * x + pole * y, dir)));
    const Vec3 b2 = w[f].GetTranslation(), c2 = w[h].GetTranslation();
    Turn(s, w, f, Arc(Unit(c2 - b2, dir), Unit(a + dir * d - b2, dir)));
}

struct Contact { int tag; float radius; };
static const Contact kContacts[] = { {1, .11f}, {3, .12f}, {4, .12f}, {5, .10f}, {22, .06f}, {32, .06f}, {23, .045f}, {33, .045f}, {24, .03f}, {34, .03f},
                                     {26, .015f}, {36, .015f}, {42, .065f}, {52, .065f}, {43, .075f}, {53, .075f}, {44, .025f}, {54, .025f} };
// how far the pose has to move UP so that no body point is below the ground. ground(x, y, fallback) returns the floor height there.
template <class G> inline float Penetration(const Skel& s, const Pose& w, G ground, float none = -1000.0f) {
    float need = none;
    for (const Contact& c : kContacts) {
        const int k = s.Find(c.tag); if (k < 0) continue;
        const Vec3 p = w[k].GetTranslation(); float z;
        if (ground(p, z)) need = std::max(need, z + c.radius - p.GetZ());
    }
    return need;
}
inline void Lift(Pose& w, float dz) { for (auto& m : w) m.SetTranslation(m.GetTranslation() + Vec3(0, 0, dz)); }

// ---------------- upright injury layer (a ped that is on its feet, under the game's control) ----------------
enum Region { R_HEAD, R_TORSO, R_ARML, R_ARMR, R_LEGL, R_LEGR, R_COUNT };
struct Injury {
    float sev[R_COUNT] = {};              // 0..1 per region, heals slowly
    float hitAge = 99.0f, hitSev = 0.0f; int region = R_TORSO, woundNode = -1;
    Vec3 woundLocal = Vec3::sZero(), hitDir = Vec3(0, 1, 0);
    float stride = 0.0f, clock = 0.0f, wUp = 0.0f, wLo = 0.0f, wWalk = 0.0f, wRun = 0.0f;
    bool Active() const { if (hitAge < 3.0f || wUp > 0.01f || wLo > 0.01f) return true; for (float v : sev) if (v > 0.12f) return true; return false; }
    float Leg() const { return std::max(sev[R_LEGL], sev[R_LEGR]); }
    void Hit(const Skel& s, const Pose& w, int reg, Vec3 point, Vec3 dir, float severity) {
        static const int node[R_COUNT] = { 5, 3, 32, 22, 41, 51 };
        region = reg; hitAge = 0.0f; hitSev = Sat(severity); hitDir = Unit(dir, Vec3(0, 1, 0));
        sev[reg] = Sat(sev[reg] + 0.25f + 0.75f * severity);
        woundNode = s.Find(node[reg]);
        if (woundNode >= 0) woundLocal = w[woundNode].Inversed() * point;
    }
    void Heal(float dt, float health01) { const float floor = Sat((0.45f - health01) * 2.2f); for (float& v : sev) v = std::max(0.0f, v - dt / 25.0f); sev[R_TORSO] = std::max(sev[R_TORSO], floor); }
};
struct UprightIn {
    float dt = 0.016f, speed = 0.0f, health01 = 1.0f, heading = 0.0f, strength = 1.0f;
    bool moving = false, armsBusy = false;                 // armsBusy: holding / aiming a gun - arms belong to the game
};

inline void Upright(const Skel& s, const Calib& cal, const Pose& game, Injury& inj, const UprightIn& in, Pose& out) {
    out = game;
    inj.hitAge += in.dt; inj.clock += in.dt;
    const float hurt = std::max({ inj.sev[R_TORSO], inj.sev[R_HEAD], inj.Leg(), inj.sev[R_ARML] * 0.6f, inj.sev[R_ARMR] * 0.6f, Sat((0.45f - in.health01) * 2.5f) });
    const float legs = std::max(inj.Leg(), Sat((0.30f - in.health01) * 3.0f));
    const float k = 1.0f - std::exp(-in.dt / 0.18f);
    inj.wWalk += ((in.speed > 0.35f ? 1.0f : 0.0f) - inj.wWalk) * k;
    inj.wRun += (Ease((in.speed - 2.5f) / 1.5f) - inj.wRun) * k;
    inj.wUp += (Ease(hurt * 1.6f - 0.15f) * in.strength - inj.wUp) * k;
    inj.wLo += (Ease(legs * 1.8f - 0.15f) * (1.0f - inj.wRun) * in.strength - inj.wLo) * k;
    // the walk cycles advance with the DISTANCE covered, so the feet do not skate at any speed
    inj.stride += in.speed * in.dt / (inj.wRun > 0.5f ? std::max(0.8f, rdanim::kClips[rdanim::INJ_UP_RUN].travel) : std::max(0.6f, rdanim::kClips[rdanim::INJ_UP_WALK].travel));

    const bool mirror = inj.sev[R_LEGL] > inj.sev[R_LEGR];          // the captured limp favours the right leg
    auto clipPose = [&](bool upper) {
        const int idle = upper ? rdanim::INJ_UP_IDLE : rdanim::INJ_LO_IDLE, walk = upper ? rdanim::INJ_UP_WALK : rdanim::INJ_LO_WALK;
        SegPose a = Sample(idle, inj.clock, true);
        SegPose b = Sample(walk, inj.stride * rdanim::kClips[walk].duration, true);
        if (upper && inj.wRun > 0.01f) {
            const SegPose r = Sample(rdanim::INJ_UP_RUN, inj.stride * rdanim::kClips[rdanim::INJ_UP_RUN].duration, true);
            for (int g = 0; g < SEG_COUNT; g++) { b.dir[g] = Unit(b.dir[g] * (1 - inj.wRun) + r.dir[g] * inj.wRun, b.dir[g]); b.side[g] = Unit(b.side[g] * (1 - inj.wRun) + r.side[g] * inj.wRun, b.side[g]); }
        }
        for (int g = 0; g < SEG_COUNT; g++) { a.dir[g] = Unit(a.dir[g] * (1 - inj.wWalk) + b.dir[g] * inj.wWalk, a.dir[g]); a.side[g] = Unit(a.side[g] * (1 - inj.wWalk) + b.side[g] * inj.wWalk, a.side[g]); }
        if (mirror) a = Mirrored(a);
        return Yawed(a, in.heading);
    };
    const Vec3 mid = (game[s.Find(41)].GetTranslation() + game[s.Find(51)].GetTranslation()) * 0.5f;
    auto lowest = [&](const Pose& w) { float z = 1e9f; for (int t : { 43, 53, 44, 54 }) { int i = s.Find(t); if (i >= 0) z = std::min(z, w[i].GetTranslation().GetZ()); } return z; };
    const float floorZ = lowest(game);
    static Pose clip, tmp;
    if (inj.wUp > 0.01f) {
        Solve(s, cal, clipPose(true), mid, clip);
        const int chest = s.Find(3);
        Blend(s, out, clip, [&](int n) {
            if (!s.Below(n, chest)) return 0.0f;                          // spine upwards only
            int a, b; float t; if (!SegOf(s.id[n], a, b, t)) return 0.0f;  // face and fingers stay the game's: no jaw deformation
            const bool arm = (a >= CLAVL && a <= HNR);
            if (arm && in.armsBusy) return 0.0f;
            return inj.wUp * (a == HEAD ? 0.5f : 0.85f);
        }, tmp); out = tmp;
    }
    if (inj.wLo > 0.01f) {
        Solve(s, cal, clipPose(false), mid, clip);
        const int l = s.Find(41), r = s.Find(51);
        Blend(s, out, clip, [&](int n) { return (s.Below(n, l) || s.Below(n, r)) ? inj.wLo * 0.9f : 0.0f; }, tmp); out = tmp;
    }
    // procedural: recoil in the direction of the hit (damped), then a drunk sway that dies away
    const Vec3 up(0, 0, 1);
    Vec3 hd = inj.hitDir - up * inj.hitDir.GetZ(); hd = Unit(hd, Vec3(0, 1, 0));
    const Vec3 tip = up.Cross(hd);                                            // turning about this tips the top of the body along hd
    const float t = inj.hitAge;
    if (t < 1.6f) {
        const float a = in.strength * (0.15f + 0.30f * inj.hitSev) * std::exp(-t / 0.35f) * std::sin(std::min(t * 11.0f, 3.14159f * 1.6f));
        Turn(s, out, s.Find(3), Quat::sRotation(tip, a * (inj.region <= R_ARMR ? 1.0f : 0.35f)));
        if (inj.region == R_HEAD) Turn(s, out, s.Find(5), Quat::sRotation(tip, a * 1.4f));
    }
    const float drunk = in.strength * std::max(Sat(1.0f - t / 3.5f) * inj.hitSev, Sat((0.3f - in.health01) * 3.0f) * 0.5f);
    if (drunk > 0.01f) {
        const float sx = std::sin(inj.clock * 3.1f) + 0.5f * std::sin(inj.clock * 5.3f + 1.7f), sy = std::sin(inj.clock * 2.3f + 0.9f);
        Turn(s, out, s.Find(3), Quat::sRotation(Vec3(1, 0, 0), sy * 0.11f * drunk) * Quat::sRotation(Vec3(0, 1, 0), sx * 0.09f * drunk));
        Turn(s, out, s.Find(5), Quat::sRotation(Vec3(0, 1, 0), -sx * 0.10f * drunk));
    }
    // the hand goes to the wound: an arm wound is held by the other hand; a bad wound keeps being held while standing still
    if (inj.woundNode >= 0) {
        float w = Ease((t - 0.08f) / 0.22f) * (1.0f - Ease((t - 1.9f) / 0.7f));
        const float held = (in.moving ? 0.0f : Ease((inj.sev[inj.region] - 0.55f) * 3.0f)) * Ease((t - 0.3f) / 0.3f);
        w = std::max(w, held) * in.strength;
        if (w > 0.01f) {
            const Vec3 wound = out[inj.woundNode] * inj.woundLocal;
            bool right;
            if (inj.region == R_ARML) right = true; else if (inj.region == R_ARMR) right = false;
            else right = (out[s.Find(24)].GetTranslation() - wound).LengthSq() < (out[s.Find(34)].GetTranslation() - wound).LengthSq();
            if (!in.armsBusy) Reach(s, out, right, wound, w);
            else if (right != true) Reach(s, out, false, wound, w);          // a gun hand keeps the gun; the free hand can still go
            if (inj.region <= R_TORSO && inj.hitSev > 0.6f && !in.armsBusy) Reach(s, out, !right, wound, w * 0.6f);
        }
    }
    // keep the feet on the floor the game had them on (no sinking, no floating)
    const float dz = floorZ - lowest(out);
    if (std::fabs(dz) < 0.5f) Lift(out, dz);
}
} // namespace rdm

#pragma once
#include "safety.hpp"
#include <array>
#include <deque>
#include <limits>

namespace pnc {
// M65 camera01_scan wire geometry, independent of the driver's advertised
// range_max (40 m on this firmware, not the point cloud projection cut-off).
struct LowerProjection {
    static constexpr unsigned bins=361;
    static constexpr double start=-1.57, step=.0087;
    std::array<unsigned,bins> counts{};
    bool near=false, malformed=false;

    static bool central(double angle) { return std::abs(angle)<=lower_half_angle*pi/180.; }
    static bool geometry(size_t n, float lo, float hi, float increment) {
        return n==bins && lo==float(start) && hi==float(-start) && increment==float(step);
    }
    static bool validRanges(const std::vector<float>& ranges, float lo, float hi) {
        if (ranges.empty() || !std::isfinite(hi) || !(lo>=0 && lo<lower_range && hi>=lower_range))
            return false;
        for (float r:ranges) {
            if (r==std::numeric_limits<float>::infinity()) continue;
            if (!(r>lo && r<hi)) return false;
        }
        return true;
    }
    void add(double x, double y, double z) {
        if (!(std::isfinite(x) && std::isfinite(y) && std::isfinite(z))) { malformed=true; return; }
        if (z<lower_min_height || z>lower_max_height) return;
        const double angle=std::atan2(y,x);
        if (angle<start || angle> -start) return;
        // Check the entire projected sector, including outside the support window.
        if (x*x+y*y<=lower_range*lower_range) { near=true; return; }
        const size_t bin=size_t((angle-start)/step);
        if (bin<bins) ++counts[bin];
    }
    unsigned minimum() const {
        unsigned support=std::numeric_limits<unsigned>::max();
        for (size_t i=0;i<bins;++i)
            if (central(start+(i+.5)*step)) support=std::min(support,counts[i]);
        return support==std::numeric_limits<unsigned>::max() ? 0 : support;
    }
    const char* failure() const {
        if (malformed) return "bad_cloud";
        if (near) return "near_point";
        if (minimum()<lower_min_bin_points) return "sparse_cloud";
        return nullptr;
    }
};

struct LowerProof {
    uint64_t ns=0;
    const char* failure=nullptr;
    unsigned minimum=0;
    double ms=0;
};

enum class LowerResult { pending, hit, empty, sparse, invalid };

// Owned by the control thread. Only summaries cross threads. The nanosecond
// source stamp, never completion time, decides which scan can be cleared.
struct LowerDepth {
    struct Sample { uint64_t ns; double acquired; };
    static constexpr size_t capacity=8;
    std::deque<Sample> waiting;
    std::deque<LowerProof> proofs;
    uint64_t seen=0, completed=0, verified=0, rejected=0, missed=0;
    bool required=false, invalid=false;
    // Only a timely exact pair can bridge a short sparse_cloud dip while tracking.
    double sparse_at=-1;
    uint64_t sparse_count=0;
    unsigned sparse_min=0;
    bool grace(const Stamp& valid, double tick) const {
        return !invalid && sparse_at>=0 && tick>=sparse_at && tick-sparse_at<=scan_timeout
               && valid.fresh(tick,lower_sparse_timeout);
    }
    bool ready(bool laser_only, const Stamp& valid, double tick, bool tracking) const {
        return lowerReady(laser_only,required,invalid,valid,tick)
            || (tracking && grace(valid,tick));
    }
    unsigned minimum=0;
    double cloud_ms=0, peak_ms=0;
    const char* detail="absent";
    const char* last_failure="";

    static bool timely(uint64_t ns, uint64_t wall) {
        return ns && wall>=ns && wall-ns<=uint64_t(std::llround(scan_timeout*1e9));
    }
    LowerResult reject(const char* why) {
        sparse_at=-1;
        ++rejected;
        required=invalid=true;
        detail=last_failure=why;
        waiting.clear();
        completed=seen;
        return LowerResult::invalid;
    }
    void miss(const char* why) {
        sparse_at=-1;
        ++missed;
        last_failure=why;
        waiting.pop_front();
    }
    void proof(const LowerProof& p) {
        cloud_ms=p.ms; peak_ms=std::max(peak_ms,p.ms);
        if (p.ns<=completed || (!proofs.empty() && p.ns<=proofs.back().ns)) return;
        if (proofs.size()==capacity) proofs.pop_front();
        proofs.push_back(p);
    }
    LowerResult accept(Stamp& stamp, Sample sample, LowerResult result) {
        completed=sample.ns;
        stamp={sample.ns*1e-9,sample.acquired};
        sparse_at=-1;
        invalid=false;
        detail=result==LowerResult::empty ? "verified_empty" : "hit";
        if (result==LowerResult::empty) ++verified;
        return result;
    }
    LowerResult scan(Stamp& stamp, uint64_t ns, uint64_t wall, double tick, bool has_hit) {
        required=true;
        if (ns<=seen || !timely(ns,wall)) return reject("scan_time");
        seen=ns;
        Sample sample{ns,tick-double(wall-ns)*1e-9};
        // A real hit supersedes every older empty candidate immediately.
        if (has_hit) {
            waiting.clear();
            return accept(stamp,sample,LowerResult::hit);
        }
        if (waiting.size()==capacity) miss("backlog");
        waiting.push_back(sample);
        detail="pairing";
        return LowerResult::pending;
    }
    LowerResult poll(Stamp& stamp, uint64_t wall, double tick, bool tracking=false) {
        while (!proofs.empty() && (proofs.front().ns<=completed ||
               !timely(proofs.front().ns,wall))) proofs.pop_front();
        while (!waiting.empty()) {
            const Sample s=waiting.front();
            if (!timely(s.ns,wall) || tick<s.acquired || tick-s.acquired>scan_timeout) {
                miss("pair_timeout"); continue;
            }
            while (!proofs.empty() && proofs.front().ns<s.ns) proofs.pop_front();
            if (proofs.empty()) break;
            if (proofs.front().ns>s.ns) { miss("stamp_mismatch"); continue; }
            const LowerProof p=proofs.front();
            proofs.pop_front();
            waiting.pop_front();
            minimum=p.minimum;
            if (p.failure && tracking && std::string(p.failure)=="sparse_cloud" &&
                    ready(false,stamp,tick,true)) {
                completed=s.ns;
                sparse_at=s.acquired;
                detail=last_failure=p.failure;
                sparse_min=sparse_count ? std::min(sparse_min,p.minimum) : p.minimum;
                ++sparse_count;
                return LowerResult::sparse;
            }
            if (p.failure) return reject(p.failure);
            return accept(stamp,s,LowerResult::empty);
        }
        return LowerResult::pending;
    }
};
} // namespace pnc

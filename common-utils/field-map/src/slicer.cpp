#include "fieldMap.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <tuple>
#include <unordered_map>

namespace {

constexpr double KEY_QUANTUM_IN = 1e-4; // section endpoints closer than this are the same point
constexpr double JOIN_TOL_IN = 0.1; // open chains whose ends are this close get joined
constexpr int MIN_CIRCLE_VERTICES = 12;
constexpr double SAMPLE_SPACING_IN = 0.1; // sampling for sectionDistance
constexpr double NAME_GRID_IN = 1.0; // shapes are numbered by their center on a grid this coarse
constexpr double FLUSH_PROBE_IN = 0.02; // a face whose first ray step is inside another part is covered
constexpr double RAY_ANGLES_DEG[] = {0.0, 30.0, -30.0, 60.0, -60.0}; // from the outward normal, so faces seen at an angle count

using Loop = std::vector<Vec2>;

struct Key {
    int64_t x;
    int64_t y;
    bool operator==(const Key& o) const { return x == o.x && y == o.y; }
};

struct KeyHash {
    size_t operator()(const Key& k) const {
        const size_t h1 = std::hash<int64_t>{}(k.x);
        const size_t h2 = std::hash<int64_t>{}(k.y);
        return h1 ^ (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2));
    }
};

Key keyOf(const Vec2& p, double quantum) {
    return {std::llround(p.x / quantum), std::llround(p.y / quantum)};
}

/**
 * @brief The endpoint keys of a directed section segment.
 */
struct SegmentKey {
    Key a; ///< start
    Key b; ///< end
    bool operator==(const SegmentKey& o) const { return a == o.a && b == o.b; }
};

/**
 * @brief Hash for SegmentKey.
 */
struct SegmentKeyHash {
    size_t operator()(const SegmentKey& k) const {
        const size_t h1 = KeyHash{}(k.a);
        const size_t h2 = KeyHash{}(k.b);
        return h1 ^ (h2 + 0x9e3779b9 + (h1 << 6) + (h1 >> 2));
    }
};

/// Cell of a uniform grid, for hashing.
Key cellOf(const Vec2& p, double cell) {
    return {static_cast<int64_t>(std::floor(p.x / cell)), static_cast<int64_t>(std::floor(p.y / cell))};
}

double dist(const Vec2& a, const Vec2& b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

Vec2 lerp(const Vec2& a, const Vec2& b, double t) {
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
}

Vec2 centroid(const std::vector<Vec2>& pts) {
    Vec2 c{0.0, 0.0};
    for (const Vec2& p : pts) {
        c.x += p.x / pts.size();
        c.y += p.y / pts.size();
    }
    return c;
}

struct Bounds {
    double minX, minY, maxX, maxY;

    static Bounds of(const Vec2& p) { return {p.x, p.y, p.x, p.y}; }

    void add(const Vec2& p) {
        minX = std::min(minX, p.x);
        minY = std::min(minY, p.y);
        maxX = std::max(maxX, p.x);
        maxY = std::max(maxY, p.y);
    }

    bool contains(const Vec2& p, double margin = 0.0) const {
        return p.x >= minX + margin && p.x <= maxX - margin && p.y >= minY + margin && p.y <= maxY - margin;
    }
};

double signedArea(const Loop& loop) {
    double area = 0.0;
    for (size_t i = 0; i < loop.size(); ++i) {
        const Vec2& a = loop[i];
        const Vec2& b = loop[(i + 1) % loop.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area;
}

bool pointInLoop(const Vec2& p, const Loop& loop) {
    bool inside = false;
    for (size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
        const Vec2& a = loop[i];
        const Vec2& b = loop[j];
        if ((a.y > p.y) != (b.y > p.y) &&
            p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
            inside = !inside;
        }
    }
    return inside;
}

double pointSegmentDist(const Vec2& p, const Vec2& a, const Vec2& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    const double t = len2 > 0.0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0;
    return dist(p, lerp(a, b, std::clamp(t, 0.0, 1.0)));
}

/// Where edge pq crosses z = h. Vertices are ordered first so both triangles sharing an edge get the same bits.
Vec2 edgeCrossing(const Vec3& p, const Vec3& q, double h) {
    const bool pFirst = p.x < q.x || (p.x == q.x && (p.y < q.y || (p.y == q.y && p.z < q.z)));
    const Vec3& a = pFirst ? p : q;
    const Vec3& b = pFirst ? q : p;
    const double t = (h - a.z) / (b.z - a.z);
    return {a.x + t * (b.x - a.x), a.y + t * (b.y - a.y)};
}

/// Douglas-Peucker on an open polyline, appends the kept points after `first` (excluded) up to `last` (included).
void simplifyRange(const Loop& pts, size_t first, size_t last, double tol, Loop& out) {
    double worst = -1.0;
    size_t worstIndex = first;
    for (size_t i = first + 1; i < last; ++i) {
        const double d = pointSegmentDist(pts[i], pts[first], pts[last]);
        if (d > worst) {
            worst = d;
            worstIndex = i;
        }
    }
    if (worst > tol) {
        simplifyRange(pts, first, worstIndex, tol, out);
        simplifyRange(pts, worstIndex, last, tol, out);
    } else {
        out.push_back(pts[last]);
    }
}

Loop simplifyLoop(const Loop& loop, double tol) {
    if (loop.size() < 4) {
        return loop;
    }

    // split at the vertex farthest from the first one, simplify both halves
    size_t far = 0;
    for (size_t i = 1; i < loop.size(); ++i) {
        if (dist(loop[i], loop[0]) > dist(loop[far], loop[0])) {
            far = i;
        }
    }

    Loop closed(loop);
    closed.push_back(loop[0]);

    Loop out{loop[0]};
    simplifyRange(closed, 0, far, tol, out);
    simplifyRange(closed, far, closed.size() - 1, tol, out);
    out.pop_back(); // the closing copy of loop[0]
    return out;
}

/**
 * @brief Every section edge at one height, hashed for ray tests: what a LiDAR ray would hit first.
 */
class Occluders {
public:
    void addLoop(const Loop& loop) {
        Bounds bounds = Bounds::of(loop[0]);
        for (const Vec2& p : loop) {
            bounds.add(p);
        }
        m_loops.emplace_back(&loop, bounds);
        for (size_t i = 0; i < loop.size(); ++i) {
            addEdge(loop[i], loop[(i + 1) % loop.size()]);
        }
    }

    /// An edge rays can't pass that isn't part of a solid (the wall lines).
    void addEdge(const Vec2& a, const Vec2& b) {
        const uint32_t index = static_cast<uint32_t>(m_edges.size());
        m_edges.emplace_back(a, b);
        forCells(a, b, [&](const Key& k) { m_grid[k].push_back(index); });
    }

    /// True if segment pq crosses any edge (past its very start).
    bool blocked(const Vec2& p, const Vec2& q) const {
        const Vec2 r{q.x - p.x, q.y - p.y};
        bool hit = false;
        forCells(p, q, [&](const Key& k) {
            const auto it = m_grid.find(k);
            if (hit || it == m_grid.end()) {
                return;
            }
            for (uint32_t index : it->second) {
                const auto& [a, b] = m_edges[index];
                const Vec2 s{b.x - a.x, b.y - a.y};
                const double denom = r.x * s.y - r.y * s.x;
                if (std::abs(denom) < 1e-12) {
                    continue; // parallel
                }
                const Vec2 qp{a.x - p.x, a.y - p.y};
                const double t = (qp.x * s.y - qp.y * s.x) / denom;
                const double u = (qp.x * r.y - qp.y * r.x) / denom;
                if (t > 1e-9 && t <= 1.0 && u >= 0.0 && u <= 1.0) {
                    hit = true;
                    return;
                }
            }
        });
        return hit;
    }

    /// True if p is inside any solid's outline (a face flush against another part).
    bool insideAny(const Vec2& p) const {
        for (const auto& [loop, b] : m_loops) {
            if (b.contains(p) && pointInLoop(p, *loop)) {
                return true;
            }
        }
        return false;
    }

private:
    static constexpr double CELL_IN = 1.0;

    /// Calls f for every grid cell in the bounding box of ab.
    template <typename F>
    static void forCells(const Vec2& a, const Vec2& b, F&& f) {
        const Key lo = cellOf({std::min(a.x, b.x), std::min(a.y, b.y)}, CELL_IN);
        const Key hi = cellOf({std::max(a.x, b.x), std::max(a.y, b.y)}, CELL_IN);
        for (int64_t x = lo.x; x <= hi.x; ++x) {
            for (int64_t y = lo.y; y <= hi.y; ++y) {
                f(Key{x, y});
            }
        }
    }

    std::vector<std::pair<const Loop*, Bounds>> m_loops;
    std::vector<std::pair<Vec2, Vec2>> m_edges;
    std::unordered_map<Key, std::vector<uint32_t>, KeyHash> m_grid;
};

/**
 * @brief Where a LiDAR can be: inside the wall lines.
 */
struct FieldBox {
    double halfWidthIn;

    bool contains(const Vec2& p) const { return std::abs(p.x) < halfWidthIn && std::abs(p.y) < halfWidthIn; }
};

/**
 * @brief A piece of a solid's outline is visible if a ray from it, straight out or at an angle, stays in the
 * field and hits nothing for rayIn. Faces turned away, covered by another part, or behind the walls drop out.
 */
bool pieceVisible(const Vec2& a, const Vec2& b, bool ccw, const Occluders& occ, const FieldBox& box, double rayIn) {
    const double len = dist(a, b);
    if (len <= 0.0) {
        return false;
    }
    // interior is on the left of a CCW loop, so outward is the right-hand normal
    const double sign = ccw ? 1.0 : -1.0;
    const Vec2 n{sign * (b.y - a.y) / len, -sign * (b.x - a.x) / len};
    const Vec2 start{0.5 * (a.x + b.x) + 1e-3 * n.x, 0.5 * (a.y + b.y) + 1e-3 * n.y};
    if (occ.insideAny({start.x + FLUSH_PROBE_IN * n.x, start.y + FLUSH_PROBE_IN * n.y})) {
        return false;
    }

    for (double deg : RAY_ANGLES_DEG) {
        const double c = std::cos(deg * std::acos(-1.0) / 180.0);
        const double s = std::sin(deg * std::acos(-1.0) / 180.0);
        const Vec2 end{start.x + rayIn * (c * n.x - s * n.y), start.y + rayIn * (s * n.x + c * n.y)};
        if (box.contains(end) && !occ.blocked(start, end)) {
            return true;
        }
    }
    return false;
}

double round3(double v) {
    return std::round(v * 1000.0) / 1000.0;
}

Vec2 round3(const Vec2& p) {
    return {round3(p.x), round3(p.y)};
}

/// True if any part of a loop's outline can be seen from inside the field. Edges are tested in short pieces.
bool outlineVisible(const Loop& loop, const Occluders& occ, const FieldBox& box, const SlicerOptions& options) {
    const bool ccw = signedArea(loop) > 0.0;
    for (size_t i = 0; i < loop.size(); ++i) {
        const Vec2& a = loop[i];
        const Vec2& b = loop[(i + 1) % loop.size()];
        const int parts = std::max(1, static_cast<int>(std::ceil(dist(a, b) / options.pieceIn)));
        for (int p = 0; p < parts; ++p) {
            const Vec2 from = lerp(a, b, static_cast<double>(p) / parts);
            const Vec2 to = lerp(a, b, static_cast<double>(p + 1) / parts);
            if (pieceVisible(from, to, ccw, occ, box, options.rayIn)) {
                return true;
            }
        }
    }
    return false;
}

/// The four inner wall faces, in the order and with the names field_overrides/*.yaml use.
std::vector<FieldShape> wallLines(const Perimeter& perimeter) {
    const double h = perimeter.halfWidthIn;
    const Vec2 sw{-h, -h}, se{h, -h}, ne{h, h}, nw{-h, h};
    const std::tuple<const char*, Vec2, Vec2> sides[] = {
        {"south_wall", sw, se}, {"east_wall", se, ne}, {"north_wall", ne, nw}, {"west_wall", nw, sw}};

    std::vector<FieldShape> walls;
    for (const auto& [name, a, b] : sides) {
        FieldShape wall;
        wall.name = name;
        wall.type = FieldShape::Type::Segment;
        wall.points = {a, b};
        walls.push_back(std::move(wall));
    }
    return walls;
}

FieldShape elementShape(const Loop& loop, double tolIn) {
    FieldShape shape;
    if (static_cast<int>(loop.size()) >= MIN_CIRCLE_VERTICES) {
        const Vec2 c = centroid(loop);
        double meanR = 0.0;
        for (const Vec2& p : loop) {
            meanR += dist(p, c) / loop.size();
        }
        // corners and edge midpoints both on the radius: a polygon with flat sides (octagon) fails at the midpoints
        double worst = 0.0;
        for (size_t i = 0; i < loop.size(); ++i) {
            const Vec2 mid = lerp(loop[i], loop[(i + 1) % loop.size()], 0.5);
            worst = std::max({worst, std::abs(dist(loop[i], c) - meanR), std::abs(dist(mid, c) - meanR)});
        }
        if (worst < tolIn) {
            shape.type = FieldShape::Type::Circle;
            shape.center = round3(c);
            shape.radius = round3(meanR);
            return shape;
        }
    }
    shape.type = FieldShape::Type::Polygon;
    for (const Vec2& p : loop) {
        shape.points.push_back(round3(p));
    }
    return shape;
}

/**
 * @brief Where a shape sorts for naming: its bounding box center snapped to NAME_GRID_IN.
 *
 * @param s The shape.
 * @return The snapped center, x then y.
 */
std::pair<int64_t, int64_t> nameOrder(const FieldShape& s) {
    Vec2 c = s.center;
    if (s.type != FieldShape::Type::Circle) {
        Bounds b = Bounds::of(s.points[0]);
        for (const Vec2& p : s.points) {
            b.add(p);
        }
        c = {0.5 * (b.minX + b.maxX), 0.5 * (b.minY + b.maxY)};
    }
    return {std::llround(c.x / NAME_GRID_IN), std::llround(c.y / NAME_GRID_IN)};
}

/// Points every SAMPLE_SPACING_IN along every shape of a section.
std::vector<Vec2> sampleSection(const FieldSection& section) {
    std::vector<Vec2> out;
    auto sampleEdge = [&](const Vec2& a, const Vec2& b) {
        const int steps = std::max(1, static_cast<int>(std::ceil(dist(a, b) / SAMPLE_SPACING_IN)));
        for (int i = 0; i <= steps; ++i) {
            out.push_back(lerp(a, b, static_cast<double>(i) / steps));
        }
    };

    for (const auto* shapes : {&section.walls, &section.elements}) {
        for (const FieldShape& s : *shapes) {
            if (s.type == FieldShape::Type::Segment) {
                sampleEdge(s.points[0], s.points[1]);
            } else if (s.type == FieldShape::Type::Polygon) {
                for (size_t i = 0; i < s.points.size(); ++i) {
                    sampleEdge(s.points[i], s.points[(i + 1) % s.points.size()]);
                }
            } else {
                const double twoPi = 2.0 * std::acos(-1.0);
                const int steps = std::max(8, static_cast<int>(std::ceil(twoPi * s.radius / SAMPLE_SPACING_IN)));
                for (int i = 0; i < steps; ++i) {
                    const double a = twoPi * i / steps;
                    out.push_back({s.center.x + s.radius * std::cos(a), s.center.y + s.radius * std::sin(a)});
                }
            }
        }
    }
    return out;
}

/// Largest distance from a point of `from` to its nearest point of `to`, capped just above cutoff.
double directedDistance(const std::vector<Vec2>& from, const std::vector<Vec2>& to, double cutoff) {
    if (from.empty()) {
        return 0.0;
    }
    if (to.empty()) {
        return std::numeric_limits<double>::infinity();
    }

    const double cell = std::max(cutoff, SAMPLE_SPACING_IN);
    std::unordered_map<Key, std::vector<Vec2>, KeyHash> grid;
    for (const Vec2& p : to) {
        grid[cellOf(p, cell)].push_back(p);
    }

    // compared squared, the square root is taken once at the end
    const double cutoff2 = cutoff * cutoff;
    double worst2 = 0.0;
    for (const Vec2& p : from) {
        const Key c = cellOf(p, cell);
        double best2 = std::numeric_limits<double>::infinity();
        for (int64_t dx = -1; dx <= 1; ++dx) {
            for (int64_t dy = -1; dy <= 1; ++dy) {
                const auto it = grid.find({c.x + dx, c.y + dy});
                if (it == grid.end()) {
                    continue;
                }
                for (const Vec2& q : it->second) {
                    best2 = std::min(best2, (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y));
                }
            }
        }
        worst2 = std::max(worst2, best2);
        if (worst2 > cutoff2) {
            break;
        }
    }
    return std::sqrt(worst2);
}

double thickness(const FieldBand& b) {
    return b.zMaxIn - b.zMinIn;
}

} // namespace

std::vector<std::vector<Vec2>> sectionLoops(
    const std::vector<Triangle>& triangles,
    double zIn,
    const SlicerOptions& options,
    size_t* openChains
) {
    // vertices exactly on the plane count as above it, consistently for every triangle sharing them
    auto above = [zIn](const Vec3& v) { return v.z >= zIn; };

    std::vector<std::pair<Vec2, Vec2>> segments;
    for (const Triangle& t : triangles) {
        const Vec3* v[3] = {&t.a, &t.b, &t.c};
        const bool up[3] = {above(t.a), above(t.b), above(t.c)};
        if (up[0] == up[1] && up[1] == up[2]) {
            continue;
        }

        Vec2 hits[2];
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            const int j = (i + 1) % 3;
            if (up[i] != up[j]) {
                hits[count++] = edgeCrossing(*v[i], *v[j], zIn);
            }
        }
        if (count != 2 || keyOf(hits[0], KEY_QUANTUM_IN) == keyOf(hits[1], KEY_QUANTUM_IN)) {
            continue;
        }

        // orient the segment so the triangle's outward normal is on its right, outlines then run CCW
        const Vec3 e1{t.b.x - t.a.x, t.b.y - t.a.y, t.b.z - t.a.z};
        const Vec3 e2{t.c.x - t.a.x, t.c.y - t.a.y, t.c.z - t.a.z};
        const double nx = e1.y * e2.z - e1.z * e2.y;
        const double ny = e1.z * e2.x - e1.x * e2.z;
        const double dx = hits[1].x - hits[0].x;
        const double dy = hits[1].y - hits[0].y;
        if (dy * nx - dx * ny < 0.0) {
            std::swap(hits[0], hits[1]);
        }
        segments.emplace_back(hits[0], hits[1]);
    }

    if (segments.empty()) {
        return {}; // most parts don't reach this height
    }

    // CAD exports can hold the same surface twice, so a repeated segment with the same direction is dropped.
    // If a segment is also there reversed it is a face shared by two touching solids and both are dropped.
    auto segmentKey = [](const std::pair<Vec2, Vec2>& s) {
        return SegmentKey{keyOf(s.first, KEY_QUANTUM_IN), keyOf(s.second, KEY_QUANTUM_IN)};
    };
    std::unordered_map<SegmentKey, size_t, SegmentKeyHash> firstCopy;
    std::vector<bool> dropped(segments.size(), false);
    for (size_t i = 0; i < segments.size(); ++i) {
        if (!firstCopy.emplace(segmentKey(segments[i]), i).second) {
            dropped[i] = true;
        }
    }
    for (const auto& entry : firstCopy) {
        const auto reversed = firstCopy.find({entry.first.b, entry.first.a});
        if (reversed != firstCopy.end()) {
            dropped[entry.second] = true;
            dropped[reversed->second] = true;
        }
    }
    size_t kept = 0;
    for (size_t i = 0; i < segments.size(); ++i) {
        if (!dropped[i]) {
            segments[kept++] = segments[i];
        }
    }
    segments.resize(kept);

    // chain segments end to start, a vertex shared by touching solids then can't turn the walk back
    std::unordered_map<Key, std::vector<size_t>, KeyHash> byStart;
    std::unordered_map<Key, std::vector<size_t>, KeyHash> byEnd;
    for (size_t i = 0; i < segments.size(); ++i) {
        byStart[keyOf(segments[i].first, KEY_QUANTUM_IN)].push_back(i);
        byEnd[keyOf(segments[i].second, KEY_QUANTUM_IN)].push_back(i);
    }

    std::vector<bool> used(segments.size(), false);
    auto takeFrom = [&](std::unordered_map<Key, std::vector<size_t>, KeyHash>& index, const Vec2& at,
                        bool forward) -> std::optional<Vec2> {
        const auto it = index.find(keyOf(at, KEY_QUANTUM_IN));
        if (it == index.end()) {
            return std::nullopt;
        }
        for (size_t j : it->second) {
            if (!used[j]) {
                used[j] = true;
                return forward ? segments[j].second : segments[j].first;
            }
        }
        return std::nullopt;
    };

    std::vector<std::deque<Vec2>> chains;
    for (size_t i = 0; i < segments.size(); ++i) {
        if (used[i]) {
            continue;
        }
        used[i] = true;
        std::deque<Vec2> chain{segments[i].first, segments[i].second};
        while (auto next = takeFrom(byStart, chain.back(), true)) {
            chain.push_back(*next);
            if (keyOf(chain.back(), KEY_QUANTUM_IN) == keyOf(chain.front(), KEY_QUANTUM_IN)) {
                break;
            }
        }
        if (!(keyOf(chain.back(), KEY_QUANTUM_IN) == keyOf(chain.front(), KEY_QUANTUM_IN))) {
            while (auto prev = takeFrom(byEnd, chain.front(), false)) {
                chain.push_front(*prev);
                if (keyOf(chain.back(), KEY_QUANTUM_IN) == keyOf(chain.front(), KEY_QUANTUM_IN)) {
                    break;
                }
            }
        }
        chains.push_back(std::move(chain));
    }

    // join open chains whose ends nearly touch (small tessellation gaps between faces)
    auto isClosed = [](const std::deque<Vec2>& c) { return c.size() > 2 && dist(c.front(), c.back()) < JOIN_TOL_IN; };
    auto isOpen = [&](const std::deque<Vec2>& c) { return !c.empty() && !isClosed(c); };
    for (bool joined = true; joined;) {
        joined = false;
        for (size_t i = 0; i < chains.size() && !joined; ++i) {
            for (size_t j = 0; j < chains.size() && !joined && isOpen(chains[i]); ++j) {
                auto& a = chains[i];
                auto& b = chains[j];
                if (i == j || !isOpen(b)) {
                    continue;
                }
                if (dist(a.back(), b.front()) < JOIN_TOL_IN) {
                    a.insert(a.end(), b.begin(), b.end());
                } else if (dist(a.back(), b.back()) < JOIN_TOL_IN) {
                    a.insert(a.end(), b.rbegin(), b.rend());
                } else {
                    continue;
                }
                b.clear();
                joined = true;
            }
        }
    }

    std::vector<Loop> loops;
    for (auto& chain : chains) {
        if (chain.empty()) {
            continue;
        }
        if (!isClosed(chain)) {
            // still open so it isn't a solid's boundary and is dropped
            if (openChains) {
                ++*openChains;
            }
            continue;
        }
        chain.pop_back(); // same point as the front
        Loop loop = simplifyLoop({chain.begin(), chain.end()}, options.simplifyIn);
        if (loop.size() >= 3 && std::abs(signedArea(loop)) >= options.minLoopAreaIn2) {
            loops.push_back(std::move(loop));
        }
    }
    return loops;
}

FieldSection sectionAt(const FieldModel& model, double zIn, const SlicerOptions& options) {
    const auto& sources = model.elements;
    std::vector<std::vector<Loop>> elementLoops(sources.size());
    size_t openChains = 0;
    for (size_t s = 0; s < sources.size(); ++s) {
        std::vector<Loop> loops;
        for (const auto& part : sources[s].parts) {
            std::vector<Loop> partLoops = sectionLoops(part, zIn, options, &openChains);
            loops.insert(loops.end(), partLoops.begin(), partLoops.end());
        }

        // drop holes and parts hidden inside another part of the same element
        std::vector<double> areas;
        for (const Loop& loop : loops) {
            areas.push_back(std::abs(signedArea(loop)));
        }
        for (size_t i = 0; i < loops.size(); ++i) {
            bool inside = false;
            for (size_t j = 0; j < loops.size() && !inside; ++j) {
                inside = j != i && areas[j] > areas[i] && pointInLoop(loops[i][0], loops[j]);
            }
            if (!inside) {
                elementLoops[s].push_back(loops[i]);
            }
        }
    }

    FieldSection section;
    section.openChains = openChains;
    const bool belowWallTop = zIn < model.perimeter.heightIn;
    if (belowWallTop) {
        section.walls = wallLines(model.perimeter);
    }

    // loops are final now, so the occluders can point at them; walls block rays from parts outside
    Occluders occ;
    for (const FieldShape& wall : section.walls) {
        occ.addEdge(wall.points[0], wall.points[1]);
    }
    for (const auto& loops : elementLoops) {
        for (const Loop& loop : loops) {
            occ.addLoop(loop);
        }
    }
    const FieldBox box{belowWallTop ? model.perimeter.halfWidthIn : std::numeric_limits<double>::infinity()};

    for (size_t s = 0; s < sources.size(); ++s) {
        std::vector<FieldShape> shapes;
        for (const Loop& loop : elementLoops[s]) {
            if (outlineVisible(loop, occ, box, options)) {
                shapes.push_back(elementShape(loop, options.circleTolIn));
            }
        }

        // names are numbered by position, so they don't change when a loop keeps a different vertex count
        std::stable_sort(shapes.begin(), shapes.end(), [](const FieldShape& l, const FieldShape& r) {
            return nameOrder(l) < nameOrder(r);
        });
        for (size_t i = 0; i < shapes.size(); ++i) {
            shapes[i].name = sources[s].name + "_" + std::to_string(i);
            section.elements.push_back(std::move(shapes[i]));
        }
    }
    return section;
}

double sectionDistance(const FieldSection& a, const FieldSection& b, double cutoffIn) {
    const std::vector<Vec2> pa = sampleSection(a);
    const std::vector<Vec2> pb = sampleSection(b);
    const double ab = directedDistance(pa, pb, cutoffIn);
    return ab > cutoffIn ? ab : std::max(ab, directedDistance(pb, pa, cutoffIn));
}

std::vector<FieldBand> buildBands(const FieldModel& model, const SlicerOptions& options) {
    // the map stops at the wall top
    const double top = model.perimeter.heightIn;
    std::vector<double> heights;
    for (const auto& source : model.elements) {
        for (const auto& part : source.parts) {
            for (const Triangle& t : part) {
                for (const Vec3* v : {&t.a, &t.b, &t.c}) {
                    if (v->z > 0.0) {
                        heights.push_back(std::round(v->z * 100.0) / 100.0);
                    }
                }
            }
        }
    }
    if (top <= 0.0) {
        return {};
    }
    std::sort(heights.begin(), heights.end());

    // critical heights (vertex heights), at least minBand apart, top kept exactly
    std::vector<double> cuts{0.0};
    for (double z : heights) {
        if (z <= top && z - cuts.back() >= options.minBandIn) {
            cuts.push_back(z);
        }
    }
    if (cuts.back() < top) {
        if (top - cuts.back() < options.minBandIn && cuts.size() > 1) {
            cuts.back() = top;
        } else {
            cuts.push_back(top);
        }
    }

    // split long intervals so sloped faces are seen changing
    std::vector<double> edges{cuts[0]};
    for (size_t i = 1; i < cuts.size(); ++i) {
        const int parts = std::max(1, static_cast<int>(std::ceil((cuts[i] - cuts[i - 1]) / options.maxStepIn)));
        for (int p = 1; p <= parts; ++p) {
            edges.push_back(cuts[i - 1] + (cuts[i] - cuts[i - 1]) * p / parts);
        }
    }

    // one section per interval, merged into the band below while it matches that band's first section
    std::vector<FieldBand> bands;
    for (size_t i = 1; i < edges.size(); ++i) {
        FieldSection section = sectionAt(model, 0.5 * (edges[i - 1] + edges[i]), options);
        if (!bands.empty() && sectionDistance(bands.back().section, section, options.tolIn) <= options.tolIn) {
            bands.back().zMaxIn = edges[i];
        } else {
            bands.push_back({edges[i - 1], edges[i], std::move(section)});
        }
    }

    // bands thinner than minSlice join the neighbour whose section is closest, thinnest first. Distances are
    // capped at the field diagonal, no two in-field shapes are farther apart
    const double far = 2.0 * std::sqrt(2.0) * model.perimeter.halfWidthIn;
    while (bands.size() > 1) {
        const size_t thin = static_cast<size_t>(
            std::min_element(bands.begin(), bands.end(),
                             [](const FieldBand& l, const FieldBand& r) { return thickness(l) < thickness(r); }) -
            bands.begin());
        if (thickness(bands[thin]) >= options.minSliceIn) {
            break;
        }

        // if the band is first or last it joins its only neighbour
        size_t intoIndex = thin == 0 ? 1 : thin - 1;
        if (thin > 0 && thin + 1 < bands.size()) {
            const double below = sectionDistance(bands[thin - 1].section, bands[thin].section, far);
            const double above = sectionDistance(bands[thin + 1].section, bands[thin].section, far);
            intoIndex = below <= above ? thin - 1 : thin + 1;
        }
        FieldBand& into = bands[intoIndex];
        into.zMinIn = std::min(into.zMinIn, bands[thin].zMinIn);
        into.zMaxIn = std::max(into.zMaxIn, bands[thin].zMaxIn);
        bands.erase(bands.begin() + static_cast<std::ptrdiff_t>(thin));

        // the absorbing band may now match a neighbour; the thicker band's section is kept
        for (size_t i = 1; i < bands.size(); ++i) {
            if (sectionDistance(bands[i - 1].section, bands[i].section, options.tolIn) <= options.tolIn) {
                if (thickness(bands[i - 1]) < thickness(bands[i])) {
                    bands[i - 1].section = std::move(bands[i].section);
                }
                bands[i - 1].zMaxIn = bands[i].zMaxIn;
                bands.erase(bands.begin() + static_cast<std::ptrdiff_t>(i));
                --i;
            }
        }
    }

    for (auto& band : bands) {
        band.zMinIn = std::round(band.zMinIn * 100.0) / 100.0;
        band.zMaxIn = std::round(band.zMaxIn * 100.0) / 100.0;
    }
    return bands;
}

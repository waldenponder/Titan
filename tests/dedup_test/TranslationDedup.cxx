#include "TranslationDedup.hxx"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace translation_dedup {
namespace {
enum class Verdict { Same, Different, Unknown };
using Sizes = std::array<double, 3>;
using Polygon = std::vector<gp_Pnt>;

int dimension(TopAbs_ShapeEnum type) {
    switch (type) {
    case TopAbs_VERTEX: return 0;
    case TopAbs_EDGE: case TopAbs_WIRE: return 1;
    case TopAbs_FACE: case TopAbs_SHELL: return 2;
    case TopAbs_SOLID: case TopAbs_COMPSOLID: return 3;
    default: return -1;
    }
}

// Keep wires, shells and solids intact for the boolean algorithm. Unpack
// compounds so that a loose edge or vertex in a mixed assembly is checked too.
bool collectParts(const TopoDS_Shape& s, std::vector<TopoDS_Shape>& parts, int& maxDim) {
    if (s.ShapeType() == TopAbs_COMPOUND) {
        for (TopoDS_Iterator it(s); it.More(); it.Next())
            if (!collectParts(it.Value(), parts, maxDim)) return false;
        return true;
    }
    const int dim = dimension(s.ShapeType());
    if (dim < 0) return false;
    if (s.ShapeType() == TopAbs_EDGE && BRep_Tool::Degenerated(TopoDS::Edge(s))) return false;
    if (s.ShapeType() != TopAbs_VERTEX && !TopoDS_Iterator(s).More()) return false;
    parts.push_back(s);
    maxDim = std::max(maxDim, dim);
    return true;
}

// A bounded planar face with exactly one closed loop of straight edges.
// Count every occurrence, including seams, before trusting WireExplorer.
Polygon polygonOf(const TopoDS_Shape& faceShape) {
    const auto face = TopoDS::Face(faceShape.Oriented(TopAbs_FORWARD));
    if (BRepAdaptor_Surface(face).GetType() != GeomAbs_Plane) return {};
    TopoDS_Iterator child(face);
    if (!child.More() || child.Value().ShapeType() != TopAbs_WIRE) return {};
    const auto wire = TopoDS::Wire(child.Value());
    child.Next();
    if (child.More() || !BRep_Tool::IsClosed(wire)) return {};
    std::size_t count = 0;
    for (TopoDS_Iterator edges(wire); edges.More(); edges.Next()) {
        const auto edge = TopoDS::Edge(edges.Value());
        if (BRep_Tool::Degenerated(edge) || BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line)
            return {};
        ++count;
    }
    Polygon polygon;
    polygon.reserve(count);
    for (BRepTools_WireExplorer it(wire); it.More(); it.Next())
        polygon.push_back(BRep_Tool::Pnt(it.CurrentVertex()));
    if (count < 3 || polygon.size() != count) return {};
    return polygon;
}

struct Descriptor {
    gp_Pnt center;
    Sizes extent{};
    int dim = -1;
    std::vector<TopoDS_Shape> parts;
    // Segment endpoints, one simple face loop, or every polyhedral solid face.
    // Curved faces and holes use the full B-rep fallback.
    std::vector<Polygon> boundary;
    // Maximum projection relative to the box center along (1,2,3)/sqrt(14).
    // Valid across different partitions of the same polyhedral boundary.
    double support = 0;
};

std::optional<Descriptor> describe(const TopoDS_Shape& s) {
    Descriptor d;
    if (s.IsNull() || !collectParts(s, d.parts, d.dim) || d.parts.empty()) return {};
    for (TopExp_Explorer it(s, TopAbs_FACE); it.More(); it.Next())
        if (!BRep_Tool::IsGeometric(TopoDS::Face(it.Current()))) return {};
    for (TopExp_Explorer it(s, TopAbs_EDGE); it.More(); it.Next()) {
        const auto& e = TopoDS::Edge(it.Current());
        if (!BRep_Tool::Degenerated(e) && !BRep_Tool::IsGeometric(e)) return {};
    }
    Bnd_Box box;
    BRepBndLib::AddOptimal(s, box, false, false);
    if (box.IsVoid() || box.IsOpen()) return {};
    double x, y, z, X, Y, Z;
    box.Get(x, y, z, X, Y, Z);
    d.extent = {X-x, Y-y, Z-z};
    for (double length : d.extent)
        if (!std::isfinite(length) || length < 0) return {};
    d.center.SetCoord(x + d.extent[0]/2, y + d.extent[1]/2, z + d.extent[2]/2);
    if (s.ShapeType() == TopAbs_EDGE) {
        const auto& edge = TopoDS::Edge(s);
        if (BRepAdaptor_Curve(edge).GetType() == GeomAbs_Line) {
            TopoDS_Vertex start, end;
            TopExp::Vertices(edge, start, end);
            if (!start.IsNull() && !end.IsNull())
                d.boundary.push_back({BRep_Tool::Pnt(start), BRep_Tool::Pnt(end)});
        }
    } else if (s.ShapeType() == TopAbs_FACE || s.ShapeType() == TopAbs_SOLID) {
        for (TopExp_Explorer it(s, TopAbs_FACE); it.More(); it.Next()) {
            if (it.Current().Orientation() == TopAbs_INTERNAL ||
                it.Current().Orientation() == TopAbs_EXTERNAL) { d.boundary.clear(); break; }
            auto poly = polygonOf(it.Current());
            if (poly.empty()) { d.boundary.clear(); break; }
            d.boundary.push_back(std::move(poly));
        }
    }
    if (!d.boundary.empty()) {
        d.support = -std::numeric_limits<double>::infinity();
        for (const auto& loop : d.boundary)
            for (const gp_Pnt& point : loop) {
                gp_Vec v(d.center, point);
                d.support = std::max(d.support, v.X()/std::sqrt(14.) +
                                      v.Y()*(2/std::sqrt(14.)) + v.Z()*(3/std::sqrt(14.)));
            }
    }
    return d;
}

bool sameLoop(const Polygon& a, const Polygon& b, const gp_Vec& shift, double tol) {
    if (a.size() != b.size()) return false;
    const std::size_t n = a.size();
    for (std::size_t start = 0; start < n; ++start) {
        if (!a[0].Translated(shift).IsEqual(b[start], tol)) continue;
        bool forward = true, reverse = true;
        for (std::size_t i = 1; i < n && (forward || reverse); ++i) {
            const gp_Pnt p = a[i].Translated(shift);
            forward = forward && p.IsEqual(b[(start + i) % n], tol);
            reverse = reverse && p.IsEqual(b[(start + n - i) % n], tol);
        }
        if (forward || reverse) return true;
    }
    return false;
}

bool sameBoundary(const Descriptor& a, const Descriptor& b, const gp_Vec& shift, double tol) {
    if (a.boundary.empty() || a.boundary.size() != b.boundary.size()) return false;
    if (a.boundary.size() == 1) return sameLoop(a.boundary[0], b.boundary[0], shift, tol);
    std::vector<bool> used(b.boundary.size());
    for (const auto& face : a.boundary) {
        std::size_t j = 0;
        while (j < used.size() && (used[j] || !sameLoop(face, b.boundary[j], shift, tol))) ++j;
        if (j == used.size()) return false;
        used[j] = true;
    }
    return true;
}

// Is every part of source covered by the union of cover? Cut away one
// eligible tool at a time. This also handles overlapping compound children.
Verdict covered(const std::vector<TopoDS_Shape>& source,
                const std::vector<TopoDS_Shape>& cover, double tol) {
    // Boolean CUT is regularized: each nonempty remainder has the source
    // dimension. Check explicitly, and retain the full remainder for the next tool.
    constexpr TopAbs_ShapeEnum basic[] = {TopAbs_VERTEX, TopAbs_EDGE, TopAbs_FACE, TopAbs_SOLID};
    for (const auto& part : source) {
        const int dim = dimension(part.ShapeType());
        TopoDS_Shape remaining = part;
        for (const auto& tool : cover) {
            if (dimension(tool.ShapeType()) < dim) continue;
            NCollection_List<TopoDS_Shape> objects, tools;
            objects.Append(remaining);
            tools.Append(tool);
            BRepAlgoAPI_Cut cut;
            cut.SetArguments(objects);
            cut.SetTools(tools);
            cut.SetNonDestructive(true);
            cut.SetRunParallel(false);
            cut.SetFuzzyValue(tol);
            cut.Build();
            if (!cut.IsDone() || cut.HasErrors() || cut.HasWarnings() || cut.Shape().IsNull())
                return Verdict::Unknown;
            remaining = cut.Shape();
            if (!TopExp_Explorer(remaining, basic[dim]).More()) {
                remaining.Nullify();
                break;
            }
        }
        if (!remaining.IsNull()) return Verdict::Different;
    }
    return Verdict::Same;
}

Verdict compare(const Descriptor& a, const Descriptor& b, const gp_Vec& shift, double tol) {
    if (!std::isfinite(shift.X()) || !std::isfinite(shift.Y()) || !std::isfinite(shift.Z()))
        return Verdict::Unknown;
    if (sameBoundary(a, b, shift, tol)) return Verdict::Same;
    if (a.parts.size() == 1 && b.parts.size() == 1 && a.dim == 0) {
        const auto p = BRep_Tool::Pnt(TopoDS::Vertex(a.parts.front())).Translated(shift);
        return p.IsEqual(BRep_Tool::Pnt(TopoDS::Vertex(b.parts.front())), tol)
            ? Verdict::Same : Verdict::Different;
    }
    gp_Trsf transform;
    transform.SetTranslation(shift);
    const TopLoc_Location location(transform);
    std::vector<TopoDS_Shape> moved;
    moved.reserve(a.parts.size());
    for (const auto& part : a.parts) moved.push_back(part.Moved(location));
    const Verdict first = covered(moved, b.parts, tol);
    return first == Verdict::Same ? covered(b.parts, moved, tol) : first;
}

struct Key {
    std::array<std::int64_t, 3> cell;
    int dim;
    bool operator==(const Key& b) const { return dim == b.dim && cell == b.cell; }
};
struct KeyHash {
    std::size_t operator()(const Key& k) const {
        std::size_t h = static_cast<std::size_t>(k.dim);
        for (auto v : k.cell)
            h ^= std::hash<std::int64_t>{}(v) + 0x9e3779b9u + (h << 6) + (h >> 2);
        return h;
    }
};
Key keyFor(const Descriptor& d, double width) {
    Key k{{}, d.dim};
    // Cap huge quotients before integer conversion; this only creates more
    // candidates. Raw extents and geometry still decide the result.
    for (int j = 0; j < 3; ++j)
        k.cell[j] = static_cast<std::int64_t>(std::min(d.extent[j] / width, 0x1p50));
    return k;
}
struct Representative { std::size_t input; Descriptor d; };

// In crowded size buckets avoid scanning every polygon with the same XYZ box.
// When the query is curved, all representatives stay eligible.
struct Bucket {
    static constexpr std::size_t threshold = 16;
    std::vector<std::size_t> all, general;
    std::multimap<double, std::size_t> bySupport;

    void insert(std::size_t id, const std::vector<Representative>& reps) {
        all.push_back(id);
        if (all.size() < threshold) return;
        const auto index = [&](std::size_t i) {
            const auto& d = reps[i].d;
            if (d.boundary.empty()) general.push_back(i);
            else bySupport.emplace(d.support, i);
        };
        if (all.size() == threshold) {
            for (auto i : all) index(i);
        } else index(id);
    }
};
} // namespace

std::vector<Match> deduplicate(const std::vector<TopoDS_Shape>& shapes, double tolerance) {
    if (!(tolerance >= Precision::Confusion()) || !std::isfinite(8 * tolerance))
        throw std::invalid_argument("tolerance must be finite, >= Precision::Confusion(), and usable in model units");
    const double slack = 4 * tolerance; // Two extrema, plus bounding-algorithm error.
    const double width = 2 * slack;
    std::unordered_map<Key, Bucket, KeyHash> buckets;
    std::vector<Representative> representatives;
    std::vector<Match> result;
    result.reserve(shapes.size());
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        Match match{i, gp_Vec(0, 0, 0), Status::Representative};
        std::optional<Descriptor> d;
        try { d = describe(shapes[i]); }
        catch (const Standard_Failure&) { /* unusable geometry */ }
        if (!d) {
            match.status = Status::Unresolved;
            result.push_back(match);
            continue;
        }
        const Key key = keyFor(*d, width);
        bool inconclusive = false;
        auto visit = [&](const Key& neighbor) {
            auto it = buckets.find(neighbor);
            if (it == buckets.end()) return;
            const auto test = [&](std::size_t id) {
                const Representative& rep = representatives[id];
                if (rep.input >= match.representative) return;
                bool close = true;
                for (int j = 0; j < 3; ++j)
                    close = close && std::abs(rep.d.extent[j] - d->extent[j]) <= slack;
                if (!close) return;
                if (!d->boundary.empty() && !rep.d.boundary.empty() &&
                    std::abs(d->support - rep.d.support) > slack) return;
                const gp_Vec shift(rep.d.center, d->center);
                Verdict verdict = Verdict::Unknown;
                try { verdict = compare(rep.d, *d, shift, tolerance); }
                catch (const Standard_Failure&) { /* keep both if inconclusive */ }
                if (verdict == Verdict::Same) {
                    match = {rep.input, shift, Status::Duplicate};
                }
                inconclusive |= verdict == Verdict::Unknown;
            };
            const auto& bucket = it->second;
            if (bucket.all.size() < Bucket::threshold || d->boundary.empty()) {
                for (auto id : bucket.all) {
                    if (representatives[id].input >= match.representative) break;
                    test(id);
                }
            } else {
                for (auto id : bucket.general) test(id);
                const auto end = bucket.bySupport.upper_bound(d->support + slack);
                for (auto p = bucket.bySupport.lower_bound(d->support - slack); p != end; ++p)
                    test(p->second);
            }
        };
        visit(key);
        if (match.representative != 0) {
            for (int x = -1; x <= 1; ++x)
                for (int y = -1; y <= 1; ++y)
                    for (int z = -1; z <= 1; ++z)
                        if (x || y || z)
                            visit({{key.cell[0]+x, key.cell[1]+y, key.cell[2]+z}, key.dim});
        }
        if (match.representative == i) {
            if (inconclusive) match.status = Status::Unresolved;
            representatives.push_back({i, std::move(*d)});
            buckets[key].insert(representatives.size()-1, representatives);
        }
        result.push_back(match);
    }
    return result;
}
} // namespace translation_dedup

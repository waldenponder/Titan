#include "ShapeDeduplicator.h"

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <BinTools_Curve2dSet.hxx>
#include <BinTools_ShapeSet.hxx>
#include <Bnd_Box.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BezierSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <IMeshData_Status.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#ifdef TITAN_USE_TBB
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#else
#include <OSD_Parallel.hxx>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{
using Index = std::size_t;
using BucketKey = std::array<int, 10>;

// The OCCT thread pool is used only when TITAN_USE_TBB is explicitly disabled.
template <class Function> void ParallelFor(Index count, Index grain, const Function& visit)
{
    if (count == 0) return;
#ifdef TITAN_USE_TBB
    tbb::parallel_for(tbb::blocked_range<Index>(0, count, grain),
                      [&](const tbb::blocked_range<Index>& range) {
                          for (Index i = range.begin(); i != range.end(); ++i) visit(i);
                      });
#else
    const Index blocks = 1 + (count - 1) / grain;
    if (blocks > static_cast<Index>((std::numeric_limits<int>::max)()))
    {
        for (Index i = 0; i < count; ++i) visit(i);
        return;
    }
    OSD_Parallel::For(0, static_cast<int>(blocks), [&](int block) {
        const Index start = block * grain;
        const Index end = (std::min)(start + grain, count);
        for (Index i = start; i < end; ++i) visit(i);
    });
#endif
}

struct Feature
{
    bool usable = false;
    bool premeshed = false;
    bool unsafe = false;
    BucketKey key{};
    gp_Pnt localAnchor;
    gp_Pnt worldAnchor;
    std::array<double, 3> lo{}, hi{};
};

struct GeometrySignature
{
    std::vector<int> topology;
    std::vector<gp_Pnt> points; // world coordinates, never quantized
    std::vector<gp_Vec> normals;
    std::vector<double> parameters; // exact intrinsic parameters, including weights
    std::string trims;              // UV curves of non-planar faces, including both seam occurrences
};

struct Signature
{
    std::string exact;
    std::unique_ptr<GeometrySignature> geometry;
};

bool Finite(const gp_Pnt& p)
{
    return std::isfinite(p.X()) && std::isfinite(p.Y()) && std::isfinite(p.Z());
}

bool Bounded(double a, double b)
{
    return std::isfinite(a) && std::isfinite(b) && a <= b && std::abs(a) < 1e100 && std::abs(b) < 1e100;
}

bool GetBox(const TopoDS_Shape& s, std::array<double, 3>& lo, std::array<double, 3>& hi)
{
    Bnd_Box box;
    BRepBndLib::AddOptimal(s, box, Standard_False, Standard_False);
    if (box.IsVoid() || box.IsOpen()) return false;
    box.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    for (int k = 0; k < 3; ++k)
        if (!Bounded(lo[k], hi[k])) return false;
    return true;
}

// Reserve rounding headroom for translation, composition of Locations and comparison.
// Reject uncertain coordinates instead of enlarging the caller's tolerance.
bool SafeScale(double value, double tol)
{
    return std::isfinite(value) && std::abs(value) * (16 * std::numeric_limits<double>::epsilon()) <= tol;
}

bool SafePoint(const gp_Pnt& point, double tol)
{
    return SafeScale(point.X(), tol) && SafeScale(point.Y(), tol) && SafeScale(point.Z(), tol);
}

Feature ExtractFeature(const TopoDS_Shape& shape, double tol)
{
    Feature f;
    if (shape.IsNull()) return f;
    const auto& root = shape.Location().Transformation();
    for (int k = 1; k <= 3; ++k)
        if (!SafeScale(root.Value(k, 4), tol))
        {
            f.unsafe = true;
            return f;
        }
    f.key[8] = static_cast<int>(shape.ShapeType());
    f.key[9] = static_cast<int>(shape.Orientation());
    // Skip pre-meshed geometry: a BRep-only comparison is not sufficient there.
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, all);
    Bnd_Box vertices;
    for (int i = 1; i <= all.Extent(); ++i)
    {
        const TopoDS_Shape& s = all(i);
        const int t = static_cast<int>(s.ShapeType());
        if (t < 0 || t >= 8) return f;
        ++f.key[t];
        if (s.ShapeType() == TopAbs_VERTEX) vertices.Add(BRep_Tool::Pnt(TopoDS::Vertex(s)));
        if (s.ShapeType() == TopAbs_FACE)
        {
            TopLoc_Location loc;
            const auto face = TopoDS::Face(s);
            if (!BRep_Tool::Triangulation(face, loc).IsNull())
            {
                f.premeshed = true;
                return f;
            }
            if (BRep_Tool::Surface(face, loc).IsNull()) return f;
        }
        if (s.ShapeType() == TopAbs_EDGE)
        {
            const TopoDS_Edge e = TopoDS::Edge(s);
            TopLoc_Location polyLoc;
            Handle(Poly_PolygonOnTriangulation) polygon;
            Handle(Poly_Triangulation) tri;
            BRep_Tool::PolygonOnTriangulation(e, polygon, tri, polyLoc);
            if (!polygon.IsNull() || !BRep_Tool::Polygon3D(e, polyLoc).IsNull())
            {
                f.premeshed = true;
                return f;
            }
            if (!BRep_Tool::Degenerated(e))
            {
                TopLoc_Location l;
                double a, b;
                if (BRep_Tool::Curve(e, l, a, b).IsNull()) return f;
            }
        }
    }
    // Vertex bounds are only a rejection filter. OCCT 7.5 AddOptimal on a
    // translated spline may return different extrema even for the same surface.
    if (!vertices.IsVoid())
        vertices.Get(f.lo[0], f.lo[1], f.lo[2], f.hi[0], f.hi[1], f.hi[2]);
    else if (!GetBox(shape, f.lo, f.hi))
        return f;
    for (int k = 0; k < 3; ++k)
        if (!Bounded(f.lo[k], f.hi[k]) || !SafeScale(f.lo[k], tol) || !SafeScale(f.hi[k], tol) ||
            !SafeScale(f.hi[k] - f.lo[k], tol))
        {
            f.unsafe = true;
            return f;
        }

    // Find an anchor in the root TShape coordinate system, before its Location.
    // The first vertex gives deterministic translation covariance for ordered BReps.
    const TopoDS_Shape local = shape.Located(TopLoc_Location());
    if (local.ShapeType() == TopAbs_VERTEX)
        f.localAnchor = BRep_Tool::Pnt(TopoDS::Vertex(local));
    else
    {
        TopExp_Explorer ex(local, TopAbs_VERTEX);
        if (ex.More())
            f.localAnchor = BRep_Tool::Pnt(TopoDS::Vertex(ex.Current()));
        else
        {
            std::array<double, 3> l{}, h{};
            if (!GetBox(local, l, h)) return f;
            f.localAnchor.SetCoord(l[0] + (h[0] - l[0]) * 0.5, l[1] + (h[1] - l[1]) * 0.5,
                                   l[2] + (h[2] - l[2]) * 0.5);
        }
    }
    f.worldAnchor = f.localAnchor.Transformed(shape.Location().Transformation());
    f.unsafe = !SafePoint(f.localAnchor, tol) || !SafePoint(f.worldAnchor, tol);
    f.usable = !f.unsafe;
    return f;
}

// Exact comparison of the normalized BRep representation, excluding mesh data.
// No hash collision is accepted as equality: the full binary strings are compared.
// Keeping the root linear transform in the key avoids accidental rotation matching.
std::string MakeExactSignature(const TopoDS_Shape& shape, const Feature& f)
{
    const TopoDS_Shape local = shape.Located(TopLoc_Location());
    gp_Trsf toOrigin;
    toOrigin.SetTranslation(gp_Vec(f.localAnchor, gp_Pnt(0, 0, 0)));
    // Copy geometry, do not merely put the inverse translation into Location.
    BRepBuilderAPI_Transform transform(local, toOrigin, Standard_True);
    if (!transform.IsDone() || transform.Shape().IsNull()) return {};
    std::ostringstream stream(std::ios::out | std::ios::binary);
    const gp_Trsf& root = shape.Location().Transformation();
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 3; ++c)
        {
            double v = root.Value(r, c);
            if (!std::isfinite(v)) return {};
            if (v == 0.0) v = 0.0; // canonicalize signed zero
            stream.write(reinterpret_cast<const char*>(&v), sizeof(v));
        }
    // OCCT 7.5: BinTools::Write always includes triangulation.
    // Use the underlying shape set explicitly, excluding mesh data.
    BinTools_ShapeSet shapeSet(Standard_False);
    shapeSet.SetFormatNb(3);
    shapeSet.Add(transform.Shape());
    shapeSet.Write(stream);
    shapeSet.Write(transform.Shape(), stream);
    return stream.good() ? stream.str() : std::string{};
}

bool AddPoint(GeometrySignature& sig, const gp_Pnt& p)
{
    if (!Finite(p)) return false;
    sig.points.push_back(p);
    return true;
}

bool AddTolerance(GeometrySignature& sig, double value, double tolerance)
{
    // Loose or malformed BReps must not use the approximate path.
    if (!std::isfinite(value) || value < 0 || value > tolerance) return false;
    sig.parameters.push_back(value);
    return true;
}

// All points may move by a common translation. Directions, radii, knots,
// parameter ranges and weights must stay identical. In particular, matching
// spline control nets only makes sense when their basis functions agree.
template <class Axes> bool AddFrame(GeometrySignature& sig, const Axes& axes, const gp_Trsf& tr)
{
    for (const auto& dir : {axes.XDirection(), axes.YDirection(), axes.Direction()})
    {
        const gp_Vec v = gp_Vec(dir).Transformed(tr);
        sig.parameters.insert(sig.parameters.end(), {v.X(), v.Y(), v.Z()});
    }
    return AddPoint(sig, axes.Location().Transformed(tr));
}

template <class Spline> bool AddSurfaceNet(GeometrySignature& sig, const Spline& s, const gp_Trsf& tr)
{
    sig.topology.insert(sig.topology.end(), {s->UDegree(), s->VDegree(), s->NbUPoles(), s->NbVPoles(),
                                             s->IsUPeriodic(), s->IsVPeriodic()});
    for (int i = 1; i <= s->NbUPoles(); ++i)
        for (int j = 1; j <= s->NbVPoles(); ++j)
        {
            if (!AddPoint(sig, s->Pole(i, j).Transformed(tr))) return false;
            sig.parameters.push_back(s->Weight(i, j));
        }
    return true;
}

bool AddSurface(GeometrySignature& sig, const Handle(Geom_Surface) & surface, const gp_Trsf& tr)
{
    if (std::abs(tr.ScaleFactor()) != 1.0) return false;
    if (auto s = Handle(Geom_BSplineSurface)::DownCast(surface))
    {
        sig.topology.insert(sig.topology.end(), {1, s->NbUKnots(), s->NbVKnots()});
        for (int i = 1; i <= s->NbUKnots(); ++i)
        {
            sig.parameters.push_back(s->UKnot(i));
            sig.topology.push_back(s->UMultiplicity(i));
        }
        for (int i = 1; i <= s->NbVKnots(); ++i)
        {
            sig.parameters.push_back(s->VKnot(i));
            sig.topology.push_back(s->VMultiplicity(i));
        }
        return AddSurfaceNet(sig, s, tr);
    }
    if (auto s = Handle(Geom_BezierSurface)::DownCast(surface))
    {
        sig.topology.push_back(2);
        return AddSurfaceNet(sig, s, tr);
    }
    if (auto s = Handle(Geom_CylindricalSurface)::DownCast(surface))
    {
        sig.topology.push_back(3);
        sig.parameters.push_back(s->Radius());
    }
    else if (auto s = Handle(Geom_ConicalSurface)::DownCast(surface))
    {
        sig.topology.push_back(4);
        sig.parameters.insert(sig.parameters.end(), {s->RefRadius(), s->SemiAngle()});
    }
    else if (auto s = Handle(Geom_SphericalSurface)::DownCast(surface))
    {
        sig.topology.push_back(5);
        sig.parameters.push_back(s->Radius());
    }
    else if (auto s = Handle(Geom_ToroidalSurface)::DownCast(surface))
    {
        sig.topology.push_back(6);
        sig.parameters.insert(sig.parameters.end(), {s->MajorRadius(), s->MinorRadius()});
    }
    else
        return false;
    return AddFrame(sig, Handle(Geom_ElementarySurface)::DownCast(surface)->Position(), tr);
}

template <class Spline> bool AddCurveNet(GeometrySignature& sig, const Spline& c, const gp_Trsf& tr)
{
    sig.topology.insert(sig.topology.end(), {c->Degree(), c->NbPoles(), c->IsPeriodic()});
    for (int i = 1; i <= c->NbPoles(); ++i)
    {
        if (!AddPoint(sig, c->Pole(i).Transformed(tr))) return false;
        sig.parameters.push_back(c->Weight(i));
    }
    return true;
}

bool AddCurve(GeometrySignature& sig, const Handle(Geom_Curve) & curve, const gp_Trsf& tr, double a,
              double b, double tol)
{
    if (std::abs(tr.ScaleFactor()) != 1.0) return false;
    if (curve->IsInstance(STANDARD_TYPE(Geom_Line)))
    {
        sig.topology.push_back(0);
        const gp_Pnt p = curve->Value(a).Transformed(tr);
        const gp_Pnt q = curve->Value(b).Transformed(tr);
        return AddPoint(sig, p) && AddPoint(sig, q) && p.Distance(q) > tol;
    }
    sig.parameters.insert(sig.parameters.end(), {a, b});
    if (auto c = Handle(Geom_Circle)::DownCast(curve))
    {
        sig.topology.push_back(1);
        sig.parameters.push_back(c->Radius());
        return AddFrame(sig, c->Position(), tr);
    }
    if (auto c = Handle(Geom_Ellipse)::DownCast(curve))
    {
        sig.topology.push_back(2);
        sig.parameters.insert(sig.parameters.end(), {c->MajorRadius(), c->MinorRadius()});
        return AddFrame(sig, c->Position(), tr);
    }
    if (auto c = Handle(Geom_BSplineCurve)::DownCast(curve))
    {
        sig.topology.insert(sig.topology.end(), {3, c->NbKnots()});
        for (int i = 1; i <= c->NbKnots(); ++i)
        {
            sig.parameters.push_back(c->Knot(i));
            sig.topology.push_back(c->Multiplicity(i));
        }
        return AddCurveNet(sig, c, tr);
    }
    if (auto c = Handle(Geom_BezierCurve)::DownCast(curve))
    {
        sig.topology.push_back(4);
        return AddCurveNet(sig, c, tr);
    }
    return false;
}

bool AddTrim(GeometrySignature& sig, const TopoDS_Edge& e, const TopoDS_Face& face,
             const Handle(Geom_Plane) & plane, const gp_Trsf& tr, double tol)
{
    if (!BRep_Tool::SameParameter(e) || !BRep_Tool::SameRange(e)) return false;
    double a, b;
    Standard_Boolean stored = Standard_False;
    const auto pc = BRep_Tool::CurveOnSurface(e, face, a, b, &stored);
    if (pc.IsNull() || !Bounded(a, b) || a == b) return false;
    sig.topology.push_back(static_cast<int>(e.Orientation()));
    if (!plane.IsNull())
    {
        const auto point = [&](double t) {
            const auto uv = pc->Value(t);
            return plane->Value(uv.X(), uv.Y()).Transformed(tr);
        };
        // An unstored pcurve is synthesized by OCCT from the 3D edge. The
        // full edge is checked separately; one projected point and the normal
        // establish the plane without relying on the projection's fitted radius.
        if (!stored)
        {
            sig.topology.push_back(3);
            return AddPoint(sig, point(a));
        }
        if (pc->IsInstance(STANDARD_TYPE(Geom2d_Line)))
        {
            sig.topology.push_back(0);
            const auto p = point(a), q = point(b);
            return AddPoint(sig, p) && AddPoint(sig, q) && p.Distance(q) > tol;
        }
        // Plane coordinates can have a different origin. Compare the conic's
        // world centre and its two full basis vectors, not just arc endpoints.
        auto conic = Handle(Geom2d_Conic)::DownCast(pc);
        if (conic.IsNull()) return false;
        if (auto c = Handle(Geom2d_Circle)::DownCast(pc))
        {
            sig.topology.push_back(1);
            sig.parameters.push_back(c->Radius());
        }
        else if (auto c = Handle(Geom2d_Ellipse)::DownCast(pc))
        {
            sig.topology.push_back(2);
            sig.parameters.insert(sig.parameters.end(), {c->MajorRadius(), c->MinorRadius()});
        }
        else
            return false;
        sig.parameters.insert(sig.parameters.end(), {a, b});
        const auto axes = conic->Position();
        const auto& frame = plane->Position();
        for (const auto& dir : {axes.XDirection(), axes.YDirection()})
        {
            gp_Vec v = gp_Vec(frame.XDirection()) * dir.X() + gp_Vec(frame.YDirection()) * dir.Y();
            v.Transform(tr);
            sig.parameters.insert(sig.parameters.end(), {v.X(), v.Y(), v.Z()});
        }
        return AddPoint(sig, plane->Value(axes.Location().X(), axes.Location().Y()).Transformed(tr));
    }
    sig.parameters.insert(sig.parameters.end(), {a, b});
    std::ostringstream stream(std::ios::out | std::ios::binary);
    BinTools_Curve2dSet::WriteCurve2d(pc, stream);
    if (!stream.good()) return false;
    const auto bytes = stream.str();
    if (bytes.empty() || bytes.size() > static_cast<Index>((std::numeric_limits<int>::max)())) return false;
    sig.topology.push_back(static_cast<int>(bytes.size()));
    sig.trims += bytes;
    return true;
}

bool AppendNode(const TopoDS_Shape& s, GeometrySignature& sig, TopTools_IndexedMapOfShape& visited,
                double tol)
{
    sig.topology.push_back(static_cast<int>(s.ShapeType()));
    sig.topology.push_back(static_cast<int>(s.Orientation()));
    sig.topology.push_back(s.Closed() ? 1 : 0);
    const int previous = visited.FindIndex(s);
    if (previous != 0)
    {
        sig.topology.push_back(previous);
        sig.topology.push_back(0); // shared subshape occurrence
        return true;
    }
    sig.topology.push_back(visited.Add(s));
    sig.topology.push_back(1); // first occurrence

    switch (s.ShapeType())
    {
    case TopAbs_VERTEX: {
        const auto v = TopoDS::Vertex(s);
        if (!AddTolerance(sig, BRep_Tool::Tolerance(v), tol) || !AddPoint(sig, BRep_Tool::Pnt(v)))
            return false;
        break;
    }
    case TopAbs_EDGE: {
        const auto e = TopoDS::Edge(s);
        if (!AddTolerance(sig, BRep_Tool::Tolerance(e), tol)) return false;
        sig.topology.push_back(BRep_Tool::SameParameter(e) ? 1 : 0);
        sig.topology.push_back(BRep_Tool::SameRange(e) ? 1 : 0);
        const bool degenerate = BRep_Tool::Degenerated(e);
        sig.topology.push_back(degenerate ? 1 : 0);
        TopLoc_Location loc;
        double a, b;
        const auto curve = BRep_Tool::Curve(e, loc, a, b);
        if (degenerate)
        {
            // Pole/apex: the face pcurve and vertex define the collapsed edge.
            if (!curve.IsNull()) return false;
        }
        else if (curve.IsNull() || !Bounded(a, b) || a == b ||
                 !AddCurve(sig, curve, loc.Transformation(), a, b, tol))
            return false;
        // A closed or degenerate edge may visit the same vertex twice.
        int vertices = 0;
        for (TopoDS_Iterator it(e, Standard_False, Standard_True); it.More(); it.Next())
            if (it.Value().ShapeType() == TopAbs_VERTEX) ++vertices;
        if (vertices != 2) return false;
        break;
    }
    case TopAbs_FACE: {
        const auto face = TopoDS::Face(s);
        TopLoc_Location loc;
        const auto surface = BRep_Tool::Surface(face, loc);
        const auto plane = Handle(Geom_Plane)::DownCast(surface);
        if (!AddTolerance(sig, BRep_Tool::Tolerance(face), tol)) return false;
        sig.topology.push_back(BRep_Tool::NaturalRestriction(face) ? 1 : 0);
        if (plane.IsNull())
        {
            if (!AddSurface(sig, surface, loc.Transformation())) return false;
        }
        else
        {
            sig.topology.push_back(0);
            gp_Pnt p;
            gp_Vec du, dv;
            plane->D1(0.0, 0.0, p, du, dv);
            du.Transform(loc.Transformation());
            dv.Transform(loc.Transformation());
            sig.normals.push_back(du.Crossed(dv).Normalized());
        }
        const auto forward = TopoDS::Face(face.Oriented(TopAbs_FORWARD));
        int edges = 0;
        for (TopExp_Explorer ex(forward, TopAbs_EDGE); ex.More(); ex.Next())
        {
            const auto e = TopoDS::Edge(ex.Current());
            if (!AddTrim(sig, e, forward, plane, loc.Transformation(), tol)) return false;
            ++edges;
        }
        if (edges == 0) return false;
        sig.topology.push_back(edges);
        break;
    }
    default:
        break;
    }
    // Local orientations, cumulative locations. Preserve order and shared topology.
    for (TopoDS_Iterator it(s, Standard_False, Standard_True); it.More(); it.Next())
        if (!AppendNode(it.Value(), sig, visited, tol)) return false;
    sig.topology.push_back(-1); // end of child list
    return true;
}

Signature BuildSignature(const TopoDS_Shape& shape, const Feature& f, double tol)
{
    Signature result;
    try
    {
        auto sig = std::make_unique<GeometrySignature>();
        TopTools_IndexedMapOfShape visited;
        if (AppendNode(shape, *sig, visited, tol) && !sig->points.empty())
        {
            for (const auto& point : sig->points)
                if (!SafePoint(point, tol)) return {};
            for (double x : sig->parameters)
                if (!std::isfinite(x)) return {};
            result.geometry = std::move(sig);
        }
        else
        {
            // Unsupported representations still require full binary equality.
            sig.reset();
            result.exact = MakeExactSignature(shape, f);
        }
    }
    catch (const Standard_Failure&)
    {
        return {};
    }
    return result;
}

bool BoxesMatch(const Feature& a, const Feature& b, const gp_Vec& delta, double tol)
{
    const double d[] = {delta.X(), delta.Y(), delta.Z()};
    for (int k = 0; k < 3; ++k)
    {
        if (!std::isfinite(d[k]) || std::abs((a.lo[k] + d[k]) - b.lo[k]) > tol ||
            std::abs((a.hi[k] + d[k]) - b.hi[k]) > tol)
            return false;
    }
    return true;
}

bool GeometryMatch(const GeometrySignature& a, const GeometrySignature& b, const gp_Vec& delta, double tol)
{
    if (a.topology != b.topology || a.points.size() != b.points.size() ||
        a.normals.size() != b.normals.size() || a.parameters != b.parameters || a.trims != b.trims)
        return false;
    for (Index k = 0; k < a.normals.size(); ++k)
        if ((a.normals[k] - b.normals[k]).Magnitude() > 1e-12) return false;
    for (Index k = 0; k < a.points.size(); ++k)
        if (a.points[k].Translated(delta).Distance(b.points[k]) > tol) return false;
    return true;
}

// Keep only fixed-size keys across the batch. Hashes never decide equality.
// A representative is rebuilt once per group, candidates once per comparison.
struct Fingerprint
{
    Index hash = 0;
    Index bytes = 0;
    double extent = 0;
    bool matched = false;
    bool capped = false;
};

Fingerprint Describe(const Signature& sig, const Feature& f)
{
    Fingerprint fp;
    if (!sig.geometry)
    {
        fp.hash = std::hash<std::string>{}(sig.exact);
        fp.bytes = sig.exact.size();
        fp.extent = f.hi[0] - f.lo[0];
        return fp;
    }
    const auto& g = *sig.geometry;
    fp.bytes = g.topology.size() * sizeof(int) + g.points.size() * sizeof(gp_Pnt) +
               g.normals.size() * sizeof(gp_Vec) + g.parameters.size() * sizeof(double) + g.trims.size();
    fp.hash = std::hash<std::string>{}(g.trims);
    auto combine = [&](Index x) { fp.hash ^= x + 0x9e3779b9U + (fp.hash << 6) + (fp.hash >> 2); };
    for (int x : g.topology) combine(std::hash<int>{}(x));
    for (double x : g.parameters) combine(std::hash<double>{}(x));
    // Include interior poles, not just boundary vertices. Each axis span can
    // change by at most 2*tol under a match, hence so can their average.
    auto low = g.points.front().XYZ(), high = low;
    for (const auto& p : g.points)
        for (int axis = 1; axis <= 3; ++axis)
        {
            low.SetCoord(axis, (std::min)(low.Coord(axis), p.Coord(axis)));
            high.SetCoord(axis, (std::max)(high.Coord(axis), p.Coord(axis)));
        }
    const auto span = high - low;
    fp.extent = (span.X() + span.Y() + span.Z()) / 3;
    return fp;
}

bool IsValid(const TopoDS_Shape& shape)
{
    try
    {
        return BRepCheck_Analyzer(shape).IsValid();
    }
    catch (const Standard_Failure&)
    {
        return false;
    }
}

bool Matches(const Signature& a, const Signature& b, const gp_Vec& delta, double tol)
{
    if (a.geometry && b.geometry) return GeometryMatch(*a.geometry, *b.geometry, delta, tol);
    return !a.exact.empty() && a.exact == b.exact;
}

void ProcessGroup(std::vector<Index>& ids, const std::vector<TopoDS_Shape>& input,
                  const std::vector<Feature>& features, std::vector<Fingerprint>& keys,
                  std::vector<TopoDS_Shape>& output, double tol)
{
    // Every candidate is compared directly with its original representative.
    // Never chain near matches. Limit pathological groups of almost identical parts.
    constexpr Index maxPasses = 64;
    for (Index pass = 0; ids.size() > 1 && pass < maxPasses; ++pass)
    {
        const Index r = ids.front();
        const auto& rf = features[r];
        const auto ref = BuildSignature(input[r], rf, tol);
        if ((ref.geometry || !ref.exact.empty()) && IsValid(input[r]))
        {
            const auto check = [&](Index k) {
                const Index i = ids[k + 1];
                const auto& f = features[i];
                const gp_Vec delta(rf.worldAnchor, f.worldAnchor);
                if (std::abs(keys[r].extent - keys[i].extent) > 2 * tol || !BoxesMatch(rf, f, delta, tol))
                    return;
                const auto sig = BuildSignature(input[i], f, tol);
                if (!Matches(ref, sig, delta, tol) || !IsValid(input[i])) return;
                try
                {
                    gp_Trsf t;
                    t.SetTranslation(delta);
                    auto instance = input[r].Moved(TopLoc_Location(t));
                    const auto placed = rf.localAnchor.Transformed(instance.Location().Transformation());
                    if (!Finite(placed) || placed.Distance(f.worldAnchor) > tol) return;
                    if (!input[i].IsPartner(input[r])) output[i] = std::move(instance);
                    keys[i].matched = true;
                }
                catch (const Standard_Failure&)
                {
                } // preserve original
            };
            if (ids.size() < 16)
                for (Index k = 0; k + 1 < ids.size(); ++k) check(k);
            else
                ParallelFor(ids.size() - 1, 4, check);
        }
        ids.erase(
            std::remove_if(ids.begin(), ids.end(), [&](Index i) { return i == r || keys[i].matched; }),
            ids.end());
    }
    if (ids.size() > 1)
        for (Index i : ids) keys[i].capped = true;
}
} // namespace

std::vector<TopoDS_Shape> ShapeDeduplicator::Execute(const std::vector<TopoDS_Shape>& input,
                                                     double tolerance)
{
    return Execute(input, tolerance, nullptr);
}

std::vector<TopoDS_Shape> ShapeDeduplicator::Execute(const std::vector<TopoDS_Shape>& input,
                                                     double tolerance, Statistics* stats)
{
    const auto start = std::chrono::steady_clock::now();
    if (!std::isfinite(tolerance) || tolerance <= 0.0 || tolerance >= 1e100)
        throw std::invalid_argument("ShapeDeduplicator: invalid tolerance");
    std::vector<TopoDS_Shape> output = input;
    try
    {
        std::vector<Feature> features(input.size());
        ParallelFor(input.size(), 32, [&](Index i) {
            try
            {
                features[i] = ExtractFeature(input[i], tolerance);
            }
            catch (const Standard_Failure&)
            {
            }
        });

        std::map<BucketKey, std::vector<Index>> buckets;
        for (Index i = 0; i < input.size(); ++i)
            if (features[i].usable) buckets[features[i].key].push_back(i);

        std::vector<Fingerprint> keys(input.size());
        std::vector<Index> candidates;
        for (const auto& entry : buckets)
            if (entry.second.size() > 1)
                candidates.insert(candidates.end(), entry.second.begin(), entry.second.end());
        ParallelFor(candidates.size(), 8, [&](Index k) {
            const Index i = candidates[k];
            keys[i] = Describe(BuildSignature(input[i], features[i], tolerance), features[i]);
        });

        std::vector<std::vector<Index>> work;
        for (auto& entry : buckets)
        {
            auto& ids = entry.second;
            ids.erase(std::remove_if(ids.begin(), ids.end(), [&](Index i) { return !keys[i].bytes; }),
                      ids.end());
            if (ids.size() < 2) continue;
            std::sort(ids.begin(), ids.end(), [&](Index a, Index b) {
                if (keys[a].hash != keys[b].hash) return keys[a].hash < keys[b].hash;
                return keys[a].extent < keys[b].extent;
            });
            Index first = 0;
            for (Index last = 1; last <= ids.size(); ++last)
            {
                if (last < ids.size() && keys[ids[last]].hash == keys[ids[first]].hash &&
                    keys[ids[last]].extent - keys[ids[last - 1]].extent <= 2 * tolerance)
                    continue;
                if (last - first > 1)
                {
                    work.emplace_back(ids.begin() + first, ids.begin() + last);
                    std::sort(work.back().begin(), work.back().end());
                }
                first = last;
            }
        }
        ParallelFor(work.size(), 1,
                    [&](Index i) { ProcessGroup(work[i], input, features, keys, output, tolerance); });
        if (stats)
        {
            *stats = {};
            stats->inputCount = input.size();
            for (Index i = 0; i < input.size(); ++i)
            {
                stats->mergedCount += keys[i].matched && !input[i].IsPartner(output[i]);
                stats->skippedLimit += keys[i].capped;
                stats->skippedMeshed += features[i].premeshed;
                stats->skippedPrecision += features[i].unsafe;
                stats->largestSignatureBytes = (std::max)(stats->largestSignatureBytes, keys[i].bytes);
            }
        }
    }
    catch (const std::bad_alloc&)
    {
        // Temporary storage failed. The result vector is already allocated.
        // Discard partial merges without trying to allocate another vector.
        std::copy(input.begin(), input.end(), output.begin());
        if (stats)
        {
            *stats = {};
            stats->inputCount = input.size();
            stats->memoryFallback = true;
        }
    }
    if (stats)
        stats->elapsedMs =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    return output;
}

std::size_t ShapeDeduplicator::MeshUnique(const std::vector<TopoDS_Shape>& shapes, double linear,
                                          double angular, bool parallel)
{
    if (!std::isfinite(linear) || linear < Precision::Confusion() || !std::isfinite(angular) ||
        angular < Precision::Angular())
        throw std::invalid_argument("MeshUnique: invalid deflection");
    std::unordered_set<const TopoDS_TShape*> meshed;
    // Distinct roots can still share faces/edges. Only OCCT may parallelize
    // inside a single meshing operation, never run overlapping writers here.
    for (const auto& shape : shapes)
    {
        if (shape.IsNull() || !meshed.insert(shape.TShape().get()).second) continue;
        const auto prototype = shape.Located(TopLoc_Location());
        BRepMesh_IncrementalMesh mesh(prototype, linear, false, angular, parallel);
        if (!mesh.IsDone() || (mesh.GetStatusFlags() & IMeshData_Failure))
            throw std::runtime_error("MeshUnique: tessellation failed");
        for (TopExp_Explorer it(prototype, TopAbs_FACE); it.More(); it.Next())
        {
            TopLoc_Location loc;
            const auto tri = BRep_Tool::Triangulation(TopoDS::Face(it.Current()), loc);
            if (tri.IsNull() || !tri->NbTriangles())
                throw std::runtime_error("MeshUnique: missing face triangles");
        }
    }
    return meshed.size();
}

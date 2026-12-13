#include "ShapeDeduplicator.h"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierSurface.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <gp_Pln.hxx>

#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
constexpr double Tol = 1e-7;
void Check(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

TopoDS_Shape Spline(const gp_Pnt& p, double height = 0.75)
{
    TColgp_Array2OfPnt poles(1, 3, 1, 3);
    for (int i = 1; i <= 3; ++i)
        for (int j = 1; j <= 3; ++j)
            poles(i, j) = p.Translated(gp_Vec(i - 1, j - 1, i == 2 && j == 2 ? height : 0));
    Handle(Geom_BezierSurface) s = new Geom_BezierSurface(poles);
    return BRepBuilderAPI_MakeFace(GeomConvert::SurfaceToBSplineSurface(s), Tol).Shape();
}

TopoDS_Shape Build(int kind, const gp_Pnt& p)
{
    const gp_Ax2 axes(p, gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
    switch (kind)
    {
    case 0:
        return BRepPrimAPI_MakeCylinder(axes, 1.05, 2.1).Shape();
    case 1:
        return BRepPrimAPI_MakeCone(axes, 1.2, 0.55, 1.8).Shape();
    case 2:
        return BRepPrimAPI_MakeSphere(axes, 1.05).Shape();
    case 3:
        return BRepPrimAPI_MakeTorus(axes, 2.3, 0.6).Shape();
    case 4: {
        const auto wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(axes, 1.05))).Wire();
        return BRepBuilderAPI_MakeFace(gp_Pln(p, axes.Direction()), wire).Shape();
    }
    case 5:
        return BRepPrimAPI_MakeCylinder(axes, 2, 4).Shape();
    case 6:
        return BRepPrimAPI_MakeCone(axes, 2, 0, 4).Shape();
    default:
        return Spline(p);
    }
}

void CheckWorldPoints(const TopoDS_Shape& before, const TopoDS_Shape& after)
{
    TopExp_Explorer a(before, TopAbs_FACE), b(after, TopAbs_FACE);
    for (; a.More() && b.More(); a.Next(), b.Next())
    {
        const auto sa = BRep_Tool::Surface(TopoDS::Face(a.Current()));
        const auto sb = BRep_Tool::Surface(TopoDS::Face(b.Current()));
        for (double u : {0.1, 0.5, 0.9})
            for (double v : {0.1, 0.5, 0.9})
                Check(sa->Value(u, v).Distance(sb->Value(u, v)) <= Tol, "World surface moved");
    }
    Check(!a.More() && !b.More(), "Face count changed");
}

void CheckTranslations()
{
    for (int kind = 0; kind < 8; ++kind)
    {
        std::vector<TopoDS_Shape> input;
        for (int i = 0; i < 20; ++i) input.push_back(Build(kind, gp_Pnt(10.1 * i, 20.2 * i, 30.3 * i)));
        ShapeDeduplicator::Statistics stats;
        auto output = ShapeDeduplicator::Execute(input, Tol, &stats);
        Check(stats.mergedCount == 19 && stats.inputCount == 20 && stats.largestSignatureBytes,
              "Unexpected merge count, kind " + std::to_string(kind));
        for (std::size_t i = 1; i < input.size(); ++i)
        {
            Check(!input[i].IsPartner(input[0]), "Shared input");
            Check(output[i].IsPartner(input[0]), "Wrong representative");
            CheckWorldPoints(input[i], output[i]);
        }
    }

    gp_Trsf shift;
    shift.SetTranslation(gp_Vec(10.1, 20.2, 30.3));
    const auto moved = Spline({}).Moved(TopLoc_Location(shift));
    const auto out = DeduplicateShapes({Spline({}), moved, Spline({}, 0.75 + 1e-9)});
    Check(out[0].IsPartner(out[1]) && out[0].IsPartner(out[2]), "Spline translation/tolerance");
    CheckWorldPoints(moved, out[1]);
}

TopoDS_Shape Patch(double sign)
{
    // Same boundary, extrema and knot vectors. Only interior poles change.
    TColgp_Array2OfPnt net(1, 4, 1, 4);
    for (int i = 1; i <= 4; ++i)
        for (int j = 1; j <= 4; ++j)
        {
            const bool inner = (i == 2 || i == 3) && (j == 2 || j == 3);
            net(i, j) = gp_Pnt(i - 1, j - 1, inner ? (i == 2 ? sign : -sign) : 0);
        }
    Handle(Geom_BezierSurface) s = new Geom_BezierSurface(net);
    return BRepBuilderAPI_MakeFace(GeomConvert::SurfaceToBSplineSurface(s), Tol).Shape();
}

TopoDS_Shape Large(double x)
{
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    builder.Add(compound, BRepPrimAPI_MakeBox(gp_Pnt(1e10, 0, 0), 4, 4, 4).Shape());
    builder.Add(compound, BRepPrimAPI_MakeBox(gp_Pnt(-100, 0, 0), 4, 4, 4).Shape());
    builder.Add(compound, Build(5, gp_Pnt(x, 0, 0)));
    return compound;
}

TopoDS_Shape WeightedPatch(double x, double weight, bool bspline)
{
    TColgp_Array2OfPnt net(1, 3, 1, 3);
    TColStd_Array2OfReal weights(1, 3, 1, 3);
    weights.Init(1.0);
    weights(2, 2) = weight;
    for (int i = 1; i <= 3; ++i)
        for (int j = 1; j <= 3; ++j) net(i, j) = gp_Pnt(x + i, j, i == 2 && j == 2 ? 1 : 0);
    Handle(Geom_BezierSurface) patch = new Geom_BezierSurface(net, weights);
    if (bspline) return BRepBuilderAPI_MakeFace(GeomConvert::SurfaceToBSplineSurface(patch), Tol).Shape();
    return BRepBuilderAPI_MakeFace(patch, Tol).Shape();
}

void CheckDifferences()
{
    auto rejected = [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
        const auto out = DeduplicateShapes({a, b});
        Check(!out[0].IsPartner(out[1]) && out[1].IsEqual(b), "False positive");
    };
    rejected(Patch(1), Patch(-1));
    for (bool bspline : {false, true})
    {
        const auto a = WeightedPatch(0, 1.2, bspline);
        const auto b = WeightedPatch(10.1, 1.2, bspline);
        const auto matched = DeduplicateShapes({a, b});
        Check(matched[0].IsPartner(matched[1]), "Rational patch missed");
        CheckWorldPoints(b, matched[1]);
        rejected(a, WeightedPatch(0, 1.3, bspline));
    }
    auto ellipse = [](double x, double minor) {
        const gp_Ax2 axes(gp_Pnt(x, 0, 0), gp_Dir(0, 0, 1));
        return BRepBuilderAPI_MakeEdge(gp_Elips(axes, 3, minor)).Shape();
    };
    const auto ellipses = DeduplicateShapes({ellipse(0, 1), ellipse(10.1, 1)});
    Check(ellipses[0].IsPartner(ellipses[1]), "Translated ellipse missed");
    rejected(ellipse(0, 1), ellipse(0, 1.1));
    rejected(Build(0, {}), Build(0, {}).Reversed());
    rejected(
        Build(0, {}),
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1), gp_Dir(0, 1, 0)), 1.05, 2.1).Shape());
    rejected(BRepPrimAPI_MakeCylinder(1, 2, 1.5).Shape(), BRepPrimAPI_MakeCylinder(1, 2, 1.6).Shape());
    rejected(Build(2, {}), BRepPrimAPI_MakeSphere(1.051).Shape());
    rejected(Build(3, {}), BRepPrimAPI_MakeTorus(2.2, 0.7).Shape());

    ShapeDeduplicator::Statistics stats;
    const auto target = Large(5e-7);
    const auto out = ShapeDeduplicator::Execute({Large(0), target}, Tol, &stats);
    Check(out[1].IsEqual(target) && stats.skippedPrecision == 2, "Large-span false merge");
}

int Count(const TopoDS_Shape& s)
{
    TopExp_Explorer it(s, TopAbs_FACE);
    TopLoc_Location loc;
    const auto tri = BRep_Tool::Triangulation(TopoDS::Face(it.Current()), loc);
    return tri.IsNull() ? 0 : tri->NbTriangles();
}

void CheckMeshes()
{
    const auto a = Build(0, {}), b = Build(0, {});
    BRepMesh_IncrementalMesh coarse(a, 0.1, false, 0.8), fine(b, 0.001, false, 0.1);
    const int na = Count(a), nb = Count(b);
    ShapeDeduplicator::Statistics stats;
    auto out = ShapeDeduplicator::Execute({a, b, Build(0, {})}, Tol, &stats);
    Check(na > 0 && na < nb && Count(out[0]) == na && Count(out[1]) == nb && !Count(out[2]) &&
              stats.skippedMeshed == 2,
          "Pre-existing LOD replaced");

    const auto first = Build(0, {}), second = Build(0, {10.1, 20.2, 30.3});
    out = DeduplicateShapes({first, second, TopoDS_Shape()});
    Check(!Count(first) && !Count(second), "Execute changed input meshes");
    Check(ShapeDeduplicator::MeshUnique(out, 0.02, 0.12) == 1, "Redundant mesh");
    Check(Count(first) && !Count(second) && Count(out[1]) == Count(first), "Wrong mesh alias");

    TopoDS_Compound c1, c2;
    BRep_Builder builder;
    builder.MakeCompound(c1);
    builder.MakeCompound(c2);
    builder.Add(c1, second);
    builder.Add(c2, second);
    Check(ShapeDeduplicator::MeshUnique({c1, c2, c1}, 0.02, 0.12) == 2 && Count(second),
          "Distinct roots with shared faces");
}
} // namespace

int main()
{
    try
    {
        CheckTranslations();
        CheckDifferences();
        CheckMeshes();
        std::cout << "Curved shape checks passed\n";
        return 0;
    }
    catch (const Standard_Failure& error)
    {
        std::cerr << error.GetMessageString() << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
    }
    return 1;
}

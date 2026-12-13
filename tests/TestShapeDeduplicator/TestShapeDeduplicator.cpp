#include "ShapeDeduplicator.h"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <TopoDS_TShape.hxx>
#include <Standard_Failure.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace
{
constexpr double Tol = 1e-6;
void Require(bool ok, const char* message)
{
    if (!ok) throw std::runtime_error(message);
}
TopoDS_Shape Box(double x, double y, double z, double dx = 2)
{
    return BRepPrimAPI_MakeBox(gp_Pnt(x,y,z), dx, 3, 4).Shape();
}
TopoDS_Shape Move(const TopoDS_Shape& shape, double x, double y, double z)
{
    gp_Trsf t;
    t.SetTranslation(gp_Vec(x,y,z));
    return shape.Moved(TopLoc_Location(t));
}
TopoDS_Shape Triangle(bool other)
{
    BRepBuilderAPI_MakePolygon p;
    p.Add(gp_Pnt(0,0,0));
    p.Add(gp_Pnt(2,0,0));
    p.Add(other ? gp_Pnt(2,3,0) : gp_Pnt(0,3,0));
    p.Close();
    return BRepBuilderAPI_MakeFace(p.Wire()).Shape();
}
std::array<double,6> Bounds(const TopoDS_Shape& shape, bool mesh)
{
    Bnd_Box b;
    if (!mesh)
        BRepBndLib::AddOptimal(shape, b, Standard_False, Standard_False);
    else
    {
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next())
        {
            const TopoDS_Face face = TopoDS::Face(e.Current());
            TopLoc_Location loc;
            const auto tri = BRep_Tool::Triangulation(face, loc);
            Require(!tri.IsNull(), "Missing face triangulation");
            for (int i = 1; i <= tri->NbNodes(); ++i)
            {
                // IMPORTANT: loc already includes the cumulative face Location.
                // Never multiply by shape.Location() again here.
                b.Add(tri->Node(i).Transformed(loc.Transformation()));
            }
        }
    }
    Require(!b.IsVoid(), "Empty world bounds");
    std::array<double,6> a{};
    b.Get(a[0], a[1], a[2], a[3], a[4], a[5]);
    return a;
}
void CheckBounds(const std::array<double,6>& a, const std::array<double,6>& b)
{
    for (int i = 0; i < 6; ++i)
        Require(std::abs(a[i]-b[i]) <= Tol, "World bounds changed");
}

void CheckAcrossBatches()
{
    Require(DeduplicateShapes({}).empty(), "Empty input changed");
    // Same topology and X extent, two different heights in one bucket.
    std::vector<TopoDS_Shape> input;
    for (int i = 0; i < 300; ++i)
        input.push_back(BRepPrimAPI_MakeBox(gp_Pnt(i * 5, -i, i), 2, 3, 4 + i % 2).Shape());
    input.push_back(Box(0,0,0).Reversed());
    const auto original = input;
    const auto output = DeduplicateShapes(input);
    Require(output.size() == input.size(), "Batch size changed");
    for (std::size_t i = 0; i < output.size(); ++i)
    {
        Require(input[i].IsEqual(original[i]), "Input changed");
        const auto& ref = i == output.size() - 1 ? original.back() : original[i % 2];
        Require(output[i].IsPartner(ref), "Wrong representative across batches");
        Require(output[i].Orientation() == original[i].Orientation(), "Orientation changed");
        CheckBounds(Bounds(original[i], false), Bounds(output[i], false));
    }
}
}

int main()
{
    try
    {
        CheckAcrossBatches();
        // Reference already has a non-identity Location, and every box is built
        // independently (different TShape pointers).
        const std::vector<TopoDS_Shape> in = {
            Move(Box(0,0,0), 10,20,30),
            Box(100,200,300),
            Box(-50.125,0.25,12.5),
            Move(Box(0,0,0), -25,-40,5),
            Box(20,30,40,5),
            Triangle(false), Triangle(true),
            TopoDS_Shape()
        };
        for (std::size_t i = 1; i <= 3; ++i)
            Require(!in[0].IsPartner(in[i]), "Input unexpectedly shares TShape");
        auto out = DeduplicateShapes(in, Tol);
        Require(out.size() == in.size(), "Size changed");
        for (std::size_t i = 1; i <= 3; ++i)
            Require(out[0].IsPartner(out[i]), "Translated box did not merge");
        Require(!out[0].IsPartner(out[4]), "Different sized boxes merged");
        Require(!out[5].IsPartner(out[6]), "Different triangles merged");
        Require(out[7].IsNull(), "Null entry changed");
        for (std::size_t i = 0; i < 7; ++i)
            CheckBounds(Bounds(in[i], false), Bounds(out[i], false));

        const auto meshed = ShapeDeduplicator::MeshUnique(out, 0.01, 0.3, false);
        Require(meshed == 4, "Expected four unique non-null roots");
        for (std::size_t i = 0; i < 7; ++i)
            CheckBounds(Bounds(in[i], false), Bounds(out[i], true));

        TopExp_Explorer a(out[0], TopAbs_FACE), b(out[1], TopAbs_FACE);
        Require(a.More() && b.More(), "No face to check");
        TopLoc_Location la, lb;
        auto ta = BRep_Tool::Triangulation(TopoDS::Face(a.Current()), la);
        auto tb = BRep_Tool::Triangulation(TopoDS::Face(b.Current()), lb);
        Require(!ta.IsNull() && ta == tb, "Triangulation is not shared");
        const gp_Pnt pa = ta->Node(1).Transformed(la.Transformation());
        const gp_Pnt pb = tb->Node(1).Transformed(lb.Transformation());
        Require(pa.Translated(gp_Vec(90,180,270)).Distance(pb) <= Tol,
                "Shared triangulation is in wrong world location");
        std::cout << "All checks passed; unique roots: " << meshed << '\n';
        return 0;
    }
    catch (const Standard_Failure& e)
    {
        std::cerr << "OCCT failure: " << e.GetMessageString() << '\n';
    }
    catch (const std::exception& e)
    {
        std::cerr << "Test failure: " << e.what() << '\n';
    }
    return 1;
}

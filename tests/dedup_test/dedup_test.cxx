#include "TranslationDedup.hxx"

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS.hxx>
#include <gp_Circ.hxx>
#include <gp_Trsf.hxx>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>

using translation_dedup::Status;
using translation_dedup::deduplicate;

static TopoDS_Wire ring(std::initializer_list<gp_Pnt> points) {
    BRepBuilderAPI_MakePolygon loop;
    for (const auto& p : points) loop.Add(p);
    loop.Close();
    return loop.Wire();
}
static TopoDS_Shape triangle(double x, double y, double z, bool reverse = false) {
    const gp_Pnt a(x,y,z), b(x+3,y,z), c(x,y+2,z);
    return BRepBuilderAPI_MakeFace(reverse ? ring({b,a,c}) : ring({a,b,c})).Shape();
}
static TopoDS_Shape plate(double x, double hole, bool split = false) {
    const gp_Pnt a(x,0,0), b(x+8,0,0), c(x+8,6,0), d(x,6,0);
    BRepBuilderAPI_MakeFace face(split ? ring({a,{x+4,0,0},b,c,d}) : ring({a,b,c,d}));
    const gp_Circ circle(gp_Ax2({x+hole,3,0},gp::DZ()), 0.7);
    auto inner = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circle).Edge()).Wire();
    face.Add(TopoDS::Wire(inner.Reversed()));
    return face.Shape();
}
static TopoDS_Shape compound(std::initializer_list<TopoDS_Shape> parts) {
    BRep_Builder builder;
    TopoDS_Compound c;
    builder.MakeCompound(c);
    for (const auto& p : parts) builder.Add(c, p);
    return c;
}
static void require(bool value, const std::string& message) {
    if (!value) { std::cerr << message << '\n'; std::exit(1); }
}
static void check(const std::vector<TopoDS_Shape>& shapes, std::size_t expected,
                  const gp_Vec& shift, Status status) {
    auto result = deduplicate(shapes);
    const auto& m = result.back();
    require(result.size() == shapes.size() && m.representative == expected &&
            (m.translation - shift).Magnitude() < 1.e-8 && m.status == status,
            "failed case " + std::to_string(shapes.front().IsNull() ? -1 : int(shapes.front().ShapeType()))
            + " expected rep " + std::to_string(expected) + " got " + std::to_string(m.representative)
            + " status " + std::to_string(int(m.status)));
}
static void verify() {
    const gp_Vec offset(17,-9,4), zero(0,0,0);
    const auto tri = triangle(0,0,0);
    check({tri,triangle(17,-9,4,true)},0,offset,Status::Duplicate);
    check({tri,BRepBuilderAPI_MakeFace(ring({{3,0,0},{3,2,0},{0,2,0}})).Shape()},
          1,zero,Status::Representative);
    check({plate(0,2),plate(11,2,true)},0,{11,0,0},Status::Duplicate);
    check({plate(0,2),plate(11,6)},1,zero,Status::Representative);
    const auto box = BRepPrimAPI_MakeBox(3,4,5).Shape();
    check({box,BRepPrimAPI_MakeBox(gp_Pnt(17,-9,4),3,4,5).Shape()},0,offset,Status::Duplicate);
    const auto cavity = BRepPrimAPI_MakeBox(gp_Pnt(1,1,1),1,1,1).Shape();
    check({box,BRepAlgoAPI_Cut(box,cavity).Shape()},1,zero,Status::Representative);
    const auto partition = compound({BRepPrimAPI_MakeBox(1,4,5).Shape(),
        BRepPrimAPI_MakeBox(gp_Pnt(1,0,0),2,4,5).Shape()});
    check({box,partition},0,zero,Status::Duplicate);
    const auto cylinder = BRepPrimAPI_MakeCylinder(2,5).Shape();
    check({cylinder,BRepPrimAPI_MakeCylinder(gp_Ax2({17,-9,4},gp::DZ()),2,5).Shape()},
          0,offset,Status::Duplicate);
    const auto edge = BRepBuilderAPI_MakeEdge(gp_Pnt(0,0,0),gp_Pnt(3,0,0)).Shape();
    check({edge,BRepBuilderAPI_MakeEdge(gp_Pnt(20,-9,4),gp_Pnt(17,-9,4)).Shape()},
          0,offset,Status::Duplicate);
    const auto vertex = BRepBuilderAPI_MakeVertex({1,1,1}).Shape();
    check({vertex,BRepBuilderAPI_MakeVertex({18,-8,5}).Shape()},0,offset,Status::Duplicate);
    const auto outside = BRepBuilderAPI_MakeVertex({2,3,6}).Shape();
    const auto other = BRepBuilderAPI_MakeVertex({1,3,6}).Shape();
    check({compound({box,outside}),compound({box,other})},1,zero,Status::Representative);
    check({box,compound({box,vertex})},0,zero,Status::Duplicate);
    check({compound({})},0,zero,Status::Unresolved);
    check({TopoDS_Shape{}},0,zero,Status::Unresolved);
    require(deduplicate({}).empty(),"empty input");
    gp_Trsf tr; tr.SetTranslation(offset);
    check({plate(0,2),plate(0,2).Moved(TopLoc_Location(tr))},0,offset,Status::Duplicate);
    const auto edgeWidth = [](double w) {
        return BRepBuilderAPI_MakeEdge(gp_Pnt(-w/2,0,0),gp_Pnt(w/2,0,0)).Shape();
    };
    check({edgeWidth(8.0-1.e-8),edgeWidth(8.0+1.e-8)},0,zero,Status::Duplicate);
    std::vector<TopoDS_Shape> crowded;
    const auto slanted = [](int k, double x) {
        return BRepBuilderAPI_MakeFace(ring({{x,0,0},{x+4,0,0},{x+k/32.,3,0}})).Shape();
    };
    for (int i=0; i<64; ++i) crowded.push_back(slanted(i,0));
    for (int i=63; i>=0; --i) crowded.push_back(slanted(i,21));
    // Generic query (compound) must still find a polygonal representative.
    crowded.push_back(compound({slanted(31,12)}));
    const auto many = deduplicate(crowded);
    for (std::size_t i=0; i<128; ++i) {
        const auto expected = i<64 ? i : 127-i;
        require(many[i].representative == expected &&
            many[i].status == (i<64 ? Status::Representative : Status::Duplicate) &&
            (many[i].translation - gp_Vec(i<64 ? 0:21,0,0)).Magnitude() < 1.e-8,
            "crowded size bucket");
    }
    require(many.back().representative == 31 && many.back().status == Status::Duplicate,
            "crowded bucket generic query");
}
int main(int argc, char** argv) {
    verify();
    std::cout << "Geometry checks passed.\n";
    if (argc >= 2) {
        const std::size_t count = std::stoull(argv[1]);
        const bool mixed = argc == 3 && std::string(argv[2]) == "mixed";
        const bool cylinders = argc == 3 && std::string(argv[2]) == "cylinders";
        const std::size_t groups = mixed ? 64 : 1;
        std::vector<TopoDS_Shape> shapes;
        shapes.reserve(count);
        for (std::size_t i=0; i<count; ++i) {
            double x = double(i%1000)*4, y = double(i/1000)*3;
            if (mixed) {
                auto loop = ring({{x,y,0},{x+4,y,0},{x+double(i%groups)/32.,y+3,0}});
                shapes.push_back(BRepBuilderAPI_MakeFace(loop).Shape());
            } else if (cylinders) {
                shapes.push_back(BRepPrimAPI_MakeCylinder(gp_Ax2({x,y,0},gp::DZ()),2,5).Shape());
            } else shapes.push_back(triangle(x,y,0,i%2 != 0));
        }
        const auto start = std::chrono::steady_clock::now();
        const auto result = deduplicate(shapes);
        const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        for (std::size_t i=0; i<count; ++i) {
            const std::size_t rep = i%groups;
            const gp_Vec expected((double(i%1000)-double(rep))*4, double(i/1000)*3, 0);
            require(result[i].representative == rep && (result[i].translation-expected).Magnitude()<1.e-8 &&
                    result[i].status == (i == rep ? Status::Representative : Status::Duplicate),"scale check failed");
        }
        std::cout << count << (cylinders ? " independent cylinders" : " independent triangles")
                  << ", " << groups << " groups, all mappings verified, dedup seconds = " << seconds << '\n';
    }
}

#include "ShapeDeduplicator.h"
#include "OsgMesh.hxx"

#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <osg/LightModel>
#include <osg/MatrixTransform>
#include <osg/Version>
#include <osgGA/TrackballManipulator>
#include <osgViewer/Viewer>

#include <iostream>
#include <stdexcept>
#include <string>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <unordered_map>
#include <vector>

namespace {
constexpr int rows = 4;
constexpr int columns = 3;
const osg::Vec4 colors[] = {{0.22f, 0.52f, 0.94f, 1}, {0.12f, 0.76f, 0.56f, 1},
                            {0.99f, 0.54f, 0.16f, 1}};

osg::Matrixd instanceMatrix(const TopLoc_Location& location)
{
    // OCCT applies matrices to column vectors, OSG to row vectors.
    const gp_Trsf& t = location.Transformation();
    return osg::Matrixd(t.Value(1,1), t.Value(2,1), t.Value(3,1), 0,
                        t.Value(1,2), t.Value(2,2), t.Value(3,2), 0,
                        t.Value(1,3), t.Value(2,3), t.Value(3,3), 0,
                        t.Value(1,4), t.Value(2,4), t.Value(3,4), 1);
}

TopoDS_Shape Box(double x, double y, double z, double dx = 2)
{
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, 3, 4).Shape();
}

osg::ref_ptr<osg::Group> makeScene()
{
    // Construct every solid from scratch, including the translated copies.
    std::vector<TopoDS_Shape> shapes;
    for (int row = 0; row < rows; ++row)
    {
        const double y = (row - 1.5) * 3.5;
        const double z = 0.25 * row;
        shapes.push_back(BRepPrimAPI_MakeBox({-5.1, y - 0.9, z}, 2.2, 1.8, 1.6).Shape());
        shapes.push_back(BRepPrimAPI_MakeCylinder(
            gp_Ax2(gp_Pnt(0, y, z), gp_Dir(0, 0, 1)), 1.05, 2.1).Shape());
        shapes.push_back(BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(4, y, z), gp_Dir(0, 0, 1)), 1.2, 0.55, 1.8).Shape());
    }

    ShapeDeduplicator::Statistics stats;
    const auto output = ShapeDeduplicator::Execute(shapes, 1e-7, &stats);
    std::cout << "Dedup: " << stats.mergedCount << "/" << stats.inputCount
              << " merged in " << stats.elapsedMs << " ms, largest signature "
              << stats.largestSignatureBytes << " bytes\n";
    if (ShapeDeduplicator::MeshUnique(output, 0.02, 0.12) != columns)
        throw std::runtime_error("Unexpected number of meshed prototypes");
    if (output.size() != shapes.size()) throw std::runtime_error("Shape count changed");

    osg::ref_ptr<osg::Group> root = new osg::Group;
    std::unordered_map<const TopoDS_TShape*, osg::ref_ptr<osg::Geode>> prototypes;
    for (std::size_t i = 0; i < output.size(); ++i)
    {
        const auto& shape = output[i];
        const auto column = i % columns;
        const auto row = i / columns;
        if (shape.IsNull() || !shape.IsPartner(output[column]) ||
            (row && shapes[i].IsPartner(shapes[column])))
            throw std::runtime_error("Unexpected TShape at instance " + std::to_string(i));

        const auto matrix = instanceMatrix(shape.Location());
        // The first row is already modeled at its world coordinates.
        const osg::Vec3d expected(0.0, 3.5 * row, 0.25 * row);
        if ((matrix.getTrans() - expected).length() > 1.e-7)
            throw std::runtime_error("Wrong instance position at " + std::to_string(i));

        auto& mesh = prototypes[shape.TShape().get()];
        if (!mesh)
        {
            // Keep child locations in the mesh, apply the root location only in OSG.
            mesh = meshedToOsg(shape.Located(TopLoc_Location()), colors[column],
                               "Prototype " + std::to_string(column));
        }
        osg::ref_ptr<osg::MatrixTransform> instance = new osg::MatrixTransform;
        instance->setName("Instance " + std::to_string(i));
        instance->setMatrix(matrix);
        instance->addChild(mesh);
        root->addChild(instance);
    }
    if (prototypes.size() != columns || root->getNumChildren() != shapes.size())
        throw std::runtime_error("Unexpected mesh or instance count");
    for (const auto& entry : prototypes)
        if (entry.second->getNumParents() != rows)
            throw std::runtime_error("OSG mesh sharing failed");

    osg::ref_ptr<osg::LightModel> light = new osg::LightModel;
    light->setAmbientIntensity(osg::Vec4(0.4f, 0.4f, 0.45f, 1));
    root->getOrCreateStateSet()->setAttributeAndModes(light, osg::StateAttribute::ON);
    std::cout << shapes.size() << " independent shapes -> " << prototypes.size()
              << " shared TShapes/meshes -> " << root->getNumChildren() << " instances\n";
    return root;
}

// Read the actual frame before swapping buffers. A blank window must fail.
struct FrameCheck : osg::Camera::DrawCallback
{
    mutable int blue = 0, green = 0, orange = 0;
    void operator()(osg::RenderInfo& info) const override
    {
        const auto* vp = info.getCurrentCamera()->getViewport();
        const int width = static_cast<int>(vp->width());
        const int height = static_cast<int>(vp->height());
        std::vector<unsigned char> pixels(width * height * 4);
        glReadPixels(0, 0, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
        blue = green = orange = 0;
        for (std::size_t i = 0; i < pixels.size(); i += 4)
        {
            const int r = pixels[i], g = pixels[i+1], b = pixels[i+2];
            if (b > g + 20 && b > r + 20) ++blue;
            if (g > r + 20 && g > b + 12) ++green;
            if (r > g + 20 && g > b + 15) ++orange;
        }
    }
};

int show(osg::Group& scene, bool smoke)
{
    osgViewer::Viewer viewer;
    viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);
    viewer.setUpViewInWindow(80, 60, 1024, 720);
    viewer.setSceneData(&scene);
    viewer.getCamera()->setClearColor({0.085f, 0.105f, 0.14f, 1});
    osg::ref_ptr<osgGA::TrackballManipulator> trackball = new osgGA::TrackballManipulator;
    trackball->setHomePosition({15,-17,20}, {0,0,1.2}, {0,0,1});
    viewer.setCameraManipulator(trackball);
    viewer.realize();
    osgViewer::Viewer::Windows windows;
    viewer.getWindows(windows);
    if (!viewer.isRealized() || windows.empty()) throw std::runtime_error("No OSG graphics window");
    windows.front()->setWindowName("Deduplicator Test | OCCT 7.5 + OSG | 12 instances / 3 meshes");
    viewer.home();
    if (!smoke) return viewer.run();

    osg::ref_ptr<FrameCheck> check = new FrameCheck;
    viewer.getCamera()->setFinalDrawCallback(check);
    viewer.frame();
    viewer.frame();
    std::cout << "Rendered pixels: blue=" << check->blue << ", green=" << check->green
              << ", orange=" << check->orange << '\n';
    if (check->blue < 100 || check->green < 100 || check->orange < 100)
        throw std::runtime_error("Not all three prototypes were visible");
    return 0;
}

    void test_topo_stats(TopoDS_Shape shape)
{
        int face_cnt = 0, vertex_cnt = 0, edge_cnt = 0;
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next())
        {
            const TopoDS_Face face = TopoDS::Face(e.Current());
            face_cnt++;
        }

        for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next())
        {
            const TopoDS_Edge face = TopoDS::Edge(e.Current());
            edge_cnt++;
        }

        for (TopExp_Explorer e(shape, TopAbs_VERTEX); e.More(); e.Next())
        {
            const TopoDS_Vertex face = TopoDS::Vertex(e.Current());
            vertex_cnt++;
        }

        TopTools_IndexedMapOfShape vertices;
        TopTools_IndexedMapOfShape edges;
        TopTools_IndexedMapOfShape faces;

        TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
        TopExp::MapShapes(shape, TopAbs_EDGE, edges);
        TopExp::MapShapes(shape, TopAbs_FACE, faces);

        std::cout << "Vertex: " << vertices.Extent() << '\n'
            << "Edge:   " << edges.Extent() << '\n'
            << "Face:   " << faces.Extent() << '\n';

        std::cout << "cnt: " << vertex_cnt << "  , " << edge_cnt << "  , " << face_cnt << "\n";
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
       auto shape = Box(10, 10, 10);
       test_topo_stats(shape);

        const std::string mode = argc > 1 ? argv[1] : "";
        if (argc > 2 || (!mode.empty() && mode != "--check" && mode != "--smoke"))
            throw std::invalid_argument("Usage: DeduplicatorTest [--check | --smoke]");
        std::cout << "OCCT " << OCC_VERSION_COMPLETE << " | OSG " << osgGetVersion() << '\n';
        auto scene = makeScene();
        if (mode == "--check") return 0;
        return show(*scene, mode == "--smoke");
    }
    catch (const Standard_Failure& error)
    {
        std::cerr << "OCCT error: " << error.GetMessageString() << '\n';
    }
    catch (const std::exception& error)
    {
        std::cerr << "Error: " << error.what() << '\n';
    }
    return 1;
}

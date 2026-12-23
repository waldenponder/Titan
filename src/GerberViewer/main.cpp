#include "GerberDocument.h"
#include <osg/Geode>
#include <osg/Geometry>
#include <osgGA/GUIEventHandler>
#include <osgViewer/Viewer>
#ifdef _WIN32
#include <osgViewer/api/Win32/GraphicsWindowWin32>
#endif
#include <fstream>
#include <iostream>
#include <stdexcept>

namespace
{
using namespace Clipper2Lib;
using Doc = titan::GerberDocument;

osg::ref_ptr<osg::Geode> makeScene(const Doc &doc)
{
    if (doc.copper.empty())
        throw std::runtime_error("No visible geometry");
    Paths64 triangles;
    if (Triangulate(doc.copper, triangles, false) != TriangulateResult::success)
        throw std::runtime_error("Gerber triangulation failed");

    const auto box = GetBounds(doc.copper);
    const auto origin = box.MidPoint();
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;
    vertices->reserve(triangles.size() * 3);
    double area = 0;
    for (const auto &tri : triangles)
    {
        area += std::abs(Area(tri));
        for (const auto &p : tri)
            vertices->push_back(
                osg::Vec3(float((p.x - origin.x) / Doc::perMm), float((p.y - origin.y) / Doc::perMm), 0));
    }
    if (vertices->empty() || std::abs(area - Area(doc.copper)) > area * 1e-6)
        throw std::runtime_error("Triangle area differs from Gerber contours");
    std::cout << doc.source.u8string() << " | " << doc.layers.size() << " layers, " << doc.tools.size() << " tools, "
              << triangles.size() << " triangles | " << box.Width() / Doc::perMm << " x " << box.Height() / Doc::perMm
              << " mm | " << area / 1e12 << " mm^2\n";

    osg::ref_ptr<osg::Geometry> mesh = new osg::Geometry;
    mesh->setUseDisplayList(false);
    mesh->setUseVertexBufferObjects(true);
    mesh->setVertexArray(vertices);
    auto *colors = new osg::Vec4Array;
    colors->push_back(osg::Vec4(0.98f, 0.72f, 0.32f, 1));
    mesh->setColorArray(colors, osg::Array::BIND_OVERALL);
    mesh->addPrimitiveSet(new osg::DrawArrays(GL_TRIANGLES, 0, GLsizei(vertices->size())));
    osg::ref_ptr<osg::Geode> node = new osg::Geode;
    node->addDrawable(mesh);
    node->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    return node;
}

class Navigation final : public osgGA::GUIEventHandler
{
    osg::Camera &camera;
    double width, height;
    double zoom = 1, x = 0, y = 0, lastX = 0, lastY = 0, scale = 1;

  public:
    Navigation(osg::Camera &c, Rect64 box)
        : camera(c), width(box.Width() / Doc::perMm), height(box.Height() / Doc::perMm)
    {
        update();
    }

    void update()
    {
        auto *vp = camera.getViewport();
        if (!vp || vp->width() <= 0 || vp->height() <= 0)
            return;
        scale = 1.1 * std::max(width / vp->width(), height / vp->height()) / zoom;
        double w = scale * vp->width() / 2, h = scale * vp->height() / 2;
        camera.setProjectionMatrixAsOrtho(x - w, x + w, y - h, y + h, -1, 1);
    }
    bool handle(const osgGA::GUIEventAdapter &e, osgGA::GUIActionAdapter &) override
    {
        using E = osgGA::GUIEventAdapter;
        const double px = e.getXnormalized() * e.getWindowWidth() / 2.;
        const double py = e.getYnormalized() * e.getWindowHeight() / 2.;
        switch (e.getEventType())
        {
        case E::RESIZE:
            update();
            return false;
        case E::PUSH:
            lastX = px;
            lastY = py;
            return true;
        case E::DRAG:
            x -= (px - lastX) * scale;
            y -= (py - lastY) * scale;
            lastX = px;
            lastY = py;
            break;
        case E::SCROLL: {
            double old = scale;
            zoom = std::clamp(zoom * (e.getScrollingMotion() == E::SCROLL_UP ? 1.25 : 0.8), 0.1, 10000.);
            update();
            x += (old - scale) * px;
            y += (old - scale) * py;
            break;
        }
        case E::KEYDOWN:
            if (e.getKey() != ' ')
                return false;
            x = y = 0;
            zoom = 1;
            break;
        default:
            return false;
        }
        update();
        return true;
    }
};

struct FrameCheck final : osg::Camera::DrawCallback
{
    std::filesystem::path output;
    mutable size_t copper = 0, background = 0;
    void operator()(osg::RenderInfo &info) const override
    {
        auto *vp = info.getCurrentCamera()->getViewport();
        int w = int(vp->width()), h = int(vp->height());
        std::vector<unsigned char> rgba(size_t(w) * h * 4);
        glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        if (!output.empty())
        {
            std::ofstream out(output, std::ios::binary);
            out.exceptions(std::ios::failbit | std::ios::badbit);
            out << "P6\n" << w << ' ' << h << "\n255\n";
            for (int y = h - 1; y >= 0; --y)
                for (int x = 0; x < w; ++x)
                    out.write(reinterpret_cast<const char *>(&rgba[4 * (y * w + x)]), 3);
        }
        copper = background = 0;
        for (size_t i = 0; i < rgba.size(); i += 4)
        {
            if (rgba[i] > 210 && rgba[i + 1] > 130 && rgba[i + 2] < 120)
                ++copper;
            if (rgba[i] < 50 && rgba[i + 1] < 85 && rgba[i + 2] < 85)
                ++background;
        }
    }
};

int run(const std::vector<std::filesystem::path> &args)
{
    bool check = false, smoke = false;
    std::filesystem::path file, output;
    for (size_t i = 0; i < args.size(); ++i)
    {
        const auto &arg = args[i];
        if (arg == "--check")
            check = true;
        else if (arg == "--smoke")
            smoke = true;
        else if (arg == "--snapshot")
        {
            if (i + 1 >= args.size())
                throw std::runtime_error("Expected --snapshot image.ppm");
            smoke = true;
            output = args[++i];
            if (output.extension() != ".ppm")
                throw std::runtime_error("Snapshot output must use the .ppm extension");
        }
        else if (file.empty())
            file = arg;
        else
            throw std::runtime_error("Usage: GerberViewer [file] [--check | --smoke | --snapshot image.ppm]");
    }
    auto doc = Doc::read(file.empty() ? GERBER_SAMPLE : file);
    if (check && smoke)
        throw std::runtime_error("Choose --check or a rendering mode");
    if (!output.empty() && std::filesystem::exists(output) && std::filesystem::equivalent(output, doc.source))
        throw std::runtime_error("Cannot overwrite the input file");
    auto scene = makeScene(doc);
    if (check)
        return 0;
#ifdef _WIN32
    struct TestWindow
    {
        HWND handle = nullptr;
        ~TestWindow()
        {
            if (handle)
                DestroyWindow(handle);
        }
    } test;
#endif
    osgViewer::Viewer viewer;
    viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);
#ifdef _WIN32
    // A hidden host also works when Windows has no active monitor.
    if (smoke)
    {
        test.handle = CreateWindowW(L"STATIC", L"Titan", WS_POPUP, 0, 0, 1152, 768, nullptr, nullptr,
                                    GetModuleHandleW(nullptr), nullptr);
        if (!test.handle)
            throw std::runtime_error("Cannot create smoke test window");
        osg::ref_ptr<osg::GraphicsContext::Traits> traits = new osg::GraphicsContext::Traits;
        traits->width = 1152;
        traits->height = 768;
        traits->doubleBuffer = true;
        traits->inheritedWindowData = new osgViewer::GraphicsWindowWin32::WindowData(test.handle, false);
        auto *context = osg::GraphicsContext::createGraphicsContext(traits);
        if (!context || !context->valid())
            throw std::runtime_error("No test GL context");
        viewer.getCamera()->setGraphicsContext(context);
        viewer.getCamera()->setViewport(0, 0, 1152, 768);
    }
    else
#endif
        viewer.setUpViewInWindow(60, 60, 1152, 768);
    viewer.setSceneData(scene);
    auto *camera = viewer.getCamera();
    camera->setClearColor(osg::Vec4(0.035f, 0.16f, 0.15f, 1));
    camera->setComputeNearFarMode(osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR);
    camera->setProjectionResizePolicy(osg::Camera::FIXED);
    camera->setViewMatrix(osg::Matrix::identity());
    viewer.addEventHandler(new Navigation(*camera, GetBounds(doc.copper)));
    viewer.realize();
    if (!viewer.isRealized())
        throw std::runtime_error("OSG could not open a window");
    osgViewer::Viewer::Windows windows;
    viewer.getWindows(windows);
    for (auto *window : windows)
        window->setWindowName("Titan | " + doc.source.filename().u8string() +
                              " | Drag: pan   Wheel: zoom   Space: fit");
    if (!smoke)
    {
        while (!viewer.done())
            viewer.frame();
        return 0;
    }
    osg::ref_ptr<FrameCheck> frame = new FrameCheck;
    viewer.frame();
    frame->output = output;
    camera->setFinalDrawCallback(frame);
    viewer.frame();
    std::cout << "Copper pixels: " << frame->copper << ", background: " << frame->background << '\n';
    return frame->copper > 100 && frame->background > 100 ? 0 : 1;
}
} // namespace

#ifdef _WIN32
int wmain(int argc, wchar_t **argv)
#else
int main(int argc, char **argv)
#endif
try
{
    return run({argv + 1, argv + argc});
}
catch (const std::exception &e)
{
    std::cerr << "GerberViewer: " << e.what() << '\n';
    return 1;
}

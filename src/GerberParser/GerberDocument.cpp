#include "GerberDocument.h"
#include <aperture/aperture.h>
#include <array>
#include <cctype>
#include <engine/engine.h>
#include <fstream>
#include <gerber/gerber_layer.h>
#include <gerber_parser/gerber_parser.h>
#include <stdexcept>

namespace titan
{
namespace
{
using namespace Clipper2Lib;
using Doc = GerberDocument;
using XY = std::pair<double, double>;
constexpr double tolerance = 0.002; // mm
constexpr double pi = 3.141592653589793;
Point64 nm(XY p)
{
    if (!(std::abs(p.first) < 1e6 && std::abs(p.second) < 1e6))
        throw std::runtime_error("Gerber coordinate outside supported range");
    return {std::llround(p.first * Doc::perMm), std::llround(p.second * Doc::perMm)};
}

XY mid(XY a, XY b)
{
    return {(a.first + b.first) / 2, (a.second + b.second) / 2};
}

// The upstream Engine callbacks supply millimetres, including for inch files.
class Recorder final : public Engine
{
    XY cursor{}, cached{};
    Paths64 paths;
    Doc::Layer *layer = nullptr;
    int tool = 0;

    void flatten(XY a, XY b, XY c, XY d, int depth)
    {
        auto deviation = [](double a, double b, double c) { return std::abs(a - 2 * b + c); };
        if (depth == 16 || std::max({deviation(a.first, b.first, c.first), deviation(a.second, b.second, c.second),
                                     deviation(b.first, c.first, d.first), deviation(b.second, c.second, d.second)}) <=
                               tolerance * 0.9)
        {
            LineTo(d);
            return;
        }
        const auto ab = mid(a, b), bc = mid(b, c), cd = mid(c, d);
        const auto left = mid(ab, bc), right = mid(bc, cd), m = mid(left, right);
        flatten(a, ab, left, m, depth + 1);
        flatten(m, right, cd, d, depth + 1);
    }

  public:
    XY CurrentPos() const override
    {
        return cursor;
    }
    XY CachedPoint() const override
    {
        return cached;
    }
    void CachePoint(const XY &p) override
    {
        cached = p;
    }
    void MoveTo(const XY &p) override
    {
        cursor = p;
        paths.push_back({nm(p)});
    }
    void LineTo(const XY &p) override
    {
        if (paths.empty())
            throw std::runtime_error("Missing path start");
        cursor = p;
        const auto v = nm(p);
        if (paths.back().back() != v)
            paths.back().push_back(v);
    }
    void CubicTo(const XY &b, const XY &c, const XY &d) override
    {
        flatten(cursor, b, c, d, 0);
    }
    void AddRect(double x, double y, double w, double h) override
    {
        MoveTo({x, y});
        LineTo({x + w, y});
        LineTo({x + w, y + h});
        LineTo({x, y + h});
    }
    void AddCircle(double x, double y, double r) override
    {
        if (!(r > 0 && r < 1e6))
            throw std::runtime_error("Invalid aperture radius");
        const int n = 4 * std::max(4, int(std::ceil(pi / (4 * std::acos(1 - std::min(1., tolerance / r))))));
        MoveTo({x + r, y});
        for (int i = 1; i < n; ++i)
        {
            double angle = 2 * pi * i / n;
            LineTo({x + r * std::cos(angle), y + r * std::sin(angle)});
        }
    }
    void DrawAperture(Aperture *a, const XY &p) override
    {
        layer->features.push_back({Doc::Feature::Kind::Flash, a->Code(), nm(p), {}});
    }
    void BeginDrawStroke(Aperture *a) override
    {
        if (!a)
            throw std::runtime_error("Stroke without aperture");
        tool = a->Code();
        paths.clear();
    }
    void EndDrawStroke() override
    {
        layer->features.push_back({Doc::Feature::Kind::Stroke, tool, Point64{}, std::move(paths)});
    }
    void BeginDrawOutline() override
    {
        if (layer)
            paths.clear();
    }
    void EndDrawOutline() override
    {
        if (layer)
            layer->features.push_back({Doc::Feature::Kind::Region, 0, Point64{}, std::move(paths)});
    }
    Doc::Tool capture(Aperture *a)
    {
        Doc::Shape shape;
        switch (a->Type())
        {
        case Aperture::tCircle:
            shape = Doc::Shape::Circle;
            break;
        case Aperture::tRectangle:
            shape = Doc::Shape::Rectangle;
            break;
        case Aperture::tObround:
            shape = Doc::Shape::Obround;
            break;
        case Aperture::tPolygon:
            shape = Doc::Shape::Polygon;
            break;
        default:
            shape = Doc::Shape::Macro;
        }
        a->Draw(this);
        return {shape, Union(paths, shape == Doc::Shape::Macro ? FillRule::NonZero : FillRule::EvenOdd)};
    }
    void capture(GerberLayer *src, Doc::Layer &dst)
    {
        layer = &dst;
        if (src->Draw(this))
            throw std::runtime_error("Unsupported stroke aperture");
    }
};

Paths64 expand(const Doc &doc, const Doc::Feature &f)
{
    using Kind = Doc::Feature::Kind;
    if (f.kind == Kind::Region)
        return Union(f.paths, FillRule::EvenOdd);
    const auto &tool = doc.tools.at(f.dCode);
    if (f.kind == Kind::Flash)
        return TranslatePaths(tool.footprint, f.position.x, f.position.y);
    if (tool.shape == Doc::Shape::Circle)
    {
        const auto radius = GetBounds(tool.footprint).Width() / 2.;
        return InflatePaths(f.paths, radius, JoinType::Round, EndType::Round, 2.0, tolerance * Doc::perMm);
    }
    // The parser already sweeps rectangular apertures into individual polygons.
    auto result = f.paths;
    for (auto &p : result)
        if (!IsPositive(p))
            std::reverse(p.begin(), p.end());
    return result;
}
} // namespace

void GerberDocument::compose()
{
    Paths result;
    for (const auto &layer : layers)
    {
        Paths ink;
        for (const auto &f : layer.features)
        {
            auto paths = expand(*this, f);
            for (auto &p : paths)
                ink.push_back(std::move(p));
        }
        if (ink.empty())
            continue;
        if (layer.columns < 1 || layer.rows < 1 || int64_t(layer.columns) * layer.rows > 100000)
            throw std::runtime_error("Unsupported step-and-repeat count");
        const auto size = ink.size();
        for (int i = 0; i < layer.columns; ++i)
            for (int j = 0; j < layer.rows; ++j)
                if (i || j)
                    for (size_t k = 0; k < size; ++k)
                        ink.push_back(TranslatePath(ink[k], i * layer.pitch.x, j * layer.pitch.y));
        result = layer.clear ? Difference(result, ink, FillRule::NonZero) : Union(result, ink, FillRule::NonZero);
    }
    copper = std::move(result);
}

GerberDocument GerberDocument::parse(std::string_view text)
{
    if (text.find("M02*") == text.npos && text.find("M2*") == text.npos)
        throw std::runtime_error("Missing Gerber end marker M02*");
    // The upstream reader does not recognise X2 metadata and can dereference
    // a null aperture on D03. Check tool selection before entering the parser.
    std::vector<char> bytes;
    bytes.reserve(text.size());
    std::array<bool, 3000> tools{};
    bool selected = false;
    auto code = [](std::string_view digits) {
        int n = 0;
        if (digits.empty() || !std::isdigit(static_cast<unsigned char>(digits.front())))
            throw std::runtime_error("Missing D-code");
        for (char c : digits)
        {
            if (c < '0' || c > '9')
                break;
            n = n * 10 + c - '0';
            if (n >= 3000)
                throw std::runtime_error("Aperture code exceeds D2999");
        }
        return n;
    };
    while (!text.empty())
    {
        auto first = text.find_first_not_of(" \r\n\t");
        if (first == text.npos)
            break;
        text.remove_prefix(first);
        bool parameter = text.front() == '%';
        auto end = text.find(parameter ? '%' : '*', parameter ? 1 : 0);
        if (end == text.npos)
            throw std::runtime_error("Unterminated Gerber command");
        auto cmd = text.substr(0, end + 1);
        text.remove_prefix(end + 1);
        if (parameter)
        {
            if (cmd.size() > 3 && cmd[1] == 'T' && std::string_view("FAOD").find(cmd[2]) != cmd.npos)
                continue;
            if (cmd.substr(0, 4) == "%ADD")
                tools[code(cmd.substr(4))] = true;
        }
        else if (cmd.substr(0, 3) != "G04" && cmd.substr(0, 2) != "G4")
        {
            auto d = cmd.rfind('D');
            if (d != cmd.npos)
            {
                int id = code(cmd.substr(d + 1));
                if (id >= 10)
                {
                    if (!tools[id])
                        throw std::runtime_error("Undefined aperture D" + std::to_string(id));
                    selected = true;
                }
                else if (id == 3 && !selected)
                    throw std::runtime_error("Flash without aperture");
            }
        }
        bytes.insert(bytes.end(), cmd.begin(), cmd.end());
        bytes.push_back('\n');
    }
    GerberParser parser(bytes);
    auto board = parser.GetGerber();
    if (!board || board->GetLayers().empty())
        throw std::runtime_error("Invalid or unsupported Gerber data");
    if (board->IsNegative())
        throw std::runtime_error("Negative image requires a board boundary");
    GerberDocument doc;
    doc.inches = board->Unit() == UnitType::guInches;
    for (auto *a : board->GetApertureList())
        if (a)
            doc.tools.emplace(a->Code(), Recorder{}.capture(a));
    for (auto *src : board->GetLayers())
    {
        doc.layers.push_back(
            {src->GetName(), src->IsNegative(), src->count_x_, src->count_y_, nm({src->step_x_, src->step_y_}), {}});
        Recorder{}.capture(src, doc.layers.back());
    }
    doc.compose();
    return doc;
}

GerberDocument GerberDocument::read(const std::filesystem::path &file)
{
    std::ifstream in(file, std::ios::binary);
    if (!in)
        throw std::runtime_error("Cannot open " + file.u8string());
    std::string data{std::istreambuf_iterator<char>(in), {}};
    auto doc = parse(data);
    doc.source = file;
    return doc;
}
} // namespace titan
